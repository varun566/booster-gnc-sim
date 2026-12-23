"""Full booster mission: liftoff to touchdown in one run.

Phases: ascent, stage separation, boostback, coast, entry burn, unpowered descent, landing burn.
One MissionConfig sets the whole flight. Each phase starts from the exact end state of the last.
"""
import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import numpy as np

from . import frames
from .constants import OMEGA_EARTH
from .dynamics import spherical
from .events import (
    air_speed,
    altitude,
    altitude_event,
    apogee_event,
    dynamic_pressure,
    ground_event,
    meco_event,
    predict_impact,
    propagate_to_event,
    separate_stage,
    surface_distance,
)
from .guidance.ascent import AscentProgram, ascent_control
from .guidance.boostback import BoostbackConfig, fly_boostback
from .guidance.entry import EntryConfig, entry_trigger, fly_entry_burn
from .guidance.pdg import PDGSolver, find_ignition
from .landing import fly_landing
from .vehicle import ILLUSTRATIVE_CD_ENTRY_TABLE, ILLUSTRATIVE_CD_TABLE, Vehicle, engine_cluster

BOOSTER_DRY = 30_000.0       # kg, illustrative


def _no_thrust(t, x):
    return np.zeros(3)


@dataclass(frozen=True)
class MissionConfig:
    """Illustrative numbers only, not any real vehicle."""
    lat_deg: float = 30.0                     # launch site
    lon_deg: float = -80.0
    lz_lat_deg: float = 30.0                  # landing zone: back at the launch site
    lz_lon_deg: float = -80.0
    liftoff_mass: float = 500_000.0           # kg
    upper_stage_mass: float = 115_000.0       # kg, leaves at separation
    booster_reserve: float = 60_000.0         # kg of booster propellant left at MECO
    landing_propellant: float = 13_000.0      # kg protected for the landing burn
    landing_reserve: float = 2_000.0          # kg that PDG must leave unused at ignition
    separation_coast: float = 5.0             # s between separation and the boostback burn
    ignition_search_altitude: float = 10e3    # m, start looking for a feasible landing burn here
    dt: float = 0.1                           # s, integration step
    predict_dt: float = 1.0                   # s, step inside the impact predictor
    ascent: AscentProgram = field(default_factory=AscentProgram)
    boostback: BoostbackConfig = field(default_factory=BoostbackConfig)
    entry: EntryConfig = field(default_factory=EntryConfig)
    stack: Vehicle = engine_cluster(6, BOOSTER_DRY, ILLUSTRATIVE_CD_TABLE)
    booster_three_engines: Vehicle = engine_cluster(3, BOOSTER_DRY, ILLUSTRATIVE_CD_ENTRY_TABLE)
    booster_one_engine: Vehicle = engine_cluster(1, BOOSTER_DRY, ILLUSTRATIVE_CD_ENTRY_TABLE)


class _Log:
    """Trajectory samples with a phase label, plus the event timeline."""

    def __init__(self):
        self.t, self.x, self.phase, self.events = [], [], [], []

    def add(self, phase: str, ts: Sequence[float], xs: Sequence[np.ndarray]) -> None:
        self.t.extend(ts)
        self.x.extend(xs)
        self.phase.extend([phase] * len(ts))

    def event(self, name: str, t: float, x: np.ndarray) -> None:
        self.events.append({"event": name, "t_s": float(t), "altitude_m": altitude(x),
                            "air_speed_mps": air_speed(x), "mass_kg": float(x[6])})


def descend_to_impact(cfg: MissionConfig, t: float, x: np.ndarray) -> np.ndarray:
    """ECEF impact point if the booster coasts, flies its planned entry burn, then falls unpowered.

    Boostback targets this point. A plain unpowered prediction would miss the range that the
    entry burn takes away.
    """
    veh = cfg.booster_three_engines
    coast = spherical(veh, _no_thrust, OMEGA_EARTH)
    ts, xs, _ = propagate_to_event(coast, t, x, entry_trigger(cfg.entry), cfg.predict_dt, t + 2000.0)
    ts, xs = fly_entry_burn(veh, cfg.entry, ts[-1], xs[-1],
                            veh.m_dry + cfg.landing_propellant, cfg.predict_dt)
    return predict_impact(veh, ts[-1], xs[-1], dt=cfg.predict_dt).r_ecef


def fly_mission(cfg: MissionConfig | None = None) -> dict:
    """Fly the whole profile. Returns a JSON-ready `summary` and the `trajectory` arrays."""
    cfg = cfg or MissionConfig()
    lat, lon = math.radians(cfg.lat_deg), math.radians(cfg.lon_deg)
    lz = math.radians(cfg.lz_lat_deg), math.radians(cfg.lz_lon_deg)
    lz_ecef = frames.geodetic_to_ecef(*lz)
    three, one = cfg.booster_three_engines, cfg.booster_one_engine
    log, burns = _Log(), {}

    # Ascent: liftoff to main engine cutoff (MECO).
    r, v = frames.launch_site_state(lat, lon)
    x = np.concatenate([r, v, [cfg.liftoff_mass]])
    log.event("liftoff", 0.0, x)
    meco_mass = BOOSTER_DRY + cfg.booster_reserve + cfg.upper_stage_mass
    f = spherical(cfg.stack, ascent_control(cfg.stack, cfg.ascent), OMEGA_EARTH)
    ts, xs, hit = propagate_to_event(f, 0.0, x, meco_event(meco_mass), cfg.dt, 600.0)
    if not hit or min(altitude(s) for s in xs) < -1.0:
        raise RuntimeError("ascent failed to reach MECO above ground")
    log.add("ascent", ts, xs)
    q = np.array([dynamic_pressure(s) for s in xs])
    log.event("ascent max-Q", ts[q.argmax()], xs[q.argmax()])
    log.event("MECO", ts[-1], xs[-1])
    ascent_max_q, burns["ascent"] = q.max(), xs[0][6] - xs[-1][6]

    # Stage separation and a short coast.
    t, x = ts[-1], separate_stage(xs[-1], BOOSTER_DRY + cfg.booster_reserve)
    log.event("stage separation", t, x)
    coast = spherical(three, _no_thrust, OMEGA_EARTH)
    iip_at_separation = surface_distance(predict_impact(three, t, x).r_ecef, lz_ecef)
    ts, xs, _ = propagate_to_event(coast, t, x, lambda _t, _x: 1.0, cfg.dt, t + cfg.separation_coast)
    log.add("coast", ts, xs)

    # Boostback: steer the impact point to the landing zone.
    log.event("boostback start", ts[-1], xs[-1])
    bb = fly_boostback(three, lambda _t, _x: descend_to_impact(cfg, _t, _x), lz_ecef, ts[-1], xs[-1],
                       three.m_dry + cfg.landing_propellant, cfg.boostback)
    log.add("boostback", bb["t"], bb["x"])
    log.event("boostback cutoff", bb["t"][-1], bb["x"][-1])
    burns["boostback"] = bb["x"][0][6] - bb["x"][-1][6]

    # Coast over the top and down to the entry burn.
    ts, xs, _ = propagate_to_event(coast, bb["t"][-1], bb["x"][-1], apogee_event, cfg.dt,
                                   bb["t"][-1] + 1000.0)
    log.add("coast", ts, xs)
    log.event("apogee", ts[-1], xs[-1])
    ts, xs, _ = propagate_to_event(coast, ts[-1], xs[-1], entry_trigger(cfg.entry), cfg.dt, ts[-1] + 1000.0)
    log.add("coast", ts, xs)
    t_entry, x_entry = ts[-1], xs[-1]

    # Reference case for the entry burn: the same state falling with the engines off.
    _, xs_off, _ = propagate_to_event(coast, t_entry, x_entry, ground_event, cfg.dt, t_entry + 1000.0)
    q_without = max(dynamic_pressure(s) for s in xs_off)

    log.event("entry burn start", t_entry, x_entry)
    ts, xs = fly_entry_burn(three, cfg.entry, t_entry, x_entry, three.m_dry + cfg.landing_propellant, cfg.dt)
    log.add("entry burn", ts, xs)
    log.event("entry burn cutoff", ts[-1], xs[-1])
    burns["entry"] = xs[0][6] - xs[-1][6]
    q_entry = [dynamic_pressure(s) for s in xs]

    # Unpowered descent, then search forward along it for the landing-burn ignition point.
    ts, xs, _ = propagate_to_event(coast, ts[-1], xs[-1], altitude_event(cfg.ignition_search_altitude),
                                   cfg.dt, ts[-1] + 500.0)
    ts2, xs2, _ = propagate_to_event(coast, ts[-1], xs[-1], ground_event, cfg.dt, ts[-1] + 500.0)
    enu = [np.concatenate(frames.eci_to_enu(s[:3], s[3:6], ti, *lz)) for ti, s in zip(ts2, xs2, strict=True)]
    enu = np.array(enu)
    every = max(round(0.5 / cfg.dt), 1)                       # try ignition every 0.5 s
    solver = PDGSolver(one)
    found = find_ignition(solver, enu[::every, :3], enu[::every, 3:], xs2[::every, 6], cfg.landing_reserve)
    if found is None:
        raise RuntimeError("no feasible landing-burn ignition point")
    k, tf = found[0] * every, found[1]
    ts, xs = np.concatenate([ts, ts2[1:k + 1]]), np.concatenate([xs, xs2[1:k + 1]])
    log.add("descent", ts, xs)
    log.event("landing burn ignition", ts[-1], xs[-1])
    q_entry += [dynamic_pressure(s) for s in xs]

    # Landing burn, flown in the local ENU frame.
    t_ign, x_ign = ts[-1], xs[-1]
    land = fly_landing(solver, enu[k, :3], enu[k, 3:], x_ign[6], tf, record=True)
    hist = land["history"]
    t_land = t_ign + hist[:, 0]
    x_land = [np.concatenate([*frames.enu_to_eci(h[1:4], h[4:7], ti, *lz), [h[7]]])
              for ti, h in zip(t_land, hist, strict=True)]
    log.add("landing burn", t_land, x_land)
    x_td = np.concatenate([*frames.enu_to_eci(land["r"], land["v"], t_ign + land["t"], *lz), [land["m"]]])
    log.event("touchdown", t_ign + land["t"], x_td)
    burns["landing"] = land["fuel"]
    q_entry += [dynamic_pressure(s) for s in x_land]

    summary = {
        "events": log.events,
        "ascent_max_q_pa": float(ascent_max_q),
        "entry_max_q_without_burn_pa": float(q_without),
        "entry_max_q_with_burn_pa": float(max(q_entry)),
        "entry_q_limit_pa": cfg.entry.q_limit,
        "impact_error_at_separation_m": float(iip_at_separation),
        "impact_error_at_boostback_cutoff_m": float(bb["errors"][-1]),
        "boostback_cutoff_reason": bb["reason"],
        "ignition_offset_m": float(np.hypot(enu[k, 0], enu[k, 1])),
        "propellant_kg": {name: float(kg) for name, kg in burns.items()},
        "propellant_left_kg": float(land["m"] - BOOSTER_DRY),
        "landing_miss_m": land["miss"],
        "touchdown_speed_mps": land["touchdown_speed"],
        "landing_max_turn_deg": land["max_turn_deg"],
        "guidance_solves": land["solves"],
        "guidance_failures": land["fails"],
        "out_of_propellant": land["out_of_prop"],
    }
    trajectory = {"t": np.array(log.t), "x": np.array(log.x), "phase": np.array(log.phase), "landing": hist}
    return {"summary": summary, "trajectory": trajectory}
