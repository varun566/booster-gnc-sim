"""Measure every analytic check and write the results.

  python scripts/validate.py

Writes results/validation.json and the results table in docs/validation.md. The pass or fail
decisions live in tests/. This script records how large each error actually is.
"""
import math
import os
import sys
from dataclasses import replace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc import events, frames
from gnc.atmosphere import R0_GEOPOT, atmosphere, speed_of_sound
from gnc.constants import (
    G0,
    J2_EARTH,
    MU_EARTH,
    OMEGA_EARTH,
    P0_SEA_LEVEL,
    R_EARTH,
    WGS84_F,
)
from gnc.dynamics import air_relative_velocity, flat, specific_energy, spherical
from gnc.guidance.pdg import PDGSolver
from gnc.guidance.scvx import SCvxSolver
from gnc.integrate import propagate
from gnc.mission import MissionConfig, fly_mission
from gnc.vehicle import Vehicle, engine_cluster
from scripts.common import ROOT, write_json
from tests.test_atmosphere import LAYERS, PUBLISHED, TABLE
from tests.test_pdg import _random_starts

BEGIN, END = "<!-- validation:begin -->", "<!-- validation:end -->"
NO_DRAG = replace(Vehicle(), cd=0.0)


def coast(t: float, x: np.ndarray) -> np.ndarray:
    return np.zeros(3)


def rel(value: float, reference: float) -> float:
    return abs(value / reference - 1.0)


def orbit(perigee: float, apogee: float, inclination: float = 0.0) -> tuple[np.ndarray, float]:
    """State at perigee and period, for altitudes in m."""
    rp, a = R_EARTH + perigee, R_EARTH + 0.5 * (perigee + apogee)
    v = math.sqrt(MU_EARTH * (2.0 / rp - 1.0 / a))                          # vis-viva
    x = np.array([rp, 0, 0, 0, v * math.cos(inclination), v * math.sin(inclination), 1000.0])
    return x, 2.0 * math.pi * math.sqrt(a**3 / MU_EARTH)                    # Kepler's third law


def atmosphere_checks() -> list[tuple]:
    bases = max(rel(got, ref) for H, *refs in TABLE
                for got, ref in zip(atmosphere(R0_GEOPOT * H / (R0_GEOPOT - H)), refs, strict=True))
    table = max(rel(got, ref) for h, *refs in PUBLISHED for got, ref in zip(atmosphere(h), refs, strict=True))
    worst = 0.0
    for h in np.arange(0.0, 86_001.0, 1000.0):
        H = R0_GEOPOT * h / (R0_GEOPOT + h)
        Hb, Tb, Pb, lapse = [layer for layer in LAYERS if layer[0] <= H][-1]
        T = Tb + lapse * (H - Hb)
        k = G0 / 287.05287
        P = Pb * (Tb / T) ** (k / lapse) if lapse else Pb * math.exp(-k * (H - Hb) / Tb)
        worst = max(worst, rel(atmosphere(h)[1], P))
    sound = max(abs(speed_of_sound(0.0) - 340.294), abs(speed_of_sound(15_000.0) - 295.069))
    return [("Atmosphere at 5 layer bases", "USSA76 table", bases, "relative", "0.1%"),
            ("Atmosphere at 7 altitudes", "USSA76 table", table, "relative", "0.1%"),
            ("Pressure every 1 km, 0 to 86 km", "closed-form layer equations", worst, "relative", "1e-5"),
            ("Speed of sound", "USSA76 table", sound, "m/s", "0.01 m/s")]


def dynamics_checks() -> list[tuple]:
    f = spherical(Vehicle(), coast)
    x0, period = orbit(400e3, 400e3)
    _, xs = propagate(f, x0, 0.0, 10 * period, 1.0)
    ten = max(rel(specific_energy(x), specific_energy(x0)) for x in xs)
    five = 0.0
    for perigee, apogee in ((200, 200), (400, 400), (1000, 1000), (200, 2000), (400, 10_000)):
        x, p = orbit(1e3 * perigee, 1e3 * apogee)
        _, xs = propagate(f, x, 0.0, 5 * p, 5.0)
        five = max(five, max(rel(specific_energy(s), specific_energy(x)) for s in xs))
    miss = [np.linalg.norm(propagate(f, x0, 0.0, period, period / n)[1][-1, :3] - x0[:3]) for n in (100, 200)]
    order = math.log2(miss[0] / miss[1])
    rocket = 0.0
    for thrust in (180e3, 285e3, 390e3, 495e3, 600e3):
        for t_burn in (2.0, 5.0, 10.0):
            start = np.array([0, 0, 100e3, 0, 0, 0, 30_000.0])
            burn = flat(Vehicle(), lambda t, x, T=thrust: np.array([0.0, 0.0, T]))
            _, xs = propagate(burn, start, 0.0, t_burn, 0.02)
            c = Vehicle().isp * G0                                           # exhaust speed
            mf = 30_000.0 - thrust * t_burn / c
            rocket = max(rocket, rel(xs[-1, 5], c * math.log(30_000.0 / mf) - G0 * t_burn))
    inc = math.radians(51.6)
    x, _ = orbit(400e3, 400e3, inc)
    _, xs = propagate(spherical(Vehicle(), coast, j2=True), x, 0.0, 86_400.0, 20.0)
    h = np.cross(xs[:, :3], xs[:, 3:6])
    raan = np.unwrap(np.arctan2(h[:, 0], -h[:, 1]))
    r = R_EARTH + 400e3
    expected = -1.5 * math.sqrt(MU_EARTH / r**3) * J2_EARTH * (R_EARTH / r) ** 2 * math.cos(inc) * 86_400.0
    return [("Energy, 10 circular orbits, dt = 1 s", "two-body energy is constant", ten, "relative", "1e-6"),
            ("Energy, 5 orbits, 5 shapes, dt = 5 s", "two-body energy is constant", five, "relative", "1e-8"),
            ("RK4 convergence order", "4 or higher", order, "order", "3.7 to 5.3"),
            ("Rocket equation, 15 burns", "dv = Isp g0 ln(m0/mf) - g0 t", rocket, "relative", "1e-8"),
            ("J2 nodal regression, 1 day", "-1.5 n J2 (R/p)^2 cos i", rel(raan[-1] - raan[0], expected),
             "relative", "2%")]


def vehicle_and_frame_checks() -> list[tuple]:
    r, v = frames.launch_site_state(math.radians(30.0), math.radians(-80.0), 5000.0)
    drift = float(np.linalg.norm(air_relative_velocity(r, v, OMEGA_EARTH)))
    veh = engine_cluster(1, 30_000.0, None)
    loss = veh.full_thrust(0.0) - veh.full_thrust(P0_SEA_LEVEL)
    polar = abs(frames.geodetic_to_ecef(math.pi / 2, 0.0, 0.0, WGS84_F)[2] - 6356752.3142)
    return [("Vehicle at rest on the pad", "zero air-relative speed", drift, "m/s", "1e-9 m/s"),
            ("Sea-level thrust loss", "p0 A_exit", rel(loss, P0_SEA_LEVEL * veh.exit_area),
             "relative", "1e-12"),
            ("WGS-84 polar radius", "6356752.3142 m", polar, "m", "1 mm")]


def event_checks() -> list[tuple]:
    f = spherical(NO_DRAG, coast)
    up = np.array([R_EARTH, 0, 0, 1000.0, 0, 0, 30_000.0])
    _, xs, _ = events.propagate_to_event(f, 0.0, up, events.apogee_event, 1.0, 500.0)
    apogee = 1.0 / (1.0 / R_EARTH - 1000.0**2 / (2.0 * MU_EARTH)) - R_EARTH   # energy conservation
    pad, ranges = np.array([R_EARTH, 0.0, 0.0]), []
    for theta in np.radians([30.0, 45.0, 60.0]):
        x = np.array([R_EARTH + 0.001, 0, 0, 300.0 * math.sin(theta), 300.0 * math.cos(theta), 0, 30_000.0])
        got = events.surface_distance(events.predict_impact(NO_DRAG, 0.0, x, omega=0.0).r_ecef, pad)
        ranges.append(rel(got, 300.0**2 * math.sin(2.0 * theta) / G0))
    r, v = frames.enu_to_eci(np.array([0, 0, 0.001]), np.array([0, 0, 500.0]), 0.0, 0.0, 0.0)
    west = -events.predict_impact(NO_DRAG, 0.0, np.concatenate([r, v, [30_000.0]]), dt=0.5).r_ecef[1]
    return [("Apogee of a vertical shot", "energy conservation", rel(events.altitude(xs[-1]), apogee),
             "relative", "1e-6"),
            ("IIP range without drag, 3 angles", "v^2 sin(2 theta) / g", max(ranges), "relative", "1%"),
            ("IIP drift on a rotating Earth", "(4/3) omega v^3 / g^2, west",
             rel(west, 4.0 / 3.0 * OMEGA_EARTH * 500.0**3 / G0**2), "relative", "2%")]


def guidance_checks() -> list[tuple]:
    veh = Vehicle()
    solver = PDGSolver(veh)
    slack, bound = 0.0, 0.0
    for r0, v0, m0 in _random_starts():
        sol = solver.solve(r0, v0, m0, 24.0)
        u = np.linalg.norm(sol["u"], axis=1)
        thrust = np.linalg.norm(sol["thrust"], axis=1)
        # Propellant charged through the slack against propellant the delivered thrust needs.
        slack = max(slack, rel(math.log(m0 / sol["m"][-1]), u.sum() * sol["dt"] / (veh.isp * G0)))
        bound = max(bound, 1.0 - thrust.min() / veh.thrust_min, thrust.max() / veh.thrust_max - 1.0)
    r0, v0 = np.array([400.0, -300.0, 1500.0]), np.array([-20.0, 15.0, -90.0])
    no_drag = SCvxSolver(veh, cd_scale=0.0).solve(r0, v0, 25_000.0, 19.5)["fuel"]
    lossless = solver.solve(r0, v0, 25_000.0, 19.5)["fuel"]
    cfg = MissionConfig()
    s = fly_mission(cfg)["summary"]
    total = (cfg.booster_one_engine.m_dry + cfg.upper_stage_mass + s["propellant_left_kg"]
             + sum(s["propellant_kg"].values()))
    return [("PDG thrust bounds, 50 random starts", "problem statement", max(bound, 0.0), "relative", "1%"),
            ("Lossless slack, 50 random starts", "propellant for delivered thrust", slack,
             "relative", "0.1%"),
            ("SCvx with zero drag, fuel", "lossless PDG", rel(no_drag, lossless), "relative", "0.1%"),
            ("Mission mass budget", "sum of all burns", abs(total - cfg.liftoff_mass), "kg", "0.1 kg")]


def main() -> None:
    rows = [*atmosphere_checks(), *dynamics_checks(), *vehicle_and_frame_checks(), *event_checks(),
            *guidance_checks()]
    keys = ("check", "reference", "measured", "unit", "test_limit")
    write_json("validation.json", {"checks": [
        dict(zip(keys, (check, ref, float(value), unit, limit), strict=True))
        for check, ref, value, unit, limit in rows]})
    lines = ["| Check | Reference | Measured error | Test limit |", "|---|---|---|---|"]
    for check, ref, value, unit, limit in rows:
        shown = f"{value:.2f} (order)" if unit == "order" else f"{value:.1e} {unit}"
        lines.append(f"| {check} | {ref} | {shown} | {limit} |")
    path = os.path.join(ROOT, "docs", "validation.md")
    with open(path) as fh:
        head, rest = fh.read().split(BEGIN)
    with open(path, "w") as fh:
        fh.write(head + BEGIN + "\n" + "\n".join(lines) + "\n" + END + rest.split(END)[1])
    print("\n".join(lines))


if __name__ == "__main__":
    main()
