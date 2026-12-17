"""Gravity-turn ascent, ballistic coast and atmospheric entry with spherical 3-DOF dynamics.

  python scripts/ascent_entry_demo.py

Illustrative first-stage numbers only. Prints the events an analyst checks first:
max dynamic pressure, MECO state, apogee and the peak entry deceleration.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.atmosphere import density           # noqa: E402
from gnc.constants import R_EARTH            # noqa: E402
from gnc.dynamics import spherical           # noqa: E402
from gnc.integrate import rk4_step           # noqa: E402
from gnc.vehicle import Vehicle              # noqa: E402

stage = Vehicle(thrust_max=7.6e6, thrust_min=3.0e6, isp=300.0, m_dry=30_000.0, cd=0.5, area=10.5)
M0, M_MECO = 549_000.0, 140_000.0            # liftoff mass; cutoff mass includes the upper stage
M_BOOSTER_AFTER_SEP = 35_000.0                # booster dry mass plus residual propellant
PITCH_KICK_T, PITCH_KICK_DEG = 8.0, float(os.environ.get("KICK_DEG", 0.75))


def control(t, x):
    if x[6] <= M_MECO:
        return np.zeros(3)
    r, v = x[:3], x[3:6]
    up = r / np.linalg.norm(r)
    if t < PITCH_KICK_T:
        d = up
    elif np.linalg.norm(v) < 1.0:
        d = up
    else:
        d = v / np.linalg.norm(v)                 # gravity turn: thrust along velocity
    return stage.thrust_max * d


def run(dt=0.1):
    x = np.array([R_EARTH, 0, 0, 0, 0, 0, M0])
    f = spherical(stage, control)
    t, kicked, events = 0.0, False, {"max_q": (0.0, 0.0), "entry_q": (0.0, 0.0)}
    peak_decel, apogee = 0.0, 0.0
    while True:
        if not kicked and t >= PITCH_KICK_T:
            k = np.radians(PITCH_KICK_DEG)        # tip velocity downrange by a few degrees
            sp = np.linalg.norm(x[3:6])
            x[3:6] = sp * np.array([np.cos(k), np.sin(k), 0.0])
            kicked = True
        x_new = rk4_step(f, t, x, dt)
        t += dt
        alt = np.linalg.norm(x_new[:3]) - R_EARTH
        q = 0.5 * density(alt) * np.linalg.norm(x_new[3:6]) ** 2
        key = "entry_q" if "meco" in events else "max_q"
        if q > events[key][0]:
            events[key] = (q, t)
        if x[6] > M_MECO >= x_new[6]:
            events["meco"] = (t, alt, np.linalg.norm(x_new[3:6]))
            x_new[6] = M_BOOSTER_AFTER_SEP            # stage separation: booster flies on alone
        apogee = max(apogee, alt)
        if "meco" in events:
            a = (f(t, x_new)[3:6] - (-3.986004418e14 * x_new[:3] / np.linalg.norm(x_new[:3]) ** 3))
            peak_decel = max(peak_decel, np.linalg.norm(a) / 9.80665)
        x = x_new
        if alt < 0 or t > 2000:
            break
    print(f"ascent max-Q {events['max_q'][0] / 1000:.1f} kPa at T+{events['max_q'][1]:.0f} s")
    if "meco" not in events:
        print(f"vehicle hit the ground at T+{t:.0f} s before MECO: pitch kick too large")
        return
    t_m, h_m, v_m = events["meco"]
    print(f"MECO T+{t_m:.0f} s at {h_m / 1000:.1f} km, {v_m:.0f} m/s")
    print(f"apogee {apogee / 1000:.1f} km, impact T+{t:.0f} s")
    print(f"entry max-Q {events['entry_q'][0] / 1000:.0f} kPa, peak drag deceleration {peak_decel:.1f} g "
          "(unpowered, no boostback or entry burn yet)")


if __name__ == "__main__":
    run()
