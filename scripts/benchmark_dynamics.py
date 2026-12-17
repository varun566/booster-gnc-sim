"""Integrator check: energy drift of a 400 km circular orbit over 10 periods at dt = 1 s.

  python scripts/benchmark_dynamics.py      writes results/energy.json
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.constants import MU_EARTH, R_EARTH
from gnc.dynamics import specific_energy, spherical
from gnc.integrate import propagate
from gnc.vehicle import Vehicle
from scripts.common import write_json


def main() -> None:
    r = R_EARTH + 400e3
    period = 2.0 * math.pi * math.sqrt(r**3 / MU_EARTH)          # Kepler's third law
    x0 = np.array([r, 0.0, 0.0, 0.0, math.sqrt(MU_EARTH / r), 0.0, 1000.0])
    _, xs = propagate(spherical(Vehicle(), lambda t, x: np.zeros(3)), x0, 0.0, 10 * period, 1.0)
    e = np.array([specific_energy(x) for x in xs])
    out = {"orbits": 10, "altitude_m": 400e3, "dt_s": 1.0,
           "max_relative_energy_drift": float(np.abs(e / e[0] - 1.0).max()),
           "closure_error_m": float(np.linalg.norm(xs[-1, :3] - x0[:3]))}
    write_json("energy.json", out)
    print(out)


if __name__ == "__main__":
    main()
