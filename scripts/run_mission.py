"""Fly the nominal mission from liftoff to touchdown and write the results.

  python scripts/run_mission.py

Writes results/mission.json (summary) and results/mission_trajectory.npz (samples for the plots).
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.mission import fly_mission
from scripts.common import RESULTS, write_json


def main() -> None:
    res = fly_mission()
    s = res["summary"]
    write_json("mission.json", s)
    np.savez_compressed(os.path.join(RESULTS, "mission_trajectory.npz"), **res["trajectory"])

    print(f"{'event':<24}{'T+ s':>8}{'alt km':>9}{'speed m/s':>11}{'mass t':>9}")
    for e in s["events"]:
        print(f"{e['event']:<24}{e['t_s']:>8.1f}{e['altitude_m'] / 1000:>9.2f}"
              f"{e['air_speed_mps']:>11.1f}{e['mass_kg'] / 1000:>9.2f}")
    for key, value in s.items():
        if key != "events":
            print(f"{key}: {value}")


if __name__ == "__main__":
    main()
