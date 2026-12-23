"""The replay page must show the committed results, not an older run."""
import csv
import json
import os

import pytest

from scripts.common import RESULTS, ROOT, read_json


@pytest.fixture(scope="module")
def data() -> dict:
    with open(os.path.join(ROOT, "docs", "replay", "index.html")) as fh:
        page = fh.read()
    start = page.index("const DATA = ") + len("const DATA = ")
    return json.JSONDecoder().raw_decode(page[start:])[0]


def test_replay_matches_mission_results(data):
    mission = read_json("mission.json")
    assert [e["event"] for e in data["events"]] == [e["event"] for e in mission["events"]]
    for shown, saved in zip(data["events"], mission["events"], strict=True):
        assert shown["t_s"] == pytest.approx(saved["t_s"], abs=0.01)
    assert data["summary"]["propellant_left_kg"] == pytest.approx(mission["propellant_left_kg"], rel=1e-3)
    ascent = next(p for p in data["phases"] if p["name"] == "ascent")
    assert max(r[8] for r in ascent["rows"]) == pytest.approx(mission["ascent_max_q_pa"] / 1e3, rel=1e-2)


def test_replay_landings_match_the_dispersion_benchmark(data):
    with open(os.path.join(RESULTS, "dispersion.csv")) as fh:
        rows = list(csv.DictReader(fh))[:len(data["landings"])]
    assert len(rows) == 100
    for shown, saved in zip(data["landings"], rows, strict=True):
        assert shown["miss"] == pytest.approx(float(saved["miss_m"]), abs=1e-3)
        assert shown["v"] == pytest.approx(float(saved["touchdown_mps"]), abs=1e-2)
