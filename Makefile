PY ?= .venv/bin/python

.PHONY: setup test test-fast lint bench plots mission tables replay all

setup:
	python3 -m venv .venv
	$(PY) -m pip install -r requirements.txt

test:
	$(PY) -m pytest -q

test-fast:
	$(PY) -m pytest -q -m "not slow"

lint:
	$(PY) -m ruff check .

bench:
	$(PY) scripts/benchmark_pdg.py solve --n 200
	$(PY) scripts/benchmark_pdg.py dispersion --cases 500 --seed 7
	$(PY) scripts/benchmark_dynamics.py
	$(PY) scripts/guidance_tradeoffs.py
	$(PY) scripts/validate.py
	$(PY) scripts/record_tests.py

tables:
	$(PY) scripts/make_readme_tables.py

mission:
	$(PY) scripts/run_mission.py

plots:
	$(PY) scripts/make_plots.py

replay:
	$(PY) scripts/make_replay.py

# Regenerate everything in results/, the README tables and the replay page.
all: mission bench plots tables replay
