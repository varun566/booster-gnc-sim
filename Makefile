PY ?= .venv/bin/python

.PHONY: setup test test-fast lint bench plots mission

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

mission:
	$(PY) scripts/run_mission.py

plots:
	$(PY) scripts/make_plots.py
