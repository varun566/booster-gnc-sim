# Progress

## Decisions

- Commits: the build plan says one commit per task, and the owner's instructions say one commit per phase named `phase N: <summary>`. The owner's instructions win.
- `pytest.ini` was replaced by the pytest section in `pyproject.toml`, so there is one source of config.
- `matplotlib` (plots) and `ruff` (lint) were added to `requirements.txt`. The plan allows or asks for both.
- The owner's instructions mention coverage minimums, SQL, gap files and an answer key. The build plan has none of these, so they do not apply here.

## Phase 1: repo hygiene
- Done: `pyproject.toml`, ruff config, Makefile, CI matrix (3.11 and 3.12), `docs/assumptions.md`.
- Results: 13 of 13 tests pass and ruff is clean, on local Python 3.12 and local Python 3.11.
- Open: CI itself has not run, because the repo is not on GitHub yet (see `HUMAN_STEPS.md`). The `plots` and `mission` make targets point at scripts that arrive in Phases 3 and 7.
- Next: Phase 2, dynamics fidelity.
