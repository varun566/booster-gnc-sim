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

## Phase 2: dynamics fidelity
- Done: Earth rotation, `frames.py`, J2 flag, pressure-dependent thrust, `Cd(Mach)`, speed of sound.
- Results: 40 tests pass. With the new options off, the trajectory and the nominal landing match values recorded from the starter before the changes.
- Decision: `control(t, x)` returns delivered thrust, and the vehicle converts it to mass flow. With `isp_vac=None` the old constant-Isp model applies, so the defaults are unchanged.
- Decision: PDG subtracts the nozzle back-pressure loss from `ln(m)` as a per-step constant, so it stays a SOCP.
- Fix: the atmosphere returned zero pressure at exactly 86 km. It now returns the model value there and zero above.
- Open: none.
- Next: Phase 3, full mission.

## Phase 3: full mission
- Done: ascent program, events with bisection, IIP predictor, boostback, entry burn, ignition search, `mission.py`, `scripts/run_mission.py`.
- Results: 63 tests pass. The nominal mission lands well inside 1 m at 1.0 m/s, and the entry burn takes entry max-Q from 344 kPa to 63 kPa against an 80 kPa limit. The final numbers are in `results/mission.json`.
- Checked by hand: the same config also lands with dt of 0.05 and 0.2 s, from the equator, from 45 degrees north on a 60 degree azimuth, and with the landing zone moved about 5 km west.
- Decision: the illustrative vehicle (6 engines of 1.2 MN at sea level, 30 t dry) was sized with a parameter sweep. The first sizing, with 0.9 MN engines, could not stop the booster on one engine. This tunes the vehicle design, not a benchmark.
- Decision: boostback thrusts horizontally from the impact point toward the landing zone. This starts out against the horizontal velocity, as the plan says, and it also removes cross-range error.
- Decision: boostback targets the impact point that includes the planned entry burn, because that burn removes range.
- Decision: "entry max-Q without the burn" means the state at entry-burn start, falling with engines off.
- Known limit: the millimetre-level nominal miss reflects a mission with no dispersions and perfect navigation. The dispersion benchmark is the meaningful accuracy number.
- Next: Phase 4, guidance upgrades.

## Phase 4: guidance upgrades
- Done: drag study at four drag levels, SCvx planner (stretch goal), guidance-rate and gate-height sweep, `scripts/guidance_tradeoffs.py`.
- Results: 71 tests pass. SCvx converges in 3 to 4 iterations on the nominal cases. Numbers are in `results/guidance_tradeoffs.json`.
- Finding: the first SCvx version held drag constant over each step and crashed from the fast start (30 m/s at half drag). Planning with spare thrust or longer burns did not fix it. Averaging drag over each step did.
- Finding: a 20 m gate wastes propellant, because the terminal phase descends at 1 m/s. Some cases run out.
- Decision: the mission still uses the drag-free PDG, as the plan specifies. SCvx is a drop-in replacement but takes several times longer per plan.
- Next: Phase 5, test suite.

## Phase 5: test suite
- Done: every parametrized group in the plan, the golden mission file, and a separate CI job for slow tests.
- Results: 243 tests pass on local Python 3.12 and 3.11 (226 fast, 17 slow), in about 21 s.
- Decision: the plan says "about 120" tests, but the groups it lists (87 altitudes, 50 PDG starts and others) add up to more. The count is the real pytest count. Most of it is parametrized cases, not separate test functions.
- Next: Phase 6, benchmarks.

## Phase 6: benchmarks and results
- Done: JSON output with CPU details for every benchmark, `make_readme_tables.py`, `record_tests.py`.
- Results: the final numbers come from one `make all` in a fresh clone with a fresh environment.
- Finding: 91 of the 200 timed solves are infeasible, because the script fixes the flight time at the nominal optimum. Feasible-only latency is now reported separately.
- Finding: all 500 dispersed cases land within 1 m, but 2 touch down faster than 2 m/s and 1 of those runs out of propellant.

## Phase 7: documentation and polish
- Done: four plots, PDG derivation, validation, README with generated tables.
- Results: 243 tests pass and ruff is clean. Line coverage of `gnc/` is 98%, measured with a temporary coverage install. The plan sets no minimum.
- Open: guidance sometimes swings to the 25 degree tilt limit. The cause is not isolated (see README).
- Open: CI has not run, and the repo is not public. See `HUMAN_STEPS.md`.
- Next: the human steps.

## After publishing: first CI run
- The first CI run failed on one PDG test on Linux (random start 28): the slack gap was 0.102% against a 0.1% tolerance. The test was right.
- Cause: the solver variables were badly scaled, so Clarabel stopped early (`optimal_inaccurate`) on up to 32 of 50 random starts.
- Fix: variables are scaled to order one. No solve in that check stops early now, and the largest slack gap is about 2e-7. The tolerance did not change.
- Side effect: re-planned landings differ. Two landing references were recorded again. Mission events up to landing-burn ignition are unchanged.
- The honest numbers are slightly worse in places: 499 of 500 dispersed cases land within 1 m (it was 500), and the nominal mission has about 0.8 t of propellant left (it was 3.3 t). The mission planner ignores drag, so an accurate plan still burns extra propellant. Using SCvx in the mission is the next improvement.

## Fix: tilt swings in the landing burn
- Cause: drag put the vehicle behind its plan, but guidance kept the arrival time until it became infeasible. The planner reached minimum thrust and then tilted to shed lift. This was a guidance problem, not a solver problem.
- Not a fault: a smooth, steady tilt early in the burn cancels sideways motion. SCvx and zero-drag plans do this too.
- Fix: `replan` keeps the flight time 3% above the shortest feasible one and stretches it in small steps.
- The margin was chosen on the first 100 cases of seed 7 (2% still allowed a 14 degree step, 5% ran out of propellant) and then checked on 200 cases of seed 101. There, all landed within 1 m and the largest step was 6.6 degrees.
- Seed 7, 500 cases: 499 within 1 m, no case out of propellant, all touchdowns under 2 m/s. `results/dispersion.json` now records the largest thrust-direction step.
- Cost: more solves per guidance cycle. Two landing references were recorded again.

## Audit against the build plan
- Checked every item in the plan against the repo. Two gaps were found and closed:
  - Section 0.2: type hints were missing on about 30 new public functions.
  - Phase 7.3: `docs/validation.md` listed limits but not results. `scripts/validate.py` now measures every check and writes the table.
- `make all` in a fresh clone, starting with an empty `results/`, reproduced every committed result exactly except the solve timings.

## Added after the plan: flight replay
- `docs/replay/index.html` is not in the build plan. It plays back simulator output and adds no dependency.
- The trajectory log stores states only, so the page's thrust is computed from propellant flow and acceleration. During the landing burn its direction is within 1 degree of the logged command.
- `tests/test_replay.py` fails if the page no longer matches `results/`.
