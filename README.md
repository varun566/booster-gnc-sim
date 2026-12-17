# Reusable Booster Trajectory and Landing Guidance Simulator

3-DOF variable-mass flight dynamics for ascent, coast, entry and landing, plus
fuel-optimal powered descent guidance (PDG) solved as a second-order cone program.

## Quick start
```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
pytest -q                                              # 13 physics and guidance tests
python scripts/benchmark_pdg.py solve --n 200          # PDG re-solve latency
python scripts/benchmark_pdg.py dispersion --cases 500 --workers 4 --out results/dispersion.csv
python scripts/ascent_entry_demo.py                    # ascent, MECO, coast, entry events
```

## Layout
| Path | What it does |
|---|---|
| `gnc/atmosphere.py` | U.S. Standard Atmosphere 1976, 0 to 86 km |
| `gnc/dynamics.py` | Spherical (inverse-square gravity) and flat (landing) 3-DOF dynamics with drag and wind |
| `gnc/integrate.py` | Fixed-step RK4 |
| `gnc/guidance/pdg.py` | Lossless-convexification PDG in CVXPY, built once with DPP parameters |
| `gnc/landing.py` | Closed loop: PDG to a 10 m gate at 4 Hz with free final time, then velocity-tracking descent |
| `tests/` | USSA76 table checks, two-body energy drift, rocket equation, PDG constraint checks, closed-loop landings |

## Starter results (2-core sandbox, Dec 2026; re-measure on your machine)
| Benchmark | Result |
|---|---|
| PDG re-solve, 40 nodes, Clarabel | 8.4 ms median, 9.7 ms p95 (200 solves) |
| 500 dispersed closed-loop landings | 99.8% within 1 m, miss p95 0.27 m, touchdown p95 1.17 m/s, 1 out-of-propellant case |
| Two-body energy drift, 10 orbits, dt = 1 s | 2.9e-14 relative |
| Ascent demo (illustrative stage) | max-Q 40 kPa at T+65 s, MECO 53 km at 3.0 km/s |

## Modeling assumptions to state in an interview
Non-rotating Earth, constant Isp, constant drag coefficient, point mass (no attitude dynamics),
PDG plans without drag and the closed loop absorbs it. Vehicle numbers are illustrative, not any real vehicle.

References: Acikmese and Ploen, "Convex Programming Approach to Powered Descent Guidance for Mars Landing" (JGCD 2007);
Blackmore, Acikmese and Scharf, "Minimum-Landing-Error Powered-Descent Guidance for Mars Landing Using Convex Optimization" (JGCD 2010).
