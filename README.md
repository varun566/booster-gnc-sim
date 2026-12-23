# Reusable Booster Trajectory and Landing Guidance Simulator

[![ci](https://github.com/varun566/booster-gnc-sim/actions/workflows/ci.yml/badge.svg)](https://github.com/varun566/booster-gnc-sim/actions/workflows/ci.yml)

A 3-DOF, variable-mass simulator of a reusable first-stage booster. One command flies ascent, stage separation, boostback, entry burn and landing burn, from liftoff to touchdown at the launch site. The landing uses fuel-optimal powered descent guidance (PDG), solved as a second-order cone program with lossless convexification.

All vehicle numbers are illustrative and do not describe any real vehicle.

![Mission profile](results/plots/mission_profile.png)

## Run it

```bash
make setup      # virtual environment and dependencies (Python 3.11 or newer)
make test       # full test suite
make mission    # fly liftoff to touchdown
make all        # regenerate every result, plot and table (several minutes)
```

## Results

<!-- results:begin -->
Measured on Apple M4 Pro, 14 cores, Python 3.12.16. This section is generated from `results/*.json`. Do not edit it by hand.

| Benchmark | Result |
| --- | --- |
| PDG solve time, 40 nodes, Clarabel | 7.6 ms median, 8.9 ms p95 over the 109 feasible of 200 solves (7.1 ms median, 9.2 ms max over all 200) |
| 500 dispersed closed-loop landings | 99.8% within 1 m, miss p95 0.24 m, max 1.08 m |
| Touchdown speed, same cases | p95 1.17 m/s, max 4.05 m/s, 99.8% under 2 m/s |
| Propellant and guidance, same cases | fuel p99 4056 kg, 1 out of propellant, 60 cases had at least one guidance cycle with no new plan |
| Two-body energy drift, 10 orbits, dt = 1 s | 2.9e-14 relative |
| Test suite | 243 passed, 0 failed |

### Nominal mission

| Event | Time (s) | Altitude (km) | Air speed (m/s) | Mass (t) |
| --- | --- | --- | --- | --- |
| liftoff | 0.0 | 0.00 | 0 | 500.0 |
| ascent max-Q | 58.4 | 10.93 | 462 | 346.9 |
| MECO | 112.5 | 53.97 | 1589 | 205.0 |
| stage separation | 112.5 | 53.97 | 1589 | 90.0 |
| boostback start | 117.5 | 60.12 | 1551 | 90.0 |
| boostback cutoff | 145.2 | 89.97 | 960 | 61.8 |
| apogee | 245.4 | 137.18 | 174 | 61.8 |
| entry burn start | 389.0 | 40.00 | 1367 | 61.8 |
| entry burn cutoff | 402.6 | 27.36 | 450 | 44.0 |
| landing burn ignition | 435.6 | 9.46 | 533 | 44.0 |
| touchdown | 498.1 | 0.00 | 1 | 30.8 |

| Nominal mission | Value |
| --- | --- |
| Ascent max-Q | 39 kPa |
| Entry max-Q, engines off | 344 kPa |
| Entry max-Q, with entry burn | 63 kPa (limit 80 kPa) |
| Booster propellant: boostback, entry, landing, left | 28.2 t, 17.8 t, 13.2 t, 0.8 t |
| Landing miss and touchdown speed | 0.0 cm, 1.00 m/s (no wind, no dispersions) |

### Planning with and without drag

| Start | Drag level | Planner | Open-loop miss (m) | Closed-loop fuel (kg) | Closed-loop miss (m) | Touchdown (m/s) |
| --- | --- | --- | --- | --- | --- | --- |
| benchmark start, 1.5 km at 93 m/s | 0.0 | PDG | 0.0 | 3061 | 0.07 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 0.0 | SCvx | 0.0 | 3061 | 0.07 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 0.5 | PDG | 175.9 | 3376 | 0.00 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 0.5 | SCvx | 0.0 | 2834 | 0.60 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 1.0 | PDG | 313.6 | 3451 | 0.00 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 1.0 | SCvx | 0.0 | 2837 | 0.27 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 1.5 | PDG | 425.4 | 3702 | 0.00 | 1.00 |
| benchmark start, 1.5 km at 93 m/s | 1.5 | SCvx | 0.0 | 2813 | 0.02 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 0.0 | PDG | 0.0 | 12882 | 0.01 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 0.0 | SCvx | 0.0 | 12895 | 0.01 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 0.5 | PDG | 2898.7 | 12931 | 0.00 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 0.5 | SCvx | 13.4 | 10371 | 0.00 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 1.0 | PDG | 4444.4 | 13207 | 0.00 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 1.0 | SCvx | 17.7 | 8860 | 0.02 | 1.00 |
| mission-like start, 9.5 km at 534 m/s | 1.5 | PDG | 5464.6 | 13543 | 0.00 | 0.98 |
| mission-like start, 9.5 km at 534 m/s | 1.5 | SCvx | 22.6 | 8330 | 0.02 | 1.00 |

| Planner and start | Median plan time (ms) |
| --- | --- |
| PDG, benchmark start, 1.5 km at 93 m/s | 7.6 |
| SCvx, benchmark start, 1.5 km at 93 m/s | 52.8 |
| PDG, mission-like start, 9.5 km at 534 m/s | 7.7 |
| SCvx, mission-like start, 9.5 km at 534 m/s | 71.4 |

### Guidance rate and gate height

40 dispersed landings per row.

| Rate (Hz) | Gate (m) | Within 1 m (%) | Miss p95 (m) | Touchdown p95 (m/s) | Mean fuel (kg) | Out of propellant | Solves per flight second |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | 2.5 | 100.0 | 0.22 | 3.89 | 3067 | 0 | 1.3 |
| 1 | 5 | 100.0 | 0.28 | 1.46 | 3250 | 0 | 1.2 |
| 1 | 10 | 100.0 | 0.42 | 1.17 | 3616 | 0 | 1.1 |
| 1 | 20 | 97.5 | 0.50 | 9.40 | 4301 | 7 | 0.9 |
| 2 | 2.5 | 100.0 | 0.12 | 3.12 | 3008 | 0 | 2.3 |
| 2 | 5 | 100.0 | 0.19 | 1.28 | 3197 | 0 | 2.1 |
| 2 | 10 | 97.5 | 0.42 | 1.17 | 3560 | 0 | 1.8 |
| 2 | 20 | 97.5 | 0.47 | 7.38 | 4271 | 6 | 1.4 |
| 4 | 2.5 | 100.0 | 0.15 | 3.28 | 2966 | 0 | 4.2 |
| 4 | 5 | 100.0 | 0.12 | 1.31 | 3165 | 0 | 3.7 |
| 4 | 10 | 97.5 | 0.23 | 1.17 | 3530 | 0 | 3.3 |
| 4 | 20 | 97.5 | 0.45 | 7.04 | 4249 | 5 | 2.6 |
| 10 | 2.5 | 100.0 | 0.06 | 2.03 | 2913 | 0 | 9.8 |
| 10 | 5 | 97.5 | 0.19 | 1.70 | 3086 | 0 | 9.3 |
| 10 | 10 | 97.5 | 0.22 | 1.17 | 3472 | 0 | 7.9 |
| 10 | 20 | 100.0 | 0.44 | 4.29 | 4202 | 5 | 6.0 |
<!-- results:end -->

![Landing burn](results/plots/landing_burn.png)
![Touchdown scatter](results/plots/touchdown_scatter.png)
![Solve times](results/plots/solve_time_histogram.png)

## How it works

| Path | What it does |
|---|---|
| `gnc/atmosphere.py` | U.S. Standard Atmosphere 1976, 0 to 86 km |
| `gnc/vehicle.py` | Thrust and flow against ambient pressure, Cd(Mach) |
| `gnc/dynamics.py` | Inertial dynamics with Earth rotation and optional J2, and a flat landing frame with wind |
| `gnc/frames.py` | ECI, ECEF and local east-north-up conversions |
| `gnc/events.py` | Event location by bisection, and the impact-point predictor |
| `gnc/guidance/` | Ascent, boostback, entry, PDG, and SCvx (PDG with drag) |
| `gnc/landing.py` | Closed loop: PDG re-solved at 4 Hz to a gate 10 m up, then a velocity-tracking descent |
| `gnc/mission.py` | The full mission |

Docs: [PDG derivation](docs/pdg_derivation.md), [validation](docs/validation.md), [assumptions](docs/assumptions.md).

## Known limitations

- This is a point-mass model with perfect navigation and instant thrust direction changes. Real landings are harder.
- Wind and parameter dispersions are applied to the landing burn only. The nominal mission has none, so its centimetre-level miss is not an accuracy claim.
- The mission uses the drag-free PDG. From a mission-like start with drag, SCvx lands on less propellant but takes several times longer per plan (see the drag table). The nominal mission lands with only a small propellant margin for this reason.
- Landing guidance sometimes swings thrust to the 25 degree tilt limit for short periods. This also happens with zero drag and with SCvx, and the cause has not been isolated. The point-mass model follows such swings instantly. A real vehicle could not, so a tilt-rate limit would be the next step.
- The booster does not steer between boostback cutoff and the landing burn.

## References

- B. Acikmese and S. Ploen, "Convex Programming Approach to Powered Descent Guidance for Mars Landing," JGCD, 2007
- L. Blackmore, B. Acikmese and D. Scharf, "Minimum-Landing-Error Powered-Descent Guidance for Mars Landing Using Convex Optimization," JGCD, 2010
- U.S. Standard Atmosphere, 1976 (NOAA, NASA, USAF)
- D. Vallado, *Fundamentals of Astrodynamics and Applications*
