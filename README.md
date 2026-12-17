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
- The mission uses the drag-free PDG. It falls behind its own plan because drag helps to brake, so it burns extra propellant and sometimes commands brief tilts up to the 25 degree limit. SCvx avoids most of that, at a higher cost per plan.
- The booster does not steer between boostback cutoff and the landing burn.

## References

- B. Acikmese and S. Ploen, "Convex Programming Approach to Powered Descent Guidance for Mars Landing," JGCD, 2007
- L. Blackmore, B. Acikmese and D. Scharf, "Minimum-Landing-Error Powered-Descent Guidance for Mars Landing Using Convex Optimization," JGCD, 2010
- U.S. Standard Atmosphere, 1976 (NOAA, NASA, USAF)
- D. Vallado, *Fundamentals of Astrodynamics and Applications*
