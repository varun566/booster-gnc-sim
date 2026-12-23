# Validation

Each row compares the code with an analytic result or a published value. `scripts/validate.py` measures the errors and writes this table and `results/validation.json`. The tests in `tests/` enforce the limits.

<!-- validation:begin -->
| Check | Reference | Measured error | Test limit |
|---|---|---|---|
| Atmosphere at 5 layer bases | USSA76 table | 4.7e-06 relative | 0.1% |
| Atmosphere at 7 altitudes | USSA76 table | 6.2e-05 relative | 0.1% |
| Pressure every 1 km, 0 to 86 km | closed-form layer equations | 7.0e-06 relative | 1e-5 |
| Speed of sound | USSA76 table | 4.9e-04 m/s | 0.01 m/s |
| Energy, 10 circular orbits, dt = 1 s | two-body energy is constant | 2.9e-14 relative | 1e-6 |
| Energy, 5 orbits, 5 shapes, dt = 5 s | two-body energy is constant | 1.7e-11 relative | 1e-8 |
| RK4 convergence order | 4 or higher | 4.20 (order) | 3.7 to 5.3 |
| Rocket equation, 15 burns | dv = Isp g0 ln(m0/mf) - g0 t | 9.7e-14 relative | 1e-8 |
| J2 nodal regression, 1 day | -1.5 n J2 (R/p)^2 cos i | 3.0e-04 relative | 2% |
| Vehicle at rest on the pad | zero air-relative speed | 0.0e+00 m/s | 1e-9 m/s |
| Sea-level thrust loss | p0 A_exit | 0.0e+00 relative | 1e-12 |
| WGS-84 polar radius | 6356752.3142 m | 4.5e-05 m | 1 mm |
| Apogee of a vertical shot | energy conservation | 2.2e-13 relative | 1e-6 |
| IIP range without drag, 3 angles | v^2 sin(2 theta) / g | 1.9e-03 relative | 1% |
| IIP drift on a rotating Earth | (4/3) omega v^3 / g^2, west | 1.1e-02 relative | 2% |
| PDG thrust bounds, 50 random starts | problem statement | 0.0e+00 relative | 1% |
| Lossless slack, 50 random starts | propellant for delivered thrust | 1.5e-07 relative | 0.1% |
| SCvx with zero drag, fuel | lossless PDG | 2.6e-07 relative | 0.1% |
| Mission mass budget | sum of all burns | 1.8e-03 kg | 0.1 kg |
<!-- validation:end -->

Two more checks have no analytic reference. `test_state_is_continuous_between_phases` checks every handoff in the mission, including ECI to ENU. `test_nominal_mission_matches_golden_file` guards against unintended changes.

## What is not validated

- There is no comparison with flight data or with another simulator.
- Drag curves and vehicle numbers are illustrative.
- Landing accuracy is measured against this project's own dispersion model, with perfect navigation.
