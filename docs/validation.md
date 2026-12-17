# Validation

Each row is an automated test. Tolerances are the ones in the test code. Current pass counts are in `results/tests.json`.

| Check | Reference | Tolerance | Test |
|---|---|---|---|
| Atmosphere at layer bases | USSA76 table | 0.1% | `test_layer_bases_match_ussa76` |
| Atmosphere at 7 geometric altitudes | USSA76 table | 0.1% | `test_published_geometric_altitude_values` |
| Atmosphere every 1 km, 0 to 86 km | closed-form layer equations, constants typed in separately | 1e-5 in pressure | `test_every_kilometre_matches_closed_form` |
| Speed of sound | USSA76 table | 0.01 m/s | `test_speed_of_sound_reference_values` |
| Energy, 10 circular orbits | two-body energy is constant | 1e-6, measured value in `results/energy.json` | `test_two_body_energy_drift_over_10_orbits` |
| Energy, 5 orbits, circular and elliptical | `-mu / 2a` | 1e-8 drift | `test_energy_conserved_for_five_orbits` |
| RK4 order | error ratio of about 16 or more when the step halves | 13 to 40 | `test_rk4_error_is_fourth_order` |
| Rocket equation, 15 burns | `dv = Isp g0 ln(m0/mf) - g0 t` | 1e-8 | `test_rocket_equation_grid` |
| J2 nodal regression, 1 day | `-1.5 n J2 (R/p)^2 cos i` | 2% | `test_j2_nodal_regression_over_one_day` |
| Co-rotation on the pad | zero air-relative speed | 1e-9 m/s | `test_vehicle_at_rest_on_pad_corotates` |
| Sea-level thrust loss | `p0 A_exit` | 1e-12 | `test_sea_level_thrust_deficit_is_pressure_times_exit_area` |
| WGS-84 polar radius | 6356752.3142 m | 1 mm | `test_wgs84_polar_radius` |
| Apogee of a vertical shot | energy conservation | 1e-6 | `test_apogee_event_matches_energy_conservation` |
| IIP range without drag | `v^2 sin(2 theta) / g` | 1% | `test_iip_matches_flat_earth_range_without_drag` |
| IIP drift on a rotating Earth | `(4/3) omega v^3 / g^2` west | 2% | `test_iip_of_a_vertical_hop_drifts_west_on_a_rotating_earth` |
| PDG constraints, 50 random starts | problem statement | 1% on thrust | `test_constraints_hold_from_random_starts` |
| Lossless slack is tight | propellant for delivered thrust | 0.1% | same test |
| SCvx with zero drag | equals lossless PDG | 0.1% fuel | `test_scvx_without_drag_equals_lossless_pdg` |
| Mission mass budget | sum of burns | 0.1 kg | `test_mission_mass_bookkeeping` |
| Handoffs between phases and frames | continuous position and velocity | 1 m | `test_state_is_continuous_between_phases` |

## What is not validated

- There is no comparison with flight data or with another simulator.
- Drag curves and vehicle numbers are illustrative.
- Landing accuracy is measured against this project's own dispersion model, with perfect navigation.
