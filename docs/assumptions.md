# Modeling assumptions

Each row states what the model assumes and what would change if the assumption were removed.

| # | Assumption | If removed |
|---|---|---|
| 1 | Point mass, 3-DOF. Thrust direction is commanded instantly. | Attitude lag would delay thrust-direction changes, and slosh and gimbal limits would appear. |
| 2 | The atmosphere turns rigidly with the Earth. Rotation is an option in `spherical()` and is on in the mission. | Without rotation, launch loses up to 465 m/s of eastward speed and the pad does not move during flight. |
| 3 | Altitude is measured from a sphere of radius 6378.137 km. `frames.py` supports the WGS-84 ellipsoid, but the dynamics do not use it. | Ellipsoidal altitude differs by up to 21 km at the poles, which shifts air density at a given radius. |
| 4 | J2 gravity is a flag, off by default. | J2 turns the orbit plane slowly and shifts a suborbital impact point slightly. |
| 5 | Vacuum Isp and nozzle exit area are constant, and flow stays attached at low throttle. | Real nozzles separate at low chamber pressure, which changes sea-level thrust. |
| 6 | `Cd(Mach)` is an illustrative table with a peak near Mach 1.1. There is no lift and no angle-of-attack effect. | A real drag table would change max-Q and entry heating. Lift would allow unpowered steering. |
| 7 | U.S. Standard Atmosphere 1976, with zero density above 86 km. | Real density varies by day and season, mostly at high altitude. |
| 8 | Landing uses a flat local frame with constant gravity. | Gravity changes by about 0.03% per km of altitude, and Coriolis acceleration is about 0.04 m/s^2 at 300 m/s. |
| 9 | PDG plans without drag. The closed loop absorbs the error. | Plans would burn less fuel, because drag helps to brake. |
| 10 | PDG uses sea-level thrust bounds and sea-level nozzle pressure loss for the whole burn. | Thrust limits would rise slightly with altitude, so the plan is mildly conservative. |
| 11 | No engine start-up or shutdown transients. | Ignition and cutoff would need lead times. |
| 12 | Navigation is perfect. Guidance sees the true state. | State errors would pass directly into landing error. |
| 13 | The engine can throttle continuously between its minimum and maximum thrust. | Quantized throttle would add a small velocity ripple. |
| 14 | The impact predictor uses the same vehicle and atmosphere models as the simulation. | In flight the two differ, so the impact point would have kilometre-scale errors and the booster would need steering during entry. |
| 15 | The boostback target accounts for the planned entry burn. After boostback cutoff nothing steers the booster until the landing burn. | With real errors, entry-burn steering or aerodynamic fins would have to remove the remaining miss. |
| 16 | The nominal mission has no wind or parameter dispersions. Dispersions are tested on the landing burn only. | A full-mission Monte Carlo would need assumption 15 fixed first. |
| 17 | Stage separation is instant and gives no push. The upper stage is not simulated after separation. | A real separation adds a small velocity change. |
| 18 | All vehicle numbers are illustrative and do not describe any real vehicle. | Not applicable. |
