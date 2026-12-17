# Modeling assumptions

Each row states what the model assumes and what would change if the assumption were removed.

## Starter prototype

| # | Assumption | If removed |
|---|---|---|
| 1 | Point mass, 3-DOF. Thrust direction is commanded instantly. | Attitude lag would delay thrust-direction changes, and slosh and gimbal limits would appear. |
| 2 | Non-rotating Earth. | Launch gains up to 465 m/s eastward, and the pad moves during flight. |
| 3 | Spherical Earth with inverse-square gravity. | J2 turns the orbit plane slowly and shifts a suborbital impact point slightly. |
| 4 | Constant Isp. | Engines lose thrust at sea level because ambient pressure acts on the nozzle exit. |
| 5 | Constant drag coefficient. | Drag rises sharply near Mach 1. |
| 6 | U.S. Standard Atmosphere 1976, with zero density above 86 km. | Real density varies by day and season, mostly at high altitude. |
| 7 | Landing uses a flat local frame with constant gravity. | Gravity changes by about 0.03% per km of altitude, and Coriolis acceleration is about 0.04 m/s^2 at 300 m/s. |
| 8 | PDG plans without drag. The closed loop absorbs the error. | Plans would burn less fuel, because drag helps to brake. See Phase 4. |
| 9 | No engine start-up or shutdown transients. | Ignition and cutoff would need lead times. |
| 10 | Navigation is perfect. Guidance sees the true state. | State errors would pass directly into landing error. |
| 11 | The engine can throttle continuously between its minimum and maximum thrust. | Quantized throttle would add a small velocity ripple. |
| 12 | No boostback burn or entry burn, and ascent and landing are separate runs. | Connecting them gives a full mission. See Phase 3. |
| 13 | All vehicle numbers are illustrative and do not describe any real vehicle. | Not applicable. |
