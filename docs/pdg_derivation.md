# Powered descent guidance: derivation

This follows Acikmese and Ploen (2007) and Blackmore, Acikmese and Scharf (2010). The code is in `gnc/guidance/pdg.py`.

## 1. The original problem

Find the thrust `T(t)` that lands with the least propellant, in a local frame with constant gravity and no drag:

```
minimize    integral of ||T|| dt
subject to  r' = v
            v' = g + T/m
            m' = -alpha ||T||                 alpha = 1 / (Isp g0)
            T_min <= ||T|| <= T_max
            T_z >= cos(tilt_max) ||T||
            ||r_xy - target_xy|| tan(gs) <= r_z - target_z
            m(tf) >= m_dry,  boundary conditions on r and v
```

Two parts are not convex:
- `T_min <= ||T||` removes a ball from the middle of the allowed set. The average of two allowed thrusts can be inside the hole.
- `T/m` multiplies a control by the inverse of a state.

## 2. Relax the lower bound with a slack

Add a scalar `G(t)` and replace `||T||` by it everywhere except in one cone:

```
||T|| <= G,    T_min <= G <= T_max,    m' = -alpha G,    T_z >= cos(tilt_max) G
```

The cone `||T|| <= G` is convex. The relaxed set is larger, because it now allows `||T|| < G`: burning more propellant than the thrust needs.

## 3. Why the relaxation is lossless

Claim: at the optimum `||T|| = G` almost everywhere, so the relaxed solution also solves the original problem.

Sketch, using Pontryagin's maximum principle and ignoring active path constraints:
1. The Hamiltonian contains the control only through `p_v . T / m - (alpha p_m + c) G`, where `p_v` is the costate (Lagrange multiplier) of velocity and `c` is the cost weight.
2. For any fixed `G`, the best `T` within `||T|| <= G` maximizes the linear term `p_v . T`. If `p_v` is not zero, a linear function over a ball is maximized on its surface, so `||T|| = G`. With the tilt limit, the maximum sits on the boundary of the truncated ball, and the papers give the condition that keeps it on the sphere.
3. With no drag and constant gravity, `p_r` is constant and `p_v' = -p_r`, so `p_v` is linear in time. It can be zero at only one instant, unless it is zero always.
4. `p_v = 0` always would contradict the transversality conditions for a minimum-fuel problem. So `||T|| = G` almost everywhere.

Intuitively, `G` is paid for in propellant, so the optimizer never carries `G` larger than the thrust it delivers unless it has a use for wasting mass.

The papers prove this for the continuous problem. This project also checks it numerically: `test_constraints_hold_from_random_starts` confirms, for 50 starts, that the propellant charged through the slack equals the propellant needed for the delivered thrust.

Limit of the claim: if the flight time is fixed much longer than the fuel-optimal time, the vehicle must waste lift. Tilting is one way to do that, and then the argument in step 4 needs care. Section 7 shows where this mattered in flight.

## 4. Remove the division by mass

Let `z = ln(m)`, `u = T/m` and `s = G/m`. Then

```
v' = g + u                 linear
z' = m'/m = -alpha s       linear
||u|| <= s                 second-order cone
u_z >= cos(tilt_max) s     linear
```

Minimizing propellant is the same as maximizing `z(tf)`. The code uses `z = ln(m / m_dry)`, which differs only by a constant and keeps `z` near zero.

The solver variables are also scaled to order one (position in km, velocity in 100 m/s, acceleration in 10 m/s^2). Without scaling, Clarabel stopped early with a loose answer on many solves, and the slack gap in Section 3 reached 0.3%. With scaling it is below 1e-6.

## 5. The thrust bounds need a Taylor expansion

The bounds become `T_min exp(-z) <= s <= T_max exp(-z)`. The lower bound is convex, because `s` must lie above a convex function, but it is exponential and not a second-order cone. The upper bound is not convex. Both are expanded around a reference `z0(t)`:

```
lower:  s >= T_min exp(-z0) [1 - (z - z0) + (z - z0)^2 / 2]    convex quadratic
upper:  s <= T_max exp(-z0) [1 - (z - z0)]                     linear
```

The reference is the mass profile of a full-thrust burn, `z0(t) = ln(m0 - alpha T_max t)`, which is the lowest mass possible. So `z >= z0` always holds. The upper tangent lies below `exp(-z)`, so `T_max` is never exceeded. The quadratic differs from the exponential only at third order, and the tests hold thrust to within 1% of both bounds.

## 6. Nozzle back pressure

With ambient pressure `p`, the flow is `m' = -(||T|| + p A_exit) / (Isp_vac g0)`. Dividing by `m` adds `p A_exit exp(-z)` to `z'`. The code evaluates that small term on the reference `z0`, which makes it a known constant at each step and keeps the problem a SOCP. Sea-level pressure is used, which slightly overstates propellant use.

## 7. Discretization and re-solving

Control is constant on each of `N = 40` intervals, so the position and velocity updates are exact for constant `u`. The problem is built once with CVXPY parameters (DPP), and each re-solve changes only numbers. Flight time is not a convex variable. `best_time_of_flight` finds it with a golden-section search.

In closed loop, a fixed final time becomes infeasible: drag and thrust errors move the vehicle off the plan, and the fixed arrival time may no longer be reachable. The final time is therefore free, and `replan` in `gnc/landing.py` adjusts it.

Changing the final time only after it becomes infeasible is not enough. Drag slows the vehicle below its plan. With the old arrival time, the plan throttles down to minimum thrust, and after that the only way to fall faster is to tilt and shed lift. The thrust then swings to the 25 degree tilt limit, the plan turns infeasible, the time jumps, and the cycle repeats. The fix keeps the flight time 3% above the shortest feasible one and stretches it in small steps. A larger margin makes the vehicle loiter and burn more propellant: with 5%, some dispersed cases ran out.

## 8. Adding drag: successive convexification

Drag depends on speed squared, density and mass, so the dynamics are no longer linear. `gnc/guidance/scvx.py` linearizes drag about the previous iterate and solves again until the predicted gain is small. A trust region limits each change. Virtual control, with an L1 penalty, keeps early iterates feasible. A solution is accepted only when the true nonlinear dynamics hold to 0.05 m/s per step.

Drag is averaged over the two ends of each interval. Holding the value at the start overstates braking while the vehicle slows down, and an early version of the solver crashed for that reason.
