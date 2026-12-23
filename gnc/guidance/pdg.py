"""Fuel-optimal powered descent guidance by lossless convexification.

Formulation follows Acikmese & Ploen (2007) and Blackmore et al. (2010):
the non-convex lower thrust bound is relaxed with a slack sigma >= ||u||,
mass is replaced by z = ln(m), and the thrust bounds are approximated
around the best-case mass profile so the whole problem is a second-order
cone program (SOCP).

The problem is built once with CVXPY Parameters (DPP), so each re-solve in
closed loop only updates numbers and skips recompilation.
Frame: local east-north-up (ENU), constant gravity, no drag in the plan.
"""
import math

import cvxpy as cp
import numpy as np

from ..constants import G0, P0_SEA_LEVEL


class PDGSolver:
    def __init__(self, vehicle, n_nodes=40, glide_slope_deg=10.0,
                 target=(0.0, 0.0, 10.0), v_final=(0.0, 0.0, -2.0),
                 solver=cp.CLARABEL):
        self.veh = vehicle
        self.N = N = n_nodes
        # Mass flow per newton of (thrust + ambient-pressure loss). The loss term is zero for a
        # constant-Isp vehicle. Sea-level pressure is used, which slightly overstates flow aloft.
        isp_vac = vehicle.isp if vehicle.isp_vac is None else vehicle.isp_vac
        self.alpha = 1.0 / (isp_vac * G0)
        self.p_loss = P0_SEA_LEVEL * vehicle.exit_area    # N, nozzle back-pressure loss
        self.solver = solver
        self.target = np.asarray(target, float)
        self.v_final = np.asarray(v_final, float)
        g = np.array([0.0, 0.0, -G0])

        # Decision variables (node k = 0..N). Control is zero-order hold on each interval.
        # Each is a unit scale times a solver variable of order one. Without this the solver mixes
        # numbers from 1e-1 to 1e3 and stops early with a loose answer on many cases.
        self.r = 1000.0 * cp.Variable((N + 1, 3))   # position, m
        self.v = 100.0 * cp.Variable((N + 1, 3))    # velocity, m/s
        self.z = 0.1 * cp.Variable(N + 1)           # ln(mass / dry mass)
        self.u = 10.0 * cp.Variable((N, 3))         # thrust acceleration T/m, m/s^2
        self.s = 10.0 * cp.Variable(N)              # slack, s >= ||u||, m/s^2

        # Parameters updated every solve.
        self.p_r0 = cp.Parameter(3)
        self.p_v0 = cp.Parameter(3)
        self.p_z0 = cp.Parameter()
        self.p_dt = cp.Parameter(nonneg=True)
        self.p_dt2 = cp.Parameter(nonneg=True)    # dt^2 / 2
        self.p_adt = cp.Parameter(nonneg=True)    # alpha * dt
        self.p_dz = cp.Parameter(N, nonneg=True)  # ln(mass) drop per step from the back-pressure loss
        # Taylor-expansion coefficients for the thrust bounds at each node.
        self.p_a = cp.Parameter(N)                # lower bound constant term
        self.p_b = cp.Parameter(N)                # lower bound linear term
        self.p_c = cp.Parameter(N, nonneg=True)   # lower bound quadratic term
        self.p_d = cp.Parameter(N, nonneg=True)   # upper bound slope
        self.p_e = cp.Parameter(N)                # upper bound constant term
        self.p_zlo = cp.Parameter(N + 1)
        self.p_zhi = cp.Parameter(N + 1)

        tan_gs = math.tan(math.radians(glide_slope_deg))
        cos_tilt = math.cos(math.radians(vehicle.max_tilt_deg))
        r, v, z, u, s = self.r, self.v, self.z, self.u, self.s
        # Translational dynamics: exact for constant u on each interval, no drag.
        dynamics = []
        for k in range(N):
            dynamics += [v[k + 1] == v[k] + self.p_dt * u[k] + self.p_dt * g,
                         r[k + 1] == r[k] + self.p_dt * v[k] + self.p_dt2 * u[k] + self.p_dt2 * g]
        # Everything else. The drag-aware planner in scvx.py reuses this list unchanged.
        cons = [r[0] == self.p_r0, v[0] == self.p_v0, z[0] == self.p_z0,
                r[N] == self.target, v[N] == self.v_final]
        for k in range(N):
            cons += [
                z[k + 1] == z[k] - self.p_adt * s[k] - self.p_dz[k],
                cp.norm(u[k]) <= s[k],
                u[k, 2] >= cos_tilt * s[k],                          # tilt limit
                s[k] >= self.p_a[k] - self.p_b[k] * z[k] + self.p_c[k] * cp.square(z[k]),
                s[k] <= self.p_e[k] - self.p_d[k] * z[k],
            ]
        for k in range(N + 1):
            cons += [z[k] >= self.p_zlo[k], z[k] <= self.p_zhi[k],
                     cp.norm(r[k, :2] - self.target[:2]) * tan_gs <= r[k, 2] - self.target[2]]
        cons += [z[N] >= 0.0]            # cannot burn below dry mass
        self.path_constraints = cons
        self.prob = cp.Problem(cp.Maximize(z[N]), dynamics + cons)   # max final mass = min fuel
        assert self.prob.is_dcp(dpp=True)

    def _set_params(self, r0, v0, m0, tgo):
        veh, N = self.veh, self.N
        dt = tgo / N
        self.p_r0.value = np.asarray(r0, float)
        self.p_v0.value = np.asarray(v0, float)
        self.p_z0.value = math.log(m0 / veh.m_dry)
        self.p_dt.value = dt
        self.p_dt2.value = 0.5 * dt * dt
        self.p_adt.value = self.alpha * dt
        t = np.arange(N + 1) * dt
        m_lo = np.maximum(m0 - self.alpha * (veh.thrust_max + self.p_loss) * t, veh.m_dry)   # max burn
        m_hi = m0 - self.alpha * (veh.thrust_min + self.p_loss) * t                        # min burn
        zlo, zhi = np.log(m_lo / veh.m_dry), np.log(m_hi / veh.m_dry)
        self.p_zlo.value, self.p_zhi.value = zlo, zhi
        z0k = zlo[:-1]                                  # expansion point per interval
        self.p_dz.value = self.alpha * dt * self.p_loss / m_lo[:-1]   # 1/m taken on the zlo profile
        mu1 = veh.thrust_min / m_lo[:-1]
        mu2 = veh.thrust_max / m_lo[:-1]
        # s >= mu1 * (1 - (z - z0) + (z - z0)^2 / 2), expanded so each term is DPP.
        self.p_a.value = mu1 * (1.0 + z0k + 0.5 * z0k**2)
        self.p_b.value = mu1 * (1.0 + z0k)
        self.p_c.value = 0.5 * mu1
        # s <= mu2 * (1 - (z - z0))
        self.p_d.value = mu2
        self.p_e.value = mu2 * (1.0 + z0k)
        return dt

    def solve(self, r0, v0, m0, tgo):
        dt = self._set_params(r0, v0, m0, tgo)
        try:
            self.prob.solve(solver=self.solver)
        except cp.SolverError:
            return {"ok": False}
        ok = self.prob.status in ("optimal", "optimal_inaccurate")
        if not ok:
            return {"ok": False, "status": self.prob.status}
        m = self.veh.m_dry * np.exp(self.z.value)
        return {"ok": True, "dt": dt, "r": self.r.value, "v": self.v.value,
                "u": self.u.value, "m": m, "fuel": m0 - m[-1],
                "thrust": self.u.value * m[:-1, None], "status": self.prob.status}

    def best_time_of_flight(self, r0, v0, m0, t_lo=5.0, t_hi=60.0, iters=25):
        """Golden-section search for the fuel-optimal final time (feasible tf only)."""
        def cost(tf):
            sol = self.solve(r0, v0, m0, tf)
            return sol["fuel"] if sol["ok"] else float("inf")
        grid = np.linspace(t_lo, t_hi, 12)
        costs = [cost(t) for t in grid]
        i = int(np.argmin(costs))
        if not math.isfinite(costs[i]):
            raise ValueError("no feasible time of flight in range")
        a, b = grid[max(i - 1, 0)], grid[min(i + 1, len(grid) - 1)]
        gr = (math.sqrt(5) - 1) / 2
        c, d = b - gr * (b - a), a + gr * (b - a)
        fc, fd = cost(c), cost(d)
        for _ in range(iters):
            if fc < fd:
                b, d, fd = d, c, fc
                c = b - gr * (b - a)
                fc = cost(c)
            else:
                a, c, fc = c, d, fd
                d = a + gr * (b - a)
                fd = cost(d)
        return 0.5 * (a + b)


def find_ignition(solver: PDGSolver, r: np.ndarray, v: np.ndarray, m: np.ndarray,
                  reserve: float) -> tuple[int, float] | None:
    """Landing-burn ignition search along an unpowered trajectory sampled in time (ENU frame).

    Steps forward in time and returns (sample index, time of flight) for the first sample where
    PDG is feasible and lands with at least `reserve` kg above dry mass. Returns None if there is none.
    """
    for k in range(len(m)):
        if r[k, 2] <= solver.target[2]:
            break                        # at or below the gate, too late to plan
        # Braking at constant deceleration from speed V over height h takes t = 2h / V.
        t_ref = 2.0 * (r[k, 2] - solver.target[2]) / max(-v[k, 2], 1.0)
        best_fuel, best_tf = math.inf, 0.0
        for tf in t_ref * np.linspace(0.7, 1.5, 9):
            sol = solver.solve(r[k], v[k], m[k], tf)
            if sol["ok"] and sol["fuel"] < best_fuel:
                best_fuel, best_tf = sol["fuel"], float(tf)
        if m[k] - best_fuel >= solver.veh.m_dry + reserve:
            return k, best_tf
    return None
