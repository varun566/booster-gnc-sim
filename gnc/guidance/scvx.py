"""Powered descent guidance with drag, by successive convexification (SCvx).

Drag is non-convex, so it is replaced by its tangent at the previous iterate and the convex
problem is solved again until the iterates stop moving. Two safeguards make this work:
  * a trust region keeps each solution close to where the tangent is valid
  * virtual control lets the linearized dynamics be violated at a high price, so an
    early iterate cannot be infeasible only because its tangent is poor
Thrust, tilt, glide-slope and mass constraints come unchanged from PDGSolver.
"""
import math

import cvxpy as cp
import numpy as np

from ..atmosphere import atmosphere
from ..constants import G0
from ..dynamics import drag_force
from .pdg import PDGSolver


class SCvxSolver(PDGSolver):
    """Same interface as PDGSolver, so landing.fly_landing can use either one."""

    def __init__(self, vehicle, n_nodes: int = 40, cd_scale: float = 1.0, max_iters: int = 15,
                 penalty: float = 0.1, trust0: float = 50.0, tol: float = 1e-4, **kwargs):
        super().__init__(vehicle, n_nodes=n_nodes, **kwargs)
        self.cd_scale, self.max_iters, self.penalty, self.trust0 = cd_scale, max_iters, penalty, trust0
        self.tol = tol                  # stop when the predicted gain in ln(final mass) is this small
        N, r, v, z, u = self.N, self.r, self.v, self.z, self.u
        self.nu = cp.Variable((N, 3))                               # virtual control, m/s per step
        self.p_A = [cp.Parameter((3, 5)) for _ in range(N + 1)]     # dt/2 * d(drag accel)/d(h, v, z)
        self.p_c_drag = cp.Parameter((N + 1, 3))                    # dt/2 * tangent offset
        self.p_h_ref = cp.Parameter(N + 1)                          # previous iterate
        self.p_v_ref = cp.Parameter((N + 1, 3))
        self.p_trust = cp.Parameter(nonneg=True)                    # m/s on velocity
        g = np.array([0.0, 0.0, -G0])
        cons = list(self.path_constraints)
        # Velocity gained from linearized drag over half a step, at each node.
        half = [self.p_A[k] @ cp.hstack([r[k, 2], v[k], z[k]]) + self.p_c_drag[k] for k in range(N + 1)]
        for k in range(N):
            cons += [
                # Drag uses the trapezoid rule. Holding its start-of-step value would overstate
                # braking, because the vehicle slows down during the step.
                v[k + 1] == v[k] + self.p_dt * u[k] + self.p_dt * g + half[k] + half[k + 1] + self.nu[k],
                r[k + 1] == r[k] + 0.5 * self.p_dt * v[k] + 0.5 * self.p_dt * v[k + 1],
            ]
        cons += [cp.abs(v - self.p_v_ref) <= self.p_trust,
                 cp.abs(r[:, 2] - self.p_h_ref) <= 10.0 * self.p_trust]   # m, 10 s times the speed limit
        objective = cp.Maximize(z[N] - penalty * cp.sum(cp.abs(self.nu)))
        self.prob_drag = cp.Problem(objective, cons)
        assert self.prob_drag.is_dcp(dpp=True)

    def drag_accel(self, y: np.ndarray) -> np.ndarray:
        """Drag acceleration in m/s^2 at y = (altitude, velocity, ln(mass / dry mass))."""
        temp, _, rho = atmosphere(y[0])
        return self.cd_scale * drag_force(self.veh, y[1:4], temp, rho) * math.exp(-y[4]) / self.veh.m_dry

    def _linearize(self, r, v, z, dt):
        """First-order Taylor expansion of drag at every node, by central differences."""
        steps = np.array([1.0, 0.01, 0.01, 0.01, 1e-4])
        offsets = np.zeros((self.N + 1, 3))
        for k in range(self.N + 1):
            y = np.concatenate([[r[k, 2]], v[k], [z[k]]])
            J = np.empty((3, 5))
            for j, h in enumerate(steps):
                e = np.zeros(5)
                e[j] = h
                J[:, j] = (self.drag_accel(y + e) - self.drag_accel(y - e)) / (2.0 * h)
            self.p_A[k].value = 0.5 * dt * J
            offsets[k] = 0.5 * dt * (self.drag_accel(y) - J @ y)
        self.p_c_drag.value = offsets

    def _defects(self, r, v, z, u, dt):
        """Velocity error per step against the true nonlinear drag, in m/s."""
        g = np.array([0.0, 0.0, -G0])
        a = np.array([self.drag_accel(np.concatenate([[r[k, 2]], v[k], [z[k]]])) for k in range(self.N + 1)])
        return v[1:] - v[:-1] - dt * (u + g + 0.5 * (a[:-1] + a[1:]))

    def solve(self, r0: np.ndarray, v0: np.ndarray, m0: float, tgo: float) -> dict:
        first = super().solve(r0, v0, m0, tgo)                      # also sets every shared parameter
        dt = tgo / self.N
        if first["ok"]:
            ref = [first["r"], first["v"], np.log(first["m"] / self.veh.m_dry), first["u"]]
        else:
            # No drag-free plan exists, but drag may make one possible. Start from a straight line.
            w = np.linspace(0.0, 1.0, self.N + 1)[:, None]
            ref = [(1 - w) * np.asarray(r0) + w * self.target, (1 - w) * np.asarray(v0) + w * self.v_final,
                   0.5 * (self.p_zlo.value + self.p_zhi.value), np.tile([0.0, 0.0, G0], (self.N, 1))]

        def merit(p):                                               # fuel plus penalized true defects
            return -p[2][-1] + self.penalty * np.abs(self._defects(*p, dt)).sum()

        trust, cost = self.trust0, merit(ref)
        for it in range(1, self.max_iters + 1):
            self._linearize(ref[0], ref[1], ref[2], dt)
            self.p_h_ref.value, self.p_v_ref.value, self.p_trust.value = ref[0][:, 2], ref[1], trust
            try:
                self.prob_drag.solve(solver=self.solver)
            except cp.SolverError:
                return {"ok": False, "iterations": it}
            if self.prob_drag.status not in ("optimal", "optimal_inaccurate"):
                trust *= 4.0                                        # the trust region itself is too tight
                continue
            new = [self.r.value, self.v.value, self.z.value, self.u.value]
            new_cost = merit(new)
            predicted = cost - (-new[2][-1] + self.penalty * np.abs(self.nu.value).sum())
            ratio = (cost - new_cost) / predicted if predicted > 0.0 else 0.0
            speed_step = np.abs(new[1] - ref[1]).max()
            alt_step = np.abs(new[0][:, 2] - ref[0][:, 2]).max()
            step = max(speed_step, 0.1 * alt_step)                  # in trust-region units
            if new_cost < cost:                                     # real improvement: accept
                ref, cost = new, new_cost
            if predicted < self.tol:
                break                                               # nothing left to gain
            # Resize the trust region by how well the tangent predicted the gain. Shrinking starts
            # from the step just taken, otherwise a rejected step would simply repeat.
            if ratio < 0.25:
                trust = 0.5 * min(trust, step)
            elif ratio > 0.75:
                trust *= 2.0
        else:
            return {"ok": False, "iterations": self.max_iters, "status": "not converged"}
        defect = float(np.abs(self._defects(*ref, dt)).max())
        if defect > 0.05:                                           # virtual control still in use
            return {"ok": False, "iterations": it, "status": "infeasible with drag", "defect": defect}
        m = self.veh.m_dry * np.exp(ref[2])
        return {"ok": True, "dt": dt, "r": ref[0], "v": ref[1], "u": ref[3], "m": m, "fuel": m0 - m[-1],
                "thrust": ref[3] * m[:-1, None], "status": "optimal", "iterations": it, "defect": defect}
