"""Closed-loop landing.

Phase 1: re-solve PDG at a fixed rate to a gate point above the pad.
Phase 2: below the gate, a velocity-tracking feedback controller holds a slow
vertical descent and kills horizontal drift until touchdown. The feedback
absorbs thrust, Isp, drag and wind errors that the PDG model does not know about.
"""
import numpy as np

from .constants import G0
from .dynamics import flat
from .guidance.pdg import PDGSolver
from .integrate import rk4_step


def fly_open_loop(solver: PDGSolver, plan: dict, r0: np.ndarray, v0: np.ndarray, m0: float,
                  sim_dt: float = 0.02, **dispersions) -> np.ndarray:
    """Fly a plan with no feedback and return the state at its final time.

    This isolates what the planning model left out. `dispersions` go to dynamics.flat.
    """
    cmd = {"u": np.zeros(3)}
    f = flat(solver.veh, lambda t, x: cmd["u"] * x[6], **dispersions)
    x = np.concatenate([r0, v0, [m0]]).astype(float)
    steps = max(round(plan["dt"] / sim_dt), 1)
    h = plan["dt"] / steps
    for u in plan["u"]:                            # zero-order hold, as in the plan
        cmd["u"] = u
        for _ in range(steps):
            x = rk4_step(f, 0.0, x, h)
    return x


def replan(solver: PDGSolver, x: np.ndarray, tgo: float,
           margin: float = 0.0) -> tuple[dict | None, float, int]:
    """One guidance cycle. Returns (plan or None, new time-to-go, number of solves).

    Arriving too early is what breaks guidance. When the vehicle falls behind its plan, a fixed
    arrival time drives the engine to minimum thrust, and then the only way left to fall faster is
    to tilt and shed lift. So the time-to-go is kept `margin` above the shortest feasible one, and
    is stretched only as much as that needs.
    """
    count = 0

    def solve(t):
        nonlocal count
        count += 1
        return solver.solve(x[:3], x[3:6], x[6], t)

    if margin > 0.0:
        if solve(tgo * (1.0 - margin))["ok"]:
            sol = solve(tgo)
            if sol["ok"]:
                return sol, tgo, count
        # Doubling steps from a small one. The usual shortfall is tiny, so this takes one or two tries.
        # The large steps are for a first cycle that starts far from the nominal state.
        for step in (0.125, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0):
            t_new = tgo * (1.0 + step * margin)
            if solve(t_new * (1.0 - margin))["ok"]:
                sol = solve(t_new)
                if sol["ok"]:
                    return sol, t_new, count
                break
    # Fallback: keep the time-to-go if feasible, otherwise adopt the first nearby one that is.
    for scale in (1.0, 1.1, 0.9, 1.25, 0.8, 1.5, 0.65):
        sol = solve(tgo * scale)
        if sol["ok"]:
            return sol, tgo * scale, count
    return None, tgo, count


def fly_landing(solver, r0, v0, m0, tf, wind=(0.0, 0.0, 0.0), thrust_scale=1.0,
                isp_scale=1.0, cd_scale=1.0, guidance_dt=0.25, sim_dt=0.02, freeze_tgo=0.5,
                descent_rate=1.0, k_vel=2.0, record=False, time_margin=0.03):
    veh = solver.veh
    state = {"T": np.zeros(3)}
    x = np.concatenate([r0, v0, [m0]]).astype(float)
    f = flat(veh, lambda t, xx: state["T"], wind, thrust_scale, isp_scale, cd_scale)
    t, next_guid, solves, fails, plan, plan_t0 = 0.0, 0.0, 0, 0, None, 0.0
    out_of_prop = False
    last_dir, max_turn = None, 0.0                 # largest step in thrust direction above the gate, rad
    history = []                                   # rows of [t, state (7), commanded thrust (3)]
    t_limit = 3.0 * tf
    while x[2] > 0.0 and t < t_limit:
        tgo = tf - t
        if t >= next_guid - 1e-9 and tgo > freeze_tgo:
            sol, tgo_new, n = replan(solver, x, tgo, time_margin)
            solves += n
            if sol is not None:
                plan, plan_t0, tf = sol, t, t + tgo_new
            else:
                fails += 1
            next_guid += guidance_dt
        terminal = x[2] <= solver.target[2] or (plan is not None and tgo <= 0.0)
        if terminal:
            v_ref = np.array([0.0, 0.0, -descent_rate])
            a_cmd = -k_vel * (x[3:6] - v_ref) + np.array([0.0, 0.0, G0])
            T = a_cmd * x[6]
        elif plan is not None:
            k = min(int((t - plan_t0) / plan["dt"]), plan["u"].shape[0] - 1)
            T = plan["u"][k] * x[6]                # thrust command from planned acceleration
        else:
            T = np.zeros(3)
        Tn = np.linalg.norm(T)
        if x[6] <= veh.m_dry:
            T = np.zeros(3)                        # propellant exhausted: engine out
            out_of_prop = True
        elif Tn > 0:
            T = T * np.clip(Tn, veh.thrust_min, veh.thrust_max) / Tn
        state["T"] = T
        if not terminal and T.any():
            d = T / np.linalg.norm(T)
            if last_dir is not None:
                # angle between unit vectors, accurate for small angles
                max_turn = max(max_turn, 2.0 * np.arcsin(min(0.5 * np.linalg.norm(d - last_dir), 1.0)))
            last_dir = d
        if record:
            history.append(np.concatenate([[t], x, T]))
        x = rk4_step(f, t, x, sim_dt)
        t += sim_dt
    return {"t": t, "r": x[:3], "v": x[3:6], "m": x[6], "fuel": m0 - x[6],
            "miss": float(np.linalg.norm(x[:2] - solver.target[:2])),
            "touchdown_speed": float(np.linalg.norm(x[3:6])),
            "solves": solves, "fails": fails, "out_of_prop": out_of_prop,
            "max_turn_deg": float(np.degrees(max_turn)),
            "history": np.array(history)}
