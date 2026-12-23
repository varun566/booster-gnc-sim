from collections.abc import Callable

import numpy as np

Dynamics = Callable[[float, np.ndarray], np.ndarray]     # f(t, x) -> dx/dt
Control = Callable[[float, np.ndarray], np.ndarray]      # control(t, x) -> thrust vector, N
Event = Callable[[float, np.ndarray], float]             # g(t, x), positive before the event


def rk4_step(f, t, x, dt):
    k1 = f(t, x)
    k2 = f(t + 0.5 * dt, x + 0.5 * dt * k1)
    k3 = f(t + 0.5 * dt, x + 0.5 * dt * k2)
    k4 = f(t + dt, x + dt * k3)
    return x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def propagate(f, x0, t0, tf, dt, stop=None):
    """Fixed-step RK4. `stop(t, x)` returning True ends the run early."""
    ts, xs = [t0], [np.asarray(x0, dtype=float)]
    t, x = t0, xs[0]
    while t < tf - 1e-12:
        h = min(dt, tf - t)
        x = rk4_step(f, t, x, h)
        t += h
        ts.append(t)
        xs.append(x)
        if stop is not None and stop(t, x):
            break
    return np.array(ts), np.array(xs)
