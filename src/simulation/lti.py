"""Simulation helpers for ODE, transfer-function, and state-space models."""

from __future__ import annotations

from collections.abc import Callable
import numpy as np
from scipy.integrate import solve_ivp
from scipy import signal


def simulate_ode(
    derivative: Callable[[float, np.ndarray], np.ndarray],
    initial_state: np.ndarray,
    time_s: np.ndarray,
) -> np.ndarray:
    time = np.asarray(time_s, dtype=float)
    result = solve_ivp(
        derivative,
        (float(time[0]), float(time[-1])),
        np.asarray(initial_state, dtype=float),
        t_eval=time,
        method="RK45",
        rtol=1e-10,
        atol=1e-12,
    )
    if not result.success:
        raise RuntimeError(result.message)
    return result.y.T


def simulate_lti(
    system,
    time_s: np.ndarray,
    input_signal: np.ndarray,
    initial_state=None,
):
    time = np.asarray(time_s, dtype=float)
    input_values = np.asarray(input_signal, dtype=float)
    return signal.lsim(
        system,
        U=input_values,
        T=time,
        X0=initial_state,
    )


def step_response(system, time_s: np.ndarray):
    return signal.step(system, T=np.asarray(time_s, dtype=float))


def impulse_response(system, time_s: np.ndarray):
    return signal.impulse(system, T=np.asarray(time_s, dtype=float))
