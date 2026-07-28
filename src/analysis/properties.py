"""System-representation analysis tools."""

from __future__ import annotations

import numpy as np
from scipy import signal


def rmse(a: np.ndarray, b: np.ndarray) -> float:
    error = np.asarray(a, dtype=float) - np.asarray(b, dtype=float)
    return float(np.sqrt(np.mean(error**2)))


def max_abs_error(a: np.ndarray, b: np.ndarray) -> float:
    return float(
        np.max(
            np.abs(
                np.asarray(a, dtype=float)
                - np.asarray(b, dtype=float)
            )
        )
    )


def controllability_matrix(
    A: np.ndarray,
    B: np.ndarray,
) -> np.ndarray:
    A = np.asarray(A, dtype=float)
    B = np.asarray(B, dtype=float)
    n = A.shape[0]
    blocks = [B]
    for power in range(1, n):
        blocks.append(np.linalg.matrix_power(A, power) @ B)
    return np.hstack(blocks)


def observability_matrix(
    A: np.ndarray,
    C: np.ndarray,
) -> np.ndarray:
    A = np.asarray(A, dtype=float)
    C = np.asarray(C, dtype=float)
    n = A.shape[0]
    blocks = [C]
    for power in range(1, n):
        blocks.append(C @ np.linalg.matrix_power(A, power))
    return np.vstack(blocks)


def matrix_rank(matrix: np.ndarray) -> int:
    return int(np.linalg.matrix_rank(np.asarray(matrix, dtype=float)))


def bode_data(
    system,
    angular_frequency_rad_s: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    return signal.bode(
        system,
        w=np.asarray(angular_frequency_rad_s, dtype=float),
    )


def dc_gain_from_tf(system: signal.TransferFunction) -> float:
    num = np.asarray(system.num, dtype=float)
    den = np.asarray(system.den, dtype=float)
    return float(num[-1] / den[-1])


def polynomial_coefficients(system: signal.TransferFunction):
    return (
        np.asarray(system.num, dtype=float),
        np.asarray(system.den, dtype=float),
    )
