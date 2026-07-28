"""Mass-spring-damper model in several mathematical representations."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np
from scipy import signal


@dataclass(frozen=True)
class MassSpringDamperParameters:
    mass_kg: float = 1.5
    damping_n_s_per_m: float = 2.2
    stiffness_n_per_m: float = 20.0

    def validate(self) -> None:
        if self.mass_kg <= 0.0:
            raise ValueError("mass_kg must be positive")
        if self.stiffness_n_per_m <= 0.0:
            raise ValueError("stiffness_n_per_m must be positive")


class MassSpringDamper:
    """Force-to-displacement plant.

    Differential equation:
        m*x_ddot + c*x_dot + k*x = force

    State:
        state[0] = displacement [m]
        state[1] = velocity [m/s]
    """

    def __init__(self, parameters: MassSpringDamperParameters) -> None:
        parameters.validate()
        self.p = parameters

    @property
    def A(self) -> np.ndarray:
        p = self.p
        return np.array(
            [
                [0.0, 1.0],
                [-p.stiffness_n_per_m / p.mass_kg,
                 -p.damping_n_s_per_m / p.mass_kg],
            ],
            dtype=float,
        )

    @property
    def B(self) -> np.ndarray:
        return np.array(
            [[0.0], [1.0 / self.p.mass_kg]],
            dtype=float,
        )

    @property
    def C_position(self) -> np.ndarray:
        return np.array([[1.0, 0.0]], dtype=float)

    @property
    def C_velocity(self) -> np.ndarray:
        return np.array([[0.0, 1.0]], dtype=float)

    @property
    def D(self) -> np.ndarray:
        return np.array([[0.0]], dtype=float)

    def derivative(
        self,
        time_s: float,
        state: np.ndarray,
        force_n: float,
    ) -> np.ndarray:
        del time_s
        x = np.asarray(state, dtype=float).reshape(2)
        return self.A @ x + self.B[:, 0] * float(force_n)

    def transfer_function_position(
        self,
    ) -> signal.TransferFunction:
        p = self.p
        numerator = [1.0]
        denominator = [
            p.mass_kg,
            p.damping_n_s_per_m,
            p.stiffness_n_per_m,
        ]
        return signal.TransferFunction(numerator, denominator)

    def state_space_position(
        self,
    ) -> signal.StateSpace:
        return signal.StateSpace(
            self.A,
            self.B,
            self.C_position,
            self.D,
        )

    def state_space_velocity(
        self,
    ) -> signal.StateSpace:
        return signal.StateSpace(
            self.A,
            self.B,
            self.C_velocity,
            self.D,
        )

    def poles(self) -> np.ndarray:
        return np.linalg.eigvals(self.A)

    def zeros_position(self) -> np.ndarray:
        numerator, denominator = signal.ss2tf(
            self.A,
            self.B,
            self.C_position,
            self.D,
        )
        del denominator
        num = np.trim_zeros(numerator[0], trim="f")
        if len(num) <= 1:
            return np.array([], dtype=complex)
        return np.roots(num)

    def dc_gain_position(self) -> float:
        return 1.0 / self.p.stiffness_n_per_m

    def natural_frequency_rad_s(self) -> float:
        return float(
            np.sqrt(
                self.p.stiffness_n_per_m
                / self.p.mass_kg
            )
        )

    def damping_ratio(self) -> float:
        return float(
            self.p.damping_n_s_per_m
            / (
                2.0
                * np.sqrt(
                    self.p.mass_kg
                    * self.p.stiffness_n_per_m
                )
            )
        )
