"""Armature-controlled DC motor model."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np
from scipy import signal


@dataclass(frozen=True)
class DCMotorParameters:
    resistance_ohm: float = 2.0
    inductance_h: float = 0.5
    torque_constant_n_m_per_a: float = 0.1
    back_emf_constant_v_s_per_rad: float = 0.1
    inertia_kg_m2: float = 0.02
    viscous_friction_n_m_s_per_rad: float = 0.02

    def validate(self) -> None:
        values = {
            "resistance_ohm": self.resistance_ohm,
            "inductance_h": self.inductance_h,
            "torque_constant_n_m_per_a": self.torque_constant_n_m_per_a,
            "back_emf_constant_v_s_per_rad": self.back_emf_constant_v_s_per_rad,
            "inertia_kg_m2": self.inertia_kg_m2,
        }
        for name, value in values.items():
            if value <= 0.0:
                raise ValueError(f"{name} must be positive")


class DCMotor:
    """Voltage-driven DC motor.

    State:
        state[0] = armature current [A]
        state[1] = angular speed [rad/s]
    """

    def __init__(self, parameters: DCMotorParameters) -> None:
        parameters.validate()
        self.p = parameters

    @property
    def A(self) -> np.ndarray:
        p = self.p
        return np.array(
            [
                [
                    -p.resistance_ohm / p.inductance_h,
                    -p.back_emf_constant_v_s_per_rad / p.inductance_h,
                ],
                [
                    p.torque_constant_n_m_per_a / p.inertia_kg_m2,
                    -p.viscous_friction_n_m_s_per_rad / p.inertia_kg_m2,
                ],
            ],
            dtype=float,
        )

    @property
    def B(self) -> np.ndarray:
        return np.array(
            [[1.0 / self.p.inductance_h], [0.0]],
            dtype=float,
        )

    @property
    def C(self) -> np.ndarray:
        return np.eye(2, dtype=float)

    @property
    def D(self) -> np.ndarray:
        return np.zeros((2, 1), dtype=float)

    def derivative(
        self,
        time_s: float,
        state: np.ndarray,
        voltage_v: float,
    ) -> np.ndarray:
        del time_s
        x = np.asarray(state, dtype=float).reshape(2)
        return self.A @ x + self.B[:, 0] * float(voltage_v)

    def state_space(self) -> signal.StateSpace:
        return signal.StateSpace(
            self.A,
            self.B,
            self.C,
            self.D,
        )

    def transfer_function_current(
        self,
    ) -> signal.TransferFunction:
        numerator, denominator = signal.ss2tf(
            self.A,
            self.B,
            np.array([[1.0, 0.0]]),
            np.array([[0.0]]),
        )
        return signal.TransferFunction(
            numerator[0],
            denominator,
        )

    def transfer_function_speed(
        self,
    ) -> signal.TransferFunction:
        numerator, denominator = signal.ss2tf(
            self.A,
            self.B,
            np.array([[0.0, 1.0]]),
            np.array([[0.0]]),
        )
        return signal.TransferFunction(
            numerator[0],
            denominator,
        )

    def poles(self) -> np.ndarray:
        return np.linalg.eigvals(self.A)
