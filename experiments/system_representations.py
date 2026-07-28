"""Phase 4: differential equations, transfer functions, and state space."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
import numpy as np
import pandas as pd
from scipy import signal

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.analysis.properties import (
    bode_data,
    controllability_matrix,
    dc_gain_from_tf,
    matrix_rank,
    max_abs_error,
    observability_matrix,
    polynomial_coefficients,
    rmse,
)
from src.models.mass_spring_damper import (
    MassSpringDamper,
    MassSpringDamperParameters,
)
from src.models.dc_motor import (
    DCMotor,
    DCMotorParameters,
)
from src.simulation.lti import (
    impulse_response,
    simulate_lti,
    simulate_ode,
    step_response,
)


FIGURES = PROJECT_ROOT / "results" / "figures"
ANIMATIONS = PROJECT_ROOT / "results" / "animations"
METRICS = PROJECT_ROOT / "results" / "metrics"


def build_models():
    msd = MassSpringDamper(
        MassSpringDamperParameters(
            mass_kg=1.5,
            damping_n_s_per_m=2.2,
            stiffness_n_per_m=20.0,
        )
    )
    motor = DCMotor(
        DCMotorParameters(
            resistance_ohm=2.0,
            inductance_h=0.5,
            torque_constant_n_m_per_a=0.1,
            back_emf_constant_v_s_per_rad=0.1,
            inertia_kg_m2=0.02,
            viscous_friction_n_m_s_per_rad=0.02,
        )
    )
    return msd, motor


def mass_spring_equivalence(msd: MassSpringDamper) -> dict:
    time = np.linspace(0.0, 12.0, 2401)

    force = np.where(time >= 0.4, 5.0, 0.0)
    arbitrary_force = (
        1.2 * np.sin(0.8 * time)
        + 0.8 * np.sin(2.3 * time)
        + np.where(time >= 5.0, 2.0, 0.0)
    )

    ode_states_step = simulate_ode(
        derivative=lambda t, x: msd.derivative(
            t,
            x,
            force_n=5.0 if t >= 0.4 else 0.0,
        ),
        initial_state=np.array([0.0, 0.0]),
        time_s=time,
    )

    _, tf_step, _ = simulate_lti(
        msd.transfer_function_position(),
        time,
        force,
    )

    _, ss_step, ss_states = simulate_lti(
        msd.state_space_position(),
        time,
        force,
        initial_state=np.array([0.0, 0.0]),
    )

    ode_states_arbitrary = simulate_ode(
        derivative=lambda t, x: msd.derivative(
            t,
            x,
            force_n=(
                1.2 * np.sin(0.8 * t)
                + 0.8 * np.sin(2.3 * t)
                + (2.0 if t >= 5.0 else 0.0)
            ),
        ),
        initial_state=np.array([0.15, -0.05]),
        time_s=time,
    )

    _, ss_arbitrary, ss_states_arbitrary = simulate_lti(
        msd.state_space_position(),
        time,
        arbitrary_force,
        initial_state=np.array([0.15, -0.05]),
    )

    return {
        "time": time,
        "step_force": force,
        "arbitrary_force": arbitrary_force,
        "ode_step": ode_states_step,
        "tf_step": tf_step,
        "ss_step": ss_step,
        "ss_states_step": ss_states,
        "ode_arbitrary": ode_states_arbitrary,
        "ss_arbitrary": ss_arbitrary,
        "ss_states_arbitrary": ss_states_arbitrary,
    }


def mass_spring_impulse(msd: MassSpringDamper) -> dict:
    time = np.linspace(0.0, 8.0, 1601)
    t_tf, y_tf = impulse_response(
        msd.transfer_function_position(),
        time,
    )
    t_ss, y_ss = impulse_response(
        msd.state_space_position(),
        time,
    )
    return {
        "time_tf": t_tf,
        "time_ss": t_ss,
        "tf": y_tf,
        "ss": y_ss,
    }


def motor_experiment(motor: DCMotor) -> dict:
    time = np.linspace(0.0, 8.0, 2401)
    voltage = np.where(time >= 0.3, 12.0, 0.0)

    ode_states = simulate_ode(
        derivative=lambda t, x: motor.derivative(
            t,
            x,
            voltage_v=12.0 if t >= 0.3 else 0.0,
        ),
        initial_state=np.array([0.0, 0.0]),
        time_s=time,
    )

    _, ss_output, ss_states = simulate_lti(
        motor.state_space(),
        time,
        voltage,
        initial_state=np.array([0.0, 0.0]),
    )

    _, tf_current, _ = simulate_lti(
        motor.transfer_function_current(),
        time,
        voltage,
    )
    _, tf_speed, _ = simulate_lti(
        motor.transfer_function_speed(),
        time,
        voltage,
    )

    return {
        "time": time,
        "voltage": voltage,
        "ode_states": ode_states,
        "ss_output": ss_output,
        "ss_states": ss_states,
        "tf_current": tf_current,
        "tf_speed": tf_speed,
    }


def save_step_equivalence(data: dict) -> None:
    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time"],
        data["ode_step"][:, 0],
        linewidth=2.4,
        label="Differential-equation simulation",
    )
    ax.plot(
        data["time"],
        data["tf_step"],
        linestyle="--",
        linewidth=2.1,
        label="Transfer-function simulation",
    )
    ax.plot(
        data["time"],
        data["ss_step"],
        linestyle=":",
        linewidth=2.3,
        label="State-space simulation",
    )
    ax.set_title("Equivalent Step Response from Three Representations")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Displacement [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "01_ode_tf_ss_step_equivalence.png",
        dpi=190,
    )
    plt.close(fig)


def save_impulse_equivalence(data: dict) -> None:
    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time_tf"],
        data["tf"],
        linewidth=2.3,
        label="Transfer function",
    )
    ax.plot(
        data["time_ss"],
        data["ss"],
        linestyle="--",
        linewidth=2.1,
        label="State space",
    )
    ax.set_title("Equivalent Impulse Response")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Displacement impulse response")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "02_tf_ss_impulse_equivalence.png",
        dpi=190,
    )
    plt.close(fig)


def save_arbitrary_input(data: dict) -> None:
    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time"],
        data["arbitrary_force"],
        linewidth=1.6,
        label="Applied force",
    )
    ax.set_title("Arbitrary Input Signal")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Force [N]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "03_arbitrary_input_signal.png",
        dpi=190,
    )
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time"],
        data["ode_arbitrary"][:, 0],
        linewidth=2.3,
        label="ODE output",
    )
    ax.plot(
        data["time"],
        data["ss_arbitrary"],
        linestyle="--",
        linewidth=2.1,
        label="State-space output",
    )
    ax.set_title("Arbitrary-Input Response Equivalence")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Displacement [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "04_arbitrary_input_response_equivalence.png",
        dpi=190,
    )
    plt.close(fig)


def save_state_trajectory(data: dict) -> None:
    fig, ax = plt.subplots(figsize=(8.8, 6.8))
    ax.plot(
        data["ss_states_step"][:, 0],
        data["ss_states_step"][:, 1],
        linewidth=2.2,
    )
    ax.scatter(
        [data["ss_states_step"][0, 0]],
        [data["ss_states_step"][0, 1]],
        s=70,
        label="Initial state",
    )
    ax.scatter(
        [data["ss_states_step"][-1, 0]],
        [data["ss_states_step"][-1, 1]],
        marker="x",
        s=100,
        label="Final state",
    )
    ax.set_title("State Trajectory: Position versus Velocity")
    ax.set_xlabel("Position [m]")
    ax.set_ylabel("Velocity [m/s]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "05_state_trajectory.png",
        dpi=190,
    )
    plt.close(fig)


def save_pole_zero(msd: MassSpringDamper, motor: DCMotor) -> None:
    fig, ax = plt.subplots(figsize=(8.7, 6.5))
    msd_poles = msd.poles()
    motor_poles = motor.poles()

    ax.scatter(
        np.real(msd_poles),
        np.imag(msd_poles),
        marker="x",
        s=120,
        linewidths=2.5,
        label="Mass-spring-damper poles",
    )
    ax.scatter(
        np.real(motor_poles),
        np.imag(motor_poles),
        marker="x",
        s=120,
        linewidths=2.5,
        label="DC motor poles",
    )

    msd_zeros = msd.zeros_position()
    if len(msd_zeros) > 0:
        ax.scatter(
            np.real(msd_zeros),
            np.imag(msd_zeros),
            facecolors="none",
            s=100,
            label="Mass-spring-damper zeros",
        )

    ax.axvline(0.0, linewidth=1.2)
    ax.axhline(0.0, linewidth=1.0)
    ax.set_title("Pole-Zero Map")
    ax.set_xlabel("Real part")
    ax.set_ylabel("Imaginary part")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "06_pole_zero_map.png",
        dpi=190,
    )
    plt.close(fig)


def save_bode(msd: MassSpringDamper) -> None:
    frequency = np.logspace(-2, 2, 800)
    w, magnitude, phase = bode_data(
        msd.transfer_function_position(),
        frequency,
    )

    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.semilogx(w, magnitude, linewidth=2.2)
    ax.axvline(
        msd.natural_frequency_rad_s(),
        linestyle="--",
        linewidth=1.3,
        label="Natural frequency",
    )
    ax.set_title("Mass-Spring-Damper Magnitude Response")
    ax.set_xlabel("Angular frequency [rad/s]")
    ax.set_ylabel("Magnitude [dB]")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "07_bode_magnitude.png",
        dpi=190,
    )
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.semilogx(w, phase, linewidth=2.2)
    ax.set_title("Mass-Spring-Damper Phase Response")
    ax.set_xlabel("Angular frequency [rad/s]")
    ax.set_ylabel("Phase [deg]")
    ax.grid(True, which="both", alpha=0.3)
    fig.tight_layout()
    fig.savefig(
        FIGURES / "08_bode_phase.png",
        dpi=190,
    )
    plt.close(fig)


def save_damping_frequency_comparison() -> None:
    frequency = np.logspace(-2, 2, 800)
    fig, ax = plt.subplots(figsize=(10.6, 5.9))

    for damping in [0.4, 2.2, 6.0, 12.0]:
        plant = MassSpringDamper(
            MassSpringDamperParameters(
                mass_kg=1.5,
                damping_n_s_per_m=damping,
                stiffness_n_per_m=20.0,
            )
        )
        w, magnitude, _ = bode_data(
            plant.transfer_function_position(),
            frequency,
        )
        ax.semilogx(
            w,
            magnitude,
            linewidth=2,
            label=f"c = {damping:.1f} N s/m",
        )

    ax.set_title("Effect of Damping on Frequency Response")
    ax.set_xlabel("Angular frequency [rad/s]")
    ax.set_ylabel("Magnitude [dB]")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "09_damping_frequency_response.png",
        dpi=190,
    )
    plt.close(fig)


def save_block_diagram() -> None:
    fig, ax = plt.subplots(figsize=(11, 4.6))
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 5)
    ax.axis("off")

    blocks = [
        (0.6, 1.7, 2.0, 1.3, "Input\nForce F(s)"),
        (4.0, 1.35, 3.7, 2.0,
         "Plant\nG(s) = 1 / (m s² + c s + k)"),
        (9.3, 1.7, 2.0, 1.3, "Output\nX(s)"),
    ]

    for x, y, w, h, label in blocks:
        patch = FancyBboxPatch(
            (x, y),
            w,
            h,
            boxstyle="round,pad=0.05",
            fill=False,
            linewidth=2.0,
        )
        ax.add_patch(patch)
        ax.text(
            x + w / 2,
            y + h / 2,
            label,
            ha="center",
            va="center",
            fontsize=11,
        )

    arrows = [
        ((2.6, 2.35), (4.0, 2.35)),
        ((7.7, 2.35), (9.3, 2.35)),
    ]
    for start, end in arrows:
        ax.add_patch(
            FancyArrowPatch(
                start,
                end,
                arrowstyle="->",
                mutation_scale=18,
                linewidth=2,
            )
        )

    ax.text(
        6.0,
        4.2,
        "Open-loop input-output representation",
        ha="center",
        fontsize=14,
    )
    fig.tight_layout()
    fig.savefig(
        FIGURES / "10_block_diagram.png",
        dpi=190,
    )
    plt.close(fig)


def save_motor_plots(data: dict, motor: DCMotor) -> None:
    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time"],
        data["ode_states"][:, 0],
        linewidth=2.3,
        label="Current from ODE",
    )
    ax.plot(
        data["time"],
        data["tf_current"],
        linestyle="--",
        linewidth=2.0,
        label="Current from transfer function",
    )
    ax.set_title("DC Motor Current: ODE and Transfer-Function Equivalence")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Current [A]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "11_dc_motor_current_equivalence.png",
        dpi=190,
    )
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.plot(
        data["time"],
        data["ode_states"][:, 1],
        linewidth=2.3,
        label="Speed from ODE",
    )
    ax.plot(
        data["time"],
        data["tf_speed"],
        linestyle="--",
        linewidth=2.0,
        label="Speed from transfer function",
    )
    ax.set_title("DC Motor Speed: ODE and Transfer-Function Equivalence")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Angular speed [rad/s]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "12_dc_motor_speed_equivalence.png",
        dpi=190,
    )
    plt.close(fig)

    frequency = np.logspace(-2, 3, 900)
    w_i, mag_i, _ = bode_data(
        motor.transfer_function_current(),
        frequency,
    )
    w_w, mag_w, _ = bode_data(
        motor.transfer_function_speed(),
        frequency,
    )

    fig, ax = plt.subplots(figsize=(10.6, 5.9))
    ax.semilogx(
        w_i,
        mag_i,
        linewidth=2.1,
        label="Voltage to current",
    )
    ax.semilogx(
        w_w,
        mag_w,
        linewidth=2.1,
        label="Voltage to speed",
    )
    ax.set_title("Different Outputs from the Same DC Motor State Model")
    ax.set_xlabel("Angular frequency [rad/s]")
    ax.set_ylabel("Magnitude [dB]")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        FIGURES / "13_dc_motor_output_frequency_responses.png",
        dpi=190,
    )
    plt.close(fig)


def save_animation(data: dict) -> None:
    time = data["time"]
    position = data["ss_states_step"][:, 0]
    velocity = data["ss_states_step"][:, 1]

    fig, ax = plt.subplots(figsize=(10, 5.2))

    def update(index: int):
        ax.clear()
        ax.set_xlim(-0.5, 5.8)
        ax.set_ylim(-1.2, 1.6)

        block_left = 3.0 + 4.0 * position[index]
        spring_x = np.linspace(0.2, block_left, 30)
        spring_y = np.zeros_like(spring_x)
        spring_y[1:-1] = (
            0.18
            * np.where(
                np.arange(len(spring_y) - 2) % 2 == 0,
                1.0,
                -1.0,
            )
        )

        ax.plot([0.0, 0.0], [-0.8, 1.0], linewidth=5)
        ax.plot(spring_x, spring_y, linewidth=2)
        ax.add_patch(
            plt.Rectangle(
                (block_left, -0.45),
                1.0,
                0.9,
                fill=False,
                linewidth=2.2,
            )
        )
        ax.plot([-0.3, 5.5], [-0.45, -0.45], linewidth=1.2)
        ax.text(
            0.02,
            0.95,
            (
                f"time = {time[index]:.2f} s\n"
                f"position = {position[index]:.4f} m\n"
                f"velocity = {velocity[index]:.4f} m/s"
            ),
            transform=ax.transAxes,
            va="top",
        )
        ax.set_title("State-Space Simulation of the Mass-Spring-Damper")
        ax.set_xlabel("Schematic horizontal position")
        ax.set_yticks([])
        ax.grid(True, axis="x", alpha=0.2)
        return []

    animation = FuncAnimation(
        fig,
        update,
        frames=range(0, len(time), 10),
        interval=45,
        blit=False,
    )
    animation.save(
        ANIMATIONS / "state_space_mass_spring_damper.gif",
        writer=PillowWriter(fps=20),
    )
    plt.close(fig)


def save_metrics(
    msd: MassSpringDamper,
    motor: DCMotor,
    equivalence: dict,
    impulse: dict,
    motor_data: dict,
) -> None:
    msd_tf = msd.transfer_function_position()
    num, den = polynomial_coefficients(msd_tf)

    controllability = controllability_matrix(msd.A, msd.B)
    observability = observability_matrix(
        msd.A,
        msd.C_position,
    )

    metrics = {
        "mass_spring_damper": {
            "A": msd.A.tolist(),
            "B": msd.B.tolist(),
            "C_position": msd.C_position.tolist(),
            "D": msd.D.tolist(),
            "transfer_function_numerator": num.tolist(),
            "transfer_function_denominator": den.tolist(),
            "poles_from_state_space": [
                str(value) for value in msd.poles()
            ],
            "zeros": [
                str(value) for value in msd.zeros_position()
            ],
            "dc_gain_analytical": msd.dc_gain_position(),
            "dc_gain_from_transfer_function": dc_gain_from_tf(msd_tf),
            "natural_frequency_rad_s": msd.natural_frequency_rad_s(),
            "damping_ratio": msd.damping_ratio(),
            "controllability_rank": matrix_rank(controllability),
            "observability_rank": matrix_rank(observability),
            "state_dimension": int(msd.A.shape[0]),
            "step_ode_vs_tf_rmse": rmse(
                equivalence["ode_step"][:, 0],
                equivalence["tf_step"],
            ),
            "step_ode_vs_ss_rmse": rmse(
                equivalence["ode_step"][:, 0],
                equivalence["ss_step"],
            ),
            "step_tf_vs_ss_max_abs_error": max_abs_error(
                equivalence["tf_step"],
                equivalence["ss_step"],
            ),
            "impulse_tf_vs_ss_rmse": rmse(
                impulse["tf"],
                impulse["ss"],
            ),
            "arbitrary_ode_vs_ss_rmse": rmse(
                equivalence["ode_arbitrary"][:, 0],
                equivalence["ss_arbitrary"],
            ),
        },
        "dc_motor": {
            "A": motor.A.tolist(),
            "B": motor.B.tolist(),
            "poles": [
                str(value) for value in motor.poles()
            ],
            "current_ode_vs_tf_rmse": rmse(
                motor_data["ode_states"][:, 0],
                motor_data["tf_current"],
            ),
            "speed_ode_vs_tf_rmse": rmse(
                motor_data["ode_states"][:, 1],
                motor_data["tf_speed"],
            ),
        },
    }

    (METRICS / "system_properties.json").write_text(
        json.dumps(metrics, indent=2),
        encoding="utf-8",
    )

    pd.DataFrame(
        {
            "time_s": equivalence["time"],
            "input_force_n": equivalence["step_force"],
            "ode_position_m": equivalence["ode_step"][:, 0],
            "tf_position_m": equivalence["tf_step"],
            "ss_position_m": equivalence["ss_step"],
            "ss_velocity_mps": equivalence["ss_states_step"][:, 1],
        }
    ).to_csv(
        METRICS / "mass_spring_step_equivalence.csv",
        index=False,
    )

    pd.DataFrame(
        {
            "time_s": equivalence["time"],
            "input_force_n": equivalence["arbitrary_force"],
            "ode_position_m": equivalence["ode_arbitrary"][:, 0],
            "ss_position_m": equivalence["ss_arbitrary"],
            "ode_velocity_mps": equivalence["ode_arbitrary"][:, 1],
            "ss_velocity_mps": equivalence["ss_states_arbitrary"][:, 1],
        }
    ).to_csv(
        METRICS / "mass_spring_arbitrary_input.csv",
        index=False,
    )

    pd.DataFrame(
        {
            "time_s": motor_data["time"],
            "input_voltage_v": motor_data["voltage"],
            "ode_current_a": motor_data["ode_states"][:, 0],
            "tf_current_a": motor_data["tf_current"],
            "ode_speed_rad_s": motor_data["ode_states"][:, 1],
            "tf_speed_rad_s": motor_data["tf_speed"],
        }
    ).to_csv(
        METRICS / "dc_motor_equivalence.csv",
        index=False,
    )


def main() -> None:
    FIGURES.mkdir(parents=True, exist_ok=True)
    ANIMATIONS.mkdir(parents=True, exist_ok=True)
    METRICS.mkdir(parents=True, exist_ok=True)

    msd, motor = build_models()
    equivalence = mass_spring_equivalence(msd)
    impulse = mass_spring_impulse(msd)
    motor_data = motor_experiment(motor)

    save_step_equivalence(equivalence)
    save_impulse_equivalence(impulse)
    save_arbitrary_input(equivalence)
    save_state_trajectory(equivalence)
    save_pole_zero(msd, motor)
    save_bode(msd)
    save_damping_frequency_comparison()
    save_block_diagram()
    save_motor_plots(motor_data, motor)
    save_animation(equivalence)
    save_metrics(
        msd,
        motor,
        equivalence,
        impulse,
        motor_data,
    )

    print("System representation project completed successfully.")
    print(
        "Mass-spring step ODE vs TF RMSE:",
        rmse(equivalence["ode_step"][:, 0], equivalence["tf_step"]),
    )
    print(
        "Mass-spring step ODE vs SS RMSE:",
        rmse(equivalence["ode_step"][:, 0], equivalence["ss_step"]),
    )
    print(
        "DC motor speed ODE vs TF RMSE:",
        rmse(motor_data["ode_states"][:, 1], motor_data["tf_speed"]),
    )


if __name__ == "__main__":
    main()
