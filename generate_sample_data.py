"""Generator data uji sintetis realistis yang meniru keluaran sensor Arduino."""

import csv
import math
import random

import config
import physics_model


def generate_run_csv(
    run_idx: int,
    q_l_min: float,
    rng: random.Random,
    t_max: float = 20.0,
) -> None:
    """Membuat 1 file CSV seolah-olah hasil pencuplikan Arduino (kuantisasi pulsa + noise)."""
    dt = config.SAMPLE_INTERVAL_S
    q_m3s_nominal = q_l_min / 60000.0
    # Simulasikan rugi-rugi nyata di laboratorium (~3% fluktuasi + sedikit deviasi aliran)
    effective_efficiency_scale = 0.965
    sim_dt = 0.005
    inertia, _ = physics_model.compute_moment_of_inertia()

    out_path = config.DATA_RAW_DIR / f"eksperimen_Q{run_idx}_{q_l_min:.1f}Lmin.csv"
    steps_per_sample = int(round(dt / sim_dt))
    total_samples = int(round(t_max / dt))

    omega = 0.0
    phase_rad = 0.0
    flow_phase_pulses = 0.0
    prev_wheel_pulses_cum = 0
    prev_flow_pulses_cum = 0

    with out_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "time_s",
                "pulses_wheel",
                "pulses_flow",
                "rpm",
                "omega_rad_s",
                "flow_L_min",
                "flow_m3_s",
            ]
        )

        for sample in range(1, total_samples + 1):
            # Fluktuasi debit kecil realistis dari pompa/keran (~1.5%)
            q_inst_lmin = max(0.0, q_l_min * (1.0 + rng.gauss(0.0, 0.015)))
            q_inst_m3s = q_inst_lmin / 60000.0

            for _ in range(steps_per_sample):
                tau_air = physics_model.fluid_torque(omega, q_inst_m3s) * effective_efficiency_scale
                if omega <= 0.0 and tau_air <= config.TAU_GESEK:
                    alpha = 0.0
                else:
                    alpha = (tau_air - config.TAU_GESEK - config.KOEF_REDAMAN_B * omega) / inertia
                omega = max(0.0, omega + alpha * sim_dt)
                phase_rad += omega * sim_dt
                flow_phase_pulses += (q_inst_lmin * config.FLOW_K_FACTOR) * sim_dt

            # Kuantisasi pulsa diskret seperti pembacaan interrupt Arduino
            wheel_pulses_cum = int(math.floor(phase_rad / (2.0 * math.pi) * config.ENCODER_PPR))
            flow_pulses_cum = int(math.floor(flow_phase_pulses))

            pulses_wheel = wheel_pulses_cum - prev_wheel_pulses_cum
            pulses_flow = flow_pulses_cum - prev_flow_pulses_cum
            prev_wheel_pulses_cum = wheel_pulses_cum
            prev_flow_pulses_cum = flow_pulses_cum

            rev_per_sec = (pulses_wheel / config.ENCODER_PPR) / dt
            rpm = rev_per_sec * 60.0
            omega_meas = rev_per_sec * 2.0 * math.pi

            flow_freq = pulses_flow / dt
            flow_l_min = flow_freq / config.FLOW_K_FACTOR
            flow_m3_s = flow_l_min / 60000.0

            writer.writerow(
                [
                    f"{sample * dt:.3f}",
                    pulses_wheel,
                    pulses_flow,
                    f"{rpm:.2f}",
                    f"{omega_meas:.4f}",
                    f"{flow_l_min:.3f}",
                    f"{flow_m3_s:.7f}",
                ]
            )


def main() -> None:
    config.DATA_RAW_DIR.mkdir(parents=True, exist_ok=True)
    rng = random.Random(42)
    debit_variations = [2.0, 3.5, 5.0, 6.5, 8.0]
    for idx, q_val in enumerate(debit_variations, start=1):
        generate_run_csv(idx, q_val, rng)
    print(f"Berhasil membuat {len(debit_variations)} dataset uji di {config.DATA_RAW_DIR}")


if __name__ == "__main__":
    main()
