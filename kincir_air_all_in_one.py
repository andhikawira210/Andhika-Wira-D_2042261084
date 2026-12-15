"""Skrip Python tunggal (all-in-one) untuk proyek Dinamika Rotasi Kincir Air.

Mencakup:
  1. Konfigurasi parameter kincir, nosel, dan sensor
  2. Perhitungan momen inersia (I +/- u_I) dan kecepatan jet (v +/- u_v)
  3. Generator data uji realistis (otomatis jika data/raw/ kosong) + perekam Serial Arduino
  4. Pengolahan data kondisi tunak & analisis ketidakpastian (Tipe A, Tipe B, gabungan)
  5. Simulasi numerik ODE dinamika rotasi dengan metode Runge-Kutta Orde 4 (RK4)
  6. Ekspor berkas .dat untuk Gnuplot, baris tabel LaTeX, dan ringkasan JSON

Cara menjalankan di VS Code:
  - Buka file ini lalu klik tombol Play (Run Python File), atau di terminal:
      python python/kincir_air_all_in_one.py
  - Untuk merekam data langsung dari Arduino (butuh: pip install pyserial):
      python python/kincir_air_all_in_one.py --record --port COM3 --label Q1_2.0Lmin --duration 25
"""

import argparse
import csv
import json
import math
import random
import shutil
import statistics
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

# ===================== 1. DIREKTORI & PARAMETER =====================
_THIS_DIR = Path(__file__).resolve().parent
ROOT_DIR = _THIS_DIR.parent if _THIS_DIR.name == "python" else _THIS_DIR
DATA_RAW_DIR = (
    _THIS_DIR / "data_raw"
    if (_THIS_DIR / "data_raw").exists()
    else ROOT_DIR / "data" / "raw"
)
DATA_PROCESSED_DIR = ROOT_DIR / "data" / "processed"
FIGURES_DIR = ROOT_DIR / "figures"
GNUPLOT_SCRIPT = (
    ROOT_DIR / "gnuplot" / "plot_all.gp"
    if (ROOT_DIR / "gnuplot" / "plot_all.gp").exists()
    else ROOT_DIR / "plot_all.gp"
)

# Konstanta fisis & geometri kincir
RHO_AIR = 998.2            # Massa jenis air (kg/m^3)
MASSA_CAKRAM = 0.320       # kg
JARI_CAKRAM = 0.110        # m
U_MASSA = 0.001            # Ketidakpastian timbangan (kg)
U_PANJANG = 0.0005         # Ketidakpastian mistar/jangka sorong (m)

JUMLAH_SUDU = 8
MASSA_SATU_SUDU = 0.025    # kg
PANJANG_SUDU = 0.050       # m
JARI_PUSAT_SUDU = 0.105    # m
JARI_EFEKTIF_R = 0.115     # m (lengan torsi tumbukan air)
DIAMETER_NOSEL = 0.010     # m (10 mm)

# Parameter dinamika rotasi
ETA_MOMENTUM = 0.85        # Faktor transfer momentum pada sudu
TAU_GESEK = 0.0045         # Torsi gesek statis bantalan (N.m)
KOEF_REDAMAN_B = 0.00065   # Koefisien redaman viskos (N.m.s/rad)

# Spesifikasi sensor Arduino (Rotary Encoder Optik + YF-S201)
ENCODER_PPR = 20
SAMPLE_INTERVAL_S = 0.20
FLOW_K_FACTOR = 7.5        # f (Hz) = FLOW_K_FACTOR * Q (L/menit)
REL_ERR_FLOW_SENSOR = 0.03

# Parameter analisis & simulasi
STEADY_STATE_START_S = 8.0
SIM_DT_S = 0.01
SIM_T_MAX_S = 20.0


# ===================== 2. MODEL FISIKA & SOLVER RK4 =====================
def compute_moment_of_inertia() -> Tuple[float, float]:
    """Momen inersia total kincir (kg.m^2) dan ketidakpastian rambat ralatnya."""
    i_cakram = 0.5 * MASSA_CAKRAM * (JARI_CAKRAM ** 2)
    i_satu_sudu = MASSA_SATU_SUDU * ((PANJANG_SUDU ** 2) / 12.0 + (JARI_PUSAT_SUDU ** 2))
    i_total = i_cakram + JUMLAH_SUDU * i_satu_sudu

    u_m = U_MASSA / math.sqrt(3.0)
    u_r = U_PANJANG / math.sqrt(3.0)
    u_i = math.sqrt(
        (0.5 * JARI_CAKRAM ** 2 * u_m) ** 2
        + (MASSA_CAKRAM * JARI_CAKRAM * u_r) ** 2
        + (JUMLAH_SUDU * ((PANJANG_SUDU ** 2) / 12.0 + JARI_PUSAT_SUDU ** 2) * u_m) ** 2
        + (JUMLAH_SUDU * MASSA_SATU_SUDU * PANJANG_SUDU / 6.0 * u_r) ** 2
        + (JUMLAH_SUDU * MASSA_SATU_SUDU * 2.0 * JARI_PUSAT_SUDU * u_r) ** 2
    )
    return i_total, u_i


def nozzle_area() -> Tuple[float, float]:
    """Luas penampang nosel (m^2) beserta ketidakpastiannya."""
    area = 0.25 * math.pi * (DIAMETER_NOSEL ** 2)
    u_d = U_PANJANG / math.sqrt(3.0)
    u_area = 0.5 * math.pi * DIAMETER_NOSEL * u_d
    return area, u_area


def compute_jet_velocity(q_m3s: float, u_q_m3s: float) -> Tuple[float, float]:
    """Kecepatan semburan air v = Q / A beserta rambat ralatnya."""
    area, u_area = nozzle_area()
    v_air = q_m3s / area
    u_v = math.sqrt((u_q_m3s / area) ** 2 + ((q_m3s * u_area) / (area ** 2)) ** 2)
    return v_air, u_v


def fluid_torque(omega: float, q_m3s: float) -> float:
    """Torsi penggerak fluida: tau = eta * rho * Q * R * (v_air - omega*R)."""
    if q_m3s <= 0.0:
        return 0.0
    area, _ = nozzle_area()
    v_rel = (q_m3s / area) - omega * JARI_EFEKTIF_R
    if v_rel <= 0.0:
        return 0.0
    return ETA_MOMENTUM * RHO_AIR * q_m3s * JARI_EFEKTIF_R * v_rel


def angular_acceleration(omega: float, q_m3s: float, inertia: float) -> float:
    """Percepatan sudut alpha = d(omega)/dt dari hukum II Newton rotasi."""
    tau_air = fluid_torque(omega, q_m3s)
    if omega <= 0.0 and tau_air <= TAU_GESEK:
        return 0.0
    return (tau_air - TAU_GESEK - KOEF_REDAMAN_B * omega) / inertia


def steady_state_omega_theory(q_m3s: float) -> float:
    """Solusi analitik kecepatan sudut tunak omega_ss (rad/s)."""
    if q_m3s <= 0.0:
        return 0.0
    area, _ = nozzle_area()
    k = ETA_MOMENTUM * RHO_AIR
    pembilang = k * (q_m3s ** 2) * JARI_EFEKTIF_R / area - TAU_GESEK
    if pembilang <= 0.0:
        return 0.0
    penyebut = k * q_m3s * (JARI_EFEKTIF_R ** 2) + KOEF_REDAMAN_B
    return pembilang / penyebut


def simulate_rk4(
    q_m3s: float,
    t_max: float = SIM_T_MAX_S,
    dt: float = SIM_DT_S,
    omega0: float = 0.0,
) -> List[Dict[str, float]]:
    """Simulasi numerik omega(t) menggunakan metode Runge-Kutta Orde 4."""
    inertia, _ = compute_moment_of_inertia()
    steps = int(round(t_max / dt))
    t = 0.0
    omega = omega0
    trajectory: List[Dict[str, float]] = []

    for step in range(steps + 1):
        trajectory.append({"t": t, "omega": omega})
        if step == steps:
            break
        k1 = angular_acceleration(omega, q_m3s, inertia)
        k2 = angular_acceleration(omega + 0.5 * dt * k1, q_m3s, inertia)
        k3 = angular_acceleration(omega + 0.5 * dt * k2, q_m3s, inertia)
        k4 = angular_acceleration(omega + dt * k3, q_m3s, inertia)
        omega = max(0.0, omega + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))
        t = (step + 1) * dt
    return trajectory


# ===================== 3. AKUISISI SERIAL & DATA UJI =====================
def record_arduino_serial(port: str, baud: int, label: str, duration: float) -> None:
    """Merekam data CSV dari Arduino ke data/raw/."""
    try:
        import serial  # type: ignore
    except ImportError:
        print("Error: pasang pyserial dengan 'pip install pyserial'", file=sys.stderr)
        sys.exit(1)

    DATA_RAW_DIR.mkdir(parents=True, exist_ok=True)
    out_path = DATA_RAW_DIR / f"eksperimen_{label}.csv"
    print(f"Menghubungkan ke {port} ({baud} baud)...")
    with serial.Serial(port, baud, timeout=1.0) as ser, out_path.open(
        "w", encoding="utf-8", newline=""
    ) as f_out:
        time.sleep(2.0)
        ser.reset_input_buffer()
        start = time.time()
        header_written = False
        while (time.time() - start) < duration:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("time_s"):
                if not header_written:
                    f_out.write(line + "\n")
                    header_written = True
                continue
            if not header_written:
                f_out.write(
                    "time_s,pulses_wheel,pulses_flow,rpm,omega_rad_s,flow_L_min,flow_m3_s\n"
                )
                header_written = True
            f_out.write(line + "\n")
            print(line)
    print(f"Rekaman selesai: {out_path}")


def generate_sample_datasets() -> None:
    """Membuat 5 dataset uji sintetis realistis jika data/raw/ masih kosong."""
    DATA_RAW_DIR.mkdir(parents=True, exist_ok=True)
    rng = random.Random(42)
    inertia, _ = compute_moment_of_inertia()
    dt = SAMPLE_INTERVAL_S
    sim_dt = 0.005
    steps_per_sample = int(round(dt / sim_dt))
    total_samples = int(round(SIM_T_MAX_S / dt))

    for idx, q_l_min in enumerate([2.0, 3.5, 5.0, 6.5, 8.0], start=1):
        out_path = DATA_RAW_DIR / f"eksperimen_Q{idx}_{q_l_min:.1f}Lmin.csv"
        omega = 0.0
        phase_rad = 0.0
        flow_phase = 0.0
        prev_w_cum = 0
        prev_f_cum = 0

        with out_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["time_s", "pulses_wheel", "pulses_flow", "rpm", "omega_rad_s", "flow_L_min", "flow_m3_s"]
            )
            for sample in range(1, total_samples + 1):
                q_inst_lmin = max(0.0, q_l_min * (1.0 + rng.gauss(0.0, 0.015)))
                q_inst_m3s = q_inst_lmin / 60000.0
                for _ in range(steps_per_sample):
                    tau_air = fluid_torque(omega, q_inst_m3s) * 0.965
                    alpha = (
                        0.0
                        if (omega <= 0.0 and tau_air <= TAU_GESEK)
                        else (tau_air - TAU_GESEK - KOEF_REDAMAN_B * omega) / inertia
                    )
                    omega = max(0.0, omega + alpha * sim_dt)
                    phase_rad += omega * sim_dt
                    flow_phase += (q_inst_lmin * FLOW_K_FACTOR) * sim_dt

                w_cum = int(math.floor(phase_rad / (2.0 * math.pi) * ENCODER_PPR))
                f_cum = int(math.floor(flow_phase))
                pw, pf = w_cum - prev_w_cum, f_cum - prev_f_cum
                prev_w_cum, prev_f_cum = w_cum, f_cum

                rev_s = (pw / ENCODER_PPR) / dt
                flow_lm = (pf / dt) / FLOW_K_FACTOR
                writer.writerow(
                    [
                        f"{sample * dt:.3f}",
                        pw,
                        pf,
                        f"{rev_s * 60.0:.2f}",
                        f"{rev_s * 2.0 * math.pi:.4f}",
                        f"{flow_lm:.3f}",
                        f"{flow_lm / 60000.0:.7f}",
                    ]
                )
    print(f"Dataset uji otomatis dibuat di: {DATA_RAW_DIR}")


# ===================== 4. PENGOLAHAN DATA & KETIDAKPASTIAN =====================
def interpolate_sim(sim_traj: List[Dict[str, float]], target_t: float) -> float:
    if target_t <= sim_traj[0]["t"]:
        return sim_traj[0]["omega"]
    if target_t >= sim_traj[-1]["t"]:
        return sim_traj[-1]["omega"]
    dt = sim_traj[1]["t"] - sim_traj[0]["t"]
    idx = min(max(int(target_t / dt), 0), len(sim_traj) - 2)
    t0, w0 = sim_traj[idx]["t"], sim_traj[idx]["omega"]
    t1, w1 = sim_traj[idx + 1]["t"], sim_traj[idx + 1]["omega"]
    return w0 if t1 == t0 else w0 + ((target_t - t0) / (t1 - t0)) * (w1 - w0)


def compute_uncertainties(
    values: List[float], resolution_step: float, rel_err: float = 0.0
) -> Tuple[float, float, float, float, float]:
    n = len(values)
    mean_v = statistics.fmean(values)
    std_v = statistics.stdev(values) if n > 1 else 0.0
    u_a = std_v / math.sqrt(n) if n > 0 else 0.0
    u_b_res = resolution_step / (2.0 * math.sqrt(3.0))
    u_b_rel = (rel_err * mean_v) / math.sqrt(3.0) if rel_err > 0.0 else 0.0
    u_b = math.sqrt(u_b_res ** 2 + u_b_rel ** 2)
    return mean_v, std_v, u_a, u_b, math.sqrt(u_a ** 2 + u_b ** 2)


def compute_metrics(y_true: List[float], y_pred: List[float]) -> Tuple[float, float]:
    n = len(y_true)
    if n == 0:
        return 0.0, 0.0
    rmse = math.sqrt(sum((yt - yp) ** 2 for yt, yp in zip(y_true, y_pred)) / n)
    mean_y = statistics.fmean(y_true)
    ss_tot = sum((yt - mean_y) ** 2 for yt in y_true)
    ss_res = sum((yt - yp) ** 2 for yt, yp in zip(y_true, y_pred))
    return rmse, (1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0)


def run_analysis_and_simulation() -> None:
    DATA_PROCESSED_DIR.mkdir(parents=True, exist_ok=True)
    FIGURES_DIR.mkdir(parents=True, exist_ok=True)

    csv_files = sorted(DATA_RAW_DIR.glob("*.csv"))
    if not csv_files:
        generate_sample_datasets()
        csv_files = sorted(DATA_RAW_DIR.glob("*.csv"))

    inertia, u_inertia = compute_moment_of_inertia()
    area, u_area = nozzle_area()
    delta_omega_res = (2.0 * math.pi) / (ENCODER_PPR * SAMPLE_INTERVAL_S)
    delta_q_res = 1.0 / (FLOW_K_FACTOR * SAMPLE_INTERVAL_S)

    runs_summary: List[Dict[str, float]] = []
    transient_blocks: List[Tuple[float, List[Tuple[float, float, float]]]] = []

    for csv_path in csv_files:
        with csv_path.open("r", encoding="utf-8") as f:
            rows = [
                {
                    "time_s": float(r["time_s"]),
                    "omega_rad_s": float(r["omega_rad_s"]),
                    "flow_L_min": float(r["flow_L_min"]),
                }
                for r in csv.DictReader(f)
            ]

        steady_rows = [r for r in rows if r["time_s"] >= STEADY_STATE_START_S] or rows[len(rows) // 2 :]
        q_mean, _, _, _, u_c_q = compute_uncertainties(
            [r["flow_L_min"] for r in steady_rows], delta_q_res, REL_ERR_FLOW_SENSOR
        )
        w_mean, w_std, u_a_w, u_b_w, u_c_w = compute_uncertainties(
            [r["omega_rad_s"] for r in steady_rows], delta_omega_res, 0.0
        )

        q_m3s = q_mean / 60000.0
        v_air, u_v_air = compute_jet_velocity(q_m3s, u_c_q / 60000.0)
        w_theory = steady_state_omega_theory(q_m3s)

        sim_traj = simulate_rk4(q_m3s, t_max=max(r["time_s"] for r in rows), dt=SIM_DT_S)
        w_sim = statistics.fmean(
            [pt["omega"] for pt in sim_traj if pt["t"] >= STEADY_STATE_START_S]
        )

        runs_summary.append(
            {
                "file": csv_path.name,
                "n_steady": len(steady_rows),
                "q_lmin": q_mean,
                "u_q_lmin": u_c_q,
                "q_m3s": q_m3s,
                "v_air": v_air,
                "u_v_air": u_v_air,
                "omega_exp": w_mean,
                "std_omega": w_std,
                "u_a_omega": u_a_w,
                "u_b_omega": u_b_w,
                "u_omega_exp": u_c_w,
                "omega_theory": w_theory,
                "omega_sim": w_sim,
                "rel_err_theory_pct": abs(w_mean - w_theory) / w_theory * 100.0 if w_theory > 0 else 0.0,
                "rel_err_sim_pct": abs(w_mean - w_sim) / w_sim * 100.0 if w_sim > 0 else 0.0,
            }
        )
        transient_blocks.append(
            (q_mean, [(r["time_s"], r["omega_rad_s"], interpolate_sim(sim_traj, r["time_s"])) for r in rows])
        )

    runs_summary.sort(key=lambda x: x["q_lmin"])
    transient_blocks.sort(key=lambda x: x[0])

    # Ekspor steady_state_comparison.dat
    with (DATA_PROCESSED_DIR / "steady_state_comparison.dat").open("w", encoding="utf-8") as f:
        f.write(
            "# Q_Lmin u_Q_Lmin Q_m3s v_air u_v_air omega_exp u_omega_exp "
            "omega_theory omega_sim rel_err_theory_pct rel_err_sim_pct\n"
        )
        for r in runs_summary:
            f.write(
                f"{r['q_lmin']:.4f} {r['u_q_lmin']:.4f} {r['q_m3s']:.7f} "
                f"{r['v_air']:.4f} {r['u_v_air']:.4f} {r['omega_exp']:.4f} "
                f"{r['u_omega_exp']:.4f} {r['omega_theory']:.4f} {r['omega_sim']:.4f} "
                f"{r['rel_err_theory_pct']:.3f} {r['rel_err_sim_pct']:.3f}\n"
            )

    # Ekspor theory_curve.dat
    q_max_plot = max(9.0, max(r["q_lmin"] for r in runs_summary) + 0.8)
    with (DATA_PROCESSED_DIR / "theory_curve.dat").open("w", encoding="utf-8") as f:
        f.write("# Q_Lmin omega_theory omega_sim_steady\n")
        q_val = 0.5
        while q_val <= q_max_plot + 1e-9:
            q_m3s_v = q_val / 60000.0
            w_th = steady_state_omega_theory(q_m3s_v)
            w_sm = simulate_rk4(q_m3s_v, t_max=20.0, dt=0.02)[-1]["omega"]
            f.write(f"{q_val:.3f} {w_th:.5f} {w_sm:.5f}\n")
            q_val += 0.1

    # Ekspor transient_comparison.dat
    with (DATA_PROCESSED_DIR / "transient_comparison.dat").open("w", encoding="utf-8") as f:
        for idx, (q_val, pts) in enumerate(transient_blocks):
            if idx > 0:
                f.write("\n\n")
            f.write(f"# Index {idx}: Q = {q_val:.2f} L/min\n# time_s omega_exp omega_sim\n")
            for t_s, w_exp, w_sim in pts:
                f.write(f"{t_s:.3f} {w_exp:.4f} {w_sim:.4f}\n")

    # Ekspor tabel LaTeX
    with (DATA_PROCESSED_DIR / "latex_table_rows.tex").open("w", encoding="utf-8") as f:
        for r in runs_summary:
            f.write(
                f"{r['q_lmin']:.2f} $\\pm$ {r['u_q_lmin']:.2f} & "
                f"{r['v_air']:.2f} $\\pm$ {r['u_v_air']:.2f} & "
                f"{r['omega_exp']:.2f} $\\pm$ {r['u_omega_exp']:.2f} & "
                f"{r['omega_theory']:.2f} & {r['omega_sim']:.2f} & "
                f"{r['rel_err_theory_pct']:.2f}\\% \\\\\n"
            )

    # Ringkasan metrik
    rmse_th, r2_th = compute_metrics([r["omega_exp"] for r in runs_summary], [r["omega_theory"] for r in runs_summary])
    rmse_sim, r2_sim = compute_metrics([r["omega_exp"] for r in runs_summary], [r["omega_sim"] for r in runs_summary])
    with (DATA_PROCESSED_DIR / "summary_metrics.json").open("w", encoding="utf-8") as f:
        json.dump(
            {
                "inertia_kg_m2": inertia,
                "u_inertia_kg_m2": u_inertia,
                "nozzle_area_m2": area,
                "u_nozzle_area_m2": u_area,
                "rmse_vs_theory_rad_s": rmse_th,
                "r2_vs_theory": r2_th,
                "rmse_vs_sim_rad_s": rmse_sim,
                "r2_vs_sim": r2_sim,
                "runs": runs_summary,
            },
            f,
            indent=2,
        )

    print(f"Momen Inersia Total I = ({inertia:.6f} +/- {u_inertia:.6f}) kg.m^2")
    print(f"Luas Penampang Nosel A = ({area:.6e} +/- {u_area:.6e}) m^2")
    print(f"RMSE vs Teori    : {rmse_th:.4f} rad/s (R^2 = {r2_th:.5f})")
    print(f"RMSE vs Simulasi : {rmse_sim:.4f} rad/s (R^2 = {r2_sim:.5f})")
    print(f"Berkas olahan tersimpan di: {DATA_PROCESSED_DIR}")

    gnuplot_exe = shutil.which("gnuplot")
    if gnuplot_exe and GNUPLOT_SCRIPT.exists():
        print("Menjalankan Gnuplot...")
        subprocess.run([gnuplot_exe, str(GNUPLOT_SCRIPT)], cwd=ROOT_DIR, check=True)
        print(f"Grafik berhasil dibuat di: {FIGURES_DIR}")
    else:
        print("Info: Jalankan 'gnuplot gnuplot/plot_all.gp' untuk membuat grafik.")


def main() -> None:
    parser = argparse.ArgumentParser(description="Skrip tunggal Kincir Air (Arduino, Python, Gnuplot).")
    parser.add_argument("--record", action="store_true", help="Rekam data Serial dari Arduino.")
    parser.add_argument("--port", default="COM3", help="Port serial Arduino (default: COM3).")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200).")
    parser.add_argument("--label", default="Q_uji", help="Label nama file rekaman.")
    parser.add_argument("--duration", type=float, default=25.0, help="Durasi rekam (detik).")
    args = parser.parse_args()

    if args.record:
        record_arduino_serial(args.port, args.baud, args.label, args.duration)
    else:
        run_analysis_and_simulation()


if __name__ == "__main__":
    main()
