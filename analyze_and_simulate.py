"""Pengolahan data eksperimen, perhitungan ketidakpastian, simulasi RK4, dan ekspor Gnuplot."""

import csv
import json
import math
import shutil
import statistics
import subprocess
from pathlib import Path
from typing import Dict, List, Tuple

import config
import physics_model


def load_csv_run(path: Path) -> List[Dict[str, float]]:
    """Membaca 1 berkas CSV mentah dari Arduino."""
    rows: List[Dict[str, float]] = []
    with path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(
                {
                    "time_s": float(row["time_s"]),
                    "omega_rad_s": float(row["omega_rad_s"]),
                    "rpm": float(row["rpm"]),
                    "flow_L_min": float(row["flow_L_min"]),
                    "flow_m3_s": float(row["flow_m3_s"]),
                }
            )
    return rows


def interpolate_sim(sim_traj: List[Dict[str, float]], target_t: float) -> float:
    """Interpolasi linear nilai omega simulasi pada waktu target_t."""
    if not sim_traj:
        return 0.0
    if target_t <= sim_traj[0]["t"]:
        return sim_traj[0]["omega"]
    if target_t >= sim_traj[-1]["t"]:
        return sim_traj[-1]["omega"]

    dt = sim_traj[1]["t"] - sim_traj[0]["t"]
    idx = int(target_t / dt)
    idx = min(max(idx, 0), len(sim_traj) - 2)
    t0, w0 = sim_traj[idx]["t"], sim_traj[idx]["omega"]
    t1, w1 = sim_traj[idx + 1]["t"], sim_traj[idx + 1]["omega"]
    if t1 == t0:
        return w0
    frac = (target_t - t0) / (t1 - t0)
    return w0 + frac * (w1 - w0)


def compute_uncertainties(values: List[float], resolution_step: float, rel_sensor_err: float = 0.0) -> Tuple[float, float, float, float, float]:
    """Menghitung mean, std dev, u_A, u_B, dan ketidakpastian gabungan u_c."""
    n = len(values)
    mean_val = statistics.fmean(values)
    std_val = statistics.stdev(values) if n > 1 else 0.0
    u_a = std_val / math.sqrt(n) if n > 0 else 0.0
    u_b_res = resolution_step / (2.0 * math.sqrt(3.0))
    u_b_rel = (rel_sensor_err * mean_val) / math.sqrt(3.0) if rel_sensor_err > 0.0 else 0.0
    u_b = math.sqrt(u_b_res ** 2 + u_b_rel ** 2)
    u_c = math.sqrt(u_a ** 2 + u_b ** 2)
    return mean_val, std_val, u_a, u_b, u_c


def compute_metrics(y_true: List[float], y_pred: List[float]) -> Tuple[float, float]:
    """Menghitung RMSE dan koefisien determinasi R^2."""
    n = len(y_true)
    if n == 0:
        return 0.0, 0.0
    mse = sum((yt - yp) ** 2 for yt, yp in zip(y_true, y_pred)) / n
    rmse = math.sqrt(mse)
    mean_y = statistics.fmean(y_true)
    ss_tot = sum((yt - mean_y) ** 2 for yt in y_true)
    ss_res = sum((yt - yp) ** 2 for yt, yp in zip(y_true, y_pred))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0 else 1.0
    return rmse, r2


def main() -> None:
    config.DATA_PROCESSED_DIR.mkdir(parents=True, exist_ok=True)
    config.FIGURES_DIR.mkdir(parents=True, exist_ok=True)

    csv_files = sorted(config.DATA_RAW_DIR.glob("*.csv"))
    if not csv_files:
        raise FileNotFoundError(
            f"Tidak ada file CSV di {config.DATA_RAW_DIR}. "
            "Jalankan generate_sample_data.py atau rekam data Arduino terlebih dahulu."
        )

    inertia, u_inertia = physics_model.compute_moment_of_inertia()
    area, u_area = physics_model.nozzle_area()

    # Resolusi pengukuran instrumen sekali cuplik
    delta_omega_res = (2.0 * math.pi) / (config.ENCODER_PPR * config.SAMPLE_INTERVAL_S)
    delta_q_lmin_res = 1.0 / (config.FLOW_K_FACTOR * config.SAMPLE_INTERVAL_S)

    runs_summary: List[Dict[str, float]] = []
    transient_blocks: List[Tuple[float, List[Tuple[float, float, float]]]] = []

    for csv_path in csv_files:
        rows = load_csv_run(csv_path)
        steady_rows = [r for r in rows if r["time_s"] >= config.STEADY_STATE_START_S]
        if not steady_rows:
            steady_rows = rows[len(rows) // 2 :]

        q_lmin_vals = [r["flow_L_min"] for r in steady_rows]
        omega_vals = [r["omega_rad_s"] for r in steady_rows]

        q_mean, q_std, u_a_q, u_b_q, u_c_q = compute_uncertainties(
            q_lmin_vals, delta_q_lmin_res, config.REL_ERR_FLOW_SENSOR
        )
        w_mean, w_std, u_a_w, u_b_w, u_c_w = compute_uncertainties(
            omega_vals, delta_omega_res, 0.0
        )

        q_m3s = q_mean / 60000.0
        u_q_m3s = u_c_q / 60000.0
        v_air, u_v_air = physics_model.compute_jet_velocity(q_m3s, u_q_m3s)

        omega_theory = physics_model.steady_state_omega_theory(q_m3s)
        t_max_run = max(r["time_s"] for r in rows)
        sim_traj = physics_model.simulate_rk4(q_m3s, t_max=t_max_run, dt=config.SIM_DT_S)
        steady_sim_vals = [
            pt["omega"] for pt in sim_traj if pt["t"] >= config.STEADY_STATE_START_S
        ]
        omega_sim = statistics.fmean(steady_sim_vals) if steady_sim_vals else sim_traj[-1]["omega"]

        rel_err_theory = (
            abs(w_mean - omega_theory) / omega_theory * 100.0 if omega_theory > 0 else 0.0
        )
        rel_err_sim = (
            abs(w_mean - omega_sim) / omega_sim * 100.0 if omega_sim > 0 else 0.0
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
                "omega_theory": omega_theory,
                "omega_sim": omega_sim,
                "rel_err_theory_pct": rel_err_theory,
                "rel_err_sim_pct": rel_err_sim,
            }
        )

        aligned_points = [
            (r["time_s"], r["omega_rad_s"], interpolate_sim(sim_traj, r["time_s"]))
            for r in rows
        ]
        transient_blocks.append((q_mean, aligned_points))

    # Urutkan berdasarkan debit Q menaik
    runs_summary.sort(key=lambda item: item["q_lmin"])
    transient_blocks.sort(key=lambda item: item[0])

    # 1. Ekspor steady_state_comparison.dat
    steady_dat = config.DATA_PROCESSED_DIR / "steady_state_comparison.dat"
    with steady_dat.open("w", encoding="utf-8") as f:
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

    # 2. Ekspor kurva teori & simulasi rapat untuk plot halus di Gnuplot
    theory_dat = config.DATA_PROCESSED_DIR / "theory_curve.dat"
    q_min_plot = 0.5
    q_max_plot = max(9.0, max(r["q_lmin"] for r in runs_summary) + 0.8)
    with theory_dat.open("w", encoding="utf-8") as f:
        f.write("# Q_Lmin omega_theory omega_sim_steady\n")
        q_val = q_min_plot
        while q_val <= q_max_plot + 1e-9:
            q_m3s_val = q_val / 60000.0
            w_th = physics_model.steady_state_omega_theory(q_m3s_val)
            traj = physics_model.simulate_rk4(q_m3s_val, t_max=20.0, dt=0.02)
            w_sim = traj[-1]["omega"]
            f.write(f"{q_val:.3f} {w_th:.5f} {w_sim:.5f}\n")
            q_val += 0.1

    # 3. Ekspor transient_comparison.dat (dipisahkan 2 baris kosong per indeks Gnuplot)
    transient_dat = config.DATA_PROCESSED_DIR / "transient_comparison.dat"
    with transient_dat.open("w", encoding="utf-8") as f:
        for idx, (q_val, pts) in enumerate(transient_blocks):
            if idx > 0:
                f.write("\n\n")
            f.write(f"# Index {idx}: Q = {q_val:.2f} L/min\n")
            f.write("# time_s omega_exp omega_sim\n")
            for t_s, w_exp, w_sim in pts:
                f.write(f"{t_s:.3f} {w_exp:.4f} {w_sim:.4f}\n")

    # 4. Ekspor baris tabel siap LaTeX
    latex_rows_path = config.DATA_PROCESSED_DIR / "latex_table_rows.tex"
    with latex_rows_path.open("w", encoding="utf-8") as f:
        for r in runs_summary:
            f.write(
                f"{r['q_lmin']:.2f} $\\pm$ {r['u_q_lmin']:.2f} & "
                f"{r['v_air']:.2f} $\\pm$ {r['u_v_air']:.2f} & "
                f"{r['omega_exp']:.2f} $\\pm$ {r['u_omega_exp']:.2f} & "
                f"{r['omega_theory']:.2f} & "
                f"{r['omega_sim']:.2f} & "
                f"{r['rel_err_theory_pct']:.2f}\\% \\\\\n"
            )

    # 5. Hitung metrik global dan simpan JSON
    w_exp_list = [r["omega_exp"] for r in runs_summary]
    w_th_list = [r["omega_theory"] for r in runs_summary]
    w_sim_list = [r["omega_sim"] for r in runs_summary]
    rmse_th, r2_th = compute_metrics(w_exp_list, w_th_list)
    rmse_sim, r2_sim = compute_metrics(w_exp_list, w_sim_list)

    summary = {
        "inertia_kg_m2": inertia,
        "u_inertia_kg_m2": u_inertia,
        "nozzle_area_m2": area,
        "u_nozzle_area_m2": u_area,
        "rmse_vs_theory_rad_s": rmse_th,
        "r2_vs_theory": r2_th,
        "rmse_vs_sim_rad_s": rmse_sim,
        "r2_vs_sim": r2_sim,
        "runs": runs_summary,
    }
    summary_path = config.DATA_PROCESSED_DIR / "summary_metrics.json"
    with summary_path.open("w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    print(f"Momen Inersia Total I = ({inertia:.6f} +/- {u_inertia:.6f}) kg.m^2")
    print(f"Luas Penampang Nosel A = ({area:.6e} +/- {u_area:.6e}) m^2")
    print(f"RMSE Eksperimen vs Teori    : {rmse_th:.4f} rad/s (R^2 = {r2_th:.5f})")
    print(f"RMSE Eksperimen vs Simulasi : {rmse_sim:.4f} rad/s (R^2 = {r2_sim:.5f})")
    print(f"Data Gnuplot dan tabel LaTeX tersimpan di: {config.DATA_PROCESSED_DIR}")

    gnuplot_exe = shutil.which("gnuplot")
    if gnuplot_exe and config.GNUPLOT_SCRIPT.exists():
        print("Menjalankan Gnuplot...")
        subprocess.run([gnuplot_exe, str(config.GNUPLOT_SCRIPT)], cwd=config.ROOT_DIR, check=True)
        print(f"Grafik Gnuplot berhasil dibuat di: {config.FIGURES_DIR}")
    else:
        print(
            "Info: 'gnuplot' belum ditemukan di PATH. "
            "Jalankan 'gnuplot gnuplot/plot_all.gp' setelah Gnuplot terpasang."
        )


if __name__ == "__main__":
    main()
