"""Model fisika dinamika rotasi kincir air dan solver numerik RK4."""

import math
from typing import Dict, List, Tuple

import config


def compute_moment_of_inertia() -> Tuple[float, float]:
    """Menghitung momen inersia total kincir (kg.m^2) beserta ketidakpastiannya.

    Komponen:
      - Cakram utama: I_cakram = 0.5 * M * R^2
      - N sudu (teorema sumbu sejajar): I_sudu = m_s * (L^2 / 12 + r_s^2)
    """
    m_c = config.MASSA_CAKRAM
    r_c = config.JARI_CAKRAM
    i_cakram = 0.5 * m_c * (r_c ** 2)

    n_s = config.JUMLAH_SUDU
    m_s = config.MASSA_SATU_SUDU
    l_s = config.PANJANG_SUDU
    r_s = config.JARI_PUSAT_SUDU
    i_satu_sudu = m_s * ((l_s ** 2) / 12.0 + (r_s ** 2))
    i_total = i_cakram + n_s * i_satu_sudu

    # Rambat ralat parsial terhadap massa dan dimensi
    u_m = config.U_MASSA_CAKRAM / math.sqrt(3.0)
    u_r = config.U_PANJANG / math.sqrt(3.0)

    di_dmc = 0.5 * (r_c ** 2)
    di_drc = m_c * r_c
    di_dms = n_s * ((l_s ** 2) / 12.0 + (r_s ** 2))
    di_dls = n_s * m_s * l_s / 6.0
    di_drs = n_s * m_s * 2.0 * r_s

    u_i = math.sqrt(
        (di_dmc * u_m) ** 2
        + (di_drc * u_r) ** 2
        + (di_dms * u_m) ** 2
        + (di_dls * u_r) ** 2
        + (di_drs * u_r) ** 2
    )
    return i_total, u_i


def nozzle_area() -> Tuple[float, float]:
    """Menghitung luas penampang nosel (m^2) dan ketidakpastiannya."""
    d = config.DIAMETER_NOSEL
    area = 0.25 * math.pi * (d ** 2)
    u_d = config.U_PANJANG / math.sqrt(3.0)
    u_area = 0.5 * math.pi * d * u_d
    return area, u_area


def compute_jet_velocity(q_m3s: float, u_q_m3s: float) -> Tuple[float, float]:
    """Menghitung kecepatan semburan air v = Q / A beserta rambat ralatnya."""
    area, u_area = nozzle_area()
    v_air = q_m3s / area
    u_v = math.sqrt((u_q_m3s / area) ** 2 + ((q_m3s * u_area) / (area ** 2)) ** 2)
    return v_air, u_v


def fluid_torque(omega: float, q_m3s: float) -> float:
    """Torsi penggerak fluida pada sudu kincir: tau = eta * rho * Q * R * (v_air - omega*R)."""
    if q_m3s <= 0.0:
        return 0.0
    area, _ = nozzle_area()
    v_air = q_m3s / area
    v_rel = v_air - omega * config.JARI_EFEKTIF_R
    if v_rel <= 0.0:
        return 0.0
    return (
        config.ETA_MOMENTUM
        * config.RHO_AIR
        * q_m3s
        * config.JARI_EFEKTIF_R
        * v_rel
    )


def angular_acceleration(omega: float, q_m3s: float, inertia: float) -> float:
    """Menghitung percepatan sudut alpha = d(omega)/dt dari hukum II Newton rotasi."""
    tau_air = fluid_torque(omega, q_m3s)
    if omega <= 0.0 and tau_air <= config.TAU_GESEK:
        return 0.0
    tau_net = tau_air - config.TAU_GESEK - config.KOEF_REDAMAN_B * omega
    return tau_net / inertia


def steady_state_omega_theory(q_m3s: float) -> float:
    """Solusi analitik kecepatan sudut tunak omega_ss (rad/s) dari sum(tau) = 0."""
    if q_m3s <= 0.0:
        return 0.0
    area, _ = nozzle_area()
    r = config.JARI_EFEKTIF_R
    k = config.ETA_MOMENTUM * config.RHO_AIR
    pembilang = k * (q_m3s ** 2) * r / area - config.TAU_GESEK
    if pembilang <= 0.0:
        return 0.0
    penyebut = k * q_m3s * (r ** 2) + config.KOEF_REDAMAN_B
    return pembilang / penyebut


def simulate_rk4(
    q_m3s: float,
    t_max: float = config.SIM_T_MAX_S,
    dt: float = config.SIM_DT_S,
    omega0: float = 0.0,
) -> List[Dict[str, float]]:
    """Menyimulasikan dinamika rotasi omega(t) menggunakan metode Runge-Kutta Orde 4."""
    inertia, _ = compute_moment_of_inertia()
    steps = int(round(t_max / dt))
    t = 0.0
    omega = omega0
    trajectory: List[Dict[str, float]] = []

    for step in range(steps + 1):
        alpha = angular_acceleration(omega, q_m3s, inertia)
        tau_air = fluid_torque(omega, q_m3s)
        trajectory.append(
            {
                "t": t,
                "omega": omega,
                "alpha": alpha,
                "tau_air": tau_air,
            }
        )
        if step == steps:
            break

        k1 = angular_acceleration(omega, q_m3s, inertia)
        k2 = angular_acceleration(omega + 0.5 * dt * k1, q_m3s, inertia)
        k3 = angular_acceleration(omega + 0.5 * dt * k2, q_m3s, inertia)
        k4 = angular_acceleration(omega + dt * k3, q_m3s, inertia)

        omega = max(0.0, omega + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4))
        t = (step + 1) * dt

    return trajectory
