"""Konfigurasi parameter fisis, geometri kincir, sensor, dan ketidakpastian."""

from pathlib import Path

# ===================== DIREKTORI PROYEK =====================
ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_RAW_DIR = ROOT_DIR / "data" / "raw"
DATA_PROCESSED_DIR = ROOT_DIR / "data" / "processed"
GNUPLOT_SCRIPT = ROOT_DIR / "gnuplot" / "plot_all.gp"
FIGURES_DIR = ROOT_DIR / "figures"

# ===================== KONSTANTA FISIS =====================
RHO_AIR = 998.2          # Massa jenis air pada ~20 C (kg/m^3)
G_GRAVITASI = 9.81       # Percepatan gravitasi (m/s^2)

# ===================== GEOMETRI & INERSIA KINCIR =====================
# Cakram utama kincir (silinder pejal: I = 0.5 * m * r^2)
MASSA_CAKRAM = 0.320     # kg
JARI_CAKRAM = 0.110      # m
U_MASSA_CAKRAM = 0.001   # Ketidakpastian timbangan digital (kg)
U_PANJANG = 0.0005       # Ketidakpastian mistar/jangka sorong (m)

# Sudu kincir (pelat persegi panjang dipasang radial pada jarak pusat r_sudu)
JUMLAH_SUDU = 8
MASSA_SATU_SUDU = 0.025  # kg
PANJANG_SUDU = 0.050     # m (arah radial)
JARI_PUSAT_SUDU = 0.105  # m (jarak pusat massa sudu ke poros)

# Titik efektif tumbukan air dan nosel
JARI_EFEKTIF_R = 0.115   # m (lengan momen gaya air terhadap poros)
DIAMETER_NOSEL = 0.010   # m (10 mm)

# ===================== PARAMETER DINAMIKA ROTASI =====================
ETA_MOMENTUM = 0.85      # Faktor efisiensi transfer momentum aliran pada sudu
TAU_GESEK = 0.0045       # Torsi gesek konstan bantalan/poros (N.m)
KOEF_REDAMAN_B = 0.00065 # Koefisien redaman viskos/aerodinamis (N.m.s/rad)

# ===================== SPESIFIKASI SENSOR & AKUISISI =====================
ENCODER_PPR = 20                 # Pulsa per putaran rotary encoder optik
SAMPLE_INTERVAL_S = 0.20         # Interval sampling Arduino (detik)
FLOW_K_FACTOR = 7.5              # Faktor kalibrasi YF-S201 (Hz per L/menit)
REL_ERR_FLOW_SENSOR = 0.03       # Ketidakpastian relatif YF-S201 terkalibrasi (3%)

# ===================== PARAMETER ANALISIS & SIMULASI =====================
STEADY_STATE_START_S = 8.0       # Waktu mulai kondisi tunak (detik)
SIM_DT_S = 0.01                  # Langkah waktu integrasi RK4 (detik)
SIM_T_MAX_S = 20.0               # Durasi simulasi transien (detik)
