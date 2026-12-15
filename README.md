# Paket Lengkap Proyek Kincir Air (Dinamika Rotasi)

Lokasi folder: `C:\Users\Andika\.gemini\antigravity\scratch\kincir-air-paket-lengkap`

## Isi Tiap Folder
1. `01_arduino/` — Kode Arduino (`kincir_air_akuisisi.ino`) untuk membaca sensor rotary encoder & YF-S201.
2. `02_python/` — Kode Python lengkap (`kincir_air_all_in_one.py` serta versi modular) dan data mentah CSV di `data_raw/`.
3. `03_gnuplot_dan_grafik/` — Skrip Gnuplot (`plot_all.gp`), data olahan (`.dat` & `summary_metrics.json`) di `data/`, serta grafik hasil (`.pdf` & `.png`) di `grafik/`.
4. `04_matlab/` — Skrip MATLAB (`analisis_dan_simulasi_kincir_air.m`) untuk pengolahan data, ketidakpastian, simulasi RK4, dan pembuatan grafik MATLAB.
5. `05_paper_overleaf/` — Proyek LaTeX siap unggah ke Overleaf (`main.tex` di root folder, `figures/`, `data/`, `kode/`).

## Cara Mengunggah Paper ke Overleaf
1. Buka [overleaf.com](https://www.overleaf.com) → **New Project → Upload Project**.
2. Pilih file **`05_paper_overleaf.zip`** (atau unggah seluruh isi folder `05_paper_overleaf/`).
3. Klik **Recompile** — seluruh tabel dan grafik langsung termuat otomatis.
