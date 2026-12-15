# Skrip Visualisasi Gnuplot Mandiri (folder 03_gnuplot_dan_grafik)
# Jalankan dari dalam folder 03_gnuplot_dan_grafik:
#   gnuplot plot_all.gp

set encoding utf8
set grid back lt 0 lc rgb "#cccccc" lw 1
set border 3 back lw 1.2
set tics nomirror

# ==============================================================================
# GRAFIK 1: Respons Transien Kecepatan Sudut omega(t) Eksperimen vs Simulasi RK4
# ==============================================================================
do for [fmt in "pdf png"] {
    if (fmt eq "pdf") {
        set terminal pdfcairo enhanced color font "Sans,10" size 6.5,4.2
        set output "grafik/fig1_transien_omega_vs_t.pdf"
    } else {
        set terminal pngcairo enhanced color font "Sans,11" size 1100,720
        set output "grafik/fig1_transien_omega_vs_t.png"
    }

    set title "Respons Transien Kecepatan Sudut Kincir: Eksperimen vs Simulasi RK4"
    set xlabel "Waktu, t (s)"
    set ylabel "Kecepatan Sudut, {/Symbol w} (rad/s)"
    set key bottom right box opaque

    plot \
        "data/transient_comparison.dat" index 0 using 1:2 with points pt 7 ps 0.7 lc rgb "#1f77b4" title "Eksperimen (Debit Rendah)", \
        "data/transient_comparison.dat" index 0 using 1:3 with lines lw 2.2 lc rgb "#1f77b4" title "Simulasi RK4 (Debit Rendah)", \
        "data/transient_comparison.dat" index 2 using 1:2 with points pt 5 ps 0.7 lc rgb "#2ca02c" title "Eksperimen (Debit Sedang)", \
        "data/transient_comparison.dat" index 2 using 1:3 with lines lw 2.2 lc rgb "#2ca02c" title "Simulasi RK4 (Debit Sedang)", \
        "data/transient_comparison.dat" index 4 using 1:2 with points pt 9 ps 0.8 lc rgb "#d62728" title "Eksperimen (Debit Tinggi)", \
        "data/transient_comparison.dat" index 4 using 1:3 with lines lw 2.2 lc rgb "#d62728" title "Simulasi RK4 (Debit Tinggi)"
    unset output
}

# ==============================================================================
# GRAFIK 2: Pengaruh Debit Q terhadap Kecepatan Sudut Tunak omega_ss
# ==============================================================================
do for [fmt in "pdf png"] {
    if (fmt eq "pdf") {
        set terminal pdfcairo enhanced color font "Sans,10" size 6.5,4.2
        set output "grafik/fig2_debit_vs_omega_ss.pdf"
    } else {
        set terminal pngcairo enhanced color font "Sans,11" size 1100,720
        set output "grafik/fig2_debit_vs_omega_ss.png"
    }

    set title "Pengaruh Debit Aliran Air terhadap Kecepatan Sudut Tunak Kincir"
    set xlabel "Debit Aliran Air, Q (L/menit)"
    set ylabel "Kecepatan Sudut Tunak, {/Symbol w}_{ss} (rad/s)"
    set key top left box opaque

    plot \
        "data/theory_curve.dat" using 1:2 with lines lw 2.4 lc rgb "#1f77b4" title "Teori Analitik", \
        "data/theory_curve.dat" using 1:3 with lines lw 2.0 dt 2 lc rgb "#ff7f0e" title "Simulasi Numerik (RK4)", \
        "data/steady_state_comparison.dat" using 1:6:2:7 with xyerrorbars pt 7 ps 1.2 lw 1.6 lc rgb "#d62728" title "Eksperimen Arduino ({/Symbol \261} u_c)"
    unset output
}

# ==============================================================================
# GRAFIK 3: Galat Relatif Eksperimen terhadap Teori dan Simulasi
# ==============================================================================
do for [fmt in "pdf png"] {
    if (fmt eq "pdf") {
        set terminal pdfcairo enhanced color font "Sans,10" size 6.5,3.8
        set output "grafik/fig3_galat_relatif.pdf"
    } else {
        set terminal pngcairo enhanced color font "Sans,11" size 1100,660
        set output "grafik/fig3_galat_relatif.png"
    }

    set title "Galat Relatif Pengukuran Eksperimen terhadap Teori dan Simulasi"
    set xlabel "Debit Aliran Air, Q (L/menit)"
    set ylabel "Galat Relatif (%)"
    set yrange [0:*]
    set key top right box opaque
    set style fill solid 0.75 border -1
    set boxwidth 0.35

    plot \
        "data/steady_state_comparison.dat" using ($1-0.18):10 with boxes lc rgb "#1f77b4" title "Galat vs Teori (%)", \
        "data/steady_state_comparison.dat" using ($1+0.18):11 with boxes lc rgb "#ff7f0e" title "Galat vs Simulasi RK4 (%)"
    unset output
}
