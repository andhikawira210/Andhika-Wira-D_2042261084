"""Perekam data Serial dari Arduino ke berkas CSV di data/raw/."""

import argparse
import sys
import time

import config


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Rekam data CSV dari Arduino ke data/raw/."
    )
    parser.add_argument(
        "--port", required=True, help="Port serial Arduino (mis. COM3 atau /dev/ttyUSB0)"
    )
    parser.add_argument(
        "--baud", type=int, default=115200, help="Baud rate serial (default: 115200)"
    )
    parser.add_argument(
        "--label",
        required=True,
        help="Label variasi debit untuk nama file (mis. Q_4.5_Lmin)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=25.0,
        help="Durasi perekaman dalam detik (default: 25)",
    )
    args = parser.parse_args()

    try:
        import serial  # type: ignore
    except ImportError:
        print(
            "Error: pustaka 'pyserial' belum terpasang. Pasang dengan: pip install pyserial",
            file=sys.stderr,
        )
        sys.exit(1)

    config.DATA_RAW_DIR.mkdir(parents=True, exist_ok=True)
    out_path = config.DATA_RAW_DIR / f"eksperimen_{args.label}.csv"

    print(f"Menghubungkan ke {args.port} ({args.baud} baud)...")
    with serial.Serial(args.port, args.baud, timeout=1.0) as ser, out_path.open(
        "w", encoding="utf-8", newline=""
    ) as f_out:
        time.sleep(2.0)  # Tunggu auto-reset Arduino
        ser.reset_input_buffer()
        print(f"Merekam selama {args.duration:.1f} detik ke {out_path} ...")
        start = time.time()
        header_written = False

        while (time.time() - start) < args.duration:
            raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw_line or raw_line.startswith("#"):
                continue
            if raw_line.startswith("time_s"):
                if not header_written:
                    f_out.write(raw_line + "\n")
                    header_written = True
                continue
            if not header_written:
                f_out.write(
                    "time_s,pulses_wheel,pulses_flow,rpm,omega_rad_s,flow_L_min,flow_m3_s\n"
                )
                header_written = True
            f_out.write(raw_line + "\n")
            print(raw_line)

    print(f"Selesai. Data tersimpan di {out_path}")


if __name__ == "__main__":
    main()
