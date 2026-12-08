"""Convert a raw RAM dump of app_motor_step_log (saved from STM32CubeProgrammer)
into response.csv for MATLAB (Tools/identify_motor_tf.m).

Usage:
    python Tools/convert_ram_to_csv.py capture.bin --left-cpr 3960 --right-cpr 3960
"""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "motor_lab"))
from model import RECORD, export_csv, fit, read_log


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Binary RAM dump of app_motor_step_log (.bin)")
    parser.add_argument("-o", "--output", type=Path, help="Output CSV path (default: response.csv next to input)")
    parser.add_argument("--left-cpr", type=float, default=3960.0)
    parser.add_argument("--right-cpr", type=float, default=3960.0)
    args = parser.parse_args()

    raw = args.input.read_bytes()
    n_records = len(raw) // RECORD.size
    trimmed = bytearray()
    for i in range(n_records):
        chunk = raw[i * RECORD.size : (i + 1) * RECORD.size]
        time_ms, elapsed_ms = RECORD.unpack(chunk)[:2]
        if time_ms == 0 and elapsed_ms == 0:
            break
        trimmed.extend(chunk)

    if not trimmed:
        raise SystemExit("ERROR: File RAM rong (toan so 0). Hay doi 12 giay cho bai do chay xong truoc khi doc RAM.")

    clean_bin = args.input.with_name(args.input.stem + "_trimmed.bin")
    clean_bin.write_bytes(bytes(trimmed))
    rows = read_log(clean_bin)
    out_csv = args.output or args.input.with_name("response.csv")
    cprs = (args.left_cpr, args.right_cpr)
    export_csv(rows, out_csv, cprs)
    print(f"Da xuat {len(rows)} mau ra: {out_csv}")

    for motor in range(2):
        try:
            m = fit(rows, motor, cprs[motor])
            print(f"{m['motor'].upper()}: G(s) = {m['transfer_function']}  [{m['units']} / PWM]  R2={m['r_squared']:.4f}")
        except ValueError as exc:
            print(f"{('LEFT', 'RIGHT')[motor]}: {exc}", file=sys.stderr)


if __name__ == "__main__":
    main()
