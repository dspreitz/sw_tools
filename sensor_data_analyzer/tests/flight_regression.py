#!/usr/bin/env python3
"""Regression test of the SIL on a recorded flight (sw_tools#49).

Runs larus_emulator on one LRSX flight log, reduces the .f124 output to a
few key figures and compares them with tests/flight_reference.json.

  flight_regression.py --emulator build/larus_emulator --data DIR flight_01
  flight_regression.py ... --update     # write the new figures as reference

Before/after comparison of a library change (sw_algorithms_lib CI):

  flight_regression.py --emulator before/larus_emulator ... --figures-out before.json
  flight_regression.py --emulator after/larus_emulator ... --against before.json --report-only

--against compares with the figures of another run instead of the stored
reference values (the tolerances still come from flight_reference.json).
--report-only lists deviations but fails only if the SIL crashes or writes
non-finite values.

Exit status: 0 pass, 1 fail, 77 skipped (flight log not available).
"""

import argparse
import hashlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from larus_data.larus_to_df import data_f124, data_system_state_vector  # noqa: E402

SKIP = 77
REFERENCE = Path(__file__).with_name("flight_reference.json")
F124 = np.dtype([(name, dtype) for name, dtype, _ in data_f124])

# flight_state_t in lib/NAV_Algorithms/AHRS.h
STRAIGHT_FLIGHT, TRANSITION, CIRCLING, ON_GROUND = range(4)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def run_sil(emulator, log, workdir):
    # The SIL writes its outputs next to the input. A link in a short work
    # directory keeps the data folder clean and the path short (sw_tools#48).
    link = Path(workdir) / log.name
    link.symlink_to(log.resolve())
    result = subprocess.run([str(Path(emulator).resolve()), "./" + log.name],
                            cwd=workdir, capture_output=True, text=True)
    output = link.with_name(log.name + ".f124")
    return result, output


def key_figures(f124_path):
    data = np.memmap(f124_path, dtype=F124, mode="r")
    state = [name for name, dtype, _ in data_system_state_vector if dtype == "f4"]
    nonfinite = int(sum(np.count_nonzero(~np.isfinite(data[name])) for name in state))

    mode = np.asarray(data["circle_mode"]).round().astype(int)
    flying = mode != ON_GROUND
    circling = mode == CIRCLING
    f = lambda name: np.asarray(data[name], dtype=np.float64)[flying]
    vario = f("vario")

    return {
        "records_out": int(len(data)),
        "nonfinite_values": nonfinite,
        "flight_minutes": float(np.count_nonzero(flying) / 100.0 / 60.0),
        "circling_share": float(np.count_nonzero(circling) / max(1, np.count_nonzero(flying))),
        "vario_mean_m_s": float(vario.mean()),
        "vario_rms_m_s": float(np.sqrt(np.mean(vario ** 2))),
        "vario_average_mean_m_s": float(f("vario_average").mean()),
        "tas_mean_m_s": float(f("tas").mean()),
        "wind_average_north_mean_m_s": float(f("wind_average_north").mean()),
        "wind_average_east_mean_m_s": float(f("wind_average_east").mean()),
        "air_density_mean_kg_m3": float(f("air_density").mean()),
        "pressure_altitude_max_m": float(f("pressure_altitude").max()),
        "roll_rms_circling_deg": float(np.degrees(np.sqrt(np.mean(
            np.asarray(data["roll_angle"], dtype=np.float64)[circling] ** 2)))),
        "magnetic_disturbance_mean": float(f("magnetic_disturbance").mean()),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--emulator", required=True)
    ap.add_argument("--data", default="", help="folder with the flight logs")
    ap.add_argument("--update", action="store_true", help="write the figures as new reference")
    ap.add_argument("--figures-out", help="also write the figures of this run to a JSON file")
    ap.add_argument("--against", help="compare with the figures in this JSON file instead of the reference")
    ap.add_argument("--report-only", action="store_true",
                    help="fail only on a crash or non-finite values, not on deviations")
    ap.add_argument("--label", default="", help="heading suffix in the job summary")
    ap.add_argument("flight", help="name of the flight in flight_reference.json")
    args = ap.parse_args()

    reference = json.loads(REFERENCE.read_text())
    entry = reference["flights"][args.flight]
    log = Path(args.data) / (args.flight + ".lrsx")
    if not args.data or not log.is_file():
        print(f"SKIP: {log} not available (set LARUS_FLIGHT_DATA)")
        return SKIP
    if sha256(log) != entry["sha256"]:
        print(f"FAIL: {log} is not the expected file (SHA256 differs from flight_reference.json)")
        return 1

    with tempfile.TemporaryDirectory() as workdir:
        result, output = run_sil(args.emulator, log, workdir)
        print(result.stdout.splitlines()[-1] if result.stdout else "(no output)")
        if result.returncode != 0 or not output.is_file():
            print(f"FAIL: larus_emulator exit status {result.returncode}")
            print(result.stdout[-2000:], result.stderr[-2000:])
            return 1
        figures = key_figures(output)

    if args.figures_out:
        Path(args.figures_out).write_text(json.dumps(figures, indent=2) + "\n")
    if figures["nonfinite_values"]:
        print(f"FAIL: {figures['nonfinite_values']} non-finite values in the SIL output")
        if args.report_only:
            return 1
    if args.figures_out and not args.against and not args.update:
        return 0

    if args.update:
        for name, value in figures.items():
            entry["figures"].setdefault(name, {})["value"] = value
        REFERENCE.write_text(json.dumps(reference, indent=2) + "\n")
        print(f"updated {REFERENCE.name}")
        return 0

    expected = {name: ref["value"] for name, ref in entry["figures"].items()}
    old_label = "Reference"
    if args.against:
        expected = json.loads(Path(args.against).read_text())
        old_label = "Before"

    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    rows = [f"### SIL on {args.flight}{' ' + args.label if args.label else ''}", "",
            f"| Figure | {old_label} | {'After' if args.against else 'New'} | Difference | Tolerance | |",
            "|---|---|---|---|---|---|"]
    failed = 0
    for name, ref in entry["figures"].items():
        ref = dict(ref, value=expected.get(name, float("nan")))
        new = figures.get(name)
        diff = None if new is None else new - ref["value"]
        ok = diff is not None and abs(diff) <= ref["tolerance"]
        failed += not ok
        line = (f"{'PASS' if ok else ('WARN' if args.report_only else 'FAIL')} {name:30s} ref {ref['value']:.6g}  new "
                f"{'-' if new is None else format(new, '.6g')}  diff "
                f"{'-' if diff is None else format(diff, '.3g')}  tol {ref['tolerance']:g}")
        print(line)
        rows.append(f"| {name} | {ref['value']:.6g} | {'-' if new is None else format(new, '.6g')} | "
                    f"{'-' if diff is None else format(diff, '.3g')} | {ref['tolerance']:g} | "
                    f"{'✅' if ok else ('⚠️' if args.report_only else '❌')} |")
    rows += ["", f"{failed} figure(s) outside tolerance"
             + (" (reported only, not a failure)" if args.report_only and failed else "")]
    if summary:
        with open(summary, "a") as f:
            f.write("\n".join(rows) + "\n\n")
    print(f"{failed} figure(s) outside tolerance")
    return 1 if failed and not args.report_only else 0


if __name__ == "__main__":
    sys.exit(main())
