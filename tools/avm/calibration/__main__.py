"""Calibrate a stationary, surveyed four-camera AVM rig."""

import argparse
import json
import math
from pathlib import Path

import cv2

from .solver import solve, verify
from .targets import NAMES, capture, initialize

ROOT = Path(__file__).resolve().parents[3]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    init = commands.add_parser("init", help="Generate printable charts and an editable survey template")
    init.add_argument("root", type=Path)
    init.add_argument("--vehicle-config", type=Path, default=ROOT / "config/avm-vehicle.example.json")
    take = commands.add_parser("capture", help="Store lossless images from video files or V4L2")
    take.add_argument("root", type=Path)
    take.add_argument("phase", choices=("intrinsics", "rig", "check"))
    take.add_argument("--input", nargs="+", required=True)
    take.add_argument(
        "--input-format", choices=("video", "nv12"), default="video", help="Video/V4L2 or packed NV12 files"
    )
    take.add_argument("--camera", choices=NAMES)
    take.add_argument("--size", type=int, nargs=2, required=True)
    take.add_argument("--count", type=int, default=1)
    take.add_argument("--interval", type=int, default=15, help="Frames between captures")
    fit = commands.add_parser("solve", help="Fit the four cameras, output a new rig and metrics")
    fit.add_argument("root", type=Path)
    fit.add_argument("output", type=Path)
    fit.add_argument("--solver", type=Path, default=ROOT / "build/calibration/osv_calibrate")
    fit.add_argument("--known-intrinsics", type=Path)
    fit.add_argument("--model", choices=("auto", "EQUIDISTANT", "MEI"), default="auto")
    fit.add_argument("--max-p95-px", type=float, default=2.0)
    check = commands.add_parser("verify", help="Score independent ground boards in millimetres")
    check.add_argument("root", type=Path)
    check.add_argument("calibration", type=Path)
    check.add_argument("--max-ground-mm", type=float, default=50)
    check.add_argument("--max-seam-mm", type=float, default=30)
    opt = parser.parse_args()
    try:
        if opt.command == "init":
            initialize(opt.root, opt.vehicle_config)
        elif opt.command == "capture":
            capture(
                opt.root,
                opt.phase,
                opt.input,
                opt.camera,
                opt.size,
                opt.count,
                opt.interval,
                opt.input_format,
            )
        else:
            job = json.loads((opt.root / "layout.json").read_text())
            if opt.command == "solve":
                known = json.loads(opt.known_intrinsics.read_text()) if opt.known_intrinsics else None
                rig, report = solve(opt.solver, opt.root, job, known, opt.model, opt.max_p95_px)
                opt.output.mkdir(parents=True, exist_ok=False)
                for file, data in (("fit.json", report), ("calibration.json", rig)):
                    (opt.output / file).write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
                print(opt.output / "calibration.json")
            else:
                if not all(math.isfinite(v) and v > 0 for v in [opt.max_ground_mm, opt.max_seam_mm]):
                    raise ValueError("Check tolerances must be finite and positive")
                rig = json.loads(opt.calibration.read_text())
                report = verify(opt.root, job, rig["cameras"])
                report["passed"] = all(
                    c["absoluteMm"]["p95"] <= opt.max_ground_mm for c in report["cameras"].values()
                ) and all(s["p95"] <= opt.max_seam_mm for s in report["seams"].values())
                print(json.dumps(report, indent=2, allow_nan=False))
                if not report["passed"]:
                    raise SystemExit(1)
    except (ValueError, KeyError, TypeError, OSError, cv2.error) as e:
        parser.error(str(e))


if __name__ == "__main__":
    main()
