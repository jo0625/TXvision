#!/usr/bin/env python3
"""Export YOLOv8-pose model.pt to OpenVINO IR format and benchmark latency on Mini-PC."""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np


def main() -> None:
    parser = argparse.ArgumentParser(description="Export YOLO model to OpenVINO and benchmark")
    parser.add_argument(
        "--pt",
        type=Path,
        default=Path("src/rm_auto_aim/deployment/yolo_v8_gray140_candidate_20260826/model.pt"),
    )
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--half", action="store_true", help="Export FP16 IR (recommended for Intel iGPU)")
    parser.add_argument("--device", default="intel:cpu", help="Benchmark device: intel:cpu or intel:gpu")
    args = parser.parse_args()

    from ultralytics import YOLO

    if not args.pt.is_file():
        raise FileNotFoundError(f"Source PyTorch weights not found: {args.pt}")

    print(f"[1/2] Exporting {args.pt} -> OpenVINO (imgsz={args.imgsz}, half={args.half})...")
    model = YOLO(str(args.pt))
    exported = Path(model.export(format="openvino", imgsz=args.imgsz, half=args.half))
    print(f"      Exported OpenVINO directory: {exported}")

    print(f"[2/2] Benchmarking OpenVINO inference on device='{args.device}'...")
    ov_model = YOLO(str(exported), task="pose")
    dummy = np.zeros((1080, 1440, 3), dtype=np.uint8)
    # Warmup
    for _ in range(3):
        ov_model.predict(source=dummy, imgsz=args.imgsz, device=args.device, verbose=False)
    times_ms = []
    for _ in range(15):
        t0 = time.perf_counter()
        ov_model.predict(source=dummy, imgsz=args.imgsz, device=args.device, verbose=False)
        times_ms.append((time.perf_counter() - t0) * 1000.0)
    avg_ms = sum(times_ms) / len(times_ms)
    p95_ms = sorted(times_ms)[int(len(times_ms) * 0.95)]
    print(f"      OpenVINO ({args.device}) avg={avg_ms:.2f} ms ({1000.0 / avg_ms:.1f} FPS), P95={p95_ms:.2f} ms")


if __name__ == "__main__":
    main()
