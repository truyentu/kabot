"""CLI entry point for offline Data Flywheel dataset export & model evaluation."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from flywheel.dataset_builder import _is_finite, _loads_strict, build_flywheel_dataset
from flywheel.lerobot_converter import DEFAULT_FPS, DEPTH_MAX_M, DEPTH_MIN_M, export_lerobot_v3_dataset
from flywheel.model_evaluator import (
    evaluate_candidate_model,
    evaluate_lerobot_dataset_gate,
    generate_synthetic_fillet_holdout,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="flywheel.cli", description="Offline Data Flywheel CLI (E6)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_ds = sub.add_parser("build-dataset", help="Export session logs to ZSTD Parquet + manifest")
    p_ds.add_argument("--sessions", nargs="+", required=True)
    p_ds.add_argument("--d9", nargs="*", default=[])
    p_ds.add_argument("--output", required=True)
    p_ds.add_argument("--max-sync-skew-ns", type=int, default=1_000_000)
    p_ds.add_argument("--adaptive-skew", action="store_true", default=False)

    p_ev = sub.add_parser("evaluate-candidate", help="Evaluate candidate perception params on holdout")
    p_ev.add_argument("--candidate-json", required=True)
    p_ev.add_argument("--dataset-manifest", default="")
    p_ev.add_argument("--output", required=True)
    p_ev.add_argument("--baseline-rms-mm", type=float, default=0.5)
    p_ev.add_argument("--max-angle-err-deg", type=float, default=1.0)
    p_ev.add_argument("--max-intervention-rate", type=float, default=0.20)
    p_ev.add_argument("--num-fixtures", type=int, default=4)

    p_lr = sub.add_parser("export-lerobot-v3", help="Export GRC sessions to LeRobotDataset v3.0 (ZSTD Parquet + MP4/FFV1)")
    p_lr.add_argument("--sessions", nargs="+", required=True); p_lr.add_argument("--d9", nargs="*", default=[])
    p_lr.add_argument("--output", required=True); p_lr.add_argument("--fps", type=int, default=DEFAULT_FPS, choices=[15, 30, 50])
    p_lr.add_argument("--task", default="generic_robot_manipulation"); p_lr.add_argument("--robot-type", default="grc_ndof_delta_b3e_csp")
    p_lr.add_argument("--action-mode", default="absolute", choices=["absolute", "relative"])
    p_lr.add_argument("--camera-latency-ms", type=float, default=0.0); p_lr.add_argument("--action-latency-ms", type=float, default=0.0)
    p_lr.add_argument("--max-sync-skew-ns", type=int, default=1_000_000); p_lr.add_argument("--adaptive-skew", action="store_true", default=False)
    p_lr.add_argument("--ood-energy-threshold", type=float, default=5.0); p_lr.add_argument("--wrench-history-steps", type=int, default=0)
    p_lr.add_argument("--depth-min-m", type=float, default=DEPTH_MIN_M); p_lr.add_argument("--depth-max-m", type=float, default=DEPTH_MAX_M)
    p_lr.add_argument("--gate-report", default="")

    args = parser.parse_args(argv)
    try:
        if args.cmd == "build-dataset":
            manifest = build_flywheel_dataset(
                [Path(p) for p in args.sessions], Path(args.output),
                d9_paths=[Path(p) for p in args.d9], max_sync_skew_ns=args.max_sync_skew_ns,
                adaptive_skew=args.adaptive_skew,
            )
            print(json.dumps(manifest, allow_nan=False))
            return 0

        if args.cmd == "export-lerobot-v3":
            prov = export_lerobot_v3_dataset(
                [Path(p) for p in args.sessions], Path(args.output), fps=args.fps, d9_paths=[Path(p) for p in args.d9],
                task_description=args.task, robot_type=args.robot_type, action_mode=args.action_mode,
                camera_latency_ms=args.camera_latency_ms, action_latency_ms=args.action_latency_ms,
                max_sync_skew_ns=args.max_sync_skew_ns, adaptive_skew=args.adaptive_skew,
                ood_energy_threshold=args.ood_energy_threshold, depth_min_m=args.depth_min_m,
                depth_max_m=args.depth_max_m, wrench_history_steps=args.wrench_history_steps,
            )
            if args.gate_report:
                rep = evaluate_lerobot_dataset_gate(Path(args.output), Path(args.gate_report), ood_energy_threshold=args.ood_energy_threshold)
                print(json.dumps({"provenance": prov, "gate_report": rep}, allow_nan=False))
                return 0 if rep["dataset_gate_passed"] else 2
            print(json.dumps(prov, allow_nan=False))
            return 0

        cand = _loads_strict(Path(args.candidate_json).read_text(encoding="utf-8"))
        obs_int = 0.0
        if args.dataset_manifest:
            dm = _loads_strict(Path(args.dataset_manifest).read_text(encoding="utf-8"))
            if not isinstance(dm, dict) or dm.get("schema_version") != "dataset-manifest/0.1" or "observed_intervention_rate" not in dm or not _is_finite(dm["observed_intervention_rate"]):
                raise ValueError("invalid_dataset_manifest")
            obs_int = float(dm["observed_intervention_rate"])
        holdout = generate_synthetic_fillet_holdout(num_fixtures=args.num_fixtures, seed=42)
        report = evaluate_candidate_model(
            cand, holdout, Path(args.output),
            baseline_rms_mm=args.baseline_rms_mm, max_angle_err_deg=args.max_angle_err_deg,
            max_intervention_rate=args.max_intervention_rate, observed_intervention_rate=obs_int,
        )
        print(json.dumps(report, allow_nan=False))
        return 0 if report["safety_regression_passed"] else 2
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}, allow_nan=False), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
