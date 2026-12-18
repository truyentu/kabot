"""B22-U1 pytest regression: verify Flywheel dataset_builder ingests shadow_canary D9 records monotonically."""
from __future__ import annotations

import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.dataset_builder import build_flywheel_dataset


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for row in rows:
            fh.write(json.dumps(row) + "\n")


def test_flywheel_ingests_shadow_canary_d9_records(tmp_path: Path):
    sdir = tmp_path / "sessions" / "sess_b22_shadow"
    sdir.mkdir(parents=True, exist_ok=True)
    start_ns = 50_000_000_000
    step_ns = 1_000_000
    (sdir / "meta.json").write_text(json.dumps({
        "schema_version": "session/1.0", "session_id": "sess_b22_shadow", "status": "closed",
        "started_ts_ns": start_ns, "ended_ts_ns": start_ns + 50 * step_ns, "robot_package": "kr10r1420",
    }), encoding="utf-8")
    _write_jsonl(sdir / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns + i * step_ns, "seq": i + 1, "num_joints": 6,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    } for i in range(50)])
    _write_jsonl(sdir / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns + 5 * step_ns,
        "session_id": "sess_b22_shadow", "event": "operator_accept", "action": "freeze_template", "reason": "ok",
    }])

    d9_path = tmp_path / "ai_predictions.jsonl"
    ident = [1.0, 0.0, 0.0, 520.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 220.0, 0.0, 0.0, 0.0, 1.0]
    _write_jsonl(d9_path, [
        {
            "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 10 * step_ns, "role": "active",
            "rollout_lane": "active", "model": "icp_point_to_plane_6d_v1", "model_version": "0.1.0",
            "model_sha256": "a" * 64, "confidence": 0.94, "inlier_ratio": 0.91, "icp_rms_mm": 0.14, "latency_ms": 3.2,
        },
        {
            "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 12 * step_ns, "role": "shadow_canary",
            "rollout_lane": "shadow_canary", "model": "ransac_fillet_canary", "model_version": "0.2.0",
            "model_sha256": "b" * 64, "active_pose": ident, "canary_pose": ident,
            "delta_mm": 0.42, "delta_deg": 0.18, "canary_latency_ms": 4.8,
            "confidence": 0.95, "inlier_ratio": 0.92, "icp_rms_mm": 0.12,
        },
    ])

    out_dir = tmp_path / "out_ds"
    manifest = build_flywheel_dataset([sdir], out_dir, d9_paths=[d9_path])
    assert manifest["schema_version"] == "dataset-manifest/0.1"
    assert manifest["row_counts"]["ai_predictions"] == 2
    assert manifest["max_observed_sync_skew_ns"] < 1_000_000
