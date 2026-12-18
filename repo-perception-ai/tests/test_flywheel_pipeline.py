import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.dataset_builder import assign_deterministic_split, build_flywheel_dataset
from flywheel.model_evaluator import (
    compute_model_manifest_sha256,
    evaluate_candidate_model,
    generate_synthetic_fillet_holdout,
)


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for row in rows:
            fh.write(json.dumps(row) + "\n")


def _mk_sess(
    base: Path, sid: str, n_d1: int = 120, start_ns: int = 20_000_000_000,
    step_ns: int = 1_000_000, skew_ns: int = 200_000, non_mono: bool = False, n_ok_d7: int = 10,
) -> tuple[Path, Path]:
    sdir = base / "sessions" / sid
    sdir.mkdir(parents=True, exist_ok=True)
    end_ns = start_ns + n_d1 * step_ns
    (sdir / "meta.json").write_text(json.dumps({"schema_version": "session/1.0", "session_id": sid, "status": "closed", "started_ts_ns": start_ns, "ended_ts_ns": end_ns, "robot_package": "ma2010"}), encoding="utf-8")
    (sdir / "summary.json").write_text(json.dumps({"schema_version": "summary/1.0", "session_id": sid, "started_ts_ns": start_ns, "ended_ts_ns": end_ns}), encoding="utf-8")
    _write_jsonl(sdir / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns if (non_mono and i == 5) else start_ns + i * step_ns,
        "seq": i + 1, "num_joints": 6, "q": [0.01 * i, -0.2, 0.3, 0.0, 0.5, 0.1], "qd": [0.05, 0, 0, 0, 0, 0],
        "cmd_q": [0.01 * i, -0.2, 0.3, 0.0, 0.5, 0.1], "safety_verdict": 0, "violation_code": 0,
    } for i in range(n_d1)])
    mid_ts = start_ns + (n_d1 // 2) * step_ns + skew_ns
    _write_jsonl(sdir / "weld_process.jsonl", [{
        "schema_version": "weld-d3/0.1", "ts_ns": start_ns + min(20, max(1, n_d1 - 2)) * step_ns + skew_ns,
        "seq": 1, "state": "ARC_ACTIVE", "fault_code": "NONE", "arc_on": True, "dry_run": False,
        "requested": {"travel_speed_mm_s": 120.0}, "measured": {"wire_feed_mm_min": 5990.0, "voltage_v": 20.9, "current_a": 179.5},
    }])
    d7 = [{"schema_version": "operator-event/1.0", "ts_ns": start_ns + (i + 1) * step_ns, "session_id": sid, "event": "operator_accept", "action": "accept_seam", "reason": "ok"} for i in range(n_ok_d7)] + [
        {"schema_version": "operator-event/1.0", "ts_ns": mid_ts, "session_id": sid, "event": "operator_intervention", "action": "jog_override", "reason": "offset"},
        {"schema_version": "operator-event/1.0", "ts_ns": mid_ts + 2 * step_ns, "session_id": sid, "event": "operator_reject", "action": "reject_seam", "reason": "p1"},
    ]
    d7.sort(key=lambda r: r["ts_ns"])
    _write_jsonl(sdir / "operator_events.jsonl", d7)
    _write_jsonl(sdir / "ui_events.jsonl", [{"schema_version": "ui-event/1.0", "ts_ns": start_ns + step_ns, "session_id": sid, "event": "ipc_request"}])
    _write_jsonl(sdir / "safety_events.jsonl", [{"schema_version": "safety-event/1.0", "ts_ns": mid_ts + step_ns, "session_id": sid, "violation": "JOINT_VEL"}])
    d9p = base / f"{sid}_ai_predictions.jsonl"
    _write_jsonl(d9p, [{"schema_version": "ai-d9/0.1", "ts_ns": start_ns + 10 * step_ns, "model": "ransac_fillet_v1", "model_version": "0.1.0", "model_sha256": "a" * 64}])
    return sdir, d9p


def test_parquet_zstd_roundtrip_10k_query_windows_and_split(tmp_path: Path):
    # 20s span (20001 samples @ 1ms) so samples outside [-10s, +5s] around t=12s are strictly excluded!
    s1, d9_1 = _mk_sess(tmp_path, "sess_fw_001", n_d1=20_001, start_ns=20_000_000_000, step_ns=1_000_000, skew_ns=150_000)
    # Place intervention at 12.0s into session -> before window [2.0s, 12.0s], after window (12.0s, 17.0s] -> excludes [0..2s) and (17s..20s]
    ev_ts = 20_000_000_000 + 12_000 * 1_000_000 + 150_000
    _write_jsonl(s1 / "operator_events.jsonl", [{"schema_version": "operator-event/1.0", "ts_ns": ev_ts, "session_id": "sess_fw_001", "event": "operator_intervention", "action": "jog_override", "reason": "win"}])
    s2, d9_2 = _mk_sess(tmp_path, "sess_fw_002", n_d1=100, start_ns=50_000_000_000)
    out = tmp_path / "ds_out"
    m = build_flywheel_dataset([s1, s2], out, d9_paths=[d9_1, d9_2])

    assert m["schema_version"] == "dataset-manifest/0.1" and m["row_counts"]["joints"] == 20_101
    assert m["row_counts"]["weld"] == 2 and m["row_counts"]["interventions"] == 3 and m["max_observed_sync_skew_ns"] < 1_000_000
    for info in m["artifacts"].values():
        fp = out / info["filename"]
        assert fp.is_file() and hashlib.sha256(fp.read_bytes()).hexdigest() == info["sha256"]
        assert pq.ParquetFile(fp).metadata.row_group(0).column(0).compression.upper() == "ZSTD"

    # Read back actual weld.parquet & interventions.parquet values (verifying [-10s, +5s] window excludes outer samples)
    wtbl = pq.read_table(out / "weld.parquet", use_threads=False)
    assert wtbl["arc_on"].to_pylist() == [True, True] and wtbl["req_travel_speed_mm_s"].to_pylist() == [120.0, 120.0]
    itbl = pq.read_table(out / "interventions.parquet", use_threads=False)
    assert itbl["d1_before_count"].to_pylist()[0] == 10_000 and itbl["d1_after_count"].to_pylist()[0] == 5_000

    # PyArrow ZSTD 10k-row analytical query < 100 ms
    t0 = time.perf_counter()
    jtbl = pq.read_table(out / "joints.parquet", columns=["ts_ns", "q0", "safety_verdict"], use_threads=False)
    high_cnt = int(np.sum(jtbl["q0"].to_numpy() > 5.0))
    assert high_cnt > 19_000 and (time.perf_counter() - t0) * 1000.0 < 100.0

    sp = [assign_deterministic_split(f"sess_{k:04d}") for k in range(1000)]
    assert sp == [assign_deterministic_split(f"sess_{k:04d}") for k in range(1000)]
    assert 640 <= sp.count("train") <= 760 and 110 <= sp.count("val") <= 190 and 110 <= sp.count("test") <= 190


@pytest.mark.parametrize("case,match", [
    ("non_mono", "non_monotonic"), ("skew_exact_1ms", "time_sync"), ("wallclock_d3", "time_sync"),
    ("empty_d1", "empty_d1"), ("bad_json", "corrupt"), ("non_utf8", "corrupt"), ("nul_byte", "corrupt"),
    ("nan_json", "corrupt"), ("overflow_int", "corrupt_d1"), ("bad_seq", "corrupt_d1"), ("d3_bool_str", "corrupt_d3"),
    ("d3_missing", "corrupt_d3"), ("bad_sum", "invalid_summary"), ("dup_sid", "duplicate"), ("d9_in_sess_skew", "time_sync"),
])
def test_dataset_builder_fail_closed_matrix(tmp_path: Path, case: str, match: str):
    s, _ = _mk_sess(tmp_path / case, f"s_{case}", n_d1=20, step_ns=10_000_000 if "skew" in case else 1_000_000, skew_ns=1_000_000 if case == "skew_exact_1ms" else 200_000, non_mono=(case == "non_mono"), n_ok_d7=2)
    dirs = [s]
    if case == "wallclock_d3":
        _write_jsonl(s / "weld_process.jsonl", [{"schema_version": "weld-d3/0.1", "ts_ns": 1_732_400_000_000_000_000, "seq": 1, "state": "IDLE", "fault_code": "NONE", "arc_on": False, "dry_run": False, "requested": {"travel_speed_mm_s": 0.0}, "measured": {"wire_feed_mm_min": 0.0, "voltage_v": 0.0, "current_a": 0.0}}])
    elif case == "empty_d1": (s / "joint_states.jsonl").write_text("", encoding="utf-8")
    elif case == "bad_json": (s / "joint_states.jsonl").write_text("{bad\n", encoding="utf-8")
    elif case == "non_utf8": (s / "joint_states.jsonl").write_bytes(b"\xff\xfe\n")
    elif case == "nul_byte": (s / "joint_states.jsonl").write_bytes(b"{\"a\":1}\x00\n")
    elif case == "nan_json": (s / "joint_states.jsonl").write_text("{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":1,\"q\":[NaN,0,0,0,0,0]}\n", encoding="utf-8")
    elif case == "overflow_int": (s / "joint_states.jsonl").write_text("{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":10,\"seq\":1,\"num_joints\":6,\"q\":[" + "9" * 400 + ",0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n", encoding="utf-8")
    elif case == "bad_seq": _write_jsonl(s / "joint_states.jsonl", [{"schema_version": "joint-state-d1/0.1", "ts_ns": 10, "seq": 0x1_0000_0000, "num_joints": 6, "q": [0]*6, "qd": [0]*6, "cmd_q": [0]*6, "safety_verdict": 0, "violation_code": 0}])
    elif case == "d3_bool_str": _write_jsonl(s / "weld_process.jsonl", [{"schema_version": "weld-d3/0.1", "ts_ns": 20_001_000_000, "seq": 1, "state": "IDLE", "fault_code": "NONE", "arc_on": "false", "dry_run": False, "requested": {"travel_speed_mm_s": 0.0}, "measured": {"wire_feed_mm_min": 0.0, "voltage_v": 0.0, "current_a": 0.0}}])
    elif case == "d3_missing": _write_jsonl(s / "weld_process.jsonl", [{"schema_version": "weld-d3/0.1", "ts_ns": 20_001_000_000}])
    elif case == "bad_sum": (s / "summary.json").write_text(json.dumps({"schema_version": "summary/1.0", "session_id": "other"}), encoding="utf-8")
    elif case == "dup_sid": dirs = [s, s]
    elif case == "d9_in_sess_skew": _write_jsonl(s / "ai_predictions.jsonl", [{"schema_version": "ai-d9/0.1", "ts_ns": 99_000_000_000, "model": "v1"}])
    out = tmp_path / f"out_{case}"
    with pytest.raises(ValueError, match=match):
        build_flywheel_dataset(dirs, out)
    assert not out.exists() and (s / "meta.json").is_file()


def test_atomic_staged_no_partial_artifacts(tmp_path: Path):
    s, _ = _mk_sess(tmp_path, "s_stage", n_d1=20, n_ok_d7=2)
    out = tmp_path / "stage_out"; out.mkdir()
    (out / "dataset_manifest.json.tmp").write_text("orphan", encoding="utf-8")
    with pytest.raises(FileExistsError):
        build_flywheel_dataset([s], out)
    assert not (out / "joints.parquet").exists() and not (out / "weld.parquet").exists()


def test_model_evaluator_parity_negatives_and_cli(tmp_path: Path):
    params = {"inlier_threshold_mm": 1.25, "min_dihedral_deg": 25.0, "min_seam_length_mm": 5.0, "min_plane_inliers": 16, "ransac_iterations": 256, "rng_seed": 0xE502BEEF}
    exp_sha = hashlib.sha256(b"ransac_fillet_v2|0.2.0|1.250000|25.000000|5.000000|16|256|3842162415").hexdigest()
    assert compute_model_manifest_sha256("ransac_fillet_v2", "0.2.0", params) == exp_sha

    holdout = generate_synthetic_fillet_holdout(num_fixtures=4, seed=42)
    cand_ok = {"model_id": "ransac_fillet_v2", "model_version": "0.2.0", "params": params}
    rep = evaluate_candidate_model(cand_ok, holdout, tmp_path / "val_ok.json", observed_intervention_rate=0.05)
    body = {k: v for k, v in rep.items() if k != "report_sha256"}
    assert rep["safety_regression_passed"] is True and rep["review_status_invariant_violations"] == 0 and rep["holdout_rms_mm"] < 0.5
    assert rep["report_sha256"] == hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()

    # Identity, bounds, outlier-dominated, coordinate overflow & bad GT negatives
    for idx, bad_c in enumerate([
        {"model_id": None, "model_version": "0.2.0", "params": params},
        {"model_id": "CON", "model_version": "0.2.0", "params": params},
        {"model_id": "a|b", "model_version": "0.2.0", "params": params},
        {"model_id": "ransac_bad", "model_version": "0.9.0", "params": {**params, "inlier_threshold_mm": 0.01}},
    ]):
        assert evaluate_candidate_model(bad_c, holdout, tmp_path / f"bad_c_{idx}.json")["safety_regression_passed"] is False

    outlier_fx = [{**holdout[0], "points_wp_mm": np.vstack([holdout[0]["points_wp_mm"], np.full((300, 3), 250.0)])}]
    huge_fx = [{**holdout[0], "points_wp_mm": holdout[0]["points_wp_mm"] * 1e200}]
    bad_gt = [{**holdout[0], "gt_tangent": np.array([10.0, 0.0, 0.0])}]
    assert evaluate_candidate_model(cand_ok, outlier_fx, tmp_path / "outl.json")["safety_regression_passed"] is False
    assert evaluate_candidate_model(cand_ok, huge_fx, tmp_path / "huge.json")["safety_regression_passed"] is False
    assert evaluate_candidate_model(cand_ok, bad_gt, tmp_path / "bgt.json")["safety_regression_passed"] is False

    # CLI positive (rc=0), high intervention (rc=2), and missing manifest field (rc=1)
    s_cli, d9_cli = _mk_sess(tmp_path / "c1", "sess_cli_01", n_d1=50, n_ok_d7=10)
    ds_out = tmp_path / "cli_ds"; cand_f = tmp_path / "cand.json"; cand_f.write_text(json.dumps(cand_ok), encoding="utf-8")
    assert subprocess.run([sys.executable, "-m", "flywheel.cli", "build-dataset", "--sessions", str(s_cli), "--d9", str(d9_cli), "--output", str(ds_out)], cwd=str(REPO_ROOT), capture_output=True, text=True).returncode == 0
    assert subprocess.run([sys.executable, "-m", "flywheel.cli", "evaluate-candidate", "--candidate-json", str(cand_f), "--dataset-manifest", str(ds_out / "dataset_manifest.json"), "--output", str(tmp_path / "v0.json")], cwd=str(REPO_ROOT), capture_output=True, text=True).returncode == 0
    bad_dm = tmp_path / "bad_dm.json"; bad_dm.write_text(json.dumps({"schema_version": "dataset-manifest/0.1"}), encoding="utf-8")
    assert subprocess.run([sys.executable, "-m", "flywheel.cli", "evaluate-candidate", "--candidate-json", str(cand_f), "--dataset-manifest", str(bad_dm), "--output", str(tmp_path / "v1.json")], cwd=str(REPO_ROOT), capture_output=True, text=True).returncode == 1
    s_hi, _ = _mk_sess(tmp_path / "c2", "sess_cli_hi", n_d1=30, n_ok_d7=0)
    ds_hi = tmp_path / "cli_ds_hi"
    assert subprocess.run([sys.executable, "-m", "flywheel.cli", "build-dataset", "--sessions", str(s_hi), "--output", str(ds_hi)], cwd=str(REPO_ROOT), capture_output=True, text=True).returncode == 0
    assert subprocess.run([sys.executable, "-m", "flywheel.cli", "evaluate-candidate", "--candidate-json", str(cand_f), "--dataset-manifest", str(ds_hi / "dataset_manifest.json"), "--output", str(tmp_path / "v2.json")], cwd=str(REPO_ROOT), capture_output=True, text=True).returncode == 2
