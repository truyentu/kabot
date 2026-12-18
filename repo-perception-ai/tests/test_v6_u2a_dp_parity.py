"""V6-U2A pytest regressions for DP-01..DP-07 + V6-U1 multi-chunk/0.2/Burst-D3 parity."""
from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path

import pyarrow.parquet as pq
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.dataset_builder import build_flywheel_dataset


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for r in rows:
            fh.write(json.dumps(r) + "\n")


def _base_session(
    root: Path, sid: str, start_ns: int = 10_000_000_000, end_ns: int = 10_050_000_000,
) -> Path:
    sdir = root / "sessions" / sid
    sdir.mkdir(parents=True, exist_ok=True)
    (sdir / "meta.json").write_text(json.dumps({
        "schema_version": "session/1.0", "session_id": sid, "status": "closed",
        "started_ts_ns": start_ns, "ended_ts_ns": end_ns, "robot_package": "kr10_9dof",
    }), encoding="utf-8")
    (sdir / "summary.json").write_text(json.dumps({
        "schema_version": "summary/1.0", "session_id": sid,
        "started_ts_ns": start_ns, "ended_ts_ns": end_ns,
    }), encoding="utf-8")
    return sdir


def test_dp01_dp03_multichunk_ndof_v02_v01_and_fail_closed(tmp_path: Path):
    # 1) 9-DOF joint-state-d1/0.2 across 3 chunks + matching dataplane_health.json
    start_ns = 20_000_000_000
    step_ns = 1_000_000
    s9 = _base_session(tmp_path / "ok", "sess_9dof_v02", start_ns, start_ns + 12 * step_ns)
    chunks_data = [
        ("joint_states.jsonl", range(0, 4)),
        ("joint_states.part001.jsonl", range(4, 8)),
        ("joint_states.part002.jsonl", range(8, 12)),
    ]
    for fn, rng in chunks_data:
        _write_jsonl(s9 / fn, [{
            "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns + i * step_ns, "seq": i + 1,
            "active_joints": 9, "joint_kind_mask11": 0b100000000,
            "q": [0.1 * i, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.25 * i],
            "qd": [0.01] * 9, "cmd_q": [0.1 * i, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.25 * i],
            "safety_verdict": 0, "violation_code": 0,
        } for i in rng])
    (s9 / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "sess_9dof_v02",
        "d1_chunk_count": 3,
        "d1_chunk_files": ["joint_states.jsonl", "joint_states.part001.jsonl", "joint_states.part002.jsonl"],
        "d1_records_written": 12, "d1_records_decimated": 0, "d1_shedding_active": False,
    }), encoding="utf-8")
    _write_jsonl(s9 / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns + 2 * step_ns,
        "session_id": "sess_9dof_v02", "event": "operator_accept", "action": "ok", "reason": "ok",
    }])

    # 2) 5-DOF PPPRR gantry (0.1 with q11) + 6R compact (0.1 without q11, V6-U1 format)
    s5 = _base_session(tmp_path / "ok", "sess_5dof_gantry", start_ns, start_ns + 4 * step_ns)
    _write_jsonl(s5 / "joint_states.jsonl", [
        {
            "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns, "seq": 1,
            "num_joints": 6, "active_joints": 5, "joint_kind_mask11": 0b00111,
            "q": [1.1, 1.2, 1.3, 0.4, 0.5, 0.0], "qd": [0.0] * 6, "cmd_q": [1.1, 1.2, 1.3, 0.4, 0.5, 0.0],
            "q11": [1.1, 1.2, 1.3, 0.4, 0.5] + [0.0] * 6,
            "qd11": [0.0] * 11, "cmd_q11": [1.1, 1.2, 1.3, 0.4, 0.5] + [0.0] * 6,
            "safety_verdict": 0, "violation_code": 0,
        },
        {
            "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns + step_ns, "seq": 2,
            "num_joints": 6, "active_joints": 6, "joint_kind_mask11": 0,
            "q": [0.1, 0.2, 0.3, 0.4, 0.5, 0.6], "qd": [0.0] * 6, "cmd_q": [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
            "safety_verdict": 0, "violation_code": 0,
        },
    ])
    _write_jsonl(s5 / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns,
        "session_id": "sess_5dof_gantry", "event": "operator_accept", "action": "ok", "reason": "ok",
    }])

    out = tmp_path / "out_ok"
    m = build_flywheel_dataset([s9, s5], out)
    assert m["row_counts"]["joints"] == 14
    jtbl = pq.read_table(out / "joints.parquet", use_threads=False)
    assert jtbl["active_joints"].to_pylist()[:12] == [9] * 12
    assert jtbl["joint_kind_mask11"].to_pylist()[:12] == [0b100000000] * 12
    assert pytest.approx(jtbl["q8"].to_pylist()[11]) == 2.75
    assert jtbl["q9"].to_pylist()[11] == 0.0 and jtbl["q10"].to_pylist()[11] == 0.0
    assert jtbl["active_joints"].to_pylist()[12:] == [5, 6]
    assert jtbl["joint_kind_mask11"].to_pylist()[12] == 0b00111

    # 3) Fail-closed negatives: chunk gap, bad part name, health mismatch, cross-chunk non-mono, 0.2 w/ q11, 0.1 act>6 w/o q11
    def _mk_neg(tag: str) -> Path:
        sd = _base_session(tmp_path / tag, f"s_{tag}", start_ns, start_ns + 5 * step_ns)
        _write_jsonl(sd / "joint_states.jsonl", [{
            "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns, "seq": 1,
            "active_joints": 6, "joint_kind_mask11": 0,
            "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
        }])
        _write_jsonl(sd / "operator_events.jsonl", [{
            "schema_version": "operator-event/1.0", "ts_ns": start_ns,
            "session_id": f"s_{tag}", "event": "operator_accept", "action": "ok", "reason": "ok",
        }])
        return sd

    s_gap = _mk_neg("gap")
    _write_jsonl(s_gap / "joint_states.part002.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns + step_ns, "seq": 2,
        "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    with pytest.raises(ValueError, match="missing_d1_chunk_gap"):
        build_flywheel_dataset([s_gap], tmp_path / "out_gap")

    s_badname = _mk_neg("badname")
    (s_badname / "joint_states.part000.jsonl").write_text("", encoding="utf-8")
    with pytest.raises(ValueError, match="corrupt_d1_chunk_name"):
        build_flywheel_dataset([s_badname], tmp_path / "out_badname")

    s_hmis = _mk_neg("hmis")
    (s_hmis / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "s_hmis",
        "d1_chunk_files": ["joint_states.jsonl", "joint_states.part001.jsonl"],
    }), encoding="utf-8")
    with pytest.raises(ValueError, match="corrupt_d1_chunk_manifest"):
        build_flywheel_dataset([s_hmis], tmp_path / "out_hmis")

    s_xmono = _mk_neg("xmono")
    _write_jsonl(s_xmono / "joint_states.part001.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns - 1, "seq": 2,
        "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    with pytest.raises(ValueError, match="non_monotonic"):
        build_flywheel_dataset([s_xmono], tmp_path / "out_xmono")

    s_v02bad = _mk_neg("v02bad")
    _write_jsonl(s_v02bad / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns, "seq": 1,
        "active_joints": 6, "joint_kind_mask11": 0, "q11": [0.0] * 11,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    with pytest.raises(ValueError, match="corrupt_d1_record"):
        build_flywheel_dataset([s_v02bad], tmp_path / "out_v02bad")

    s_v01no11 = _mk_neg("v01no11")
    _write_jsonl(s_v01no11 / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns, "seq": 1,
        "num_joints": 6, "active_joints": 9, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    with pytest.raises(ValueError, match="corrupt_d1_arrays"):
        build_flywheel_dataset([s_v01no11], tmp_path / "out_v01no11")


def test_dp02_dp04_dp05_dp06_dp07_end_to_end_and_cli(tmp_path: Path):
    start_ns = 30_000_000_000
    step_ns = 10_000_000  # 10 ms decimated D1
    dur_ns = 1_800_000_000_000  # 0.5 hour
    s1 = _base_session(tmp_path, "sess_dp_e2e", start_ns, start_ns + dur_ns)

    # DP-02: present force_d2 + camera_d4 -> missing_streams drops them dynamically
    (s1 / "force_d2.jsonl").write_text("", encoding="utf-8")
    (s1 / "camera_d4_manifest.jsonl").write_text("", encoding="utf-8")

    # DP-04: decimated + shedding gap (300 ms internal hole)
    d1_ts = [start_ns + i * step_ns for i in range(10)] + [start_ns + 400_000_000 + i * step_ns for i in range(10)]
    _write_jsonl(s1 / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": idx + 1,
        "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    } for idx, ts in enumerate(d1_ts)])
    (s1 / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "sess_dp_e2e",
        "d1_chunk_files": ["joint_states.jsonl"], "d1_records_decimated": 180, "d1_shedding_active": True,
    }), encoding="utf-8")

    # DP-07: full D3 fields (4 ms away from nearest decimated D1 sample)
    _write_jsonl(s1 / "weld_process.jsonl", [{
        "schema_version": "weld-d3/0.1", "ts_ns": start_ns + 24_000_000, "seq": 1,
        "state": "ARC_ACTIVE", "fault_code": "NONE", "arc_on": True, "gas_valve_on": True,
        "weave_active": True, "dry_run": False, "weave_amplitude_mm": 2.75,
        "requested": {"travel_speed_mm_s": 10.5, "current_a": 195.0, "voltage_v": 22.5, "wire_feed_mm_min": 6500.0},
        "measured": {"current_a": 193.0, "voltage_v": 22.3, "wire_feed_mm_min": 6480.0},
    }])

    # DP-06: 2 interventions + 0 accepts + 50 config/rollout admin events -> rate MUST stay 1.0 (not 2/52!)
    d7 = [
        {"schema_version": "operator-event/1.0", "ts_ns": start_ns + 200_000_000, "session_id": "sess_dp_e2e",
         "event": "operator_intervention", "action": "jog_override", "reason": "inside_shedding_gap"},
        {"schema_version": "operator-event/1.0", "ts_ns": start_ns + 420_000_000, "session_id": "sess_dp_e2e",
         "event": "operator_reject", "action": "reject_seam", "reason": "bad_seam"},
    ] + [
        {"schema_version": "operator-event/1.0", "ts_ns": start_ns + 1_000 + k, "session_id": "sess_dp_e2e",
         "event": "canary_shadow_mode_updated", "action": "enable_shadow", "reason": "budget_ms=120"}
        for k in range(50)
    ]
    d7.sort(key=lambda r: r["ts_ns"])
    _write_jsonl(s1 / "operator_events.jsonl", d7)

    # DP-05: in-session D9 + shared external D9 with own session, OTHER session (must be filtered!), and legacy untagged
    _write_jsonl(s1 / "ai_predictions.jsonl", [{
        "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 14_000_000, "session_id": "sess_dp_e2e",
        "role": "active", "rollout_lane": "active", "model": "icp_6d", "model_version": "0.1.0",
        "model_sha256": "a" * 64, "proposal_id": "p_in", "workpiece_frame_id": "wp", "scene_revision": 3,
        "confidence": 0.92, "inlier_ratio": 0.88, "rms_residual_mm": 0.16, "latency_ms": 4.2, "ood_energy_score": -1.5,
    }])
    ext_d9 = tmp_path / "shared_d9.jsonl"
    _write_jsonl(ext_d9, [
        {
            "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 15_000_000, "session_id": "sess_dp_e2e",
            "role": "shadow_canary", "rollout_lane": "shadow_canary", "model": "canary_m", "model_version": "0.2.0",
            "model_sha256": "b" * 64, "proposal_id": "p_sh", "workpiece_frame_id": "wp", "scene_revision": 3,
            "delta_mm": 1.25, "delta_deg": 0.45, "canary_latency_ms": 18.5, "budget_exceeded": False,
            "canary_status": "OK", "confidence": 0.95, "inlier_ratio": 0.91, "rms_residual_mm": 0.11, "ood_energy_score": 2.3,
        },
        {
            "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 16_000_000, "session_id": "sess_OTHER_999",
            "role": "shadow_canary", "model": "other_m", "delta_mm": 99.0,
        },
        {
            "schema_version": "ai-d9/0.1", "ts_ns": start_ns + 17_000_000,
            "role": "active", "model": "legacy_untagged", "latency_ms": 2.1,
        },
    ])

    # Default strict skew=False MUST still reject 4ms skew on decimated D1!
    with pytest.raises(ValueError, match="time_sync_skew_exceeded"):
        build_flywheel_dataset([s1], tmp_path / "out_strict", d9_paths=[ext_d9])

    # Adaptive skew=True via CLI MUST pass and write all 4 ZSTD Parquets
    out_ad = tmp_path / "out_adaptive"
    res = subprocess.run(
        [sys.executable, "-m", "flywheel.cli", "build-dataset",
         "--sessions", str(s1), "--d9", str(ext_d9), "--output", str(out_ad), "--adaptive-skew"],
        cwd=str(REPO_ROOT), capture_output=True, text=True,
    )
    assert res.returncode == 0, res.stderr
    m = json.loads(res.stdout)
    assert m["adaptive_skew_enabled"] is True and m["effective_max_sync_skew_ns"] >= 20_000_001
    assert m["missing_streams"] == ["imu_d5", "audio_d6"]
    assert m["observed_intervention_rate"] == 1.0
    assert m["intervention_rate_per_episode"] == 2.0
    assert m["intervention_rate_per_hour"] == 4.0  # 2 / 0.5h
    assert m["row_counts"]["decision_events"] == 2 and m["row_counts"]["operator_events"] == 52
    assert m["row_counts"]["ai_predictions"] == 3  # 1 in-session + 1 own ext + 1 legacy untagged (OTHER skipped!)

    # Verify full D3 fields in weld.parquet
    wtbl = pq.read_table(out_ad / "weld.parquet", use_threads=False)
    assert wtbl["gas_valve_on"].to_pylist() == [True]
    assert wtbl["weave_active"].to_pylist() == [True]
    assert wtbl["weave_amplitude_mm"].to_pylist() == [2.75]
    assert wtbl["req_current_a"].to_pylist() == [195.0]
    assert wtbl["req_voltage_v"].to_pylist() == [22.5]
    assert wtbl["req_wire_feed_mm_min"].to_pylist() == [6500.0]

    # Verify full D9 fields in ai_predictions.parquet + SHA-256 + ZSTD
    d9_info = m["artifacts"]["ai_predictions"]
    d9_fp = out_ad / d9_info["filename"]
    assert hashlib.sha256(d9_fp.read_bytes()).hexdigest() == d9_info["sha256"]
    assert pq.ParquetFile(d9_fp).metadata.row_group(0).column(0).compression.upper() == "ZSTD"
    d9tbl = pq.read_table(d9_fp, use_threads=False)
    assert d9tbl["session_id"].to_pylist() == ["sess_dp_e2e", "sess_dp_e2e", ""]
    assert d9tbl["model"].to_pylist() == ["icp_6d", "canary_m", "legacy_untagged"]
    assert d9tbl["delta_mm"].to_pylist()[1] == 1.25 and d9tbl["ood_energy_score"].to_pylist()[1] == 2.3

    # Adaptive skew MUST still reject wall-clock timestamps far outside session bounds!
    _write_jsonl(s1 / "weld_process.jsonl", [{
        "schema_version": "weld-d3/0.1", "ts_ns": 1_732_400_000_000_000_000, "seq": 1,
        "state": "IDLE", "fault_code": "NONE", "arc_on": False, "dry_run": False,
        "requested": {"travel_speed_mm_s": 0.0}, "measured": {"current_a": 0.0, "voltage_v": 0.0, "wire_feed_mm_min": 0.0},
    }])
    with pytest.raises(ValueError, match="time_sync_skew_exceeded"):
        build_flywheel_dataset([s1], tmp_path / "out_wall", adaptive_skew=True)

    # DP-07 negative: malformed gas_valve_on & negative weave_amplitude_mm
    _write_jsonl(s1 / "weld_process.jsonl", [{
        "schema_version": "weld-d3/0.1", "ts_ns": start_ns + 1_000, "seq": 1,
        "state": "IDLE", "fault_code": "NONE", "arc_on": False, "dry_run": False, "gas_valve_on": "yes",
        "requested": {"travel_speed_mm_s": 0.0}, "measured": {"current_a": 0.0, "voltage_v": 0.0, "wire_feed_mm_min": 0.0},
    }])
    with pytest.raises(ValueError, match="corrupt_d3_record"):
        build_flywheel_dataset([s1], tmp_path / "out_bad_d3_1", adaptive_skew=True)

    _write_jsonl(s1 / "weld_process.jsonl", [{
        "schema_version": "weld-d3/0.1", "ts_ns": start_ns + 1_000, "seq": 1,
        "state": "IDLE", "fault_code": "NONE", "arc_on": False, "dry_run": False, "weave_amplitude_mm": -1.0,
        "requested": {"travel_speed_mm_s": 0.0}, "measured": {"current_a": 0.0, "voltage_v": 0.0, "wire_feed_mm_min": 0.0},
    }])
    with pytest.raises(ValueError, match="corrupt_d3_values"):
        build_flywheel_dataset([s1], tmp_path / "out_bad_d3_2", adaptive_skew=True)


def test_major1_real_joint_state_logger_shedding_scenarios_and_minor_negatives(tmp_path: Path):
    start_ns = 40_000_000_000
    step_ns = 1_000_000

    # Scenario A (recovered mid-session shedding): d1_shedding_active=False at close, dropped_d1_records > 0
    s_rec = _base_session(tmp_path / "rec", "sess_shed_rec", start_ns, start_ns + 500_000_000)
    d1_ts_rec = [start_ns + i * step_ns for i in range(5)] + [start_ns + 400_000_000 + i * step_ns for i in range(5)]
    _write_jsonl(s_rec / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": k + 1, "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    } for k, ts in enumerate(d1_ts_rec)])
    (s_rec / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "sess_shed_rec",
        "d1_chunk_count": 1, "d1_chunk_files": ["joint_states.jsonl"],
        "d1_shedding_active": False, "dropped_d1_records": 395,
    }), encoding="utf-8")
    _write_jsonl(s_rec / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns + 200_000_000,
        "session_id": "sess_shed_rec", "event": "operator_intervention", "action": "jog_override", "reason": "gap",
    }])
    m_rec = build_flywheel_dataset([s_rec], tmp_path / "out_rec", adaptive_skew=True)
    assert m_rec["row_counts"]["interventions"] == 1

    # Scenario B (tail shedding persisted until close): d1_shedding_active=True, events occur in (d1_ts[-1], ended_ts_ns]
    s_tail = _base_session(tmp_path / "tail", "sess_shed_tail", start_ns, start_ns + 900_000_000)
    _write_jsonl(s_tail / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns + i * step_ns, "seq": i + 1,
        "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    } for i in range(5)])
    (s_tail / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "sess_shed_tail",
        "d1_chunk_count": 1, "d1_chunk_files": ["joint_states.jsonl"],
        "d1_shedding_active": True, "dropped_d1_records": 895,
    }), encoding="utf-8")
    _write_jsonl(s_tail / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns + 750_000_000,
        "session_id": "sess_shed_tail", "event": "operator_accept", "action": "ok", "reason": "tail_ok",
    }])
    _write_jsonl(s_tail / "safety_events.jsonl", [{
        "schema_version": "safety-event/1.0", "ts_ns": start_ns + 850_000_000,
        "session_id": "sess_shed_tail", "violation": "ESTOP",
    }])
    m_tail = build_flywheel_dataset([s_tail], tmp_path / "out_tail", adaptive_skew=True)
    assert m_tail["row_counts"]["safety_events"] == 1 and m_tail["row_counts"]["operator_events"] == 1

    # Tail shedding MUST still reject events strictly beyond ended_ts_ns (and wall-clock epoch) fail-closed!
    _write_jsonl(s_tail / "safety_events.jsonl", [{
        "schema_version": "safety-event/1.0", "ts_ns": start_ns + 950_000_000,
        "session_id": "sess_shed_tail", "violation": "OUT_OF_SESSION",
    }])
    with pytest.raises(ValueError, match="time_sync_skew_exceeded"):
        build_flywheel_dataset([s_tail], tmp_path / "out_tail_past", adaptive_skew=True)

    # MINOR-1 negatives: non-3-digit padded part name & d1_chunk_count mismatch
    s_pad = _base_session(tmp_path / "pad", "sess_pad", start_ns, start_ns + 10 * step_ns)
    _write_jsonl(s_pad / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns, "seq": 1, "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    _write_jsonl(s_pad / "joint_states.part1.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns + step_ns, "seq": 2, "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    _write_jsonl(s_pad / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns, "session_id": "sess_pad", "event": "operator_accept", "action": "ok", "reason": "ok",
    }])
    with pytest.raises(ValueError, match="corrupt_d1_chunk_name"):
        build_flywheel_dataset([s_pad], tmp_path / "out_pad")

    s_cc = _base_session(tmp_path / "cc", "sess_cc", start_ns, start_ns + 10 * step_ns)
    _write_jsonl(s_cc / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.2", "ts_ns": start_ns, "seq": 1, "active_joints": 6, "joint_kind_mask11": 0,
        "q": [0.0] * 6, "qd": [0.0] * 6, "cmd_q": [0.0] * 6, "safety_verdict": 0, "violation_code": 0,
    }])
    (s_cc / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": "sess_cc", "d1_chunk_count": 2,
    }), encoding="utf-8")
    _write_jsonl(s_cc / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns, "session_id": "sess_cc", "event": "operator_accept", "action": "ok", "reason": "ok",
    }])
    with pytest.raises(ValueError, match="corrupt_d1_chunk_manifest"):
        build_flywheel_dataset([s_cc], tmp_path / "out_cc")

    # MINOR-2 negative: 0.1 active_joints=5 without q11 MUST reject non-zero trailing q[5]
    s_zt = _base_session(tmp_path / "zt", "sess_zt", start_ns, start_ns + 10 * step_ns)
    _write_jsonl(s_zt / "joint_states.jsonl", [{
        "schema_version": "joint-state-d1/0.1", "ts_ns": start_ns, "seq": 1, "num_joints": 6,
        "active_joints": 5, "joint_kind_mask11": 0b00111,
        "q": [0.1, 0.2, 0.3, 0.4, 0.5, 0.99], "qd": [0.0] * 6, "cmd_q": [0.1, 0.2, 0.3, 0.4, 0.5, 0.0],
        "safety_verdict": 0, "violation_code": 0,
    }])
    _write_jsonl(s_zt / "operator_events.jsonl", [{
        "schema_version": "operator-event/1.0", "ts_ns": start_ns, "session_id": "sess_zt", "event": "operator_accept", "action": "ok", "reason": "ok",
    }])
    with pytest.raises(ValueError, match="corrupt_d1_arrays"):
        build_flywheel_dataset([s_zt], tmp_path / "out_zt")

