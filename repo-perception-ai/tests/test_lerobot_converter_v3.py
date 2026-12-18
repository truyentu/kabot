"""V6-U2B pytest suite: LeRobotDataset v3.0 converter, ffv1 gray12le/h264 roundtrip, 4-stage filter & gate."""
from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pytest
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel import (
    assign_deterministic_split,
    decode_video_frames,
    dequantize_depth_log12,
    evaluate_lerobot_dataset_gate,
    export_lerobot_v3_dataset,
    quantize_depth_log12,
)


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        for r in rows:
            fh.write(json.dumps(r) + "\n")


def _find_sids_for_split(target_split: str, count: int, prefix: str = "sess_v3") -> list[str]:
    out: list[str] = []
    i = 0
    while len(out) < count:
        cand = f"{prefix}_{i:04d}"
        if assign_deterministic_split(cand) == target_split:
            out.append(cand)
        i += 1
    return out


def _make_rich_session(
    root: Path,
    sid: str,
    *,
    active_joints: int = 6,
    joint_kind_mask11: int = 0,
    d1_schema: str = "joint-state-d1/0.2",
    n_d1: int = 400,
    start_ns: int = 50_000_000_000,
    step_ns: int = 1_000_000,
    split_chunks: bool = False,
    with_d2: str = "",  # "", "jsonl", "parquet"
    d2_force_base: float = 1.0,
    d2_force_amp: float = 0.5,
    d2_status: str = "OK",
    d2_status_flags: int = 0,
    with_d3: bool = True,
    with_d4: bool = False,
    with_mcap_archival: bool = False,
    with_d10: bool = False,
    d1_reject_at: int = -1,
    d8_bead_verdict: str = "",
    ood_score: float = 1.2,
    n_accept: int = 10,
    n_interventions: int = 0,
    stationary_slice: tuple[int, int] | None = None,
    contact_slice: tuple[int, int] | None = None,
    shedding_hole: tuple[int, int] | None = None,
    cam_fps: int = 30,
    cam_latency_ms: float = 0.0,
    cam_h: int = 32,
    cam_w: int = 48,
) -> Path:
    sdir = root / "sessions" / sid
    sdir.mkdir(parents=True, exist_ok=True)
    end_ns = start_ns + (n_d1 - 1) * step_ns
    (sdir / "meta.json").write_text(json.dumps({
        "schema_version": "session/1.0", "session_id": sid, "status": "closed",
        "started_ts_ns": start_ns, "ended_ts_ns": end_ns, "robot_package": "kr10_ndof",
    }), encoding="utf-8")
    (sdir / "summary.json").write_text(json.dumps({
        "schema_version": "summary/1.0", "session_id": sid,
        "started_ts_ns": start_ns, "ended_ts_ns": end_ns,
    }), encoding="utf-8")

    # D1 rows
    d1_rows: list[dict] = []
    q_cur = [0.0] * active_joints
    for i in range(n_d1):
        if shedding_hole is not None and shedding_hole[0] <= i < shedding_hole[1]:
            continue
        ts = start_ns + i * step_ns
        if stationary_slice is not None and stationary_slice[0] <= i < stationary_slice[1]:
            q_val = list(q_cur)
        else:
            q_val = [round(0.002 * i + 0.05 * j, 6) for j in range(active_joints)]
            q_cur = q_val
        qd_val = [0.2 + 0.01 * j for j in range(active_joints)]
        cmd_val = [round(v + 0.01, 6) for v in q_val]
        verd = 2 if (d1_reject_at >= 0 and i == d1_reject_at) else 0
        if d1_schema == "joint-state-d1/0.2":
            rec = {
                "schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": i + 1,
                "active_joints": active_joints, "joint_kind_mask11": joint_kind_mask11,
                "q": q_val, "qd": qd_val, "cmd_q": cmd_val,
                "safety_verdict": verd, "violation_code": 7 if verd >= 2 else 0,
            }
        else:
            q6 = (q_val + [0.0] * 6)[:6]
            qd6 = (qd_val + [0.0] * 6)[:6]
            cmd6 = (cmd_val + [0.0] * 6)[:6]
            rec = {
                "schema_version": "joint-state-d1/0.1", "ts_ns": ts, "seq": i + 1,
                "num_joints": 6, "active_joints": active_joints, "joint_kind_mask11": joint_kind_mask11,
                "q": q6, "qd": qd6, "cmd_q": cmd6,
                "q11": q_val + [0.0] * (11 - active_joints),
                "qd11": qd_val + [0.0] * (11 - active_joints),
                "cmd_q11": cmd_val + [0.0] * (11 - active_joints),
                "safety_verdict": verd, "violation_code": 7 if verd >= 2 else 0,
            }
        d1_rows.append(rec)

    if split_chunks and len(d1_rows) >= 6:
        mid = len(d1_rows) // 2
        _write_jsonl(sdir / "joint_states.jsonl", d1_rows[:mid])
        _write_jsonl(sdir / "joint_states.part001.jsonl", d1_rows[mid:])
        chunk_files = ["joint_states.jsonl", "joint_states.part001.jsonl"]
    else:
        _write_jsonl(sdir / "joint_states.jsonl", d1_rows)
        chunk_files = ["joint_states.jsonl"]

    dropped = (shedding_hole[1] - shedding_hole[0]) if shedding_hole is not None else 0
    (sdir / "dataplane_health.json").write_text(json.dumps({
        "schema_version": "dataplane-health/0.1", "session_id": sid,
        "d1_chunk_count": len(chunk_files), "d1_chunk_files": chunk_files,
        "d1_records_written": len(d1_rows), "d1_records_decimated": 0,
        "dropped_d1_records": dropped, "d1_shedding_active": False,
    }), encoding="utf-8")

    # D3 weld
    if with_d3:
        _write_jsonl(sdir / "weld_process.jsonl", [{
            "schema_version": "weld-d3/0.1", "ts_ns": d1_rows[0]["ts_ns"], "seq": 1,
            "state": "ARC_ACTIVE", "fault_code": "NONE", "arc_on": True, "gas_valve_on": True,
            "weave_active": True, "dry_run": False, "weave_amplitude_mm": 2.5,
            "requested": {"travel_speed_mm_s": 12.0, "current_a": 180.0, "voltage_v": 21.0, "wire_feed_mm_min": 6000.0},
            "measured": {"current_a": 179.5, "voltage_v": 20.9, "wire_feed_mm_min": 5990.0},
        }])

    # D7 operator events
    d7: list[dict] = []
    for k in range(n_accept):
        d7.append({
            "schema_version": "operator-event/1.0", "ts_ns": d1_rows[min(k, len(d1_rows) - 1)]["ts_ns"],
            "session_id": sid, "event": "operator_accept", "action": "ok", "reason": "ok",
        })
    for k in range(n_interventions):
        d7.append({
            "schema_version": "operator-event/1.0", "ts_ns": d1_rows[min(len(d1_rows) // 2 + k, len(d1_rows) - 1)]["ts_ns"],
            "session_id": sid, "event": "operator_intervention", "action": "jog_override", "reason": "trim",
        })
    d7.sort(key=lambda r: r["ts_ns"])
    _write_jsonl(sdir / "operator_events.jsonl", d7)

    # D8 UI events
    d8 = [{"schema_version": "ui-event/1.0", "ts_ns": d1_rows[0]["ts_ns"], "session_id": sid, "event": "template_loaded", "template_sha256": "a" * 64}]
    if d8_bead_verdict:
        d8.append({"schema_version": "ui-event/1.0", "ts_ns": d1_rows[-1]["ts_ns"], "session_id": sid, "event": "bead_qa", "bead_qa_verdict": d8_bead_verdict})
    _write_jsonl(sdir / "ui_events.jsonl", d8)

    # D9 AI predictions
    _write_jsonl(sdir / "ai_predictions.jsonl", [{
        "schema_version": "ai-d9/0.1", "ts_ns": d1_rows[0]["ts_ns"], "session_id": sid,
        "role": "shadow_canary", "model": "dp3_v1", "ood_energy_score": ood_score,
    }])

    # D10 safety
    if with_d10:
        _write_jsonl(sdir / "safety_events.jsonl", [{
            "schema_version": "safety-event/1.0", "ts_ns": d1_rows[len(d1_rows) // 2]["ts_ns"],
            "session_id": sid, "event": "RT_VERDICT_REJECT", "violation": "JOINT_VEL",
        }])

    # Optional D2 Force/Torque
    if with_d2:
        d2_ts: list[int] = []
        d2_rows_j: list[dict] = []
        fx_l, fy_l, fz_l, tx_l, ty_l, tz_l, st_l, sf_l = [], [], [], [], [], [], [], []
        for i, rec in enumerate(d1_rows):
            ts = rec["ts_ns"]
            orig_i = (ts - start_ns) // step_ns
            if contact_slice is not None and contact_slice[0] <= orig_i < contact_slice[1]:
                fz = 12.0  # > 3.0 N contact exemption
            else:
                fz = d2_force_base + d2_force_amp * np.sin(0.15 * i)
            fx, fy, fz_v, tx, ty, tz = 0.1, -0.1, float(fz), 0.02, -0.02, 0.01
            d2_ts.append(ts)
            fx_l.append(fx); fy_l.append(fy); fz_l.append(fz_v)
            tx_l.append(tx); ty_l.append(ty); tz_l.append(tz)
            st_l.append(d2_status); sf_l.append(d2_status_flags)
            d2_rows_j.append({
                "schema_version": "ft-wrench-d2/0.1", "ts_ns": ts,
                "wrench_tcp_comp_n_nm": [fx, fy, fz_v, tx, ty, tz],
                "status": d2_status, "status_flags": d2_status_flags,
            })
        if with_d2 == "jsonl":
            _write_jsonl(sdir / "force_d2.jsonl", d2_rows_j)
        elif with_d2 == "parquet":
            pq.write_table(pa.table({
                "ts_ns": pa.array(d2_ts, type=pa.int64()),
                "fx": fx_l, "fy": fy_l, "fz": fz_l, "tx": tx_l, "ty": ty_l, "tz": tz_l,
                "status": st_l, "status_flags": pa.array(sf_l, type=pa.int64()),
            }), sdir / "wrench_ft.parquet", compression="zstd")

    # Optional D4 Camera RGB-D (PNG 16UC1 depth + PNG/NPY RGB)
    if with_d4:
        cam_dir = sdir / "camera_d4"
        cam_dir.mkdir(parents=True, exist_ok=True)
        cam_dt = int(round(1e9 / cam_fps))
        lat_ns = int(round(cam_latency_ms * 1e6))
        man_rows: list[dict] = []
        t_first, t_last = d1_rows[0]["ts_ns"], d1_rows[-1]["ts_ns"]
        n_cam = max(2, int((t_last - t_first) // cam_dt) + 1)
        for ci in range(n_cam):
            cts = t_first + ci * cam_dt + lat_ns
            # Wrist RGB (.png): color encodes frame index ci in R channel
            rgb = np.zeros((cam_h, cam_w, 3), dtype=np.uint8)
            rgb[:, :, 0] = min(255, 20 + ci * 12)
            rgb[:, :, 1] = 100
            rgb[:, :, 2] = 60
            rgb_rel = f"camera_d4/wrist_rgb_{ci:04d}.png"
            Image.fromarray(rgb, mode="RGB").save(sdir / rgb_rel)
            man_rows.append({"schema_version": "camera-d4/0.1", "ts_ns": cts, "camera": "wrist", "modality": "rgb", "path": rgb_rel})

            # Front RGB (.npy)
            frgb = np.full((cam_h, cam_w, 3), 80, dtype=np.uint8)
            frgb[:, :, 2] = min(255, 30 + ci * 10)
            frgb_rel = f"camera_d4/front_rgb_{ci:04d}.npy"
            np.save(sdir / frgb_rel, frgb)
            man_rows.append({"schema_version": "camera-d4/0.1", "ts_ns": cts, "camera": "front", "modality": "rgb", "path": frgb_rel})

            # Wrist Depth (.png 16UC1 in 0.1 mm units = depth_scale_m=0.0001 -> exact 0.5000 m = 5000!)
            depth_u16 = np.full((cam_h, cam_w), 5000, dtype=np.uint16)  # 0.5000 m
            depth_u16[0, 0] = 0       # invalid sensor pixel
            depth_u16[1, :] = 1500    # 0.1500 m (d_min)
            depth_u16[2, :] = 25000   # 2.5000 m (d_max)
            depth_u16[3, :] = 5000 + ci * 100  # 0.50 m + 1 cm * ci
            dep_rel = f"camera_d4/wrist_depth_{ci:04d}.png"
            Image.fromarray(depth_u16).save(sdir / dep_rel)
            man_rows.append({"schema_version": "camera-d4/0.1", "ts_ns": cts, "camera": "wrist", "modality": "depth", "path": dep_rel, "depth_scale_m": 0.0001})
        man_rows.sort(key=lambda r: r["ts_ns"])
        _write_jsonl(sdir / "camera_d4_manifest.jsonl", man_rows)
        if with_mcap_archival:
            (sdir / "camera.mcap").write_bytes(b"MCAP0_ARCHIVE_PLACEHOLDER_RAW_16UC1")
    return sdir


def test_depth_log12_quantization_accuracy_and_real_video_roundtrip(tmp_path: Path):
    # 1) Verify ~0.34 mm resolution @ 0.5 m (max error <= 0.18 mm << 0.5 mm welding tolerance)
    z_grid = np.linspace(0.49, 0.51, 2001, dtype=np.float64).reshape(1, -1)
    codes = quantize_depth_log12(z_grid, 0.15, 2.50)
    rec = dequantize_depth_log12(codes, 0.15, 2.50)
    max_err_mm = float(np.max(np.abs(rec - z_grid))) * 1000.0
    uniq_vals = np.unique(rec)
    step_mm = float(np.median(np.diff(uniq_vals))) * 1000.0
    assert 0.33 <= step_mm <= 0.36, f"Expected ~0.3436 mm step at 0.5 m, got {step_mm:.4f} mm"
    assert max_err_mm <= 0.18, f"Max roundtrip error {max_err_mm:.4f} mm > 0.18 mm"

    # Invalid / NaN / 0 pixels map strictly to code 0 -> 0.0 m (never fake 0.15 m obstacle)
    special = np.array([[0.0, -0.5, float("nan"), 0.15, 0.50, 2.50]], dtype=np.float64)
    sc = quantize_depth_log12(special)
    assert sc[0, 0] == 0 and sc[0, 1] == 0 and sc[0, 2] == 0 and sc[0, 3] == 1 and sc[0, 5] == 4095
    sr = dequantize_depth_log12(sc)
    assert sr[0, 0] == 0.0 and sr[0, 1] == 0.0 and sr[0, 2] == 0.0
    assert abs(float(sr[0, 4]) - 0.50) * 1000.0 <= 0.18

    # 2) Full real ffv1 gray12le (.mkv) & libx264 yuv420p (.mp4) export + decode roundtrip
    train_sid = _find_sids_for_split("train", 1, "vid")[0]
    s1 = _make_rich_session(
        tmp_path, train_sid, active_joints=6, n_d1=350, with_d2="jsonl",
        with_d4=True, with_mcap_archival=True, cam_fps=30, cam_h=32, cam_w=48,
    )
    out = tmp_path / "lerobot_vid_v3"
    prov = export_lerobot_v3_dataset([s1], out, fps=30, task_description="weld_seam_approach")

    info = json.loads((out / "meta/info.json").read_text(encoding="utf-8"))
    assert info["codebase_version"] == "v3.0" and info["fps"] == 30
    assert info["grc_metadata"]["depth_range_m"] == [0.15, 2.50]
    assert info["features"]["observation.images.wrist_depth"]["info"]["video.codec"] == "ffv1"
    assert info["features"]["observation.images.wrist_depth"]["info"]["video.pix_fmt"] == "gray12le"
    assert info["features"]["observation.images.wrist_depth"]["info"]["video.is_depth_map"] is True
    assert info["features"]["observation.images.wrist"]["info"]["video.codec"] == "h264"
    assert info["features"]["observation.images.wrist"]["info"]["video.pix_fmt"] == "yuv420p"
    assert "camera_d4" not in prov["missing_streams"] and "force_d2" not in prov["missing_streams"]

    # Decode real ffv1 gray12le depth video and verify BIT-EXACT lossless roundtrip & <= 0.18 mm accuracy
    depth_mkv = out / "videos/observation.images.wrist_depth/chunk-000/file-000.mkv"
    rgb_mp4 = out / "videos/observation.images.wrist/chunk-000/file-000.mp4"
    assert depth_mkv.is_file() and rgb_mp4.is_file()
    dec_depth_codes = decode_video_frames(depth_mkv, width=48, height=32, is_depth=True)
    dec_rgb = decode_video_frames(rgb_mp4, width=48, height=32, is_depth=False)
    n_frames = info["total_frames"]
    assert dec_depth_codes.shape == (n_frames, 32, 48) and dec_rgb.shape == (n_frames, 32, 48, 3)

    # Check exact lossless values on frame 0: (0,0)=0 invalid, row 1=0.15m (code 1), row 2=2.50m (code 4095), row 4=0.50m
    dec_m = dequantize_depth_log12(dec_depth_codes, 0.15, 2.50)
    assert int(dec_depth_codes[0, 0, 0]) == 0 and float(dec_m[0, 0, 0]) == 0.0
    assert int(dec_depth_codes[0, 1, 10]) == 1 and pytest.approx(float(dec_m[0, 1, 10]), abs=1e-4) == 0.15
    assert int(dec_depth_codes[0, 2, 10]) == 4095 and pytest.approx(float(dec_m[0, 2, 10]), abs=1e-4) == 2.50
    assert abs(float(dec_m[0, 4, 10]) - 0.50) * 1000.0 <= 0.18
    # Verify RGB color channel survived libx264 cleanly
    assert abs(float(np.mean(dec_rgb[0, :, :, 1])) - 100.0) <= 5.0
    # Verify raw_mcap_sha256 preserved in episode metadata
    ep_tbl = pq.read_table(out / "meta/episodes/chunk-000/file-000.parquet", use_threads=False)
    assert ep_tbl["raw_mcap_sha256"].to_pylist()[0] == hashlib.sha256(b"MCAP0_ARCHIVE_PLACEHOLDER_RAW_16UC1").hexdigest()


def test_ndof11_multichunk_information_hiding_latency_matching_and_relative_action(tmp_path: Path):
    sids = _find_sids_for_split("train", 2, "ndof11")
    mask11 = 0b00111000000  # 6R arm + 3 prismatic gantry + 2 rotary positioner
    s1 = _make_rich_session(
        tmp_path, sids[0], active_joints=11, joint_kind_mask11=mask11, d1_schema="joint-state-d1/0.2",
        n_d1=300, split_chunks=True, with_d2="parquet", with_d4=True, cam_fps=30, cam_latency_ms=33.333,
    )
    s2 = _make_rich_session(
        tmp_path, sids[1], active_joints=11, joint_kind_mask11=mask11, d1_schema="joint-state-d1/0.1",
        n_d1=300, start_ns=90_000_000_000, split_chunks=False, with_d2="parquet", with_d4=True, cam_fps=30, cam_latency_ms=33.333,
    )
    # External D9 file with both matching session_id and unrelated session_id (must isolate!)
    d9_ext = tmp_path / "ext_d9.jsonl"
    _write_jsonl(d9_ext, [
        {"schema_version": "ai-d9/0.1", "ts_ns": 50_050_000_000, "session_id": sids[0], "model": "smolvla", "ood_energy_score": 2.4},
        {"schema_version": "ai-d9/0.1", "ts_ns": 50_060_000_000, "session_id": "unrelated_sess", "model": "smolvla", "ood_energy_score": 99.9},
    ])

    out_rel = tmp_path / "out_rel_50hz"
    prov = export_lerobot_v3_dataset(
        [s1, s2], out_rel, fps=50, d9_paths=[d9_ext], action_mode="relative",
        camera_latency_ms=33.333, action_latency_ms=20.0, wrench_history_steps=5, wrench_history_hz=100,
    )
    info = json.loads((out_rel / "meta/info.json").read_text(encoding="utf-8"))
    assert info["fps"] == 50 and info["grc_metadata"]["active_joints"] == 11
    assert info["grc_metadata"]["joint_kind_mask11"] == mask11
    assert info["grc_metadata"]["action_mode"] == "relative"
    assert info["grc_metadata"]["information_hiding_enforced"] is True
    assert info["features"]["observation.state"]["shape"] == [11]
    assert info["features"]["observation.joint_vel"]["shape"] == [11]
    assert info["features"]["observation.weld_state"]["shape"] == [8]
    assert info["features"]["observation.wrench"]["shape"] == [6]
    assert info["features"]["observation.wrench_history"]["shape"] == [5, 6]

    # ZSTD compression verified across all 3 Parquet artifacts
    for rel_pq in ("data/chunk-000/file-000.parquet", "meta/tasks.parquet", "meta/episodes/chunk-000/file-000.parquet"):
        assert pq.ParquetFile(out_rel / rel_pq).metadata.row_group(0).column(0).compression.upper() == "ZSTD"

    dtbl = pq.read_table(out_rel / "data/chunk-000/file-000.parquet", use_threads=False)
    # Relative action with action_latency_ms=20 ms: q moves +0.002/ms -> +0.04 in 20 ms, cmd = q + 0.01 -> action = +0.05!
    acts = np.array(dtbl["action"].to_pylist(), dtype=np.float64)
    assert np.allclose(acts[0], 0.05, atol=1e-3), f"Expected relative latency-matched action ~0.05, got {acts[0]}"
    # Unrelated D9 99.9 MUST NOT leak into sids[0]
    oods = np.array(dtbl["ood_energy_score"].to_pylist(), dtype=np.float64)
    assert float(np.max(oods)) <= 2.5

    # Verify stats.json has all 10 keys (including q01..q99) for 11-DOF
    stats = json.loads((out_rel / "meta/stats.json").read_text(encoding="utf-8"))
    for fk in ("observation.state", "action", "observation.joint_vel", "observation.weld_state", "observation.wrench"):
        assert set(("min", "max", "mean", "std", "count", "q01", "q10", "q50", "q90", "q99")).issubset(stats[fk])
    assert len(stats["observation.state"]["q99"]) == 11

    # Verify gate PASS on this valid dataset
    rep = evaluate_lerobot_dataset_gate(out_rel, tmp_path / "gate_11dof.json")
    assert rep["dataset_gate_passed"] is True and rep["quarantine_isolation_valid"] is True and rep["artifacts_sha256_valid"] is True
    assert prov["episode_count"] == 2


def test_four_stage_filter_quarantine_noop_contact_3sigma_and_shedding_split(tmp_path: Path):
    # 4 clean expert demos (force std ~ 0.35 N) + 1 bad 3-sigma force demo (force std ~ 18 N)
    # + 1 FT SATURATED demo + 1 D10 Safety Quarantine demo + 1 D8 REJECT_DEFECT demo
    clean_sids = _find_sids_for_split("train", 4, "exp")
    other_sids = _find_sids_for_split("train", 4, "bad")
    s_clean = [
        _make_rich_session(
            tmp_path, clean_sids[k], n_d1=300, start_ns=(20 + 10 * k) * 10**9,
            with_d2="jsonl", d2_force_base=1.0, d2_force_amp=0.5 + 0.05 * k,
            # All 4 expert demos share the same 12 N contact phase; demo 0 also has stationary low-force wait (dropped) + stationary 12 N hold (exempt!)
            stationary_slice=(100, 260) if k == 0 else None,
            contact_slice=(180, 260),
            with_d4=True, cam_h=16, cam_w=16,
        ) for k in range(4)
    ]

    s_3sig = _make_rich_session(tmp_path, other_sids[0], n_d1=300, start_ns=70 * 10**9, with_d2="jsonl", d2_force_base=1.0, d2_force_amp=35.0, contact_slice=(180, 260), with_d4=True, cam_h=16, cam_w=16)
    s_sat = _make_rich_session(tmp_path, other_sids[1], n_d1=300, start_ns=80 * 10**9, with_d2="jsonl", d2_status="SATURATED", with_d4=True, cam_h=16, cam_w=16)
    s_d10 = _make_rich_session(tmp_path, other_sids[2], n_d1=300, start_ns=90 * 10**9, with_d2="jsonl", with_d10=True, d2_force_base=400.0, with_d4=True, cam_h=16, cam_w=16)
    s_def = _make_rich_session(tmp_path, other_sids[3], n_d1=300, start_ns=100 * 10**9, with_d2="jsonl", d8_bead_verdict="REJECT_DEFECT", with_d4=True, cam_h=16, cam_w=16)

    all_sessions = s_clean + [s_3sig, s_sat, s_d10, s_def]
    out_a = tmp_path / "out_4stage_a"
    out_b = tmp_path / "out_4stage_b"
    prov_a = export_lerobot_v3_dataset(all_sessions, out_a, fps=30)
    prov_b = export_lerobot_v3_dataset(list(reversed(all_sessions)), out_b, fps=30)

    # Stage 4: Deterministic ordering regardless of input order
    assert (out_a / "meta/info.json").read_text(encoding="utf-8") == (out_b / "meta/info.json").read_text(encoding="utf-8")
    assert (out_a / "meta/stats.json").read_text(encoding="utf-8") == (out_b / "meta/stats.json").read_text(encoding="utf-8")

    # Stage 1 & Stage 3: Verify exact quarantine tiers & ZERO leakage into splits["train"]
    ep_tbl = pq.read_table(out_a / "meta/episodes/chunk-000/file-000.parquet", use_threads=False)
    by_sid = {r["session_id"]: r for r in ep_tbl.to_pylist()}
    for csid in clean_sids:
        assert by_sid[csid]["episode_tier"] == "clean" and by_sid[csid]["split"] == "train"
    assert by_sid[other_sids[0]]["episode_tier"] == "quarantine_force_anomaly" and by_sid[other_sids[0]]["force_anomaly_reason"] == "force_std_gt_3sigma"
    assert by_sid[other_sids[1]]["episode_tier"] == "quarantine_force_anomaly" and by_sid[other_sids[1]]["force_anomaly_reason"] == "ft_status_fault"
    assert by_sid[other_sids[2]]["episode_tier"] == "quarantine_safety" and by_sid[other_sids[2]]["split"] == "quarantine"
    assert by_sid[other_sids[3]]["episode_tier"] == "quarantine_defect" and by_sid[other_sids[3]]["split"] == "quarantine"
    assert set(prov_a["splits"]["train"]) == set(clean_sids)
    assert set(prov_a["splits"]["quarantine"]) == set(other_sids)

    # Stats computed ONLY on clean frames -> 400 N spike inside s_d10 MUST NOT pollute observation.wrench max!
    stats = json.loads((out_a / "meta/stats.json").read_text(encoding="utf-8"))
    assert prov_a["stats_source"] == "non_quarantine"
    assert stats["observation.wrench"]["max"][2] < 20.0

    # Stage 2: Force-Aware No-Op dropped stationary low-force frames AND kept stationary 12 N contact frames!
    assert prov_a["filter_summary"]["noop_frames_dropped"] >= 1
    assert prov_a["filter_summary"]["noop_contact_exempt_frames"] >= 1
    # Video frame count MUST still match Parquet total_frames 1:1 after No-Op dropping!
    info = json.loads((out_a / "meta/info.json").read_text(encoding="utf-8"))
    dec_d = decode_video_frames(out_a / "videos/observation.images.wrist_depth/chunk-000/file-000.mkv", 16, 16, is_depth=True)
    assert dec_d.shape[0] == info["total_frames"]

    # Disk-shedding hole segmentation with adaptive_skew=True -> splits into 2 clean sub-episodes
    shed_sid = _find_sids_for_split("train", 1, "shed")[0]
    s_shed = _make_rich_session(tmp_path, shed_sid, n_d1=600, shedding_hole=(200, 400))
    out_shed = tmp_path / "out_shed"
    p_shed = export_lerobot_v3_dataset([s_shed], out_shed, fps=15, adaptive_skew=True)
    assert p_shed["episode_count"] == 2 and p_shed["session_count"] == 1


def test_dataset_gate_negatives_and_cli_export_lerobot_v3(tmp_path: Path):
    sids = _find_sids_for_split("train", 2, "gate")
    s1 = _make_rich_session(tmp_path, sids[0], n_d1=200, ood_score=1.0, n_accept=10, n_interventions=0)
    s2 = _make_rich_session(tmp_path, sids[1], n_d1=200, start_ns=80 * 10**9, with_d10=True, ood_score=1.0)
    out = tmp_path / "ds_gate"
    # Run via CLI with --gate-report (1/2 quarantined = 0.50 > default 0.25 -> exit code 2!)
    res_fail = subprocess.run(
        [sys.executable, "-m", "flywheel.cli", "export-lerobot-v3", "--sessions", str(s1), str(s2), "--output", str(out), "--gate-report", str(tmp_path / "cli_gate_fail.json")],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
    )
    assert res_fail.returncode == 2
    gfail = json.loads((tmp_path / "cli_gate_fail.json").read_text(encoding="utf-8"))
    assert gfail["dataset_gate_passed"] is False and "quarantine_ratio_exceeded" in gfail["failure_reasons"]

    # Passing gate via CLI on clean session
    out_ok = tmp_path / "ds_gate_ok"
    res_ok = subprocess.run(
        [sys.executable, "-m", "flywheel.cli", "export-lerobot-v3", "--sessions", str(s1), "--output", str(out_ok), "--fps", "15", "--gate-report", str(tmp_path / "cli_gate_ok.json")],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
    )
    assert res_ok.returncode == 0, res_ok.stderr
    gok = json.loads((tmp_path / "cli_gate_ok.json").read_text(encoding="utf-8"))
    assert gok["dataset_gate_passed"] is True
    body = {k: v for k, v in gok.items() if k != "report_sha256"}
    assert gok["report_sha256"] == hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()

    # Negative 1: High OOD Energy Score triggers gate failure
    s_ood = _make_rich_session(tmp_path, "sess_ood_high", n_d1=200, ood_score=9.5)
    out_ood = tmp_path / "ds_ood"
    export_lerobot_v3_dataset([s_ood], out_ood, fps=30, ood_energy_threshold=5.0)
    rep_ood = evaluate_lerobot_dataset_gate(out_ood, tmp_path / "rep_ood.json", min_train_episodes=0, ood_energy_threshold=5.0, max_ood_trigger_rate=0.30)
    assert rep_ood["dataset_gate_passed"] is False and "ood_trigger_rate_exceeded" in rep_ood["failure_reasons"]

    # Negative 2: Tamper splits["train"] to include quarantined episode -> quarantine_leak_in_train
    info_p = out / "meta/info.json"
    info_doc = json.loads(info_p.read_text(encoding="utf-8"))
    info_doc["splits"]["train"] = "0:2"
    info_p.write_text(json.dumps(info_doc, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    # Update info sha so we specifically test quarantine isolation check (not only sha mismatch)
    prov_p = out / "dataset_provenance.json"
    prov_doc = json.loads(prov_p.read_text(encoding="utf-8"))
    prov_doc["artifacts"]["info"]["sha256"] = hashlib.sha256(info_p.read_bytes()).hexdigest()
    prov_p.write_text(json.dumps(prov_doc, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rep_leak = evaluate_lerobot_dataset_gate(out, tmp_path / "rep_leak.json", max_quarantine_ratio=1.0)
    assert rep_leak["dataset_gate_passed"] is False and rep_leak["quarantine_isolation_valid"] is False
    assert "quarantine_leak_in_train" in rep_leak["failure_reasons"]

    # Negative 3: Tamper Parquet bytes -> sha256_mismatch
    data_p = out_ok / "data/chunk-000/file-000.parquet"
    data_p.write_bytes(data_p.read_bytes() + b"\x00")
    rep_sha = evaluate_lerobot_dataset_gate(out_ok, tmp_path / "rep_sha.json")
    assert rep_sha["dataset_gate_passed"] is False and rep_sha["artifacts_sha256_valid"] is False


def test_converter_fail_closed_negatives_and_mcap_hook(tmp_path: Path):
    # 1) camera.mcap without mcap_reader or manifest -> explicit fail-closed
    s_mcap = _make_rich_session(tmp_path, "sess_mcap_only", n_d1=120)
    (s_mcap / "camera.mcap").write_bytes(b"FAKE_MCAP_BINARY")
    out_mcap = tmp_path / "out_mcap_fail"
    with pytest.raises(ValueError, match="mcap_decoder_unavailable"):
        export_lerobot_v3_dataset([s_mcap], out_mcap)
    assert not out_mcap.exists()

    # 2) camera.mcap WITH injected mcap_reader hook -> succeeds cleanly!
    def _mock_mcap_reader(p: Path) -> list[dict]:
        assert p.name == "camera.mcap"
        rows = []
        for k in range(5):
            ts = 50_000_000_000 + k * 33_333_333
            rows.append({"ts_ns": ts, "camera": "wrist", "modality": "rgb", "frame": np.full((16, 16, 3), 120, dtype=np.uint8)})
            rows.append({"ts_ns": ts, "camera": "wrist", "modality": "depth", "frame": np.full((16, 16), 0.50, dtype=np.float64)})
        return rows

    out_mcap_ok = tmp_path / "out_mcap_ok"
    p_mcap = export_lerobot_v3_dataset([s_mcap], out_mcap_ok, fps=30, mcap_reader=_mock_mcap_reader)
    assert p_mcap["total_frames"] >= 2 and (out_mcap_ok / "videos/observation.images.wrist_depth/chunk-000/file-000.mkv").is_file()

    # 3) Path escape in camera_d4_manifest.jsonl -> fail-closed
    s_esc = _make_rich_session(tmp_path, "sess_esc", n_d1=100)
    _write_jsonl(s_esc / "camera_d4_manifest.jsonl", [
        {"schema_version": "camera-d4/0.1", "ts_ns": 50_000_000_000, "camera": "wrist", "modality": "rgb", "path": "../evil.png"},
    ])
    with pytest.raises(ValueError, match="invalid_d4_frame_path"):
        export_lerobot_v3_dataset([s_esc], tmp_path / "out_esc")

    # 4) 8-bit PNG depth (not 16UC1) -> fail-closed
    s_d8bit = _make_rich_session(tmp_path, "sess_d8bit", n_d1=100)
    Image.fromarray(np.full((16, 16), 100, dtype=np.uint8), mode="L").save(s_d8bit / "bad_depth.png")
    _write_jsonl(s_d8bit / "camera_d4_manifest.jsonl", [
        {"schema_version": "camera-d4/0.1", "ts_ns": 50_000_000_000, "camera": "wrist", "modality": "depth", "path": "bad_depth.png"},
    ])
    with pytest.raises(ValueError, match="corrupt_depth_dtype_expected_16uc1"):
        export_lerobot_v3_dataset([s_d8bit], tmp_path / "out_d8bit")

    # 5) Mixed robot morphology (6R + 9-DOF) -> fail-closed
    sa = _make_rich_session(tmp_path, "sess_m6", active_joints=6, n_d1=80)
    sb = _make_rich_session(tmp_path, "sess_m9", active_joints=9, n_d1=80, start_ns=80 * 10**9)
    with pytest.raises(ValueError, match="inconsistent_robot_morphology"):
        export_lerobot_v3_dataset([sa, sb], tmp_path / "out_morph")

    # 6) Ambiguous D2 (both parquet & jsonl) -> fail-closed
    s_amb = _make_rich_session(tmp_path, "sess_amb", n_d1=80, with_d2="jsonl")
    (s_amb / "wrench_ft.parquet").write_bytes(b"dup")
    with pytest.raises(ValueError, match="ambiguous_d2_stream"):
        export_lerobot_v3_dataset([s_amb], tmp_path / "out_amb")

    # 7) Invalid fps / action_mode / existing target -> fail-closed
    with pytest.raises(ValueError, match="invalid_converter_arguments"):
        export_lerobot_v3_dataset([sa], tmp_path / "out_bad_fps", fps=24)
    with pytest.raises(ValueError, match="invalid_converter_arguments"):
        export_lerobot_v3_dataset([sa], tmp_path / "out_bad_mode", action_mode="euler")
    out_exist = tmp_path / "out_exist"
    (out_exist / "meta").mkdir(parents=True)
    (out_exist / "meta/info.json.tmp").write_text("orphan", encoding="utf-8")
    with pytest.raises(FileExistsError):
        export_lerobot_v3_dataset([sa], out_exist)


def test_round1_review_regressions_major1_to_major5_and_minors(tmp_path: Path, monkeypatch: pytest.MonkeyPatch):
    import flywheel.lerobot_converter as lc

    # 1) MAJOR-1: NaN in ood_energy_score & Inf in observation.wrench must produce fail-closed report (0 ValueError crash!)
    tr_sid = _find_sids_for_split("train", 1, "r1m1")[0]
    s_base = _make_rich_session(tmp_path, tr_sid, n_d1=200, with_d2="jsonl", with_d4=True, cam_h=16, cam_w=16)
    out_m1 = tmp_path / "out_m1"
    export_lerobot_v3_dataset([s_base], out_m1, fps=30)

    def _rehash_data_and_gate(ds: Path, rep_name: str, mutate_fn) -> dict:
        dp = ds / "data/chunk-000/file-000.parquet"
        tbl = pq.read_table(dp, use_threads=False)
        cols = {c: tbl[c].to_pylist() for c in tbl.column_names}
        mutate_fn(cols)
        pq.write_table(pa.table(cols, schema=tbl.schema), dp, compression="zstd")
        pp = ds / "dataset_provenance.json"
        pd = json.loads(pp.read_text(encoding="utf-8"))
        pd["artifacts"]["data"]["sha256"] = hashlib.sha256(dp.read_bytes()).hexdigest()
        pp.write_text(json.dumps(pd, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        return evaluate_lerobot_dataset_gate(ds, tmp_path / rep_name)

    rep_nan = _rehash_data_and_gate(out_m1, "rep_m1_nan.json", lambda c: c["ood_energy_score"].__setitem__(0, float("nan")))
    assert rep_nan["dataset_gate_passed"] is False and rep_nan["all_values_finite"] is False
    assert "non_finite_values:ood_energy_score" in rep_nan["failure_reasons"]

    rep_inf = _rehash_data_and_gate(out_m1, "rep_m1_inf.json", lambda c: (c["ood_energy_score"].__setitem__(0, 1.0), c["observation.wrench"][0].__setitem__(2, float("inf"))))
    assert rep_inf["dataset_gate_passed"] is False and rep_inf["all_values_finite"] is False
    assert "non_finite_values:observation.wrench" in rep_inf["failure_reasons"]

    # 2) MAJOR-2: Artifact path aliasing bypass + deleted video artifact entry must fail closed
    out_m2 = tmp_path / "out_m2"
    export_lerobot_v3_dataset([s_base], out_m2, fps=30)
    pp2 = out_m2 / "dataset_provenance.json"
    orig_prov = json.loads(pp2.read_text(encoding="utf-8"))
    aliased = json.loads(json.dumps(orig_prov))
    aliased["artifacts"]["data"] = dict(aliased["artifacts"]["tasks"])
    pp2.write_text(json.dumps(aliased, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rep_alias = evaluate_lerobot_dataset_gate(out_m2, tmp_path / "rep_m2_alias.json")
    assert rep_alias["dataset_gate_passed"] is False and rep_alias["artifacts_sha256_valid"] is False
    assert "artifact_path_or_entry_invalid:data" in rep_alias["failure_reasons"]

    no_vid = json.loads(json.dumps(orig_prov))
    no_vid["artifacts"].pop("video:observation.images.wrist_depth")
    pp2.write_text(json.dumps(no_vid, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rep_novid = evaluate_lerobot_dataset_gate(out_m2, tmp_path / "rep_m2_novid.json")
    assert rep_novid["dataset_gate_passed"] is False and rep_novid["artifacts_sha256_valid"] is False
    assert "artifact_path_or_entry_invalid:video:observation.images.wrist_depth" in rep_novid["failure_reasons"]

    # 3) MAJOR-3: Quarantine leak into val + Unicode digit slice "0:²" must fail closed without crash
    s_tr2 = _make_rich_session(tmp_path / "m3", _find_sids_for_split("train", 1, "m3t")[0], n_d1=150)
    s_q2 = _make_rich_session(tmp_path / "m3", _find_sids_for_split("train", 1, "m3q")[0], n_d1=150, start_ns=80 * 10**9, with_d10=True)
    out_m3 = tmp_path / "out_m3"
    export_lerobot_v3_dataset([s_tr2, s_q2], out_m3, fps=30)
    ip3, pp3 = out_m3 / "meta/info.json", out_m3 / "dataset_provenance.json"
    info3 = json.loads(ip3.read_text(encoding="utf-8"))
    info3["splits"] = {"train": "0:1", "val": "1:2"}
    ip3.write_text(json.dumps(info3, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    p3 = json.loads(pp3.read_text(encoding="utf-8")); p3["artifacts"]["info"]["sha256"] = hashlib.sha256(ip3.read_bytes()).hexdigest()
    pp3.write_text(json.dumps(p3, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rep_val_leak = evaluate_lerobot_dataset_gate(out_m3, tmp_path / "rep_m3_val.json", max_quarantine_ratio=1.0)
    assert rep_val_leak["dataset_gate_passed"] is False and rep_val_leak["quarantine_isolation_valid"] is False
    assert "quarantine_leak_in_val" in rep_val_leak["failure_reasons"]

    info3["splits"] = {"train": "0:²", "quarantine": "1:2"}
    ip3.write_text(json.dumps(info3, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    p3["artifacts"]["info"]["sha256"] = hashlib.sha256(ip3.read_bytes()).hexdigest()
    pp3.write_text(json.dumps(p3, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    rep_uni = evaluate_lerobot_dataset_gate(out_m3, tmp_path / "rep_m3_uni.json", max_quarantine_ratio=1.0)
    assert rep_uni["dataset_gate_passed"] is False and rep_uni["quarantine_isolation_valid"] is False

    # 4) MAJOR-4: Mid-encode failure rolls back partial .tmp & empty videos/ dirs so clean retry into same dir succeeds!
    out_m4 = tmp_path / "out_m4_retry"
    real_enc = lc._encode_video_ffmpeg
    def _boom(frames, tmp_path_arg, fps_arg, is_depth):
        tmp_path_arg.write_bytes(b"partial_junk")
        raise RuntimeError("injected_ffmpeg_fail")
    monkeypatch.setattr(lc, "_encode_video_ffmpeg", _boom)
    with pytest.raises(RuntimeError, match="injected_ffmpeg_fail"):
        export_lerobot_v3_dataset([s_base], out_m4, fps=30)
    assert not list(out_m4.rglob("*.tmp")) if out_m4.exists() else True
    monkeypatch.setattr(lc, "_encode_video_ffmpeg", real_enc)
    prov_retry = export_lerobot_v3_dataset([s_base], out_m4, fps=30)
    assert prov_retry["total_frames"] > 0

    # 5) MAJOR-5: mcap_reader uint16 depth respects depth_scale_m=0.0001 (5000 -> 0.50 m) and rejects uint8 depth
    s_m5 = _make_rich_session(tmp_path / "m5", _find_sids_for_split("train", 1, "m5")[0], n_d1=150)
    (s_m5 / "camera.mcap").write_bytes(b"MCAP_16UC1")
    def _mcap_u16(p: Path) -> list[dict]:
        return [
            {"ts_ns": 50_000_000_000 + k * 33_333_333, "camera": "wrist", "modality": "depth", "frame": np.full((16, 16), 5000, dtype=np.uint16), "depth_scale_m": 0.0001}
            for k in range(6)
        ]
    out_m5 = tmp_path / "out_m5"
    export_lerobot_v3_dataset([s_m5], out_m5, fps=30, mcap_reader=_mcap_u16)
    dec_m5 = dequantize_depth_log12(decode_video_frames(out_m5 / "videos/observation.images.wrist_depth/chunk-000/file-000.mkv", 16, 16, is_depth=True))
    assert abs(float(dec_m5[0, 4, 4]) - 0.50) * 1000.0 <= 0.18
    with pytest.raises(ValueError, match="corrupt_depth_dtype"):
        export_lerobot_v3_dataset([s_m5], tmp_path / "out_m5_u8", fps=30, mcap_reader=lambda p: [{"ts_ns": 50_000_000_000, "camera": "wrist", "modality": "depth", "frame": np.full((16, 16), 50, dtype=np.uint8)}])

    # 6) MINOR-1/2/3/6/8: FT_STATUS_* token, D1 verdict>=2, D8 REJECT_DEFECT then PASS, reject+jog advantage=-1, shedding gap w/o adaptive_skew, empty wrench_tcp_comp_n_nm
    s_ft = _make_rich_session(tmp_path / "mn", "s_ft_tok", n_d1=120, with_d2="jsonl", d2_status="FT_STATUS_SATURATED|OVERLOAD")
    s_d1r = _make_rich_session(tmp_path / "mn", "s_d1_rej", n_d1=120, start_ns=70 * 10**9, with_d2="jsonl", d1_reject_at=10)
    s_d8m = _make_rich_session(tmp_path / "mn", "s_d8_mix", n_d1=120, start_ns=90 * 10**9, with_d2="jsonl")
    _write_jsonl(s_d8m / "ui_events.jsonl", [
        {"schema_version": "ui-event/1.0", "ts_ns": 90_005_000_000, "session_id": "s_d8_mix", "event": "bead_qa", "bead_qa_verdict": "REJECT_DEFECT"},
        {"schema_version": "ui-event/1.0", "ts_ns": 90_010_000_000, "session_id": "s_d8_mix", "event": "bead_qa", "bead_qa_verdict": "PASS"},
    ])
    s_ov = _make_rich_session(tmp_path / "mn", _find_sids_for_split("train", 1, "ov")[0], n_d1=120, start_ns=110 * 10**9, with_d2="jsonl")
    _write_jsonl(s_ov / "operator_events.jsonl", [
        {"schema_version": "operator-event/1.0", "ts_ns": 110_050_000_000, "session_id": s_ov.name, "event": "operator_reject", "action": "reject_seam", "reason": "bad"},
        {"schema_version": "operator-event/1.0", "ts_ns": 110_051_000_000, "session_id": s_ov.name, "event": "operator_intervention", "action": "jog_override", "reason": "jog"},
    ])
    out_mn = tmp_path / "out_mn"
    export_lerobot_v3_dataset([s_ft, s_d1r, s_d8m, s_ov], out_mn, fps=30)
    ep_mn = {r["session_id"]: r for r in pq.read_table(out_mn / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()}
    assert ep_mn["s_ft_tok"]["episode_tier"] == "quarantine_force_anomaly"
    assert ep_mn["s_d1_rej"]["episode_tier"] == "quarantine_safety"
    assert ep_mn["s_d8_mix"]["episode_tier"] == "quarantine_defect"
    d_mn = pq.read_table(out_mn / "data/chunk-000/file-000.parquet", use_threads=False)
    ov_ep_i = ep_mn[s_ov.name]["episode_index"]
    ov_adv = [a for ei, a in zip(d_mn["episode_index"].to_pylist(), d_mn["advantage_label"].to_pylist()) if ei == ov_ep_i]
    assert all(a == -1 for a in ov_adv), f"Expected operator_reject+jog_override overlap -> advantage_label=-1, got {ov_adv}"

    # Shedding gap with adaptive_skew=False must fail closed (never interpolate across hole!)
    s_shf = _make_rich_session(tmp_path / "mn", "s_shf", n_d1=400, shedding_hole=(100, 300))
    with pytest.raises(ValueError, match="d1_shedding_gap_requires_adaptive_skew"):
        export_lerobot_v3_dataset([s_shf], tmp_path / "out_shf", fps=30, adaptive_skew=False)

    # Empty wrench_tcp_comp_n_nm must fail closed
    s_ebad = _make_rich_session(tmp_path / "mn", "s_ebad", n_d1=80)
    _write_jsonl(s_ebad / "force_d2.jsonl", [{"schema_version": "ft-wrench-d2/0.1", "ts_ns": 50_000_000_000, "wrench_tcp_comp_n_nm": [], "fx": 0.0, "fy": 0.0, "fz": 0.0, "tx": 0.0, "ty": 0.0, "tz": 0.0}])
    with pytest.raises(ValueError, match="corrupt_d2_record"):
        export_lerobot_v3_dataset([s_ebad], tmp_path / "out_ebad", fps=30)

    # Quantitative camera_latency_ms shift check on decoded RGB frame 0 (frame 1 has R=32 vs frame 0 R=20)
    s_lat = _make_rich_session(tmp_path / "lat", _find_sids_for_split("train", 1, "lat")[0], n_d1=200, with_d4=True, cam_fps=30, cam_latency_ms=0.0, cam_h=16, cam_w=16)
    out_l0, out_l1 = tmp_path / "out_l0", tmp_path / "out_l1"
    export_lerobot_v3_dataset([s_lat], out_l0, fps=30, camera_latency_ms=0.0)
    export_lerobot_v3_dataset([s_lat], out_l1, fps=30, camera_latency_ms=33.333)
    rgb_l0 = decode_video_frames(out_l0 / "videos/observation.images.wrist/chunk-000/file-000.mp4", 16, 16, is_depth=False)
    rgb_l1 = decode_video_frames(out_l1 / "videos/observation.images.wrist/chunk-000/file-000.mp4", 16, 16, is_depth=False)
    assert float(np.mean(rgb_l1[0, :, :, 0])) - float(np.mean(rgb_l0[0, :, :, 0])) >= 8.0


def test_d2_ft_status_flags_abi_v1_parity_jsonl_and_parquet(tmp_path: Path):
    """V6-U6C parity: abi_vla_v1.h FT_STATUS_VALID(1)/TARE_ACTIVE(9) & legacy 0 clean; SATURATED|OVERLOAD|FAULT|bare_tare|unknown fault."""
    import flywheel.lerobot_converter as lc

    # Exhaustive bitmask verification 0..64 matching abi_vla_v1.h + legacy sf==0 + allow_zero=False + bool/neg fail-closed
    for sf in range(0, 65):
        expected_healthy = sf in (0, lc.FT_STATUS_VALID, lc.FT_STATUS_VALID | lc.FT_STATUS_TARE_ACTIVE)
        assert lc._is_ft_fault_flags(sf) is (not expected_healthy), f"sf={sf}"
        expected_strict = sf in (lc.FT_STATUS_VALID, lc.FT_STATUS_VALID | lc.FT_STATUS_TARE_ACTIVE)
        assert lc._is_ft_fault_flags(sf, allow_zero=False) is (not expected_strict), f"strict sf={sf}"
    assert lc._is_ft_fault_flags(-1) is True
    assert lc._is_ft_fault_flags(True) is True
    assert lc._is_ft_fault_flags(False) is True

    # Allowlist status string fail-closed parity (FT_STATUS_OK / bare TARE_ACTIVE / empty / unknown / stale / malformed -> FAULT!)
    for ok_st in ("OK", " ok ", "VALID", "FT_STATUS_VALID", "VALID|TARE_ACTIVE", "FT_STATUS_VALID|FT_STATUS_TARE_ACTIVE", "TARE_ACTIVE|VALID"):
        assert lc._is_ft_fault_status(ok_st) is False, f"expected clean: {ok_st!r}"
    for bad_st in ("FT_STATUS_OK", "ft_status_ok", "VAL\u0131D", "TARE_ACTIVE", "FT_STATUS_TARE_ACTIVE", "", "   ", "|", "VALID|", "|VALID", "VALID|VALID", "FT_STATUS_VALID|VALID", "OK|TARE_ACTIVE", "OK|VALID", "INVALID", "FAULT", "OVERLOAD", "SATURATED", "STALE", "UNKNOWN", "ERROR", "VALID|UNKNOWN"):
        assert lc._is_ft_fault_status(bad_st) is True, f"expected fault: {bad_st!r}"

    for fmt in ("jsonl", "parquet"):
        sub = tmp_path / f"fmt_{fmt}"
        clean_sids = _find_sids_for_split("train", 3, f"ftok_{fmt}")
        bad_sids = _find_sids_for_split("train", 14, f"ftbad_{fmt}")
        sessions = [
            _make_rich_session(sub, clean_sids[0], n_d1=120, start_ns=10 * 10**9, with_d2=fmt, d2_status="OK", d2_status_flags=0),
            _make_rich_session(sub, clean_sids[1], n_d1=120, start_ns=20 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=1),
            _make_rich_session(sub, clean_sids[2], n_d1=120, start_ns=30 * 10**9, with_d2=fmt, d2_status="VALID|TARE_ACTIVE", d2_status_flags=9),
            _make_rich_session(sub, bad_sids[0], n_d1=120, start_ns=40 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=2),   # SATURATED
            _make_rich_session(sub, bad_sids[1], n_d1=120, start_ns=50 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=3),   # VALID|SATURATED
            _make_rich_session(sub, bad_sids[2], n_d1=120, start_ns=60 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=5),   # VALID|OVERLOAD
            _make_rich_session(sub, bad_sids[3], n_d1=120, start_ns=70 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=7),   # VALID|SAT|OVL
            _make_rich_session(sub, bad_sids[4], n_d1=120, start_ns=80 * 10**9, with_d2=fmt, d2_status="TARE_ACTIVE", d2_status_flags=8),  # missing VALID
            _make_rich_session(sub, bad_sids[5], n_d1=120, start_ns=90 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=16),  # FAULT
            _make_rich_session(sub, bad_sids[6], n_d1=120, start_ns=100 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=32), # unknown bit > 31
            _make_rich_session(sub, bad_sids[7], n_d1=120, start_ns=110 * 10**9, with_d2=fmt, d2_status="INVALID", d2_status_flags=1), # status token INVALID
            _make_rich_session(sub, bad_sids[8], n_d1=120, start_ns=120 * 10**9, with_d2=fmt, d2_status="TARE_ACTIVE", d2_status_flags=0), # bare TARE_ACTIVE string with legacy sf=0
            _make_rich_session(sub, bad_sids[9], n_d1=120, start_ns=130 * 10**9, with_d2=fmt, d2_status="", d2_status_flags=0),       # empty status string
            _make_rich_session(sub, bad_sids[10], n_d1=120, start_ns=140 * 10**9, with_d2=fmt, d2_status="STALE", d2_status_flags=1), # unknown/stale status string
            _make_rich_session(sub, bad_sids[11], n_d1=120, start_ns=150 * 10**9, with_d2=fmt, d2_status="FT_STATUS_OK", d2_status_flags=0), # non-standard FT_STATUS_OK
            _make_rich_session(sub, bad_sids[12], n_d1=120, start_ns=160 * 10**9, with_d2=fmt, d2_status="VALID", d2_status_flags=0), # contradictory VALID + sf=0
            _make_rich_session(sub, bad_sids[13], n_d1=120, start_ns=170 * 10**9, with_d2=fmt, d2_status="VALID|TARE_ACTIVE", d2_status_flags=0), # contradictory VALID|TARE_ACTIVE + sf=0
        ]
        out = sub / "out"
        export_lerobot_v3_dataset(sessions, out, fps=30)
        ep_by_sid = {r["session_id"]: r for r in pq.read_table(out / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()}
        for sid in clean_sids:
            assert ep_by_sid[sid]["episode_tier"] == "clean", (fmt, sid, ep_by_sid[sid])
            assert ep_by_sid[sid]["split"] == "train", (fmt, sid, ep_by_sid[sid])
        for sid in bad_sids:
            assert ep_by_sid[sid]["episode_tier"] == "quarantine_force_anomaly", (fmt, sid, ep_by_sid[sid])
            assert ep_by_sid[sid]["force_anomaly_reason"] == "ft_status_fault", (fmt, sid, ep_by_sid[sid])
            assert ep_by_sid[sid]["split"] == "quarantine", (fmt, sid, ep_by_sid[sid])

        # Negative and boolean status_flags must fail closed with corrupt_d2_record
        s_neg = _make_rich_session(sub, f"ftneg_{fmt}", n_d1=80, start_ns=180 * 10**9, with_d2=fmt, d2_status_flags=-1)
        with pytest.raises(ValueError, match="corrupt_d2_record"):
            export_lerobot_v3_dataset([s_neg], sub / "out_neg", fps=30)

    # Legacy Parquet without "status" column: sf=0 stays clean, sf=4 (OVERLOAD) still quarantines
    pq_nost_clean_sid = _find_sids_for_split("train", 1, "pqnost_ok")[0]
    pq_nost_bad_sid = _find_sids_for_split("train", 1, "pqnost_bad")[0]
    s_pq_ok = _make_rich_session(tmp_path / "pqnost", pq_nost_clean_sid, n_d1=120, start_ns=10 * 10**9, with_d2="parquet", d2_status="OK", d2_status_flags=0)
    s_pq_bad = _make_rich_session(tmp_path / "pqnost", pq_nost_bad_sid, n_d1=120, start_ns=20 * 10**9, with_d2="parquet", d2_status="OK", d2_status_flags=4)
    for sd in (s_pq_ok, s_pq_bad):
        t = pq.read_table(sd / "wrench_ft.parquet", use_threads=False).drop(["status"])
        pq.write_table(t, sd / "wrench_ft.parquet", compression="zstd")
    out_pqnost = tmp_path / "pqnost" / "out"
    export_lerobot_v3_dataset([s_pq_ok, s_pq_bad], out_pqnost, fps=30)
    ep_pqnost = {r["session_id"]: r for r in pq.read_table(out_pqnost / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()}
    assert ep_pqnost[pq_nost_clean_sid]["episode_tier"] == "clean"
    assert ep_pqnost[pq_nost_bad_sid]["episode_tier"] == "quarantine_force_anomaly"

    s_bool = _make_rich_session(tmp_path / "ftbool", "ftbool_0", n_d1=80)
    _write_jsonl(s_bool / "force_d2.jsonl", [{
        "schema_version": "ft-wrench-d2/0.1", "ts_ns": 50_000_000_000,
        "wrench_tcp_comp_n_nm": [0.0] * 6, "status": "VALID", "status_flags": True,
    }])
    with pytest.raises(ValueError, match="corrupt_d2_record"):
        export_lerobot_v3_dataset([s_bool], tmp_path / "out_bool", fps=30)

    # Mixed-row Parquet & JSONL: row 0 legacy ("OK", 0) + row 1 contradictory ("VALID", 0) or ("FT_STATUS_VALID", 0) -> quarantined!
    mix_pq_sid = _find_sids_for_split("train", 1, "mixpq")[0]
    s_mix_pq = _make_rich_session(tmp_path / "mixpq", mix_pq_sid, n_d1=120, start_ns=10 * 10**9, with_d2="parquet", d2_status="OK", d2_status_flags=0)
    t_orig = pq.read_table(s_mix_pq / "wrench_ft.parquet", use_threads=False)
    n_rows = t_orig.num_rows
    st_mixed = ["OK"] + ["VALID"] * (n_rows - 1)
    t_mixed = t_orig.set_column(t_orig.schema.get_field_index("status"), "status", pa.array(st_mixed, type=pa.string()))
    pq.write_table(t_mixed, s_mix_pq / "wrench_ft.parquet", compression="zstd")
    out_mix_pq = tmp_path / "mixpq" / "out"
    export_lerobot_v3_dataset([s_mix_pq], out_mix_pq, fps=30)
    ep_mix_pq = pq.read_table(out_mix_pq / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()
    assert ep_mix_pq[0]["episode_tier"] == "quarantine_force_anomaly"
    assert ep_mix_pq[0]["force_anomaly_reason"] == "ft_status_fault"

    mix_jl_sid = _find_sids_for_split("train", 1, "mixjl")[0]
    s_mix_jl = _make_rich_session(tmp_path / "mixjl", mix_jl_sid, n_d1=120, start_ns=10 * 10**9, with_d2="jsonl", d2_status="OK", d2_status_flags=0)
    jl_rows = [json.loads(ln) for ln in (s_mix_jl / "force_d2.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    jl_rows[-1]["status"] = "FT_STATUS_VALID"
    jl_rows[-1]["status_flags"] = 0
    _write_jsonl(s_mix_jl / "force_d2.jsonl", jl_rows)
    out_mix_jl = tmp_path / "mixjl" / "out"
    export_lerobot_v3_dataset([s_mix_jl], out_mix_jl, fps=30)
    ep_mix_jl = pq.read_table(out_mix_jl / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()
    assert ep_mix_jl[0]["episode_tier"] == "quarantine_force_anomaly"
    assert ep_mix_jl[0]["force_anomaly_reason"] == "ft_status_fault"
