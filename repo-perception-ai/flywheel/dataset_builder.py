"""Offline Data Flywheel dataset builder & ZSTD Parquet exporter (F071, F072, DATA_MODEL.md §3/§6)."""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

MAX_LINE_BYTES = 65536
INTERVENTION_BEFORE_NS = 10_000_000_000
INTERVENTION_AFTER_NS = 5_000_000_000
MAX_I64 = (1 << 63) - 1
MAX_ADAPTIVE_SKEW_NS = 500_000_000
MISSING_STREAMS = ["force_d2", "camera_d4", "imu_d5", "audio_d6"]
_INTERVENTION_EVENTS = frozenset({"operator_intervention", "operator_reject"})
_DECISION_EVENTS = frozenset({"operator_intervention", "operator_reject", "operator_accept"})


def _reject_const(tok: str) -> Any:
    raise ValueError(f"non_standard_json_constant:{tok}")


def _loads_strict(text: str) -> Any:
    return json.loads(text, parse_constant=_reject_const)


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_finite(v: Any) -> bool:
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def assign_deterministic_split(session_id: str) -> str:
    if not isinstance(session_id, str) or not session_id:
        raise ValueError("invalid_session_id")
    b = int(hashlib.sha256(session_id.encode("utf-8")).hexdigest()[:8], 16) % 100
    return "train" if b < 70 else ("val" if b < 85 else "test")


def _read_jsonl_monotonic(
    path: Path, expected_schema: str | tuple[str, ...], prev_ts: int = -1,
) -> list[dict[str, Any]]:
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"missing_file:{path.name}")
    schemas = (expected_schema,) if isinstance(expected_schema, str) else expected_schema
    rows: list[dict[str, Any]] = []
    last_ts = prev_ts
    with path.open("rb") as fh:
        while True:
            raw = fh.readline(MAX_LINE_BYTES + 1)
            if not raw:
                break
            if len(raw) > MAX_LINE_BYTES or b"\x00" in raw:
                raise ValueError(f"corrupt_jsonl:{path.name}")
            try:
                line = raw.decode("utf-8", errors="strict").strip()
            except UnicodeDecodeError as exc:
                raise ValueError(f"corrupt_jsonl:{path.name}") from exc
            if not line:
                continue
            try:
                obj = _loads_strict(line)
            except (json.JSONDecodeError, ValueError) as exc:
                raise ValueError(f"corrupt_jsonl:{path.name}") from exc
            if not isinstance(obj, dict) or obj.get("schema_version") not in schemas:
                raise ValueError(f"corrupt_schema:{path.name}")
            ts = obj.get("ts_ns")
            if not _is_int(ts) or ts <= 0 or ts > MAX_I64:
                raise ValueError(f"corrupt_timestamp:{path.name}")
            if last_ts >= 0 and ts < last_ts:
                raise ValueError(f"non_monotonic_timestamp:{path.name}")
            last_ts = ts
            rows.append(obj)
    return rows


def _collect_d1_chunks_and_health(sdir: Path, sid: str) -> tuple[list[Path], dict[str, Any] | None]:
    part0 = sdir / "joint_states.jsonl"
    if not part0.is_file() or part0.is_symlink():
        raise ValueError(f"missing_file:{part0.name}")
    parts_map: dict[int, Path] = {}
    for entry in sdir.iterdir():
        nm = entry.name
        if nm.startswith("joint_states.part") and nm.endswith(".jsonl"):
            if not entry.is_file() or entry.is_symlink():
                raise ValueError(f"invalid_stream_path:{nm}")
            mid = nm[len("joint_states.part"):-len(".jsonl")]
            if not mid or len(mid) > 6 or not mid.isascii() or not mid.isdigit():
                raise ValueError(f"corrupt_d1_chunk_name:{nm}")
            idx = int(mid)
            if idx <= 0 or mid != f"{idx:03d}" or idx in parts_map:
                raise ValueError(f"corrupt_d1_chunk_name:{nm}")
            parts_map[idx] = entry
    for exp_idx in range(1, len(parts_map) + 1):
        if exp_idx not in parts_map:
            raise ValueError(f"missing_d1_chunk_gap:{exp_idx}")
    chunks = [part0] + [parts_map[i] for i in range(1, len(parts_map) + 1)]
    health: dict[str, Any] | None = None
    hp = sdir / "dataplane_health.json"
    if hp.exists() or hp.is_symlink():
        if not hp.is_file() or hp.is_symlink():
            raise ValueError(f"invalid_health_schema:{sdir}")
        try:
            hdoc = _loads_strict(hp.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc:
            raise ValueError(f"corrupt_health:{sdir}") from exc
        if not isinstance(hdoc, dict) or hdoc.get("schema_version") != "dataplane-health/0.1" or hdoc.get("session_id") != sid:
            raise ValueError(f"invalid_health_schema:{sdir}")
        if "d1_chunk_files" in hdoc:
            cf = hdoc["d1_chunk_files"]
            if not isinstance(cf, list) or cf != [p.name for p in chunks]:
                raise ValueError(f"corrupt_d1_chunk_manifest:{sdir.name}")
        if "d1_chunk_count" in hdoc:
            cc = hdoc["d1_chunk_count"]
            if not _is_int(cc) or cc != len(chunks):
                raise ValueError(f"corrupt_d1_chunk_manifest:{sdir.name}")
        health = hdoc
    return chunks, health


def _is_reg(p: Path) -> bool:
    return p.is_file() and not p.is_symlink()


def _detect_present_streams(sdir: Path) -> set[str]:
    present: set[str] = set()
    if _is_reg(sdir / "wrench_ft.parquet") or _is_reg(sdir / "force_d2.jsonl"):
        present.add("force_d2")
    c4_dir = sdir / "camera_d4"
    if _is_reg(sdir / "camera.mcap") or _is_reg(sdir / "camera_d4_manifest.jsonl") or (c4_dir.is_dir() and not c4_dir.is_symlink() and any(c4_dir.iterdir())):
        present.add("camera_d4")
    if _is_reg(sdir / "imu.parquet") or _is_reg(sdir / "imu_d5.jsonl"):
        present.add("imu_d5")
    if _is_reg(sdir / "audio.parquet") or _is_reg(sdir / "audio_d6.jsonl") or _is_reg(sdir / "audio.wav"):
        present.add("audio_d6")
    return present


def _parse_d1_record(r: dict[str, Any]) -> tuple[int, int, int, int, int, int, list[float], list[float], list[float]]:
    sv = r.get("schema_version")
    seq, verd, vcode = r.get("seq"), r.get("safety_verdict"), r.get("violation_code")
    if not (_is_int(seq) and 0 <= seq <= 0xFFFFFFFF and _is_int(verd) and 0 <= verd <= 3 and _is_int(vcode) and 0 <= vcode <= 0xFFFF):
        raise ValueError("corrupt_d1_record")
    if sv == "joint-state-d1/0.2":
        if any(k in r for k in ("num_joints", "q11", "qd11", "cmd_q11")):
            raise ValueError("corrupt_d1_record")
        act, mask = r.get("active_joints"), r.get("joint_kind_mask11")
        if not (_is_int(act) and 3 <= act <= 11 and _is_int(mask) and 0 <= mask < (1 << act)):
            raise ValueError("corrupt_d1_record")
        arrs = (r.get("q"), r.get("qd"), r.get("cmd_q"))
        if not all(isinstance(a, list) and len(a) == act and all(_is_finite(v) for v in a) for a in arrs):
            raise ValueError("corrupt_d1_arrays")
        q11 = [float(v) for v in arrs[0]] + [0.0] * (11 - act)
        qd11 = [float(v) for v in arrs[1]] + [0.0] * (11 - act)
        cmd11 = [float(v) for v in arrs[2]] + [0.0] * (11 - act)
        return int(r["ts_ns"]), int(seq), int(act), int(mask), int(verd), int(vcode), q11, qd11, cmd11
    nj = r.get("num_joints")
    if not (_is_int(nj) and nj == 6):
        raise ValueError("corrupt_d1_record")
    act = r.get("active_joints", 6)
    mask = r.get("joint_kind_mask11", 0)
    if not (_is_int(act) and 3 <= act <= 11 and _is_int(mask) and 0 <= mask < (1 << act)):
        raise ValueError("corrupt_d1_record")
    arr6 = (r.get("q"), r.get("qd"), r.get("cmd_q"))
    if not all(isinstance(a, list) and len(a) == 6 and all(_is_finite(v) for v in a) for a in arr6):
        raise ValueError("corrupt_d1_arrays")
    has11 = [k in r for k in ("q11", "qd11", "cmd_q11")]
    if any(has11):
        if not all(has11):
            raise ValueError("corrupt_d1_arrays")
        arr11 = (r["q11"], r["qd11"], r["cmd_q11"])
        if not all(isinstance(a, list) and len(a) == 11 and all(_is_finite(v) for v in a) and all(float(a[i]) == 0.0 for i in range(act, 11)) for a in arr11):
            raise ValueError("corrupt_d1_arrays")
        q11, qd11, cmd11 = ([float(v) for v in a] for a in arr11)
    else:
        if act > 6 or not all(float(a[i]) == 0.0 for a in arr6 for i in range(act, 6)):
            raise ValueError("corrupt_d1_arrays")
        q11 = [float(arr6[0][i]) for i in range(6)] + [0.0] * 5
        qd11 = [float(arr6[1][i]) for i in range(6)] + [0.0] * 5
        cmd11 = [float(arr6[2][i]) for i in range(6)] + [0.0] * 5
    return int(r["ts_ns"]), int(seq), int(act), int(mask), int(verd), int(vcode), q11, qd11, cmd11


def _append_d9_row(d9cols: dict[str, list[Any]], ev: dict[str, Any], default_sid: str) -> None:
    sid_v = ev.get("session_id", default_sid)
    if not isinstance(sid_v, str):
        raise ValueError("corrupt_d9_record")
    sfields = {
        "role": ev.get("role", ""), "rollout_lane": ev.get("rollout_lane", ""), "model": ev.get("model", ""),
        "model_version": ev.get("model_version", ""), "model_sha256": ev.get("model_sha256", ""),
        "proposal_id": ev.get("proposal_id", ""), "workpiece_frame_id": ev.get("workpiece_frame_id", ""),
        "canary_status": ev.get("canary_status", ""),
    }
    if not all(isinstance(v, str) for v in sfields.values()):
        raise ValueError("corrupt_d9_record")
    srev = ev.get("scene_revision", 0)
    bex = ev.get("budget_exceeded", False)
    if not (_is_int(srev) and 0 <= srev <= MAX_I64 and isinstance(bex, bool)):
        raise ValueError("corrupt_d9_record")
    lat = ev.get("canary_latency_ms", ev.get("latency_ms", ev.get("inference_ms", 0.0)))
    rms = ev.get("rms_residual_mm", ev.get("icp_rms_mm", 0.0))
    nfields = {
        "delta_mm": ev.get("delta_mm", 0.0), "delta_deg": ev.get("delta_deg", 0.0),
        "canary_latency_ms": lat, "confidence": ev.get("confidence", 0.0),
        "inlier_ratio": ev.get("inlier_ratio", 0.0), "rms_residual_mm": rms,
        "ood_energy_score": ev.get("ood_energy_score", 0.0),
    }
    if not all(_is_finite(v) for v in nfields.values()):
        raise ValueError("corrupt_d9_values")
    d9cols["session_id"].append(sid_v); d9cols["ts_ns"].append(int(ev["ts_ns"]))
    d9cols["scene_revision"].append(int(srev)); d9cols["budget_exceeded"].append(bex)
    for k, v in sfields.items():
        d9cols[k].append(v)
    for k, v in nfields.items():
        d9cols[k].append(float(v))


def _read_optional_stream(path: Path, schema: str) -> list[dict[str, Any]]:
    if not path.exists() and not path.is_symlink():
        return []
    if not path.is_file():
        raise ValueError(f"invalid_stream_path:{path.name}")
    return _read_jsonl_monotonic(path, schema)


def _check_skew(
    d1_ts: np.ndarray, ts: int, max_sync_skew_ns: int, cur_max: int,
    shed_window: tuple[int, int] | None = None,
) -> int:
    if d1_ts.size == 0:
        raise ValueError("empty_d1_stream")
    idx = int(np.searchsorted(d1_ts, ts))
    best = 1 << 64
    if idx < d1_ts.size:
        best = min(best, abs(int(d1_ts[idx]) - ts))
    if idx > 0:
        best = min(best, abs(int(d1_ts[idx - 1]) - ts))
    if best >= max_sync_skew_ns:
        if shed_window is not None and shed_window[0] <= ts <= shed_window[1]:
            return max(cur_max, best)
        raise ValueError(f"time_sync_skew_exceeded:{best}")
    return max(cur_max, best)


def _file_sha256(path: Path) -> str:
    with path.open("rb") as fh:
        return hashlib.file_digest(fh, "sha256").hexdigest()


def build_flywheel_dataset(
    session_dirs: list[Path],
    output_dir: Path,
    d9_paths: list[Path] | None = None,
    max_sync_skew_ns: int = 1_000_000,
    adaptive_skew: bool = False,
) -> dict[str, Any]:
    if not isinstance(session_dirs, (list, tuple)) or not session_dirs or not _is_int(max_sync_skew_ns) or max_sync_skew_ns <= 0 or not isinstance(adaptive_skew, bool):
        raise ValueError("invalid_arguments")
    out_dir = Path(output_dir)
    names = ("joints.parquet", "weld.parquet", "interventions.parquet", "ai_predictions.parquet", "dataset_manifest.json")
    for nm in names:
        t, tmp = out_dir / nm, out_dir / (nm + ".tmp")
        if t.exists() or t.is_symlink() or tmp.exists() or tmp.is_symlink():
            raise FileExistsError(f"target_or_tmp_exists:{nm}")

    jcols: dict[str, list[Any]] = {
        "session_id": [], "ts_ns": [], "seq": [], "active_joints": [], "joint_kind_mask11": [],
        "safety_verdict": [], "violation_code": [],
        **{f"{p}{i}": [] for p in ("q", "qd", "cmd_q") for i in range(11)},
    }
    wcols: dict[str, list[Any]] = {
        "session_id": [], "ts_ns": [], "seq": [], "state": [], "fault_code": [], "arc_on": [],
        "gas_valve_on": [], "weave_active": [], "dry_run": [], "weave_amplitude_mm": [],
        "req_travel_speed_mm_s": [], "req_current_a": [], "req_voltage_v": [], "req_wire_feed_mm_min": [],
        "meas_current_a": [], "meas_voltage_v": [], "meas_wire_feed_mm_min": [],
    }
    icols: dict[str, list[Any]] = {
        "session_id": [], "event_ts_ns": [], "event": [], "action": [], "reason": [],
        "d1_before_count": [], "d1_after_count": [], "d3_count": [], "safety_count": [],
    }
    d9cols: dict[str, list[Any]] = {
        "session_id": [], "ts_ns": [], "role": [], "rollout_lane": [], "model": [], "model_version": [],
        "model_sha256": [], "proposal_id": [], "workpiece_frame_id": [], "scene_revision": [],
        "delta_mm": [], "delta_deg": [], "canary_latency_ms": [], "budget_exceeded": [], "canary_status": [],
        "confidence": [], "inlier_ratio": [], "rms_residual_mm": [], "ood_energy_score": [],
    }
    splits: dict[str, list[str]] = {"train": [], "val": [], "test": []}
    seen_sids: set[str] = set()
    present_streams: set[str] = set()
    max_skew_ns = effective_skew_max = total_d7 = decision_d7 = total_d8 = total_d10 = total_d9 = total_dur_ns = 0

    for sdir_in in session_dirs:
        sdir = Path(sdir_in)
        meta_p = sdir / "meta.json"
        if not meta_p.is_file():
            raise ValueError(f"missing_meta:{sdir}")
        try:
            meta = _loads_strict(meta_p.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc:
            raise ValueError(f"corrupt_meta:{sdir}") from exc
        if not isinstance(meta, dict) or meta.get("schema_version") != "session/1.0":
            raise ValueError(f"invalid_meta_schema:{sdir}")
        sid = meta.get("session_id")
        if not isinstance(sid, str) or not sid or sid in seen_sids:
            raise ValueError(f"duplicate_or_invalid_session_id:{sid}")
        sum_p = sdir / "summary.json"
        if sum_p.exists() or sum_p.is_symlink():
            if not sum_p.is_file():
                raise ValueError(f"invalid_summary_schema:{sdir}")
            try:
                sdoc = _loads_strict(sum_p.read_text(encoding="utf-8"))
            except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc:
                raise ValueError(f"corrupt_summary:{sdir}") from exc
            if not isinstance(sdoc, dict) or sdoc.get("schema_version") != "summary/1.0" or sdoc.get("session_id") != sid:
                raise ValueError(f"invalid_summary_schema:{sdir}")
        seen_sids.add(sid)
        splits[assign_deterministic_split(sid)].append(sid)
        present_streams.update(_detect_present_streams(sdir))

        d1_chunks, health = _collect_d1_chunks_and_health(sdir, sid)
        d1_rows: list[dict[str, Any]] = []
        last_d1_ts = -1
        for cp in d1_chunks:
            chunk_rows = _read_jsonl_monotonic(cp, ("joint-state-d1/0.1", "joint-state-d1/0.2"), prev_ts=last_d1_ts)
            if chunk_rows:
                last_d1_ts = int(chunk_rows[-1]["ts_ns"])
                d1_rows.extend(chunk_rows)
        if not d1_rows:
            raise ValueError(f"empty_d1_stream:{sdir.name}")
        d7_rows = _read_jsonl_monotonic(sdir / "operator_events.jsonl", "operator-event/1.0")
        d8_rows = _read_optional_stream(sdir / "ui_events.jsonl", "ui-event/1.0")
        d10_rows = _read_optional_stream(sdir / "safety_events.jsonl", "safety-event/1.0")
        d3_rows = _read_optional_stream(sdir / "weld_process.jsonl", "weld-d3/0.1")
        d9_in_sess = _read_optional_stream(sdir / "ai_predictions.jsonl", "ai-d9/0.1")
        total_d7 += len(d7_rows); total_d8 += len(d8_rows); total_d10 += len(d10_rows); total_d9 += len(d9_in_sess)

        d1_ts_list: list[int] = []
        for r in d1_rows:
            ts, seq, act, mask, verd, vcode, q11, qd11, cmd11 = _parse_d1_record(r)
            d1_ts_list.append(ts)
            jcols["session_id"].append(sid); jcols["ts_ns"].append(ts); jcols["seq"].append(seq)
            jcols["active_joints"].append(act); jcols["joint_kind_mask11"].append(mask)
            jcols["safety_verdict"].append(verd); jcols["violation_code"].append(vcode)
            for i in range(11):
                jcols[f"q{i}"].append(q11[i]); jcols[f"qd{i}"].append(qd11[i]); jcols[f"cmd_q{i}"].append(cmd11[i])

        d1_ts = np.array(d1_ts_list, dtype=np.int64)
        st_ns, en_ns = meta.get("started_ts_ns"), meta.get("ended_ts_ns")
        if _is_int(st_ns) and _is_int(en_ns) and st_ns > 0 and en_ns > st_ns:
            total_dur_ns += int(en_ns - st_ns)
        elif d1_ts.size >= 2:
            total_dur_ns += max(0, int(d1_ts[-1] - d1_ts[0]))

        eff_skew_ns = max_sync_skew_ns
        shed_window: tuple[int, int] | None = None
        if adaptive_skew:
            if d1_ts.size >= 2:
                diffs = np.diff(d1_ts)
                pos_diffs = diffs[diffs > 0]
                if pos_diffs.size > 0:
                    dt_med = int(np.median(pos_diffs))
                    decim = bool(health and _is_int(health.get("d1_records_decimated")) and health["d1_records_decimated"] > 0)
                    if decim or dt_med > max_sync_skew_ns:
                        eff_skew_ns = max(max_sync_skew_ns, min(MAX_ADAPTIVE_SKEW_NS, 2 * dt_med + 1))
            shed_now = bool(health and health.get("d1_shedding_active") is True)
            had_drops = bool(health and _is_int(health.get("dropped_d1_records")) and health["dropped_d1_records"] > 0)
            if shed_now or had_drops:
                lo_w, hi_w = int(d1_ts[0]), int(d1_ts[-1])
                if (_is_int(st_ns) and _is_int(en_ns) and 0 < st_ns <= lo_w <= hi_w <= en_ns
                        and (en_ns - st_ns) <= 7 * 86_400_000_000_000):
                    lo_w = min(lo_w, int(st_ns))
                    if shed_now:
                        hi_w = max(hi_w, int(en_ns))
                shed_window = (lo_w, hi_w)
        effective_skew_max = max(effective_skew_max, eff_skew_ns)

        d3_ts_list: list[int] = []
        for r in d3_rows:
            req, meas, seq = r.get("requested"), r.get("measured"), r.get("seq")
            st_s, fc_s, arc_on, dry_run = r.get("state"), r.get("fault_code"), r.get("arc_on"), r.get("dry_run")
            gas_on = r.get("gas_valve_on", False)
            weave_on = r.get("weave_active", False)
            weave_amp = r.get("weave_amplitude_mm", 0.0)
            if not (isinstance(req, dict) and isinstance(meas, dict) and _is_int(seq) and 0 <= seq <= 0xFFFFFFFF
                    and isinstance(st_s, str) and st_s and isinstance(fc_s, str)
                    and isinstance(arc_on, bool) and isinstance(dry_run, bool)
                    and isinstance(gas_on, bool) and isinstance(weave_on, bool)):
                raise ValueError("corrupt_d3_record")
            vals = (
                req.get("travel_speed_mm_s"), meas.get("current_a"), meas.get("voltage_v"), meas.get("wire_feed_mm_min"),
                weave_amp, req.get("current_a", 0.0), req.get("voltage_v", 0.0), req.get("wire_feed_mm_min", 0.0),
            )
            if not all(_is_finite(v) for v in vals) or float(vals[0]) < 0.0 or float(vals[4]) < 0.0:
                raise ValueError("corrupt_d3_values")
            ts = int(r["ts_ns"]); d3_ts_list.append(ts)
            max_skew_ns = _check_skew(d1_ts, ts, eff_skew_ns, max_skew_ns, shed_window)
            wcols["session_id"].append(sid); wcols["ts_ns"].append(ts); wcols["seq"].append(int(seq))
            wcols["state"].append(st_s); wcols["fault_code"].append(fc_s); wcols["arc_on"].append(arc_on)
            wcols["gas_valve_on"].append(gas_on); wcols["weave_active"].append(weave_on); wcols["dry_run"].append(dry_run)
            wcols["weave_amplitude_mm"].append(float(vals[4])); wcols["req_travel_speed_mm_s"].append(float(vals[0]))
            wcols["req_current_a"].append(float(vals[5])); wcols["req_voltage_v"].append(float(vals[6]))
            wcols["req_wire_feed_mm_min"].append(float(vals[7])); wcols["meas_current_a"].append(float(vals[1]))
            wcols["meas_voltage_v"].append(float(vals[2])); wcols["meas_wire_feed_mm_min"].append(float(vals[3]))

        d3_ts = np.array(d3_ts_list, dtype=np.int64)
        d10_ts = np.array([int(r["ts_ns"]) for r in d10_rows], dtype=np.int64)
        for stream in (d8_rows, d10_rows):
            for ev in stream:
                if "session_id" in ev and ev["session_id"] != sid:
                    raise ValueError("corrupt_session_id_mismatch")
                max_skew_ns = _check_skew(d1_ts, int(ev["ts_ns"]), eff_skew_ns, max_skew_ns, shed_window)
        for ev in d9_in_sess:
            if "session_id" in ev and ev["session_id"] != sid:
                raise ValueError("corrupt_session_id_mismatch")
            max_skew_ns = _check_skew(d1_ts, int(ev["ts_ns"]), eff_skew_ns, max_skew_ns, shed_window)
            _append_d9_row(d9cols, ev, sid)
        for ev in d7_rows:
            if "session_id" in ev and ev["session_id"] != sid:
                raise ValueError("corrupt_session_id_mismatch")
            ev_name, act_name, rsn = ev.get("event"), ev.get("action", ""), ev.get("reason", "")
            if not (isinstance(ev_name, str) and ev_name and isinstance(act_name, str) and isinstance(rsn, str)):
                raise ValueError("corrupt_d7_record")
            ts = int(ev["ts_ns"])
            max_skew_ns = _check_skew(d1_ts, ts, eff_skew_ns, max_skew_ns, shed_window)
            is_int_ev = (ev_name in _INTERVENTION_EVENTS) or (act_name == "jog_override")
            if is_int_ev or ev_name in _DECISION_EVENTS:
                decision_d7 += 1
            if is_int_ev:
                lo, hi = max(0, ts - INTERVENTION_BEFORE_NS), min(MAX_I64, ts + INTERVENTION_AFTER_NS)
                icols["session_id"].append(sid); icols["event_ts_ns"].append(ts)
                icols["event"].append(ev_name); icols["action"].append(act_name); icols["reason"].append(rsn)
                icols["d1_before_count"].append(int(np.sum((d1_ts >= lo) & (d1_ts <= ts))))
                icols["d1_after_count"].append(int(np.sum((d1_ts > ts) & (d1_ts <= hi))))
                icols["d3_count"].append(int(np.sum((d3_ts >= lo) & (d3_ts <= hi))))
                icols["safety_count"].append(int(np.sum((d10_ts >= lo) & (d10_ts <= hi))))

    for d9p in d9_paths or []:
        for ev in _read_jsonl_monotonic(Path(d9p), "ai-d9/0.1"):
            ev_sid = ev.get("session_id", "")
            if not isinstance(ev_sid, str):
                raise ValueError("corrupt_d9_record")
            if ev_sid and ev_sid not in seen_sids:
                continue
            _append_d9_row(d9cols, ev, "")
            total_d9 += 1
    for k in splits:
        splits[k].sort()

    j_schema = pa.schema([
        ("session_id", pa.string()), ("ts_ns", pa.uint64()), ("seq", pa.uint32()),
        ("active_joints", pa.uint8()), ("joint_kind_mask11", pa.uint16()),
        ("safety_verdict", pa.uint8()), ("violation_code", pa.uint16()),
    ] + [(f"{p}{i}", pa.float64()) for p in ("q", "qd", "cmd_q") for i in range(11)])
    w_schema = pa.schema([
        ("session_id", pa.string()), ("ts_ns", pa.uint64()), ("seq", pa.uint32()), ("state", pa.string()),
        ("fault_code", pa.string()), ("arc_on", pa.bool_()), ("gas_valve_on", pa.bool_()),
        ("weave_active", pa.bool_()), ("dry_run", pa.bool_()), ("weave_amplitude_mm", pa.float64()),
        ("req_travel_speed_mm_s", pa.float64()), ("req_current_a", pa.float64()), ("req_voltage_v", pa.float64()),
        ("req_wire_feed_mm_min", pa.float64()), ("meas_current_a", pa.float64()), ("meas_voltage_v", pa.float64()),
        ("meas_wire_feed_mm_min", pa.float64()),
    ])
    i_schema = pa.schema([
        ("session_id", pa.string()), ("event_ts_ns", pa.uint64()), ("event", pa.string()), ("action", pa.string()),
        ("reason", pa.string()), ("d1_before_count", pa.int64()), ("d1_after_count", pa.int64()),
        ("d3_count", pa.int64()), ("safety_count", pa.int64()),
    ])
    d9_schema = pa.schema([
        ("session_id", pa.string()), ("ts_ns", pa.uint64()), ("role", pa.string()), ("rollout_lane", pa.string()),
        ("model", pa.string()), ("model_version", pa.string()), ("model_sha256", pa.string()),
        ("proposal_id", pa.string()), ("workpiece_frame_id", pa.string()), ("scene_revision", pa.uint64()),
        ("delta_mm", pa.float64()), ("delta_deg", pa.float64()), ("canary_latency_ms", pa.float64()),
        ("budget_exceeded", pa.bool_()), ("canary_status", pa.string()), ("confidence", pa.float64()),
        ("inlier_ratio", pa.float64()), ("rms_residual_mm", pa.float64()), ("ood_energy_score", pa.float64()),
    ])

    out_dir.mkdir(parents=True, exist_ok=True)
    staged: list[tuple[Path, Path]] = []
    artifacts: dict[str, dict[str, str]] = {}
    tables = (
        ("joints", "joints.parquet", pa.table(jcols, schema=j_schema)),
        ("weld", "weld.parquet", pa.table(wcols, schema=w_schema)),
        ("interventions", "interventions.parquet", pa.table(icols, schema=i_schema)),
        ("ai_predictions", "ai_predictions.parquet", pa.table(d9cols, schema=d9_schema)),
    )
    for key, fname, tbl in tables:
        tgt, tmp = out_dir / fname, out_dir / (fname + ".tmp")
        pq.write_table(tbl, tmp, compression="zstd")
        artifacts[key] = {"filename": fname, "sha256": _file_sha256(tmp)}
        staged.append((tmp, tgt))
    n_int = len(icols["session_id"])
    total_hrs = (total_dur_ns / 3.6e12) if total_dur_ns > 0 else 0.0
    missing_out = [s for s in MISSING_STREAMS if s not in present_streams]
    manifest: dict[str, Any] = {
        "schema_version": "dataset-manifest/0.1", "compression": "zstd", "session_count": len(seen_sids),
        "splits": splits,
        "observed_intervention_rate": round((n_int / decision_d7) if decision_d7 > 0 else 0.0, 6),
        "intervention_rate_per_episode": round(n_int / len(seen_sids), 6),
        "intervention_rate_per_hour": round((n_int / total_hrs) if total_hrs > 0.0 else 0.0, 6),
        "adaptive_skew_enabled": adaptive_skew, "effective_max_sync_skew_ns": int(effective_skew_max),
        "max_observed_sync_skew_ns": int(max_skew_ns), "missing_streams": missing_out,
        "row_counts": {
            "joints": len(jcols["ts_ns"]), "weld": len(wcols["ts_ns"]), "interventions": n_int,
            "decision_events": decision_d7, "operator_events": total_d7, "ui_events": total_d8,
            "safety_events": total_d10, "ai_predictions": total_d9,
        },
        "artifacts": artifacts,
    }
    m_tgt, m_tmp = out_dir / "dataset_manifest.json", out_dir / "dataset_manifest.json.tmp"
    m_tmp.write_text(json.dumps(manifest, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    staged.append((m_tmp, m_tgt))
    for tmp, tgt in staged:
        tmp.replace(tgt)
    return manifest
