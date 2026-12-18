"""Offline Data Flywheel converter: GRC D1..D10 sessions -> LeRobotDataset v3.0 (ADR-011, V6-U2B)."""
from __future__ import annotations

import json, math, subprocess
from pathlib import Path
from typing import Any, Callable

import imageio_ffmpeg
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image

from flywheel import dataset_builder as db
from flywheel.model_evaluator import _sandbox_dataset_file, is_safe_perception_id

DEPTH_MIN_M, DEPTH_MAX_M = 0.15, 2.50
SUPPORTED_FPS, DEFAULT_FPS = (15, 30, 50), 30
FT_STATUS_VALID, FT_STATUS_SATURATED, FT_STATUS_OVERLOAD, FT_STATUS_TARE_ACTIVE, FT_STATUS_FAULT, FT_STATUS_MASK = 1, 2, 4, 8, 16, 31
_FT_STATUS_FAULT_BITS = FT_STATUS_SATURATED | FT_STATUS_OVERLOAD | FT_STATUS_FAULT
_FT_HEALTHY_TOKENS = frozenset({"VALID", "TARE_ACTIVE"})
_SPLIT_RANK = {"train": 0, "val": 1, "test": 2, "quarantine": 3}
_QUANTILES = (("q01", 0.01), ("q10", 0.10), ("q50", 0.50), ("q90", 0.90), ("q99", 0.99))
_WELD_NAMES = ["arc_on", "gas_valve_on", "weave_active", "req_travel_speed_mm_s", "meas_current_a", "meas_voltage_v", "meas_wire_feed_mm_min", "weave_amplitude_mm"]
_SCALAR_COLS = (
    ("index", "int64", pa.int64()), ("episode_index", "int64", pa.int64()), ("frame_index", "int64", pa.int64()),
    ("timestamp", "float32", pa.float32()), ("task_index", "int64", pa.int64()), ("is_intervention", "bool", pa.bool_()),
    ("intervention_code", "uint8", pa.uint8()), ("ood_energy_score", "float32", pa.float32()), ("is_ood_trigger", "bool", pa.bool_()),
    ("advantage_label", "int8", pa.int8()), ("safety_verdict", "uint8", pa.uint8()), ("violation_code", "uint16", pa.uint16()),
)

def _r6(v: float) -> float:
    r = round(float(v), 6)
    return 0.0 if r == 0.0 else r

def _nearest_idx(ts_arr: np.ndarray, target: np.ndarray) -> np.ndarray:
    ni = np.clip(np.searchsorted(ts_arr, target), 0, ts_arr.size - 1)
    pi = np.clip(ni - 1, 0, ts_arr.size - 1)
    return np.where(np.abs(ts_arr[pi] - target) < np.abs(ts_arr[ni] - target), pi, ni)

def _interp_cols(grid: np.ndarray, ts: np.ndarray, mat: np.ndarray) -> np.ndarray:
    return np.column_stack([np.interp(grid, ts, mat[:, j]) for j in range(mat.shape[1])]).astype(np.float32)

def _check_depth_range(dmin: float, dmax: float) -> tuple[float, float]:
    if not (db._is_finite(dmin) and db._is_finite(dmax) and 0.0 < dmin < dmax):
        raise ValueError("invalid_depth_range")
    return float(dmin), float(dmax)

def quantize_depth_log12(depth_m: np.ndarray, depth_min_m: float = DEPTH_MIN_M, depth_max_m: float = DEPTH_MAX_M) -> np.ndarray:
    """Log-quantize metric depth [m] to 12-bit gray12le uint16 (0=invalid, 1..4095=[d_min, d_max])."""
    dmin, dmax = _check_depth_range(depth_min_m, depth_max_m)
    arr = np.asarray(depth_m, dtype=np.float64)
    if arr.ndim not in (2, 3) or arr.size == 0:
        raise ValueError("invalid_depth_shape")
    out, valid = np.zeros(arr.shape, dtype=np.uint16), np.isfinite(arr) & (arr > 0.0)
    if np.any(valid):
        lo, hi = math.log(dmin), math.log(dmax)
        out[valid] = np.clip(np.rint(1.0 + 4094.0 * (np.log(np.clip(arr[valid], dmin, dmax)) - lo) / (hi - lo)), 1, 4095).astype(np.uint16)
    return out

def dequantize_depth_log12(codes: np.ndarray, depth_min_m: float = DEPTH_MIN_M, depth_max_m: float = DEPTH_MAX_M) -> np.ndarray:
    """Inverse of quantize_depth_log12: 0 -> 0.0 m (invalid), 1..4095 -> float32 meters."""
    dmin, dmax = _check_depth_range(depth_min_m, depth_max_m)
    arr = np.asarray(codes)
    if arr.ndim not in (2, 3) or arr.size == 0 or arr.dtype not in (np.uint16, np.int32, np.int64):
        raise ValueError("invalid_depth_codes")
    if int(np.min(arr)) < 0 or int(np.max(arr)) > 4095:
        raise ValueError("depth_code_out_of_12bit_range")
    out, valid = np.zeros(arr.shape, dtype=np.float32), arr > 0
    if np.any(valid):
        out[valid] = np.exp(math.log(dmin) + ((arr[valid].astype(np.float64) - 1.0) / 4094.0) * math.log(dmax / dmin)).astype(np.float32)
    return out

def _is_ft_fault_status(st_s: str) -> bool:
    if not isinstance(st_s, str) or not st_s.isascii():
        return True
    parts = [p.strip() for p in st_s.upper().split("|")]
    if not parts or any(not p for p in parts):
        return True
    if parts == ["OK"]:
        return False
    toks = [t[10:] if t.startswith("FT_STATUS_") else t for t in parts]
    return not (len(toks) == len(set(toks)) and "VALID" in toks and all(t in _FT_HEALTHY_TOKENS for t in toks))


def _is_ft_fault_flags(sf: int, allow_zero: bool = True) -> bool:
    if not db._is_int(sf) or sf < 0:
        return True
    if sf == 0:
        return not allow_zero
    if (sf & ~FT_STATUS_MASK) != 0 or (sf & _FT_STATUS_FAULT_BITS) != 0:
        return True
    return (sf & FT_STATUS_VALID) == 0


def _encode_video_ffmpeg(frames: np.ndarray, tmp_path: Path, fps: int, is_depth: bool) -> None:
    exe = imageio_ffmpeg.get_ffmpeg_exe()
    tmp_path.parent.mkdir(parents=True, exist_ok=True)
    if is_depth:
        if frames.ndim != 3 or frames.dtype != np.uint16 or frames.shape[0] == 0 or int(frames.max()) > 4095 or frames.shape[1] < 2 or frames.shape[2] < 2:
            raise ValueError("invalid_depth_video_frames")
        h, w = int(frames.shape[1]), int(frames.shape[2])
        payload = np.ascontiguousarray(frames, dtype="<u2").tobytes()
        cmd = [exe, "-y", "-f", "rawvideo", "-pix_fmt", "gray12le", "-s", f"{w}x{h}", "-r", str(fps), "-i", "pipe:0", "-c:v", "ffv1", "-level", "3", "-pix_fmt", "gray12le", "-f", "matroska", str(tmp_path.resolve())]
    else:
        if frames.ndim != 4 or frames.shape[3] != 3 or frames.dtype != np.uint8 or frames.shape[0] == 0 or frames.shape[1] < 2 or frames.shape[2] < 2 or (frames.shape[1] % 2) or (frames.shape[2] % 2):
            raise ValueError("invalid_rgb_video_frames")
        h, w = int(frames.shape[1]), int(frames.shape[2])
        payload = np.ascontiguousarray(frames, dtype=np.uint8).tobytes()
        cmd = [exe, "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "pipe:0", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-f", "mp4", str(tmp_path.resolve())]
    proc = subprocess.run(cmd, input=payload, capture_output=True, check=False)
    if proc.returncode != 0 or not tmp_path.is_file() or tmp_path.stat().st_size == 0:
        raise RuntimeError(f"ffmpeg_encode_failed:{proc.stderr.decode('utf-8', errors='replace')[-200:]}")

def decode_video_frames(path: Path, width: int, height: int, is_depth: bool = False) -> np.ndarray:
    """Decode encoded RGB (.mp4) or Depth (.mkv ffv1 gray12le) video via imageio_ffmpeg."""
    if not path.is_file() or path.is_symlink() or not (db._is_int(width) and db._is_int(height) and width >= 2 and height >= 2):
        raise ValueError("invalid_video_decode_arguments")
    pix = "gray12le" if is_depth else "rgb24"
    proc = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-i", str(path.resolve()), "-f", "rawvideo", "-pix_fmt", pix, "pipe:1"], capture_output=True, check=False)
    bpf = width * height * (2 if is_depth else 3)
    if proc.returncode != 0 or not proc.stdout or len(proc.stdout) % bpf != 0:
        raise RuntimeError("ffmpeg_decode_failed")
    return np.frombuffer(proc.stdout, dtype=np.dtype("<u2") if is_depth else np.uint8).reshape((-1, height, width) if is_depth else (-1, height, width, 3)).astype(np.uint16 if is_depth else np.uint8, copy=True)

def _resolve_sandbox_file(sdir: Path, rel_path: Any) -> Path:
    fp = _sandbox_dataset_file(sdir, sdir.resolve(), rel_path)
    if fp is None:
        raise ValueError("invalid_d4_frame_path")
    return fp

def _read_d2_stream(sdir: Path) -> tuple[np.ndarray, np.ndarray, bool] | None:
    p_pq, p_jl = sdir / "wrench_ft.parquet", sdir / "force_d2.jsonl"
    if p_pq.is_symlink() or p_jl.is_symlink(): raise ValueError("invalid_stream_path:d2")
    if p_pq.exists() and p_jl.exists(): raise ValueError("ambiguous_d2_stream")
    if not p_pq.exists() and not p_jl.exists(): return None
    ts_l: list[int] = []; fault = False
    if p_jl.exists():
        rows = db._read_jsonl_monotonic(p_jl, "ft-wrench-d2/0.1")
        if not rows:
            raise ValueError("empty_d2_stream")
        w_l: list[list[float]] = []
        for r in rows:
            vec = r["wrench_tcp_comp_n_nm"] if "wrench_tcp_comp_n_nm" in r else [r.get(k) for k in ("fx", "fy", "fz", "tx", "ty", "tz")]
            st_s, sf = r.get("status", "OK"), r.get("status_flags", 0)
            if not (isinstance(vec, list) and len(vec) == 6 and all(db._is_finite(v) for v in vec) and isinstance(st_s, str) and db._is_int(sf) and sf >= 0):
                raise ValueError("corrupt_d2_record")
            fault = fault or _is_ft_fault_status(st_s) or _is_ft_fault_flags(sf, allow_zero=(st_s.strip().upper() == "OK"))
            ts_l.append(int(r["ts_ns"])); w_l.append([float(v) for v in vec])
        return np.array(ts_l, dtype=np.int64), np.array(w_l, dtype=np.float64), fault
    if not p_pq.is_file(): raise ValueError("invalid_stream_path:wrench_ft.parquet")
    tbl, req = pq.read_table(p_pq, use_threads=False), ("ts_ns", "fx", "fy", "fz", "tx", "ty", "tz")
    if tbl.num_rows == 0 or not set(req).issubset(tbl.column_names): raise ValueError("corrupt_d2_parquet")
    if any(not (pa.types.is_floating(tbl.schema.field(k).type) or pa.types.is_integer(tbl.schema.field(k).type)) for k in req[1:]):
        raise ValueError("corrupt_d2_values")
    last_ts = -1
    for ts in tbl["ts_ns"].to_pylist():
        if not db._is_int(ts) or ts <= 0 or ts > db.MAX_I64 or (last_ts >= 0 and ts < last_ts): raise ValueError("corrupt_d2_timestamp")
        last_ts = int(ts); ts_l.append(int(ts))
    mat = np.column_stack([tbl[k].to_numpy().astype(np.float64) for k in req[1:]])
    if not np.all(np.isfinite(mat)): raise ValueError("corrupt_d2_values")
    st_col = tbl["status"].to_pylist() if "status" in tbl.column_names else None
    sf_col = tbl["status_flags"].to_pylist() if "status_flags" in tbl.column_names else None
    if st_col is not None:
        for st_s in st_col:
            if not isinstance(st_s, str): raise ValueError("corrupt_d2_record")
            fault = fault or _is_ft_fault_status(st_s)
    if sf_col is not None:
        for i, sf in enumerate(sf_col):
            if not db._is_int(sf) or sf < 0: raise ValueError("corrupt_d2_record")
            fault = fault or _is_ft_fault_flags(sf, allow_zero=(st_col is None or st_col[i].strip().upper() == "OK"))
    return np.array(ts_l, dtype=np.int64), mat, fault

def _validate_d4_frame(fr: np.ndarray, mod: str) -> np.ndarray:
    if mod == "rgb":
        if fr.ndim != 3 or fr.shape[2] != 3 or fr.dtype != np.uint8 or fr.shape[0] < 2 or fr.shape[1] < 2 or (fr.shape[0] % 2) or (fr.shape[1] % 2):
            raise ValueError("corrupt_rgb_frame")
        return fr.copy()
    if fr.ndim != 2 or fr.dtype not in (np.float32, np.float64) or fr.shape[0] < 2 or fr.shape[1] < 2 or not np.all(np.isfinite(fr)) or float(np.min(fr)) < 0.0:
        raise ValueError("corrupt_depth_values")
    return fr.astype(np.float64, copy=True)

def _scale_depth_array(raw: np.ndarray, depth_scale_m: Any) -> np.ndarray:
    if raw.ndim != 2 or raw.dtype not in (np.uint16, np.float32, np.float64):
        raise ValueError("corrupt_depth_dtype")
    scale = (0.001 if raw.dtype == np.uint16 else 1.0) if depth_scale_m is None else depth_scale_m
    if not (db._is_finite(scale) and float(scale) > 0.0):
        raise ValueError("invalid_depth_scale")
    return _validate_d4_frame(raw.astype(np.float64) * float(scale), "depth")

def _load_d4_frame(fp: Path, mod: str, depth_scale_m: Any) -> np.ndarray:
    ext = fp.suffix.lower()
    if mod == "rgb":
        if ext == ".png":
            with Image.open(fp) as im:
                if im.mode not in ("RGB", "RGBA"): raise ValueError("corrupt_rgb_frame_mode")
                return _validate_d4_frame(np.asarray(im.convert("RGB"), dtype=np.uint8), "rgb")
        if ext == ".npy":
            return _validate_d4_frame(np.load(fp, allow_pickle=False), "rgb")
        raise ValueError(f"unsupported_rgb_ext:{ext}")
    if ext == ".png":
        with Image.open(fp) as im: raw = np.asarray(im)
        if raw.ndim != 2 or raw.dtype not in (np.uint16, np.int32) or (raw.dtype == np.int32 and (int(raw.min()) < 0 or int(raw.max()) > 65535)):
            raise ValueError("corrupt_depth_dtype_expected_16uc1")
        return _scale_depth_array(raw.astype(np.uint16, copy=False), 0.001 if depth_scale_m is None else depth_scale_m)
    if ext == ".npy":
        return _scale_depth_array(np.load(fp, allow_pickle=False), depth_scale_m)
    raise ValueError(f"unsupported_depth_ext:{ext}")

def _read_d4_stream(sdir: Path, mcap_reader: Callable[[Path], list[dict[str, Any]]] | None) -> tuple[dict[str, dict[str, Any]] | None, str]:
    p_mcap, p_man = sdir / "camera.mcap", sdir / "camera_d4_manifest.jsonl"
    if p_mcap.is_symlink() or p_man.is_symlink() or (p_mcap.exists() and not p_mcap.is_file()) or (p_man.exists() and not p_man.is_file()):
        raise ValueError("invalid_stream_path:camera_d4")
    raw_sha = db._file_sha256(p_mcap) if p_mcap.is_file() else ""
    if p_man.is_file():
        rows = db._read_jsonl_monotonic(p_man, "camera-d4/0.1")
        if not rows: raise ValueError("empty_d4_stream")
    elif p_mcap.is_file():
        if mcap_reader is None:
            raise ValueError("mcap_decoder_unavailable:install_mcap_or_provide_camera_d4_manifest")
        rows = mcap_reader(p_mcap)
        if not isinstance(rows, list) or not rows: raise ValueError("empty_d4_mcap_stream")
    else:
        return None, ""
    streams: dict[str, dict[str, Any]] = {}
    for r in rows:
        if not isinstance(r, dict): raise ValueError("corrupt_d4_record")
        ts, cam, mod = r.get("ts_ns"), r.get("camera"), r.get("modality")
        if not (db._is_int(ts) and 0 < ts <= db.MAX_I64 and is_safe_perception_id(cam) and mod in ("rgb", "depth")):
            raise ValueError("corrupt_d4_record")
        vk = f"observation.images.{cam}" if mod == "rgb" else f"observation.images.{cam}_depth"
        if "frame" in r and p_mcap.is_file() and not p_man.is_file():
            raw_fr = np.asarray(r["frame"])
            fr = _scale_depth_array(raw_fr, r.get("depth_scale_m")) if mod == "depth" else _validate_d4_frame(raw_fr, "rgb")
        else:
            fr = _load_d4_frame(_resolve_sandbox_file(sdir, r.get("path")), mod, r.get("depth_scale_m"))
        st = streams.setdefault(vk, {"modality": mod, "ts": [], "frames": [], "shape": fr.shape})
        if st["shape"] != fr.shape or (st["ts"] and int(ts) < st["ts"][-1]):
            raise ValueError(f"corrupt_d4_stream:{vk}")
        st["ts"].append(int(ts)); st["frames"].append(fr)
    for st in streams.values(): st["ts"] = np.array(st["ts"], dtype=np.int64)
    return streams, raw_sha

def _feature_stats(arr: np.ndarray) -> dict[str, Any]:
    mat = arr.reshape(arr.shape[0], -1).astype(np.float64)
    return {
        "min": [_r6(v) for v in np.min(mat, axis=0)], "max": [_r6(v) for v in np.max(mat, axis=0)],
        "mean": [_r6(v) for v in np.mean(mat, axis=0)], "std": [_r6(v) for v in np.std(mat, axis=0)],
        "count": [int(mat.shape[0])], **{qn: [_r6(v) for v in np.quantile(mat, qv, axis=0)] for qn, qv in _QUANTILES},
    }

def _detect_3sigma_outliers(values: list[float], sigma: float) -> list[bool]:
    if len(values) < 4: return [False] * len(values)
    arr = np.array(values, dtype=np.float64)
    med = float(np.median(arr)); rob_s = 1.4826 * float(np.median(np.abs(arr - med)))
    flags: list[bool] = []
    for i, val in enumerate(arr):
        others = np.delete(arr, i); lm, ls = float(np.mean(others)), float(np.std(others))
        loo_scale = max(ls, 0.10 * abs(lm), 1e-6)
        flags.append(bool((rob_s > 1e-9 and (val - med) / rob_s > sigma and val > med * 1.15) or ((val - lm) / loo_scale > sigma and val > lm * 1.15)))
    return flags

def _load_session_meta_and_d1(sdir: Path, seen_sids: set[str]) -> tuple[str, dict[str, Any], list[tuple[Any, ...]], dict[str, Any] | None]:
    mp = sdir / "meta.json"
    if not mp.is_file() or mp.is_symlink(): raise ValueError(f"missing_meta:{sdir}")
    try: meta = db._loads_strict(mp.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, UnicodeDecodeError, ValueError) as exc: raise ValueError(f"corrupt_meta:{sdir}") from exc
    sid = meta.get("session_id") if isinstance(meta, dict) and meta.get("schema_version") == "session/1.0" else None
    if not isinstance(sid, str) or not sid or sid in seen_sids: raise ValueError(f"duplicate_or_invalid_session_id:{sid}")
    sp = sdir / "summary.json"
    if sp.exists() or sp.is_symlink():
        if not sp.is_file() or sp.is_symlink(): raise ValueError(f"invalid_summary_schema:{sdir}")
        sdoc = db._loads_strict(sp.read_text(encoding="utf-8"))
        if not isinstance(sdoc, dict) or sdoc.get("schema_version") != "summary/1.0" or sdoc.get("session_id") != sid:
            raise ValueError(f"invalid_summary_schema:{sdir}")
    chunks, health = db._collect_d1_chunks_and_health(sdir, sid)
    rows: list[dict[str, Any]] = []; last_ts = -1
    for cp in chunks:
        cr = db._read_jsonl_monotonic(cp, ("joint-state-d1/0.1", "joint-state-d1/0.2"), prev_ts=last_ts)
        if cr: last_ts = int(cr[-1]["ts_ns"]); rows.extend(cr)
    if not rows: raise ValueError(f"empty_d1_stream:{sdir.name}")
    return sid, meta, [db._parse_d1_record(r) for r in rows], health

def _compute_skew_window(d1_ts: np.ndarray, meta: dict[str, Any], health: dict[str, Any] | None, max_skew: int, adaptive: bool) -> tuple[int, tuple[int, int] | None, bool]:
    shed_now = bool(health and health.get("d1_shedding_active") is True)
    had_drops = bool(health and db._is_int(health.get("dropped_d1_records")) and health["dropped_d1_records"] > 0)
    eff_skew, shed_win = max_skew, None
    if adaptive:
        pdiffs = np.diff(d1_ts)[np.diff(d1_ts) > 0] if d1_ts.size >= 2 else np.array([], dtype=np.int64)
        if pdiffs.size > 0:
            dt_med = int(np.median(pdiffs))
            if (health and db._is_int(health.get("d1_records_decimated")) and health["d1_records_decimated"] > 0) or dt_med > max_skew:
                eff_skew = max(max_skew, min(db.MAX_ADAPTIVE_SKEW_NS, 2 * dt_med + 1))
        if shed_now or had_drops:
            lo_w, hi_w = int(d1_ts[0]), int(d1_ts[-1])
            st_ns, en_ns = meta.get("started_ts_ns"), meta.get("ended_ts_ns")
            if db._is_int(st_ns) and db._is_int(en_ns) and 0 < st_ns <= lo_w <= hi_w <= en_ns and (en_ns - st_ns) <= 7 * 86_400_000_000_000:
                lo_w, hi_w = min(lo_w, int(st_ns)), (max(hi_w, int(en_ns)) if shed_now else hi_w)
            shed_win = (lo_w, hi_w)
    return eff_skew, shed_win, (shed_now or had_drops)

def export_lerobot_v3_dataset(
    session_dirs: list[Path], output_dir: Path, *, fps: int = DEFAULT_FPS, d9_paths: list[Path] | None = None,
    task_description: str = "generic_robot_manipulation", robot_type: str = "grc_ndof_delta_b3e_csp",
    action_mode: str = "absolute", camera_latency_ms: float = 0.0, action_latency_ms: float = 0.0,
    max_sync_skew_ns: int = 1_000_000, adaptive_skew: bool = False, noop_eps_q: float = 1e-4,
    contact_force_threshold_n: float = 3.0, force_anomaly_sigma: float = 3.0, ood_energy_threshold: float = 5.0,
    depth_min_m: float = DEPTH_MIN_M, depth_max_m: float = DEPTH_MAX_M,
    wrench_history_steps: int = 0, wrench_history_hz: int = 100, mcap_reader: Callable[[Path], list[dict[str, Any]]] | None = None,
) -> dict[str, Any]:
    """Convert validated GRC D1..D10 sessions into an atomic LeRobotDataset v3.0 directory."""
    if not (isinstance(session_dirs, (list, tuple)) and session_dirs and db._is_int(fps) and fps in SUPPORTED_FPS and action_mode in ("absolute", "relative") and isinstance(task_description, str) and task_description.strip() and isinstance(robot_type, str) and robot_type.strip() and db._is_finite(camera_latency_ms) and -500.0 <= camera_latency_ms <= 500.0 and db._is_finite(action_latency_ms) and -500.0 <= action_latency_ms <= 500.0 and db._is_int(max_sync_skew_ns) and max_sync_skew_ns > 0 and isinstance(adaptive_skew, bool) and all(db._is_finite(v) and v >= 0.0 for v in (noop_eps_q, contact_force_threshold_n, ood_energy_threshold)) and db._is_finite(force_anomaly_sigma) and force_anomaly_sigma > 0.0 and db._is_finite(depth_min_m) and db._is_finite(depth_max_m) and 0.0 < depth_min_m < depth_max_m and db._is_int(wrench_history_steps) and 0 <= wrench_history_steps <= 600 and db._is_int(wrench_history_hz) and 10 <= wrench_history_hz <= 1000):
        raise ValueError("invalid_converter_arguments")

    out_dir = Path(output_dir)
    if any(p.is_symlink() for p in (out_dir, out_dir / "meta", out_dir / "data", out_dir / "videos")) or ((out_dir / "videos").exists() and any((out_dir / "videos").rglob("*"))):
        raise FileExistsError("target_exists_or_symlink")
    for rel in ("meta/info.json", "meta/stats.json", "meta/tasks.parquet", "meta/episodes/chunk-000/file-000.parquet", "data/chunk-000/file-000.parquet", "dataset_provenance.json"):
        tgt = out_dir / rel; tmp = tgt.with_name(tgt.name + ".tmp")
        if tgt.exists() or tgt.is_symlink() or tmp.exists() or tmp.is_symlink(): raise FileExistsError(f"target_or_tmp_exists:{tgt.name}")

    dt_ns, cam_lat_ns, act_lat_ns = int(round(1e9 / fps)), int(round(camera_latency_ms * 1e6)), int(round(action_latency_ms * 1e6))
    ext_d9: dict[str, list[dict[str, Any]]] = {}
    for d9p in d9_paths or []:
        for ev in db._read_jsonl_monotonic(Path(d9p), "ai-d9/0.1"):
            ev_sid = ev.get("session_id", "")
            if not isinstance(ev_sid, str): raise ValueError("corrupt_d9_record")
            if ev_sid: ext_d9.setdefault(ev_sid, []).append(ev)

    seen_sids: set[str] = set(); present_streams: set[str] = set(); episodes: list[dict[str, Any]] = []
    act_ref: int | None = None; mask_ref: int | None = None; d2_ref: bool | None = None; d4_ref: dict[str, tuple[str, tuple[int, ...]]] | None = None
    decision_d7 = total_int = total_dur_ns = noop_dropped = noop_exempt = 0

    for sdir_in in session_dirs:
        sdir = Path(sdir_in); sid, meta, p_d1, health = _load_session_meta_and_d1(sdir, seen_sids)
        seen_sids.add(sid); present_streams.update(db._detect_present_streams(sdir))
        act0, mask0 = p_d1[0][2], p_d1[0][3]
        if any(p[2] != act0 or p[3] != mask0 for p in p_d1) or (act_ref is not None and (act0 != act_ref or mask0 != mask_ref)):
            raise ValueError(f"inconsistent_robot_morphology:{sid}")
        act_ref, mask_ref = act0, mask0

        d1_ts = np.array([p[0] for p in p_d1], dtype=np.int64)
        d1_verd, d1_vcode = np.array([p[4] for p in p_d1], dtype=np.uint8), np.array([p[5] for p in p_d1], dtype=np.uint16)
        d1_q, d1_qd, d1_cmd = (np.array([p[idx][:act0] for p in p_d1], dtype=np.float64) for idx in (6, 7, 8))
        st_ns, en_ns = meta.get("started_ts_ns"), meta.get("ended_ts_ns")
        total_dur_ns += int(en_ns - st_ns) if (db._is_int(st_ns) and db._is_int(en_ns) and 0 < st_ns < en_ns) else (max(0, int(d1_ts[-1] - d1_ts[0])) if d1_ts.size >= 2 else 0)
        eff_skew, shed_win, had_shed = _compute_skew_window(d1_ts, meta, health, max_sync_skew_ns, adaptive_skew)

        d7_rows = db._read_jsonl_monotonic(sdir / "operator_events.jsonl", "operator-event/1.0")
        d8_rows, d10_rows, d3_rows, d9_rows = (db._read_optional_stream(sdir / f, s) for f, s in (("ui_events.jsonl", "ui-event/1.0"), ("safety_events.jsonl", "safety-event/1.0"), ("weld_process.jsonl", "weld-d3/0.1"), ("ai_predictions.jsonl", "ai-d9/0.1")))
        d2_data = _read_d2_stream(sdir); d4_data, raw_mcap_sha = _read_d4_stream(sdir, mcap_reader)
        has_d2 = d2_data is not None; d4_sig = {k: (v["modality"], tuple(v["shape"])) for k, v in d4_data.items()} if d4_data else {}
        if (d2_ref is not None and has_d2 != d2_ref) or (d4_ref is not None and d4_sig != d4_ref):
            raise ValueError(f"inconsistent_modalities:{sid}")
        d2_ref, d4_ref = has_d2, d4_sig

        c_skew = 0; d3_ts_l: list[int] = []; d3_vec_l: list[list[float]] = []; d3_flg_l: list[tuple[bool, bool, bool]] = []
        for r in d3_rows:
            req, meas, seq = r.get("requested"), r.get("measured"), r.get("seq")
            st_s, fc_s, arc_on, dry_run = r.get("state"), r.get("fault_code"), r.get("arc_on"), r.get("dry_run")
            gas_on, weave_on, w_amp = r.get("gas_valve_on", False), r.get("weave_active", False), r.get("weave_amplitude_mm", 0.0)
            vals = (req.get("travel_speed_mm_s") if isinstance(req, dict) else None, meas.get("current_a") if isinstance(meas, dict) else None, meas.get("voltage_v") if isinstance(meas, dict) else None, meas.get("wire_feed_mm_min") if isinstance(meas, dict) else None, w_amp)
            if not (isinstance(req, dict) and isinstance(meas, dict) and db._is_int(seq) and 0 <= seq <= 0xFFFFFFFF and isinstance(st_s, str) and st_s and isinstance(fc_s, str) and all(isinstance(b, bool) for b in (arc_on, dry_run, gas_on, weave_on)) and all(db._is_finite(v) for v in vals) and float(vals[0]) >= 0.0 and float(vals[4]) >= 0.0):
                raise ValueError("corrupt_d3_record")
            c_skew = db._check_skew(d1_ts, int(r["ts_ns"]), eff_skew, c_skew, shed_win)
            d3_ts_l.append(int(r["ts_ns"])); d3_flg_l.append((arc_on, gas_on, weave_on))
            d3_vec_l.append([float(arc_on), float(gas_on), float(weave_on), float(vals[0]), float(vals[1]), float(vals[2]), float(vals[3]), float(vals[4])])

        for ev in d8_rows + d10_rows + d9_rows:
            if "session_id" in ev and ev["session_id"] != sid: raise ValueError("corrupt_session_id_mismatch")
            c_skew = db._check_skew(d1_ts, int(ev["ts_ns"]), eff_skew, c_skew, shed_win)
        d8_tsha = next((ev["template_sha256"] for ev in reversed(d8_rows) if isinstance(ev.get("template_sha256"), str) and ev["template_sha256"]), "")
        has_defect = any(isinstance(ev.get("bead_qa_verdict"), str) and ev["bead_qa_verdict"].upper() == "REJECT_DEFECT" for ev in d8_rows)
        d8_bqa = "REJECT_DEFECT" if has_defect else next((ev["bead_qa_verdict"] for ev in reversed(d8_rows) if isinstance(ev.get("bead_qa_verdict"), str) and ev["bead_qa_verdict"]), "")

        d9_m: list[tuple[int, float]] = []
        for ev in d9_rows + ext_d9.get(sid, []):
            c_skew = db._check_skew(d1_ts, int(ev["ts_ns"]), eff_skew, c_skew, shed_win)
            es = ev.get("ood_energy_score", 0.0)
            if not db._is_finite(es): raise ValueError("corrupt_d9_values")
            d9_m.append((int(ev["ts_ns"]), float(es)))
        d9_m.sort(key=lambda x: x[0])

        int_wins: list[tuple[int, int, int, int]] = []; op_acc = False
        for ev in d7_rows:
            ev_n, act_s = ev.get("event"), ev.get("action", "")
            if ("session_id" in ev and ev["session_id"] != sid) or not (isinstance(ev_n, str) and ev_n and isinstance(act_s, str)):
                raise ValueError("corrupt_d7_record")
            ts = int(ev["ts_ns"]); c_skew = db._check_skew(d1_ts, ts, eff_skew, c_skew, shed_win)
            op_acc = op_acc or (ev_n == "operator_accept")
            is_iv = (ev_n in db._INTERVENTION_EVENTS) or (act_s == "jog_override")
            decision_d7 += int(is_iv or ev_n in db._DECISION_EVENTS)
            if is_iv:
                total_int += 1
                int_wins.append((max(0, ts - db.INTERVENTION_BEFORE_NS), min(db.MAX_I64, ts + db.INTERVENTION_AFTER_NS), 2 if ev_n == "operator_reject" else (3 if act_s == "jog_override" else 1), ts))

        for ts in ((int(d2_data[0][0]), int(d2_data[0][-1])) if d2_data is not None else ()):
            c_skew = db._check_skew(d1_ts, ts, max(eff_skew, dt_ns), c_skew, shed_win)
        for st in (d4_data.values() if d4_data is not None else ()):
            for ts in (int(st["ts"][0]) - cam_lat_ns, int(st["ts"][-1]) - cam_lat_ns):
                c_skew = db._check_skew(d1_ts, ts, max(eff_skew, dt_ns), c_skew, shed_win)

        has_safety, has_d2_fault = bool(d10_rows) or bool(np.any(d1_verd >= 2)), bool(d2_data is not None and d2_data[2])
        gap_cuts = [int(i) for i in np.flatnonzero(np.diff(d1_ts) > max(2 * dt_ns, eff_skew))] if (had_shed and d1_ts.size >= 2) else []
        if gap_cuts and not adaptive_skew:
            raise ValueError(f"d1_shedding_gap_requires_adaptive_skew:{sid}")
        cuts = gap_cuts if adaptive_skew else []
        d3_ts_a, d3_vec_a, d3_flg_a = np.array(d3_ts_l, dtype=np.int64), (np.array(d3_vec_l, dtype=np.float32) if d3_vec_l else np.zeros((0, 8), dtype=np.float32)), (np.array(d3_flg_l, dtype=np.bool_) if d3_flg_l else np.zeros((0, 3), dtype=np.bool_))
        d9_ts_a, d9_es_a = np.array([x[0] for x in d9_m], dtype=np.int64), np.array([x[1] for x in d9_m], dtype=np.float32)

        for seg_idx, (s_i, e_i) in enumerate(zip([0] + [c + 1 for c in cuts], cuts + [int(d1_ts.size - 1)])):
            ts_seg = d1_ts[s_i:e_i + 1]
            t_lo, t_hi = int(ts_seg[0]) + max(0, -act_lat_ns), int(ts_seg[-1]) - max(0, act_lat_ns)
            if d2_data is not None: t_lo, t_hi = max(t_lo, int(d2_data[0][0]) - eff_skew), min(t_hi, int(d2_data[0][-1]) + eff_skew)
            for st in (d4_data.values() if d4_data is not None else ()):
                t_lo, t_hi = max(t_lo, int(st["ts"][0]) - cam_lat_ns - dt_ns // 2), min(t_hi, int(st["ts"][-1]) - cam_lat_ns + dt_ns // 2)
            if t_hi < t_lo: continue
            grid = np.arange(t_lo, t_hi + 1, dt_ns, dtype=np.int64)
            if grid.size == 0: continue

            q_rs, qd_rs = _interp_cols(grid, ts_seg, d1_q[s_i:e_i + 1]), _interp_cols(grid, ts_seg, d1_qd[s_i:e_i + 1])
            cmd_rs = _interp_cols(grid + act_lat_ns, ts_seg, d1_cmd[s_i:e_i + 1])
            act_rs = (cmd_rs - q_rs).astype(np.float32) if action_mode == "relative" else cmd_rs
            pick = _nearest_idx(ts_seg, grid); verd_rs, vcode_rs = d1_verd[s_i:e_i + 1][pick], d1_vcode[s_i:e_i + 1][pick]

            weld_rs, wflg_rs = np.zeros((grid.size, 8), dtype=np.float32), np.zeros((grid.size, 3), dtype=np.bool_)
            if d3_ts_a.size > 0:
                zoh = np.searchsorted(d3_ts_a, grid, side="right") - 1; vz = zoh >= 0
                weld_rs[vz], wflg_rs[vz] = d3_vec_a[zoh[vz]], d3_flg_a[zoh[vz]]

            wrench_rs = whist_rs = None
            if d2_data is not None:
                wrench_rs = _interp_cols(grid, d2_data[0], d2_data[1])
                if wrench_history_steps > 0:
                    offs = np.arange(wrench_history_steps - 1, -1, -1, dtype=np.int64) * int(round(1e9 / wrench_history_hz))
                    whist_rs = _interp_cols((grid[:, None] - offs[None, :]).reshape(-1), d2_data[0], d2_data[1]).reshape(grid.size, wrench_history_steps, 6)

            vframes_rs: dict[str, list[np.ndarray]] = {}
            if d4_data is not None:
                ct = grid + cam_lat_ns
                for vk, st in d4_data.items():
                    cp = _nearest_idx(st["ts"], ct)
                    if int(np.max(np.abs(st["ts"][cp] - ct))) > max(dt_ns, eff_skew): raise ValueError(f"camera_sync_skew_exceeded:{vk}")
                    vframes_rs[vk] = [st["frames"][int(idx)] for idx in cp]

            is_int_rs, int_c_rs, has_rej_rs = np.zeros(grid.size, dtype=np.bool_), np.zeros(grid.size, dtype=np.uint8), np.zeros(grid.size, dtype=np.bool_)
            seg_int_cnt = 0
            for lo_w, hi_w, code, ev_ts in int_wins:
                if t_lo <= ev_ts <= t_hi: seg_int_cnt += 1
                m = (grid >= lo_w) & (grid <= hi_w); is_int_rs |= m; int_c_rs[m] = np.maximum(int_c_rs[m], code)
                if code == 2: has_rej_rs |= m
            ood_rs = np.zeros(grid.size, dtype=np.float32)
            if d9_ts_a.size > 0:
                z9 = np.searchsorted(d9_ts_a, grid, side="right") - 1; v9 = z9 >= 0
                ood_rs[v9] = d9_es_a[z9[v9]]

            m_len = int(grid.size)
            if m_len == 1: keep_mask = np.array([True], dtype=np.bool_)
            else:
                nb = np.minimum(np.arange(m_len) + 1, m_len - 1); nb[-1] = m_len - 2
                idle = (np.max(np.abs(q_rs[nb] - q_rs), axis=1) < noop_eps_q) & np.all(wflg_rs[nb] == wflg_rs, axis=1)
                in_c = (np.linalg.norm(wrench_rs[:, :3], axis=1) > contact_force_threshold_n) if wrench_rs is not None else np.zeros(m_len, dtype=np.bool_)
                noop_dropped += int(np.sum(idle & ~in_c)); noop_exempt += int(np.sum(idle & in_c)); keep_mask = (~idle) | in_c
            k_arr = np.flatnonzero(keep_mask); all_noop = k_arr.size == 0
            if all_noop: k_arr = np.array([0], dtype=np.int64)
            tier, a_rsn = ("quarantine_safety", "") if has_safety else (("quarantine_force_anomaly", "ft_status_fault") if has_d2_fault else (("quarantine_defect", "") if has_defect else (("quarantine_noop", "") if all_noop else ("clean", ""))))
            ep_w = wrench_rs[k_arr] if wrench_rs is not None else None
            episodes.append({
                "session_id": sid, "seg_idx": seg_idx, "split": "quarantine" if tier != "clean" else db.assign_deterministic_split(sid),
                "episode_tier": tier, "force_anomaly_reason": a_rsn,
                "force_std_n": float(np.std(np.linalg.norm(ep_w[:, :3], axis=1))) if ep_w is not None else 0.0, "duration_s": float(k_arr.size / fps),
                "q": q_rs[k_arr], "qd": qd_rs[k_arr], "action": act_rs[k_arr], "weld": weld_rs[k_arr], "wrench": ep_w,
                "whist": whist_rs[k_arr] if whist_rs is not None else None, "vframes": {vk: [vf[int(i)] for i in k_arr] for vk, vf in vframes_rs.items()},
                "is_int": is_int_rs[k_arr], "int_code": int_c_rs[k_arr], "has_rej": has_rej_rs[k_arr], "ood_es": ood_rs[k_arr], "ood_trig": ood_rs[k_arr] > float(ood_energy_threshold),
                "verd": verd_rs[k_arr], "vcode": vcode_rs[k_arr], "intervention_count": seg_int_cnt, "template_sha256": d8_tsha,
                "bead_qa_verdict": d8_bqa, "operator_accept": op_acc, "has_d2": has_d2, "has_d3": bool(d3_rows), "has_d4": bool(d4_data), "raw_mcap_sha256": raw_mcap_sha,
            })

    if not episodes or act_ref is None or mask_ref is None: raise ValueError("no_exportable_episodes")
    c_d2 = [i for i, e in enumerate(episodes) if e["episode_tier"] == "clean" and e["has_d2"]]
    if len(c_d2) >= 4:
        ff, df = _detect_3sigma_outliers([episodes[i]["force_std_n"] for i in c_d2], force_anomaly_sigma), _detect_3sigma_outliers([episodes[i]["duration_s"] for i in c_d2], force_anomaly_sigma)
        for pos, ei in enumerate(c_d2):
            if ff[pos] or df[pos]: episodes[ei].update(episode_tier="quarantine_force_anomaly", split="quarantine", force_anomaly_reason="force_std_gt_3sigma" if ff[pos] else "duration_gt_3sigma")

    episodes.sort(key=lambda e: (_SPLIT_RANK[e["split"]], e["session_id"], e["seg_idx"]))
    split_slices: dict[str, str] = {}; split_sessions: dict[str, list[str]] = {k: [] for k in ("train", "val", "test", "quarantine")}
    for sp in ("train", "val", "test", "quarantine"):
        idxs = [i for i, e in enumerate(episodes) if e["split"] == sp]
        if idxs: split_slices[sp] = f"{idxs[0]}:{idxs[-1] + 1}"; split_sessions[sp] = sorted({episodes[i]["session_id"] for i in idxs})

    act_n, vkeys = int(act_ref), sorted((d4_ref or {}).keys())
    vbufs: dict[str, list[np.ndarray]] = {vk: [] for vk in vkeys}; ep_rows: list[dict[str, Any]] = []; g_idx = 0
    for ep_i, ep in enumerate(episodes):
        L = int(ep["q"].shape[0])
        row: dict[str, Any] = {
            "episode_index": ep_i, "tasks": [task_description], "length": L, "data/chunk_index": 0, "data/file_index": 0,
            "dataset_from_index": g_idx, "dataset_to_index": g_idx + L, "ood_max_energy_score": _r6(float(np.max(ep["ood_es"]))),
            **{k: ep[k] for k in ("session_id", "split", "episode_tier", "force_anomaly_reason", "intervention_count", "template_sha256", "bead_qa_verdict", "operator_accept", "has_d2", "has_d3", "has_d4", "raw_mcap_sha256")},
        }
        for vk in vkeys:
            vs = len(vbufs[vk]); vbufs[vk].extend(ep["vframes"][vk])
            row.update({f"videos/{vk}/chunk_index": 0, f"videos/{vk}/file_index": 0, f"videos/{vk}/from_timestamp": _r6(vs / fps), f"videos/{vk}/to_timestamp": _r6((vs + L) / fps)})
        ep_rows.append(row); g_idx += L

    q_cat, qd_cat, act_cat, weld_cat, ood_cat = (np.concatenate([e[k] for e in episodes]) for k in ("q", "qd", "action", "weld", "ood_es"))
    fi_cat = np.concatenate([np.arange(e["q"].shape[0], dtype=np.int64) for e in episodes]); ts_cat = (fi_cat / float(fps)).astype(np.float32)
    c_mask = np.concatenate([np.full(e["q"].shape[0], e["episode_tier"] == "clean", dtype=np.bool_) for e in episodes])
    w_cat = np.concatenate([e["wrench"] for e in episodes]) if d2_ref else None
    sel = c_mask if bool(np.any(c_mask)) else np.ones(g_idx, dtype=np.bool_)
    stats_src = "non_quarantine" if bool(np.any(c_mask)) else "all_frames_fallback"
    stats_doc = {
        "observation.state": _feature_stats(q_cat[sel]), "action": _feature_stats(act_cat[sel]), "observation.joint_vel": _feature_stats(qd_cat[sel]),
        "observation.weld_state": _feature_stats(weld_cat[sel]), "ood_energy_score": _feature_stats(ood_cat[sel].reshape(-1, 1)),
        "timestamp": _feature_stats(ts_cat[sel].reshape(-1, 1)), **({"observation.wrench": _feature_stats(w_cat[sel])} if w_cat is not None else {}),
    }

    jnames = [f"j{i + 1}" for i in range(act_n)]
    features_info: dict[str, Any] = {
        "observation.state": {"dtype": "float32", "shape": [act_n], "names": jnames}, "action": {"dtype": "float32", "shape": [act_n], "names": jnames},
        "observation.joint_vel": {"dtype": "float32", "shape": [act_n], "names": jnames}, "observation.weld_state": {"dtype": "float32", "shape": [8], "names": _WELD_NAMES},
        **{nm: {"dtype": dt, "shape": [1], "names": None} for nm, dt, _ in _SCALAR_COLS},
    }
    adv_cat = np.concatenate([np.where((e["episode_tier"] != "clean") | e["has_rej"], -1, np.where(e["is_int"], 0, 1)).astype(np.int8) for e in episodes])
    d_cols: dict[str, Any] = {
        "index": np.arange(g_idx, dtype=np.int64), "episode_index": np.concatenate([np.full(e["q"].shape[0], i, dtype=np.int64) for i, e in enumerate(episodes)]),
        "frame_index": fi_cat, "timestamp": ts_cat, "task_index": np.zeros(g_idx, dtype=np.int64),
        "observation.state": q_cat.tolist(), "action": act_cat.tolist(), "observation.joint_vel": qd_cat.tolist(), "observation.weld_state": weld_cat.tolist(),
        "is_intervention": np.concatenate([e["is_int"] for e in episodes]), "intervention_code": np.concatenate([e["int_code"] for e in episodes]),
        "ood_energy_score": ood_cat, "is_ood_trigger": np.concatenate([e["ood_trig"] for e in episodes]), "advantage_label": adv_cat,
        "safety_verdict": np.concatenate([e["verd"] for e in episodes]), "violation_code": np.concatenate([e["vcode"] for e in episodes]),
    }
    d_fields: list[tuple[str, pa.DataType]] = [(nm, pt) for nm, _, pt in _SCALAR_COLS] + [("observation.state", pa.list_(pa.float32(), act_n)), ("action", pa.list_(pa.float32(), act_n)), ("observation.joint_vel", pa.list_(pa.float32(), act_n)), ("observation.weld_state", pa.list_(pa.float32(), 8))]
    if w_cat is not None:
        features_info["observation.wrench"] = {"dtype": "float32", "shape": [6], "names": ["fx", "fy", "fz", "tx", "ty", "tz"]}
        d_cols["observation.wrench"] = w_cat.tolist(); d_fields.append(("observation.wrench", pa.list_(pa.float32(), 6)))
        if wrench_history_steps > 0:
            features_info["observation.wrench_history"] = {"dtype": "float32", "shape": [wrench_history_steps, 6], "names": None}
            d_cols["observation.wrench_history"] = np.concatenate([e["whist"] for e in episodes]).tolist(); d_fields.append(("observation.wrench_history", pa.list_(pa.list_(pa.float32(), 6), wrench_history_steps)))

    staged: list[tuple[Path, Path]] = []; created_dirs: list[Path] = []; artifacts: dict[str, dict[str, str]] = {}
    def _ensure_parent(p: Path) -> None:
        anc = [a for a in reversed(p.parents) if a == out_dir or out_dir in a.parents]
        for d in anc:
            if not d.exists(): d.mkdir(); created_dirs.append(d)
    def _stage_pq(key: str, rel: str, tbl: pa.Table) -> None:
        tgt = out_dir / rel; _ensure_parent(tgt); tmp = tgt.with_name(tgt.name + ".tmp"); staged.append((tmp, tgt))
        pq.write_table(tbl, tmp, compression="zstd"); artifacts[key] = {"path": rel, "sha256": db._file_sha256(tmp)}
    def _stage_js(key: str | None, rel: str, payload: dict[str, Any]) -> None:
        tgt = out_dir / rel; _ensure_parent(tgt); tmp = tgt.with_name(tgt.name + ".tmp"); staged.append((tmp, tgt))
        tmp.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
        if key is not None: artifacts[key] = {"path": rel, "sha256": db._file_sha256(tmp)}

    try:
        for vk in vkeys:
            mod, shp = (d4_ref or {})[vk]; is_d = mod == "depth"
            rel = f"videos/{vk}/chunk-000/file-000.{'mkv' if is_d else 'mp4'}"; tgt = out_dir / rel; _ensure_parent(tgt)
            tmp = tgt.with_name(tgt.name + ".tmp"); staged.append((tmp, tgt))
            stack = quantize_depth_log12(np.stack(vbufs[vk], axis=0), depth_min_m, depth_max_m) if is_d else np.stack(vbufs[vk], axis=0).astype(np.uint8)
            _encode_video_ffmpeg(stack, tmp, fps, is_depth=is_d)
            vinfo = {"video.fps": fps, "video.height": int(shp[0]), "video.width": int(shp[1]), "video.is_depth_map": is_d, **({"video.codec": "ffv1", "video.pix_fmt": "gray12le", "video.container": "mkv", "video.use_log": True, "video.depth_min_m": float(depth_min_m), "video.depth_max_m": float(depth_max_m)} if is_d else {"video.codec": "h264", "video.pix_fmt": "yuv420p", "video.container": "mp4"})}
            features_info[vk] = {"dtype": "video", "shape": [int(shp[0]), int(shp[1]), 1 if is_d else 3], "names": ["height", "width", "channel"], "info": vinfo}
            artifacts[f"video:{vk}"] = {"path": rel, "sha256": db._file_sha256(tmp)}

        _stage_pq("data", "data/chunk-000/file-000.parquet", pa.table(d_cols, schema=pa.schema(d_fields)))
        _stage_pq("tasks", "meta/tasks.parquet", pa.table({"task": [task_description], "task_index": [0]}, schema=pa.schema([("task", pa.string()), ("task_index", pa.int64())])))
        _stage_pq("episodes", "meta/episodes/chunk-000/file-000.parquet", pa.Table.from_pylist(ep_rows))
        _stage_js("stats", "meta/stats.json", stats_doc)
        _stage_js("info", "meta/info.json", {
            "codebase_version": "v3.0", "robot_type": robot_type, "fps": int(fps), "total_episodes": len(episodes), "total_frames": g_idx,
            "total_tasks": 1, "total_chunks": 1, "chunks_size": 1000, "data_files_size_in_mb": 100, "video_files_size_in_mb": 200, "splits": split_slices,
            "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet", "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
            "grc_metadata": {"active_joints": act_n, "joint_kind_mask11": int(mask_ref), "units": "ADR-009-SI-rad-m-N-Nm", "depth_range_m": [float(depth_min_m), float(depth_max_m)], "depth_video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mkv", "action_mode": action_mode, "camera_latency_ms": float(camera_latency_ms), "action_latency_ms": float(action_latency_ms), "information_hiding_enforced": True},
            "features": features_info,
        })
        total_hrs = (total_dur_ns / 3.6e12) if total_dur_ns > 0 else 0.0
        tiers: dict[str, int] = {}
        for e in episodes: tiers[e["episode_tier"]] = tiers.get(e["episode_tier"], 0) + 1
        provenance: dict[str, Any] = {
            "schema_version": "lerobot-v3-provenance/0.1", "codebase_version": "v3.0", "compression": "zstd",
            "session_count": len(seen_sids), "episode_count": len(episodes), "total_frames": g_idx, "splits": split_sessions,
            "episode_splits": split_slices, "stats_source": stats_src,
            "observed_intervention_rate": _r6((total_int / decision_d7) if decision_d7 > 0 else 0.0),
            "intervention_rate_per_episode": _r6(total_int / len(episodes)),
            "intervention_rate_per_hour": _r6((total_int / total_hrs) if total_hrs > 0.0 else 0.0),
            "filter_summary": {"episode_tier_counts": tiers, "noop_frames_dropped": noop_dropped, "noop_contact_exempt_frames": noop_exempt, "ood_energy_threshold": float(ood_energy_threshold)},
            "missing_streams": [s for s in db.MISSING_STREAMS if s not in present_streams], "artifacts": artifacts,
        }
        _stage_js(None, "dataset_provenance.json", provenance)
        for tmp, tgt in staged: tmp.replace(tgt)
    except Exception:
        for tmp, _ in staged:
            if tmp.exists(): tmp.unlink(missing_ok=True)
        for d in reversed(created_dirs):
            try: d.rmdir()
            except OSError: pass
        raise
    return provenance
