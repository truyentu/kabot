"""DP3 (MIT) LeRobotDataset v3.0 Trainer, Inference & Live VlaLanBridge Evaluator (V6-U7B; MIT/Apache-2.0/BSD, 0 color XYZ)."""
from __future__ import annotations
import argparse, hashlib, importlib.util, json, math, subprocess, sys, time, types
from pathlib import Path
from typing import Any, Callable
import numpy as np, pyarrow.parquet as pq
from flywheel.lerobot_converter import decode_video_frames, dequantize_depth_log12
from flywheel.model_evaluator import _sandbox_dataset_file, evaluate_digital_twin_policy_gate, is_safe_perception_id
from sim.grc_urdf_generator import _eval_spec_fk, _load_package_spec, _no_symlink, _rot_rpy, compute_fk_pose_error
from sim.maniskill3_grc_pickplace import _GRASP_DZ, _WORKSPACES, PickPlaceWorkpieceGrcEnv, compute_wrist_camera_extrinsics, sample_cropped_xyz_fg_bg
from sim.vla_lan_bridge import VLA_MAX_HORIZON, BridgeEndpoints, VlaLanBridge, validate_zmq_endpoint
DP3_MIT_PINNED_COMMIT, DP3_LICENSE_SPDX, DP3_USE_PC_COLOR = "47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97", "MIT", False
DP3_DEPENDENCY_LICENSES = ["MIT", "Apache-2.0", "BSD-3-Clause", "BSD-2-Clause"]
_MAX_SHADOW_IPC_BYTES, _SHA_HEX = 262_144, frozenset("0123456789abcdef")
class _AttrDict(dict):
    def __getattr__(self, k: str) -> Any:
        try: return self[k]
        except KeyError as exc: raise AttributeError(k) from exc
    def __setattr__(self, k: str, v: Any) -> None: self[k] = v
def _is_int(v: Any) -> bool: return isinstance(v, int) and not isinstance(v, bool)
def _is_finite(v: Any) -> bool: return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))
def _has_bool(x: Any) -> bool: return isinstance(x, (bool, np.bool_)) or (isinstance(x, np.ndarray) and x.dtype == np.bool_) or (isinstance(x, (list, tuple)) and any(_has_bool(e) for e in x))
def _num_ndarray(x: Any, err: str, dtype: Any = np.float64) -> np.ndarray:
    if _has_bool(x) or (r := np.asarray(x)).dtype == np.bool_ or not np.issubdtype(r.dtype, np.number): raise ValueError(err)
    return np.asarray(r, dtype=dtype)
def _file_sha256(p: Path) -> str:
    with p.open("rb") as fh: return hashlib.file_digest(fh, "sha256").hexdigest()
def _strict_json(raw: str) -> Any:
    return json.loads(raw, parse_constant=lambda t: (_ for _ in ()).throw(ValueError(f"non_finite_json:{t}")))
def _safe_json_load(p: Path) -> Any:
    if not p.is_file() or not _no_symlink(p): raise ValueError(f"invalid_or_symlink_json:{p}")
    return _strict_json(p.read_text(encoding="utf-8"))
def _sandbox_file(root: Path, root_res: Path, rel: str) -> Path:
    fp = _sandbox_dataset_file(root, root_res, rel)
    if fp is None or not _no_symlink(fp): raise ValueError(f"missing_or_unsafe_dataset_file:{rel}")
    return fp
def _spec_tcp_tf(spec: dict[str, Any], q: np.ndarray) -> np.ndarray:
    xyz, rpy = _eval_spec_fk(spec, q); tf = np.eye(4, dtype=np.float64); tf[:3, :3] = _rot_rpy((float(rpy[0]), float(rpy[1]), float(rpy[2]))); tf[:3, 3] = xyz; return tf
def _ws_world_bounds(dof: int) -> tuple[float, float, float, float, float, float] | None:
    if (ws := _WORKSPACES.get(dof)) is None: return None
    (x0, x1), (y0, y1), tz = ws["x_rng"], ws["y_rng"], ws["table_z"]; return (x0 - 0.15, x1 + 0.15, y0 - 0.15, y1 + 0.15, tz - 0.02, tz + 0.40)
def validate_xyz_point_cloud(pc: Any, *, min_points: int = 2) -> np.ndarray:
    """Enforce DP3 MIT 0-color XYZ point cloud contract (float32, shape[-1] == 3, finite)."""
    out = _num_ndarray(pc, "dp3_requires_xyz_0color_point_cloud", np.float32)
    if out.ndim not in (2, 3) or out.shape[-1] != 3 or out.shape[-2] < min_points: raise ValueError("dp3_requires_xyz_0color_point_cloud")
    if not np.all(np.isfinite(out)): raise ValueError("non_finite_point_cloud")
    return out
def depth_frame_to_cropped_xyz(depth_m: np.ndarray, *, num_points: int = 256, fovy_rad: float = math.radians(60.0), depth_min_m: float = 0.15, depth_max_m: float = 2.50, crop_xy_m: float = 0.55, seed: int = 0, c2w_opengl: np.ndarray | None = None, world_bounds: tuple[float, float, float, float, float, float] | None = None) -> np.ndarray:
    """Unproject 2D metric depth frame [m] into foreground-prioritized cropped 0-color XYZ float32[N, 3] (camera or world frame)."""
    if not (_is_int(num_points) and 2 <= num_points <= 4096 and _is_finite(fovy_rad) and 0.05 < fovy_rad < math.pi and _is_finite(depth_min_m) and _is_finite(depth_max_m) and 0.0 < depth_min_m < depth_max_m and _is_finite(crop_xy_m) and crop_xy_m > 0.0): raise ValueError("invalid_depth_unproject_args")
    d = _num_ndarray(depth_m, "invalid_depth_frame_shape")
    if d.ndim != 2 or d.shape[0] < 2 or d.shape[1] < 2: raise ValueError("invalid_depth_frame_shape")
    h, w = d.shape; f = 0.5 * float(h) / math.tan(0.5 * float(fovy_rad)); yy, xx = np.mgrid[0:h, 0:w]; valid = np.isfinite(d) & (d >= depth_min_m) & (d <= depth_max_m)
    if not np.any(valid): return np.zeros((num_points, 3), dtype=np.float32)
    dv = d[valid]; x_cv, y_cv = (xx[valid] - 0.5 * (w - 1)) * dv / f, (yy[valid] - 0.5 * (h - 1)) * dv / f
    if c2w_opengl is not None:
        c2w = _num_ndarray(c2w_opengl, "invalid_c2w_opengl")
        if c2w.shape != (4, 4) or not np.all(np.isfinite(c2w)): raise ValueError("invalid_c2w_opengl")
        pts = np.column_stack([x_cv, -y_cv, -dv]) @ c2w[:3, :3].T + c2w[:3, 3]
        if world_bounds is not None:
            bx0, bx1, by0, by1, bz0, bz1 = world_bounds
            pts = pts[(pts[:, 0] >= bx0) & (pts[:, 0] <= bx1) & (pts[:, 1] >= by0) & (pts[:, 1] <= by1) & (pts[:, 2] >= bz0) & (pts[:, 2] <= bz1)]
            if pts.shape[0] == 0: return np.zeros((num_points, 3), dtype=np.float32)
    else:
        pts = np.column_stack([x_cv, y_cv, dv]); in_crop = (np.abs(pts[:, 0]) <= crop_xy_m) & (np.abs(pts[:, 1]) <= crop_xy_m); pts = pts[in_crop] if np.any(in_crop) else pts
    return sample_cropped_xyz_fg_bg(pts, num_points, world_frame=(c2w_opengl is not None))
def compute_energy_score_joint(samples: np.ndarray | list[Any], eval_chunk: np.ndarray | list[Any] | None = None, joint_weights: np.ndarray | list[float] | None = None) -> dict[str, Any]:
    """HIL-UMI Eq. 4-6 Energy Score in joint space matching C++ PolicyCanaryScorer.cpp (0-ULP sequential SortedSum & scaled L2)."""
    s_arr = _num_ndarray(samples, "invalid_energy_score_samples")
    if s_arr.ndim != 3: raise ValueError("invalid_energy_score_samples")
    n, h, dof = s_arr.shape
    if not (1 <= n <= 16 and 1 <= h <= VLA_MAX_HORIZON and 3 <= dof <= 11) or not np.all(np.isfinite(s_arr)) or np.any(np.abs(s_arr) > 1e9): raise ValueError("invalid_energy_score_samples")
    w = np.ones(dof, dtype=np.float64) if joint_weights is None else _num_ndarray(joint_weights, "invalid_joint_weights")
    if w.shape != (dof,) or not np.all(np.isfinite(w)) or np.any(w <= 0.0) or np.any(w > 1e6): raise ValueError("invalid_joint_weights")
    ev_arr = None if eval_chunk is None else _num_ndarray(eval_chunk, "invalid_eval_chunk")
    if ev_arr is not None and (ev_arr.shape != (h, dof) or not np.all(np.isfinite(ev_arr)) or np.any(np.abs(ev_arr) > 1e9)): raise ValueError("invalid_eval_chunk")
    def _seq_sum(it: Any) -> float:
        acc = 0.0
        for v in it: acc += float(v)
        return acc
    def _step_d(a: np.ndarray, b: np.ndarray) -> float:
        sc = w * np.abs(a - b); ms = float(np.max(sc))
        return 0.0 if ms == 0.0 else ms * math.sqrt(_seq_sum((float(v) / ms) ** 2 for v in sc))
    _rho = lambda a, b: _seq_sum(_step_d(a[t], b[t]) for t in range(h)) * (1.0 / float(h))
    pairs = [_rho(s_arr[i], s_arr[j]) for i in range(n) for j in range(i + 1, n)]; mean_spread = (_seq_sum(sorted(pairs)) / float(len(pairs))) if pairs else 0.0
    if ev_arr is not None: mean_eval = _seq_sum(sorted(_rho(ev_arr, s_arr[i]) for i in range(n))) * (1.0 / float(n)); raw_es = mean_eval - 0.5 * mean_spread
    else: mean_eval, raw_es = 0.0, 0.5 * mean_spread
    return {"ood_energy_score": 0.0 if raw_es <= 0.0 else float(raw_es), "mean_eval_distance": float(mean_eval), "mean_pairwise_spread": float(mean_spread), "sample_count": n, "horizon": h}
def load_lerobot_v3_dp3_dataset(dataset_dir: Path, *, splits: tuple[str, ...] = ("train",), n_obs_steps: int = 2, horizon: int = 8, num_points: int = 256, seed: int = 42, robot_yaml: Path | None = None) -> dict[str, Any]:
    """Fail-closed LeRobotDataset v3.0 loader -> DP3 cropped 0-color XYZ windows (0 quarantine leakage)."""
    if not splits or any(s not in ("train", "val", "test") for s in splits): raise ValueError("invalid_or_forbidden_split")
    if not (_is_int(n_obs_steps) and 1 <= n_obs_steps <= 8 and _is_int(horizon) and 1 <= horizon <= VLA_MAX_HORIZON and _is_int(num_points) and 16 <= num_points <= 4096): raise ValueError("invalid_dp3_window_args")
    droot = Path(dataset_dir)
    if not droot.is_dir() or not _no_symlink(droot): raise ValueError("invalid_or_symlink_dataset_dir")
    dres = droot.resolve(); info_p, stats_p, prov_p = (_sandbox_file(droot, dres, r) for r in ("meta/info.json", "meta/stats.json", "dataset_provenance.json"))
    ep_p, data_p = _sandbox_file(droot, dres, "meta/episodes/chunk-000/file-000.parquet"), _sandbox_file(droot, dres, "data/chunk-000/file-000.parquet")
    info, stats, prov = _safe_json_load(info_p), _safe_json_load(stats_p), _safe_json_load(prov_p)
    if not (isinstance(info, dict) and isinstance(stats, dict) and isinstance(prov, dict) and info.get("codebase_version") == "v3.0" and prov.get("schema_version") == "lerobot-v3-provenance/0.1"): raise ValueError("unsupported_lerobot_dataset_version")
    gm, feats, arts = info.get("grc_metadata"), info.get("features"), prov.get("artifacts")
    if not (isinstance(gm, dict) and gm.get("information_hiding_enforced") is True and isinstance(feats, dict) and isinstance(arts, dict)): raise ValueError("invalid_lerobot_metadata")
    dof, fps = gm.get("active_joints"), info.get("fps")
    if not (_is_int(dof) and 3 <= dof <= 11 and fps in (15, 30, 50)): raise ValueError("invalid_lerobot_dof_or_fps")
    for ak, fp in (("info", info_p), ("stats", stats_p), ("episodes", ep_p), ("data", data_p)):
        if not isinstance(arts.get(ak), dict) or _file_sha256(fp) != arts[ak].get("sha256"): raise ValueError(f"dataset_artifact_sha256_mismatch:{ak}")
    depth_key = "observation.images.wrist_depth" if "observation.images.wrist_depth" in feats else next((k for k, sp in feats.items() if isinstance(sp, dict) and sp.get("dtype") == "video" and isinstance(sp.get("info"), dict) and sp["info"].get("video.is_depth_map") is True), None)
    if depth_key is None or not isinstance(feats[depth_key].get("info"), dict): raise ValueError("missing_depth_video_feature")
    vinfo, d_fp = feats[depth_key]["info"], _sandbox_file(droot, dres, f"videos/{depth_key}/chunk-000/file-000.mkv")
    if not isinstance(arts.get(f"video:{depth_key}"), dict) or _file_sha256(d_fp) != arts[f"video:{depth_key}"].get("sha256"): raise ValueError(f"dataset_artifact_sha256_mismatch:video:{depth_key}")
    vw, vh, d_min_r, d_max_r = vinfo.get("video.width"), vinfo.get("video.height"), vinfo.get("video.depth_min_m", 0.15), vinfo.get("video.depth_max_m", 2.50)
    if not (_is_int(vw) and vw >= 2 and _is_int(vh) and vh >= 2 and _is_finite(d_min_r) and _is_finite(d_max_r) and 0.0 < float(d_min_r) < float(d_max_r)): raise ValueError("invalid_depth_video_metadata")
    d_min, d_max = float(d_min_r), float(d_max_r); depth_m = dequantize_depth_log12(decode_video_frames(d_fp, int(vw), int(vh), is_depth=True), d_min, d_max)
    ep_tbl, d_tbl = pq.read_table(ep_p, use_threads=False), pq.read_table(data_p, use_threads=False); total_frames = int(d_tbl.num_rows)
    if not (_is_int(info.get("total_frames")) and _is_int(info.get("total_episodes")) and total_frames == info["total_frames"] and int(ep_tbl.num_rows) == info["total_episodes"] and depth_m.shape[0] == total_frames): raise ValueError("depth_video_frame_count_mismatch")
    if not {"observation.state", "action", "safety_verdict"}.issubset(d_tbl.column_names) or not {"split", "episode_tier", "dataset_from_index", "dataset_to_index"}.issubset(ep_tbl.column_names): raise ValueError("missing_required_parquet_columns")
    states, actions, verdicts = np.asarray(d_tbl["observation.state"].to_pylist(), dtype=np.float32), np.asarray(d_tbl["action"].to_pylist(), dtype=np.float32), np.asarray(d_tbl["safety_verdict"].to_pylist(), dtype=np.int64)
    if states.shape != (total_frames, dof) or actions.shape != (total_frames, dof) or not (np.all(np.isfinite(states)) and np.all(np.isfinite(actions))): raise ValueError("corrupt_or_non_finite_dataset_tensors")
    pkg_spec = _load_package_spec(Path(robot_yaml)) if robot_yaml is not None else None
    if pkg_spec is not None and len(pkg_spec["joints"]) != dof: raise ValueError("dataset_robot_yaml_dof_mismatch")
    pc_frame, wbounds = ("world", _ws_world_bounds(dof)) if pkg_spec is not None else ("wrist_camera", None)
    obs_pcs, obs_qs, act_chunks, ep_ids = [], [], [], []; ep_loaded = quar_excl = 0
    for ep in ep_tbl.to_pylist():
        sp_name, tier = str(ep.get("split", "")), str(ep.get("episode_tier", ""))
        if sp_name in ("train", "val", "test") and tier != "clean": raise ValueError("quarantine_leak_in_clean_split")
        if sp_name == "quarantine" or tier != "clean": quar_excl += 1; continue
        if sp_name not in splits: continue
        rf0, rf1 = ep["dataset_from_index"], ep["dataset_to_index"]
        if not (_is_int(rf0) and _is_int(rf1) and 0 <= rf0 < rf1 <= total_frames): raise ValueError("invalid_episode_index_bounds")
        f0, f1 = int(rf0), int(rf1)
        if np.any(verdicts[f0:f1] >= 2): raise ValueError("safety_reject_frame_in_clean_episode")
        ep_len, ep_q, ep_a = f1 - f0, states[f0:f1], actions[f0:f1]
        ep_pcs = np.stack([depth_frame_to_cropped_xyz(depth_m[f0 + t], num_points=num_points, depth_min_m=d_min, depth_max_m=d_max, seed=seed + f0 + t, c2w_opengl=(compute_wrist_camera_extrinsics(_spec_tcp_tf(pkg_spec, ep_q[t]))[2] if pkg_spec is not None else None), world_bounds=wbounds) for t in range(ep_len)], axis=0)
        for t in range(ep_len):
            hist_i = [max(0, t - k) for k in range(n_obs_steps - 1, -1, -1)]
            obs_pcs.append(ep_pcs[hist_i]); obs_qs.append(ep_q[hist_i]); act_chunks.append(ep_a[[min(ep_len - 1, t + k) for k in range(horizon)]]); ep_ids.append(ep_loaded)
        ep_loaded += 1
    if ep_loaded == 0 or not obs_pcs: raise ValueError("no_clean_episodes_in_split")
    return {"obs_pc": np.stack(obs_pcs, axis=0).astype(np.float32), "obs_state": np.stack(obs_qs, axis=0).astype(np.float32), "actions": np.stack(act_chunks, axis=0).astype(np.float32), "ep_ids": np.asarray(ep_ids, dtype=np.int32), "active_joints": int(dof), "fps": int(fps), "pc_frame": pc_frame, "action_mode": str(gm.get("action_mode", "absolute")), "episodes_loaded": ep_loaded, "quarantine_excluded": quar_excl, "depth_feature_key": depth_key, "depth_range_m": [d_min, d_max], "dataset_info_sha256": _file_sha256(info_p)}
def audit_dp3_mit_repo(dp3_repo_dir: Path, *, expected_commit: str | None = None) -> dict[str, Any]:
    """Fail-closed license & pinned commit SHA audit of scratch-cloned YanjieZe/3D-Diffusion-Policy."""
    exp = DP3_MIT_PINNED_COMMIT if expected_commit is None else expected_commit
    if not isinstance(exp, str) or len(exp) != 40 or not set(exp.lower()).issubset(_SHA_HEX): raise ValueError("invalid_expected_dp3_commit")
    rdir = Path(dp3_repo_dir); lic_p, dp3_py = rdir / "LICENSE", rdir / "3D-Diffusion-Policy" / "diffusion_policy_3d" / "policy" / "dp3.py"
    if not rdir.is_dir() or not _no_symlink(rdir): raise ValueError("invalid_or_symlink_dp3_repo")
    if not lic_p.is_file() or not _no_symlink(lic_p) or not dp3_py.is_file() or not _no_symlink(dp3_py): raise ValueError("incomplete_dp3_repo_layout")
    lic_txt = lic_p.read_text(encoding="utf-8", errors="replace").lower()
    if "mit license" not in lic_txt or "agpl" in lic_txt or "non-commercial" in lic_txt: raise ValueError("dp3_license_audit_failed")
    if not (rdir / ".git").exists() or not _no_symlink(rdir / ".git"): raise ValueError("dp3_repo_missing_git_metadata")
    proc = subprocess.run(["git", "-C", str(rdir), "rev-parse", "HEAD"], capture_output=True, text=True, check=False); head_sha = proc.stdout.strip().lower()
    if proc.returncode != 0 or head_sha != exp.lower(): raise ValueError(f"dp3_commit_sha_mismatch:{head_sha}!={exp}")
    if subprocess.run(["git", "-C", str(rdir), "diff", "--quiet", "HEAD"], capture_output=True, check=False).returncode != 0: raise ValueError("dp3_repo_dirty_tracked_files")
    return {"dp3_repo_dir": str(rdir), "license_spdx": DP3_LICENSE_SPDX, "commit_sha": head_sha, "dp3_pkg_root": str(rdir / "3D-Diffusion-Policy")}
def _encode_knn_feat(pc_hist: np.ndarray, q_hist: np.ndarray, *, world_frame: bool = False) -> np.ndarray:
    p = validate_xyz_point_cloud(pc_hist); p2 = p[-1] if p.ndim == 3 else p; z = p2[:, 2]; m_all = np.mean(p2, axis=0)
    if world_frame: z_hi, z_bg = float(np.max(z)), float(np.quantile(z, 0.10)); c1, c2 = p2[z >= z_hi - 0.03], p2[(z < z_hi - 0.03) & (z > z_bg + 0.005)]
    else: z_lo, z_bg = float(np.min(z)), float(np.quantile(z, 0.90)); c1, c2 = p2[z <= z_lo + 0.03], p2[(z > z_lo + 0.03) & (z < z_bg - 0.015)]
    m1, m2 = (np.mean(c1, axis=0) if c1.size else m_all), (np.mean(c2, axis=0) if c2.size else m_all)
    qh = np.asarray(q_hist, dtype=np.float64); q_cur = qh[-1] if qh.ndim == 2 else qh
    return np.concatenate([m1, m2, q_cur, (qh[-1] - qh[0]) if (qh.ndim == 2 and qh.shape[0] >= 2) else np.zeros_like(q_cur)]).astype(np.float64)
def _import_upstream_dp3(dp3_pkg_root: str) -> tuple[Any, Any, Any, Any]:
    try: import torch; from diffusers.schedulers.scheduling_ddim import DDIMScheduler
    except ImportError as exc: raise ImportError("dp3_mit_torch_requires_linux_gpu_env: install training/requirements-gpu.txt on Linux GPU") from exc
    if "pytorch3d" not in sys.modules and importlib.util.find_spec("pytorch3d") is None:
        p3d, p3d_ops = types.ModuleType("pytorch3d"), types.ModuleType("pytorch3d.ops"); p3d.ops = p3d_ops; sys.modules["pytorch3d"], sys.modules["pytorch3d.ops"] = p3d, p3d_ops  # type: ignore[attr-defined]
    if dp3_pkg_root not in sys.path: sys.path.insert(0, dp3_pkg_root)
    from diffusion_policy_3d.model.common.normalizer import LinearNormalizer; from diffusion_policy_3d.policy.dp3 import DP3
    return torch, DDIMScheduler, DP3, LinearNormalizer
def _build_upstream_dp3_model(dp3_cls: Any, sched_cls: Any, dof: int, num_points: int, n_obs_steps: int, horizon: int, n_action_steps: int) -> Any:
    sched = sched_cls(num_train_timesteps=100, beta_start=0.0001, beta_end=0.02, beta_schedule="squaredcos_cap_v2", clip_sample=True, set_alpha_to_one=True, steps_offset=0, prediction_type="sample")
    return dp3_cls(shape_meta={"obs": {"point_cloud": {"shape": [num_points, 3]}, "agent_pos": {"shape": [dof]}}, "action": {"shape": [dof]}}, noise_scheduler=sched, horizon=horizon, n_action_steps=n_action_steps, n_obs_steps=n_obs_steps, num_inference_steps=10, obs_as_global_cond=True, diffusion_step_embed_dim=64, down_dims=(64, 128), kernel_size=3, n_groups=4, encoder_output_dim=64, use_pc_color=False, pointnet_type="pointnet", pointcloud_encoder_cfg=_AttrDict(in_channels=3, out_channels=64, use_layernorm=True, final_norm="layernorm", normal_channel=False))
class Dp3GrcPolicy:
    """Unified DP3 (MIT, 0-color cropped XYZ PC) policy interface across Cloud GPU & Machine 1 smoke."""
    def __init__(self, *, backend: str, policy_id: str, policy_version: str, policy_sha256: str, active_joints: int, n_obs_steps: int, horizon: int, n_action_steps: int, num_points: int, action_mode: str = "absolute", pc_frame: str = "wrist_camera", checkpoint_path: str = "", knn_state: dict[str, Any] | None = None, torch_model: Any = None, torch_mod: Any = None, device: str = "cpu") -> None:
        if backend not in ("dp3-mit-torch", "smoke-knn"): raise ValueError(f"unsupported_dp3_backend:{backend}")
        if not (is_safe_perception_id(policy_id) and is_safe_perception_id(policy_version) and len(policy_version) <= 64 and isinstance(policy_sha256, str) and len(policy_sha256) == 64 and set(policy_sha256).issubset(_SHA_HEX)): raise ValueError("invalid_dp3_policy_identity")
        if not (_is_int(active_joints) and 3 <= active_joints <= 11 and _is_int(n_obs_steps) and 1 <= n_obs_steps <= 8 and _is_int(horizon) and 1 <= horizon <= VLA_MAX_HORIZON and _is_int(n_action_steps) and 1 <= n_action_steps <= horizon and _is_int(num_points) and 16 <= num_points <= 4096): raise ValueError("invalid_dp3_policy_dimensions")
        if backend == "dp3-mit-torch" and (horizon < 2 or (horizon % 2) != 0): raise ValueError("dp3_torch_requires_even_horizon")
        if action_mode not in ("absolute", "relative") or pc_frame not in ("world", "wrist_camera"): raise ValueError("invalid_dp3_policy_mode_or_frame")
        self.backend, self.policy_id, self.policy_version, self.policy_sha256 = backend, policy_id, policy_version, policy_sha256
        self.active_joints, self.n_obs_steps, self.horizon, self.n_action_steps, self.num_points = active_joints, n_obs_steps, horizon, n_action_steps, num_points
        self.action_mode, self.pc_frame, self.checkpoint_path = action_mode, pc_frame, checkpoint_path
        self.license_spdx, self.dependency_licenses, self.use_pc_color = DP3_LICENSE_SPDX, list(DP3_DEPENDENCY_LICENSES), DP3_USE_PC_COLOR
        self._knn, self._torch_model, self._torch, self._device = knn_state, torch_model, torch_mod, device
    @property
    def policy_meta(self) -> dict[str, Any]:
        return {"policy_id": self.policy_id, "policy_version": self.policy_version, "policy_sha256": self.policy_sha256, "license_spdx": self.license_spdx, "dependency_licenses": list(self.dependency_licenses)}
    def _prepare_obs(self, point_cloud: np.ndarray, agent_pos: np.ndarray, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
        pc = validate_xyz_point_cloud(point_cloud)
        if pc.ndim == 2: pc = np.repeat(pc[None, :, :], self.n_obs_steps, axis=0)
        elif pc.shape[0] != self.n_obs_steps: raise ValueError("invalid_pc_obs_horizon")
        if pc.shape[1] != self.num_points: pc = np.stack([pc[t][rng.choice(pc.shape[1], size=self.num_points, replace=(pc.shape[1] < self.num_points))] for t in range(self.n_obs_steps)], axis=0)
        q = _num_ndarray(agent_pos, "invalid_agent_pos", np.float32)
        if q.ndim == 1:
            if q.shape[0] != self.active_joints: raise ValueError("invalid_agent_pos_dof")
            q = np.repeat(q[None, :], self.n_obs_steps, axis=0)
        elif q.shape != (self.n_obs_steps, self.active_joints): raise ValueError("invalid_agent_pos_shape")
        if not np.all(np.isfinite(q)): raise ValueError("non_finite_agent_pos")
        return pc.astype(np.float32), q
    def predict_chunks(self, point_cloud: np.ndarray, agent_pos: np.ndarray, *, num_samples: int = 4, seed: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """Predict (eval_chunk[H, dof], stochastic_samples[N, H, dof]) from 0-color XYZ PC + agent_pos."""
        if not (_is_int(num_samples) and 1 <= num_samples <= 16) or (seed is not None and not _is_int(seed)): raise ValueError("invalid_num_samples")
        rng = np.random.default_rng(seed); pc_h, q_h = self._prepare_obs(point_cloud, agent_pos, rng)
        if self.backend == "dp3-mit-torch":
            if self._torch_model is None or self._torch is None: raise RuntimeError("torch_model_not_loaded")
            torch, bsz = self._torch, num_samples + 1
            obs = {"point_cloud": torch.from_numpy(np.repeat(pc_h[None, ...], bsz, axis=0)).to(self._device), "agent_pos": torch.from_numpy(np.repeat(q_h[None, ...], bsz, axis=0)).to(self._device)}
            if seed is not None: torch.manual_seed(int(seed))
            with torch.no_grad(): out = self._torch_model.predict_action(obs)
            pred = np.asarray(out["action_pred"].detach().cpu().numpy(), dtype=np.float32)
            if pred.shape != (bsz, self.horizon, self.active_joints) or not np.all(np.isfinite(pred)): raise ValueError("non_finite_dp3_prediction")
            return pred[0].copy(), pred[1:].copy()
        if self._knn is None: raise RuntimeError("knn_model_not_loaded")
        f_mu, f_std, f_bank, a_bank, nn_p95, ep_ids = self._knn["feat_mean"], self._knn["feat_std"], self._knn["feat_bank"], self._knn["action_bank"], float(self._knn["train_nn_p95"]), self._knn.get("ep_ids")
        feat = (_encode_knn_feat(pc_h, q_h, world_frame=(self.pc_frame == "world")) - f_mu) / f_std; dists = np.linalg.norm(f_bank - feat[None, :], axis=1); d_min = float(np.min(dists))
        uniq_ep = np.unique(ep_ids) if (self.pc_frame == "world" and ep_ids is not None and ep_ids.size > 0) else None
        if uniq_ep is not None and uniq_ep.size >= 2:
            d_ph = np.linalg.norm(f_bank[:, 6:] - feat[None, 6:], axis=1) + 0.5 * np.abs(f_bank[:, 2] - feat[2])
            top_i = np.array([int(np.flatnonzero(ep_ids == e)[int(np.argmin(d_ph[ep_ids == e]))]) for e in uniq_ep], dtype=np.int64)
            v_nb, y_nb = f_bank[top_i, :6], a_bank[top_i]; d_v = np.linalg.norm(v_nb - feat[None, :6], axis=1); w = np.exp(-(d_v - float(np.min(d_v))) / 3.0); w /= float(np.sum(w))
            v_bar, y_bar = np.tensordot(w, v_nb, axes=(0, 0)), np.tensordot(w, y_nb, axes=(0, 0)).astype(np.float64)
            dv, dy = v_nb - v_bar[None, :], (y_nb - y_bar[None, ...]).reshape(int(top_i.size), -1); wv = dv * w[:, None]
            mu = np.clip(y_bar + ((feat[:6] - v_bar) @ np.linalg.solve(dv.T @ wv + 0.15 * np.eye(6), wv.T @ dy)).reshape(y_bar.shape), np.min(a_bank, axis=0), np.max(a_bank, axis=0))
            local_std = np.sqrt(np.tensordot(w, (y_nb - y_bar[None, ...]) ** 2, axes=(0, 0)) + 1e-8)
        else:
            k = min(3, int(dists.shape[0])); top_i = np.argpartition(dists, k - 1)[:k]; top_d = dists[top_i]; w = np.exp(-(top_d - float(np.min(top_d))) / max(0.12, 0.10 * nn_p95)); w /= float(np.sum(w))
            mu = np.tensordot(w, a_bank[top_i], axes=(0, 0)).astype(np.float64); local_std = np.sqrt(np.tensordot(w, (a_bank[top_i] - mu[None, ...]) ** 2, axes=(0, 0)) + 1e-8)
        ood_excess = max(0.0, d_min - max(2.5 * nn_p95, 2.5)); spread = (0.008 + 0.12 * local_std) + (ood_excess * 2.0)
        eval_chunk, samples = mu.astype(np.float32), (mu[None, ...] + rng.normal(0.0, 1.0, size=(num_samples, *mu.shape)) * spread[None, ...]).astype(np.float32)
        if not (np.all(np.isfinite(eval_chunk)) and np.all(np.isfinite(samples))): raise ValueError("non_finite_knn_prediction")
        return eval_chunk, samples
def _atomic_write_file(out_p: Path, tmp_p: Path, write_fn: Callable[[Path], None]) -> str:
    try: write_fn(tmp_p); tmp_p.replace(out_p)
    except BaseException:
        if tmp_p.exists() and not tmp_p.is_symlink(): tmp_p.unlink(missing_ok=True)
        raise
    return _file_sha256(out_p)
def train_dp3_policy(dataset_dir: Path, checkpoint_path: Path, *, backend: str = "dp3-mit-torch", dp3_repo_dir: Path | None = None, robot_yaml: Path | None = None, policy_id: str = "dp3_pickplace_grc", policy_version: str = "v0_1_0", n_obs_steps: int = 2, horizon: int = 8, n_action_steps: int = 6, num_points: int = 256, epochs: int = 50, batch_size: int = 32, lr: float = 1e-4, seed: int = 42, device: str = "auto", use_pc_color: bool = False) -> tuple[Dp3GrcPolicy, dict[str, Any]]:
    """Train DP3 (MIT, 0-color cropped XYZ PC) from LeRobotDataset v3.0 and save atomic checkpoint."""
    if use_pc_color is not False: raise ValueError("dp3_forbids_pc_color")
    if backend not in ("dp3-mit-torch", "smoke-knn"): raise ValueError(f"unsupported_dp3_backend:{backend}")
    if not (is_safe_perception_id(policy_id) and is_safe_perception_id(policy_version) and len(policy_version) <= 64 and _is_int(epochs) and 1 <= epochs <= 10000 and _is_int(batch_size) and 1 <= batch_size <= 1024 and _is_finite(lr) and 0.0 < lr <= 1.0 and _is_int(horizon) and 1 <= horizon <= VLA_MAX_HORIZON and _is_int(n_action_steps) and 1 <= n_action_steps <= horizon and _is_int(seed)): raise ValueError("invalid_dp3_train_args")
    out_p, tmp_p = Path(checkpoint_path), Path(checkpoint_path).with_name(Path(checkpoint_path).name + ".tmp")
    if (backend == "smoke-knn" and out_p.suffix != ".npz") or (backend == "dp3-mit-torch" and out_p.suffix != ".pt"): raise ValueError("smoke_knn_requires_npz_checkpoint" if backend == "smoke-knn" else "dp3_torch_requires_pt_checkpoint")
    if not _no_symlink(out_p) or not _no_symlink(tmp_p): raise ValueError("refuse_symlink_output")
    ds = load_lerobot_v3_dp3_dataset(dataset_dir, splits=("train",), n_obs_steps=n_obs_steps, horizon=horizon, num_points=num_points, seed=seed, robot_yaml=robot_yaml)
    dof, n_win, pc_frame = ds["active_joints"], int(ds["actions"].shape[0]), str(ds["pc_frame"])
    meta: dict[str, Any] = {"schema_version": "dp3-grc-ckpt/0.1", "backend": backend, "policy_id": policy_id, "policy_version": policy_version, "license_spdx": DP3_LICENSE_SPDX, "dependency_licenses": list(DP3_DEPENDENCY_LICENSES), "use_pc_color": False, "active_joints": dof, "n_obs_steps": n_obs_steps, "horizon": horizon, "n_action_steps": n_action_steps, "num_points": num_points, "action_mode": ds["action_mode"], "pc_frame": pc_frame, "dataset_info_sha256": ds["dataset_info_sha256"]}
    out_p.parent.mkdir(parents=True, exist_ok=True)
    if backend == "dp3-mit-torch":
        if horizon < 2 or (horizon % 2) != 0: raise ValueError("dp3_torch_requires_even_horizon")
        if n_win < 2: raise ValueError("insufficient_training_windows")
        if dp3_repo_dir is None: raise ValueError("dp3_repo_dir_required_for_torch_backend")
        audit = audit_dp3_mit_repo(dp3_repo_dir); meta["dp3_commit_sha"] = audit["commit_sha"]
        torch, sched_cls, dp3_cls, norm_cls = _import_upstream_dp3(audit["dp3_pkg_root"])
        dev = ("cuda" if torch.cuda.is_available() else "cpu") if device == "auto" else device; torch.manual_seed(seed)
        model = _build_upstream_dp3_model(dp3_cls, sched_cls, dof, num_points, n_obs_steps, horizon, n_action_steps)
        norm = norm_cls(); norm.fit({"point_cloud": ds["obs_pc"], "agent_pos": ds["obs_state"], "action": ds["actions"]}, last_n_dims=1, mode="limits")
        model.set_normalizer(norm); model = model.to(dev)  # Move AFTER set_normalizer so normalizer.params_dict lives on dev
        opt, rng, final_loss = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-6), np.random.default_rng(seed), 0.0; model.train()
        for _ in range(epochs):
            perm, ep_losses = rng.permutation(n_win), []
            for s0 in range(0, n_win, batch_size):
                bi = perm[s0:s0 + batch_size]
                batch = {"obs": {"point_cloud": torch.from_numpy(ds["obs_pc"][bi]).to(dev), "agent_pos": torch.from_numpy(ds["obs_state"][bi]).to(dev)}, "action": torch.from_numpy(ds["actions"][bi]).to(dev)}
                opt.zero_grad(set_to_none=True); loss, _ = model.compute_loss(batch); lv = float(loss.item())
                if not math.isfinite(lv): raise RuntimeError("non_finite_dp3_training_loss")
                loss.backward(); torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0); opt.step(); ep_losses.append(lv)
            final_loss = float(np.mean(ep_losses))
        model.eval()
        sha = _atomic_write_file(out_p, tmp_p, lambda tp: torch.save({"meta": meta, "state_dict": {k: v.detach().cpu() for k, v in model.state_dict().items()}}, tp))
        pol = Dp3GrcPolicy(backend="dp3-mit-torch", policy_id=policy_id, policy_version=policy_version, policy_sha256=sha, active_joints=dof, n_obs_steps=n_obs_steps, horizon=horizon, n_action_steps=n_action_steps, num_points=num_points, action_mode=ds["action_mode"], pc_frame=pc_frame, checkpoint_path=str(out_p), torch_model=model, torch_mod=torch, device=dev)
        return pol, {"backend": backend, "epochs": epochs, "windows": n_win, "final_loss": final_loss, "policy_sha256": sha, "episodes_loaded": ds["episodes_loaded"], "quarantine_excluded": ds["quarantine_excluded"]}
    feats = np.stack([_encode_knn_feat(ds["obs_pc"][i], ds["obs_state"][i], world_frame=(pc_frame == "world")) for i in range(n_win)], axis=0)
    f_mu, f_std = np.mean(feats, axis=0), np.maximum(np.std(feats, axis=0), np.concatenate([np.full(6, 0.01), np.full(feats.shape[1] - 6, 0.05)])); f_bank = (feats - f_mu) / f_std
    if n_win >= 2:
        nn_d = np.empty(n_win, dtype=np.float64)
        for i0 in range(0, n_win, 128):
            sl = slice(i0, min(n_win, i0 + 128)); dm = np.linalg.norm(f_bank[sl, None, :] - f_bank[None, :, :], axis=-1)
            for r in range(dm.shape[0]): dm[r, i0 + r] = np.inf
            nn_d[sl] = np.min(dm, axis=1)
        nn_p95 = float(np.quantile(nn_d, 0.95))
    else: nn_p95 = 1.0
    knn_state = {"feat_mean": f_mu, "feat_std": f_std, "feat_bank": f_bank, "action_bank": ds["actions"].astype(np.float64), "ep_ids": ds["ep_ids"], "train_nn_p95": max(nn_p95, 0.25)}
    def _save_npz(tp: Path) -> None:
        with tp.open("wb") as fh: np.savez_compressed(fh, meta_json=np.array(json.dumps(meta, sort_keys=True, allow_nan=False)), feat_mean=f_mu, feat_std=f_std, feat_bank=f_bank, action_bank=knn_state["action_bank"], ep_ids=ds["ep_ids"], train_nn_p95=np.array([knn_state["train_nn_p95"]], dtype=np.float64))
    sha = _atomic_write_file(out_p, tmp_p, _save_npz)
    pol = Dp3GrcPolicy(backend="smoke-knn", policy_id=policy_id, policy_version=policy_version, policy_sha256=sha, active_joints=dof, n_obs_steps=n_obs_steps, horizon=horizon, n_action_steps=n_action_steps, num_points=num_points, action_mode=ds["action_mode"], pc_frame=pc_frame, checkpoint_path=str(out_p), knn_state=knn_state)
    return pol, {"backend": backend, "epochs": 1, "windows": n_win, "final_loss": 0.0, "policy_sha256": sha, "episodes_loaded": ds["episodes_loaded"], "quarantine_excluded": ds["quarantine_excluded"]}
def load_dp3_policy(checkpoint_path: Path, *, dp3_repo_dir: Path | None = None, device: str = "auto") -> Dp3GrcPolicy:
    """Load and audit a saved DP3 (MIT, 0-color) checkpoint (.npz smoke-knn or .pt dp3-mit-torch)."""
    cp = Path(checkpoint_path)
    if not cp.is_file() or not _no_symlink(cp): raise ValueError("invalid_or_symlink_checkpoint")
    if cp.suffix not in (".npz", ".pt"): raise ValueError("unsupported_checkpoint_suffix")
    sha = _file_sha256(cp)
    def _chk_meta(m: Any, exp_bk: str) -> tuple[str, str, int, int, int, int, int, str, str]:
        if not isinstance(m, dict) or m.get("schema_version") != "dp3-grc-ckpt/0.1" or m.get("backend") != exp_bk or m.get("use_pc_color") is not False or m.get("license_spdx") != DP3_LICENSE_SPDX: raise ValueError("invalid_dp3_checkpoint_metadata")
        pid, pver, amode, pcf = m.get("policy_id"), m.get("policy_version"), m.get("action_mode", "absolute"), m.get("pc_frame", "wrist_camera")
        if not (is_safe_perception_id(pid) and is_safe_perception_id(pver) and len(pver) <= 64 and amode in ("absolute", "relative") and pcf in ("world", "wrist_camera")): raise ValueError("invalid_dp3_checkpoint_metadata")
        dims = tuple(m.get(k) for k in ("active_joints", "n_obs_steps", "horizon", "n_action_steps", "num_points"))
        if not all(_is_int(x) for x in dims): raise ValueError("invalid_dp3_checkpoint_metadata")
        dof_v, to_v, h_v, na_v, np_v = (int(x) for x in dims)  # type: ignore[arg-type]
        if not (3 <= dof_v <= 11 and 1 <= to_v <= 8 and 1 <= h_v <= VLA_MAX_HORIZON and 1 <= na_v <= h_v and 16 <= np_v <= 4096): raise ValueError("invalid_dp3_checkpoint_metadata")
        if exp_bk == "dp3-mit-torch" and (h_v < 2 or (h_v % 2) != 0): raise ValueError("dp3_torch_requires_even_horizon")
        return str(pid), str(pver), dof_v, to_v, h_v, na_v, np_v, str(amode), str(pcf)
    if cp.suffix == ".npz":
        with np.load(cp, allow_pickle=False) as zf:
            if not {"meta_json", "feat_mean", "feat_std", "feat_bank", "action_bank", "train_nn_p95"}.issubset(zf.files): raise ValueError("corrupt_knn_checkpoint_tensors")
            meta = _strict_json(str(zf["meta_json"].item())); pid_m, pver_m, dof_m, to_m, h_m, na_m, np_m, am_m, pf_m = _chk_meta(meta, "smoke-knn")
            p95_a = _num_ndarray(zf["train_nn_p95"], "corrupt_knn_checkpoint_tensors").reshape(-1)
            if p95_a.size != 1 or not (math.isfinite(float(p95_a[0])) and float(p95_a[0]) > 0.0): raise ValueError("corrupt_knn_checkpoint_tensors")
            ep_a: np.ndarray | None = None
            if "ep_ids" in zf.files:
                ep_raw = np.asarray(zf["ep_ids"])
                if ep_raw.dtype == np.bool_ or not np.issubdtype(ep_raw.dtype, np.integer): raise ValueError("corrupt_knn_checkpoint_tensors")
                ep_a = ep_raw.astype(np.int64)
            knn_state = {k: _num_ndarray(zf[k], "corrupt_knn_checkpoint_tensors") for k in ("feat_mean", "feat_std", "feat_bank", "action_bank")} | {"ep_ids": ep_a, "train_nn_p95": float(p95_a[0])}
        fdim, fb, ab, fm, fs = 6 + 2 * dof_m, knn_state["feat_bank"], knn_state["action_bank"], knn_state["feat_mean"], knn_state["feat_std"]
        if fb.ndim != 2 or fb.shape[0] < 1 or fb.shape[1] != fdim or ab.shape != (fb.shape[0], h_m, dof_m) or fm.shape != (fdim,) or fs.shape != (fdim,) or (ep_a is not None and (ep_a.shape != (fb.shape[0],) or np.any(ep_a < 0))) or not (np.all(np.isfinite(fb)) and np.all(np.isfinite(ab)) and np.all(np.isfinite(fm)) and np.all(np.isfinite(fs)) and np.all(fs > 0.0)): raise ValueError("corrupt_knn_checkpoint_tensors")
        return Dp3GrcPolicy(backend="smoke-knn", policy_id=pid_m, policy_version=pver_m, policy_sha256=sha, active_joints=dof_m, n_obs_steps=to_m, horizon=h_m, n_action_steps=na_m, num_points=np_m, action_mode=am_m, pc_frame=pf_m, checkpoint_path=str(cp), knn_state=knn_state)
    if dp3_repo_dir is None: raise ValueError("dp3_repo_dir_required_for_torch_checkpoint")
    audit = audit_dp3_mit_repo(dp3_repo_dir); torch, sched_cls, dp3_cls, _ = _import_upstream_dp3(audit["dp3_pkg_root"])
    dev = ("cuda" if torch.cuda.is_available() else "cpu") if device == "auto" else device; blob = torch.load(cp, map_location=dev, weights_only=True)
    if not isinstance(blob, dict) or not isinstance(blob.get("state_dict"), dict): raise ValueError("invalid_dp3_checkpoint_metadata")
    meta = blob.get("meta"); pid_m, pver_m, dof_m, to_m, h_m, na_m, np_m, am_m, pf_m = _chk_meta(meta, "dp3-mit-torch")
    if meta.get("dp3_commit_sha") != audit["commit_sha"]: raise ValueError("dp3_checkpoint_commit_mismatch")
    model = _build_upstream_dp3_model(dp3_cls, sched_cls, dof_m, np_m, to_m, h_m, na_m); model.load_state_dict(blob["state_dict"]); model = model.to(dev); model.eval()
    return Dp3GrcPolicy(backend="dp3-mit-torch", policy_id=pid_m, policy_version=pver_m, policy_sha256=sha, active_joints=dof_m, n_obs_steps=to_m, horizon=h_m, n_action_steps=na_m, num_points=np_m, action_mode=am_m, pc_frame=pf_m, checkpoint_path=str(cp), torch_model=model, torch_mod=torch, device=dev)
def build_shadow_policy_d9_payload(policy: Dp3GrcPolicy, *, session_id: str, proposal_id: str, samples: np.ndarray, eval_chunk: np.ndarray | None = None, workpiece_frame_id: str = "base", ood_energy_threshold: float = 5.0) -> dict[str, Any]:
    """Build exact SUBMIT_SHADOW_POLICY_CHUNK JSON payload validated by C++ PolicyCanaryScorer.cpp."""
    if not (is_safe_perception_id(session_id) and is_safe_perception_id(proposal_id) and is_safe_perception_id(workpiece_frame_id) and _is_finite(ood_energy_threshold) and 0.0 <= ood_energy_threshold <= 1e9): raise ValueError("invalid_shadow_d9_args")
    s_arr = _num_ndarray(samples, "invalid_shadow_d9_samples")
    if s_arr.ndim != 3 or s_arr.shape[2] != policy.active_joints or not (1 <= s_arr.shape[0] <= 16 and 1 <= s_arr.shape[1] <= VLA_MAX_HORIZON) or not np.all(np.isfinite(s_arr)) or np.any(np.abs(s_arr) > 1e9): raise ValueError("invalid_shadow_d9_samples")
    pl: dict[str, Any] = {"policy_id": policy.policy_id, "policy_version": policy.policy_version, "policy_sha256": policy.policy_sha256, "proposal_id": proposal_id, "session_id": session_id, "workpiece_frame_id": workpiece_frame_id, "action_space": "joint", "active_joints": policy.active_joints, "ood_energy_threshold": float(ood_energy_threshold), "samples": np.round(s_arr, 6).tolist()}
    if eval_chunk is not None:
        ev = _num_ndarray(eval_chunk, "invalid_shadow_d9_eval_chunk")
        if ev.shape != (s_arr.shape[1], policy.active_joints) or not np.all(np.isfinite(ev)) or np.any(np.abs(ev) > 1e9): raise ValueError("invalid_shadow_d9_eval_chunk")
        pl["eval_chunk"] = np.round(ev, 6).tolist()
    if len(json.dumps({"schema_version": "perception-ipc/0.1", "type": "SUBMIT_SHADOW_POLICY_CHUNK", "correlation_id": "x" * max(64, len(proposal_id)), "ts_ms": 9_999_999_999_999, "payload": pl}, allow_nan=False).encode("utf-8")) > _MAX_SHADOW_IPC_BYTES: raise ValueError("shadow_d9_payload_exceeds_256kib")
    return pl
def evaluate_dp3_digital_twin(policy: Dp3GrcPolicy, robot_yaml: Path, output_root: Path, *, num_episodes: int = 10, sim_backend: str = "kinematic-cpu", img_size: int = 64, fps: int = 30, steps_per_episode: int = 60, num_samples: int = 4, seed: int = 42, min_success_rate: float = 0.80) -> dict[str, Any]:
    """Closed-loop PickPlaceWorkpiece-GRC-v0 rollout of DP3 policy -> signed Digital Twin Policy Gate."""
    if not (_is_int(num_episodes) and 1 <= num_episodes <= 200 and _is_int(steps_per_episode) and 1 <= steps_per_episode <= 500 and _is_finite(fps) and 1.0 <= float(fps) <= 1000.0 and _is_int(num_samples) and 1 <= num_samples <= 16 and _is_int(seed) and _is_finite(min_success_rate) and 0.0 <= float(min_success_rate) <= 1.0): raise ValueError("invalid_eval_sim_args")
    root, gate_p = Path(output_root), Path(output_root) / "digital_twin_policy_gate.json"
    if not _no_symlink(root) or not _no_symlink(gate_p): raise ValueError("refuse_symlink_output")
    root.mkdir(parents=True, exist_ok=True); pkg_spec = _load_package_spec(Path(robot_yaml))
    env = PickPlaceWorkpieceGrcEnv(robot_yaml, root / "urdf", backend=sim_backend, img_size=img_size, seed=seed)
    if env.dof != policy.active_joints: raise ValueError("policy_robot_dof_mismatch")
    rollout_eps: list[dict[str, Any]] = []; wbounds = _ws_world_bounds(env.dof)
    for ep in range(num_episodes):
        obs = env.reset(seed=seed + ep)
        def _obs_pc(o: dict[str, Any], s: int) -> np.ndarray:
            if policy.pc_frame == "world" and env.sensor_source == "maniskill3_vulkan_physx": return env.get_cropped_point_cloud(policy.num_points)
            return depth_frame_to_cropped_xyz(o["wrist_depth_mm"].astype(np.float64) * 1e-3, num_points=policy.num_points, seed=s, c2w_opengl=(compute_wrist_camera_extrinsics(_spec_tcp_tf(pkg_spec, o["q"]))[2] if policy.pc_frame == "world" else None), world_bounds=(wbounds if policy.pc_frame == "world" else None))
        pc_hist, q_hist = [_obs_pc(obs, seed + ep)] * policy.n_obs_steps, [obs["q"].copy()] * policy.n_obs_steps
        max_fk, max_f, max_ood, rej_cnt, last_ok, cached_chunk, chunk_i = compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0], float(np.linalg.norm(obs["wrench"][:3])), 0.0, 0, False, None, 0
        for si in range(steps_per_episode):
            if cached_chunk is None or chunk_i >= policy.n_action_steps:
                ev_c, smps = policy.predict_chunks(np.stack(pc_hist, axis=0), np.stack(q_hist, axis=0), num_samples=num_samples, seed=seed + ep * 1000 + si)
                max_ood = max(max_ood, compute_energy_score_joint(smps, ev_c)["ood_energy_score"]); cached_chunk, chunk_i = ev_c, 0
            q_cmd = (obs["q"] + cached_chunk[chunk_i]) if policy.action_mode == "relative" else cached_chunk[chunk_i]; chunk_i += 1
            at_goal = float(np.linalg.norm(obs["obj_xyz"][:2] - obs["goal_xyz"][:2])) <= 0.035 and abs(float(obs["obj_xyz"][2] - obs["goal_xyz"][2])) <= 0.02
            near_obj = (not at_goal) and float(np.linalg.norm(obs["tcp_xyz"] - (obs["obj_xyz"] + np.array([0.0, 0.0, _GRASP_DZ])))) <= 0.045
            over_goal = float(np.linalg.norm(obs["tcp_xyz"][:2] - obs["goal_xyz"][:2])) <= 0.030 and abs(float(obs["tcp_xyz"][2] - (obs["goal_xyz"][2] + _GRASP_DZ))) <= 0.020
            obs, last_ok = env.step(q_cmd, (env.grasped and not over_goal) or (not env.grasped and near_obj and not over_goal), dt_s=1.0 / fps)
            if env.last_limit_violated: rej_cnt += 1
            max_f, max_fk = max(max_f, float(np.linalg.norm(obs["wrench"][:3]))), max(max_fk, compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0])
            pc_hist, q_hist = pc_hist[1:] + [_obs_pc(obs, seed + ep * 1000 + si + 1)], q_hist[1:] + [obs["q"].copy()]
        rollout_eps.append({"episode_id": f"dp3_eval_{env.urdf_meta['robot_name']}_{ep:03d}", "success": bool(last_ok and rej_cnt == 0), "safety_reject_count": rej_cnt, "fk_parity_max_err_m": max_fk, "ood_max_energy_score": round(max_ood, 6), "max_contact_force_n": round(max_f, 4), "steps": steps_per_episode, "shadow_push_attempts": 0, "uses_noncommercial_assets": False})
    return {"episodes": rollout_eps, "digital_twin_gate": evaluate_digital_twin_policy_gate(policy.policy_meta, rollout_eps, gate_p, min_episodes=min(num_episodes, 10), min_success_rate=min_success_rate), "sensor_source": env.sensor_source}
def _rate_limit_waypoints(q_cur: np.ndarray, pred_chunk: np.ndarray, action_mode: str, max_step_rad: float) -> list[list[float]]:
    prev, out = np.asarray(q_cur, dtype=np.float64).copy(), []
    for k in range(pred_chunk.shape[0]):
        tgt = (prev + pred_chunk[k]) if action_mode == "relative" else np.asarray(pred_chunk[k], dtype=np.float64)
        prev = prev + np.clip(tgt - prev, -max_step_rad, max_step_rad); out.append(prev.tolist())
    return out
def run_dp3_live_bridge_eval(policy: Dp3GrcPolicy, endpoints: BridgeEndpoints, *, session_id: str, lane: str = "SHADOW_CANARY", num_cycles: int = 6, num_samples: int = 4, ood_energy_threshold: float = 5.0, operator_confirmed: bool = False, weld_arc_locked_off: bool = True, authority_pct: int = 80, max_step_rad: float = 0.012, action_dt_ns: int = 20_000_000, lease_ns: int = 350_000_000, cycle_sleep_s: float = 0.02, obs_pc_provider: Callable[[dict[str, Any], int], np.ndarray] | None = None, arm_extra_payload: dict[str, Any] | None = None, seed: int = 42) -> dict[str, Any]:
    """Run live 2-machine DP3 policy evaluation over VlaLanBridge (SHADOW_CANARY D9 or ACTIVE_LEAF_SKILL)."""
    if lane not in ("SHADOW_CANARY", "ACTIVE_LEAF_SKILL"): raise ValueError(f"invalid_vla_lane:{lane}")
    if not (is_safe_perception_id(session_id) and _is_int(num_cycles) and 1 <= num_cycles <= 500 and _is_int(num_samples) and 1 <= num_samples <= 16 and _is_finite(ood_energy_threshold) and 0.0 <= ood_energy_threshold <= 1e9 and isinstance(operator_confirmed, bool) and isinstance(weld_arc_locked_off, bool) and _is_int(authority_pct) and 1 <= authority_pct <= 100 and _is_finite(max_step_rad) and 1e-5 <= max_step_rad <= 0.15 and _is_int(action_dt_ns) and _is_int(lease_ns) and _is_finite(cycle_sleep_s) and 0.0 <= cycle_sleep_s <= 5.0 and _is_int(seed)): raise ValueError("invalid_live_bridge_eval_args")
    if lane == "ACTIVE_LEAF_SKILL" and not operator_confirmed: raise PermissionError("active_leaf_skill_requires_operator_confirmed")
    if lane == "ACTIVE_LEAF_SKILL" and obs_pc_provider is None: raise ValueError("active_leaf_skill_requires_obs_pc_provider")
    def _obs_q(o: dict[str, Any]) -> np.ndarray:
        qv = _num_ndarray(o["q11"][:policy.active_joints], "invalid_live_daemon_q11", np.float32)
        if qv.shape != (policy.active_joints,) or not np.all(np.isfinite(qv)): raise ValueError("invalid_live_daemon_q11")
        return qv
    with VlaLanBridge(endpoints, lane=lane) as br:
        br.arm(branch="BRANCH_5B", operator_confirmed=operator_confirmed, weld_arc_locked_off=weld_arc_locked_off, trusted_authority_cap_pct=authority_pct, extra_payload=arm_extra_payload)
        body_exc = False
        try:
            obs0 = br.recv_latest_observation()
            if int(obs0["active_joints"]) != policy.active_joints: raise ValueError("live_daemon_dof_mismatch")
            q0 = _obs_q(obs0)
            pc_hist: list[np.ndarray] = []; q_hist: list[np.ndarray] = [q0.copy()] * policy.n_obs_steps; max_ood, ood_blocked, ood_scores, q_delta_max = 0.0, 0, [], 0.0
            for cy in range(num_cycles):
                obs = obs0 if cy == 0 else br.recv_latest_observation(); q_cur = _obs_q(obs)
                q_delta_max = max(q_delta_max, float(np.max(np.abs(q_cur.astype(np.float64) - q0.astype(np.float64)))))
                pc_cur = validate_xyz_point_cloud(obs_pc_provider(obs, cy)) if obs_pc_provider is not None else np.random.default_rng(seed + cy).uniform([-0.15, -0.15, 0.25], [0.15, 0.15, 0.55], size=(policy.num_points, 3)).astype(np.float32)
                pc_hist, q_hist = (([pc_cur] * policy.n_obs_steps) if not pc_hist else (pc_hist[1:] + [pc_cur])), q_hist[1:] + [q_cur.copy()]
                ev_c, smps = policy.predict_chunks(np.stack(pc_hist, axis=0), np.stack(q_hist, axis=0), num_samples=num_samples, seed=seed + cy)
                es = compute_energy_score_joint(np.round(smps.astype(np.float64), 6), np.round(ev_c.astype(np.float64), 6))["ood_energy_score"]; ood_scores.append(es); max_ood = max(max_ood, es)
                if lane == "ACTIVE_LEAF_SKILL":
                    if es > ood_energy_threshold: ood_blocked += 1
                    else:
                        wps = _rate_limit_waypoints(q_cur, ev_c, policy.action_mode, max_step_rad)
                        br.push_action_chunk(obs, wps, authority_pct=authority_pct, execute_horizon_s=min(policy.n_action_steps, len(wps)), action_dt_ns=action_dt_ns, lease_ns=lease_ns)
                if endpoints.perception_rep:
                    br.submit_shadow_d9(build_shadow_policy_d9_payload(policy, session_id=session_id, proposal_id=f"dp3_{lane.lower()}_{cy:03d}", samples=smps, eval_chunk=ev_c, ood_energy_threshold=ood_energy_threshold), f"dp3-d9-{cy:03d}", sync_controller_d1=(lane == "SHADOW_CANARY"))
                if lane == "ACTIVE_LEAF_SKILL": time.sleep(cycle_sleep_s)
            q_delta_max = max(q_delta_max, float(np.max(np.abs(_obs_q(br.recv_latest_observation()).astype(np.float64) - q0.astype(np.float64)))))
        except BaseException: body_exc = True; raise
        finally:
            try: br.disarm()
            except Exception:
                if not body_exc: raise
        st: dict[str, Any] = {}; dl = time.monotonic() + 4.0
        while time.monotonic() < dl:
            st = br.send_ctrl("GET_VLA_STREAM_STATE", "dp3-eval-final")["payload"]
            if st.get("runner_state") == "IDLE": break
            time.sleep(0.01)
        return {"lane": lane, "policy_id": policy.policy_id, "policy_version": policy.policy_version, "policy_sha256": policy.policy_sha256, "cycles_completed": num_cycles, "chunks_pushed": br.chunks_sent, "ood_blocked_chunks": ood_blocked, "shadow_d9_submitted": br.shadow_d9_submitted, "blocked_local_pushes": br.blocked_local_pushes, "max_ood_energy_score": round(max_ood, 6), "ood_scores": [round(x, 6) for x in ood_scores], "q_delta_max_rad": round(q_delta_max, 6), "accepted_chunks": int(st.get("accepted_chunks", 0)), "pushed_chunks_ctrl": int(st.get("pushed_chunks", 0)), "reject_ticks": int(st.get("reject_ticks", 0)), "blocked_shadow_writes": int(st.get("blocked_shadow_writes", 0)), "runner_state": str(st.get("runner_state", "")), "phase": str(st.get("phase", "")), "last_stop_reason": str(st.get("last_stop_reason", ""))}
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="DP3 (MIT, 0-color XYZ) GRC Trainer & Evaluator"); sub = ap.add_subparsers(dest="cmd", required=True)
    p_tr = sub.add_parser("train"); p_tr.add_argument("--dataset", required=True); p_tr.add_argument("--checkpoint", required=True); p_tr.add_argument("--backend", default="dp3-mit-torch", choices=["dp3-mit-torch", "smoke-knn"]); p_tr.add_argument("--dp3-repo", default=""); p_tr.add_argument("--robot-yaml", default=""); p_tr.add_argument("--epochs", type=int, default=50); p_tr.add_argument("--batch-size", type=int, default=32); p_tr.add_argument("--num-points", type=int, default=256); p_tr.add_argument("--horizon", type=int, default=8); p_tr.add_argument("--n-obs-steps", type=int, default=2); p_tr.add_argument("--n-action-steps", type=int, default=6); p_tr.add_argument("--seed", type=int, default=42)
    p_ev = sub.add_parser("eval-sim"); p_ev.add_argument("--checkpoint", required=True); p_ev.add_argument("--robot-yaml", required=True); p_ev.add_argument("--output", required=True); p_ev.add_argument("--dp3-repo", default=""); p_ev.add_argument("--sim-backend", default="kinematic-cpu", choices=["kinematic-cpu", "maniskill3"]); p_ev.add_argument("--num-episodes", type=int, default=10); p_ev.add_argument("--img-size", type=int, default=64); p_ev.add_argument("--seed", type=int, default=42)
    p_br = sub.add_parser("eval-bridge"); p_br.add_argument("--checkpoint", required=True); p_br.add_argument("--ctrl-rep", required=True); p_br.add_argument("--perc-rep", default=""); p_br.add_argument("--dp3-repo", default=""); p_br.add_argument("--dataset", default=""); p_br.add_argument("--robot-yaml", default=""); p_br.add_argument("--vla-pub-bind", default=""); p_br.add_argument("--vla-pull-bind", default=""); p_br.add_argument("--vla-pub-override", default=""); p_br.add_argument("--vla-pull-override", default=""); p_br.add_argument("--tunnel-host", default=""); p_br.add_argument("--session-id", required=True); p_br.add_argument("--lane", default="SHADOW_CANARY", choices=["SHADOW_CANARY", "ACTIVE_LEAF_SKILL"]); p_br.add_argument("--cycles", type=int, default=6); p_br.add_argument("--operator-confirmed", action="store_true", default=False); p_br.add_argument("--authority-pct", type=int, default=80); p_br.add_argument("--ood-threshold", type=float, default=5.0)
    args = ap.parse_args(argv)
    if args.cmd == "train":
        _, summ = train_dp3_policy(Path(args.dataset), Path(args.checkpoint), backend=args.backend, dp3_repo_dir=Path(args.dp3_repo) if args.dp3_repo else None, robot_yaml=Path(args.robot_yaml) if args.robot_yaml else None, epochs=args.epochs, batch_size=args.batch_size, num_points=args.num_points, horizon=args.horizon, n_obs_steps=args.n_obs_steps, n_action_steps=args.n_action_steps, seed=args.seed)
        print(json.dumps(summ, sort_keys=True)); return 0
    pol = load_dp3_policy(Path(args.checkpoint), dp3_repo_dir=Path(args.dp3_repo) if args.dp3_repo else None)
    if args.cmd == "eval-sim":
        res = evaluate_dp3_digital_twin(pol, Path(args.robot_yaml), Path(args.output), num_episodes=args.num_episodes, sim_backend=args.sim_backend, img_size=args.img_size, seed=args.seed)
        ok = bool(res["digital_twin_gate"]["digital_twin_gate_passed"]); print(json.dumps({"ok": ok, "success_rate": res["digital_twin_gate"]["success_rate"], "sensor_source": res["sensor_source"]}, sort_keys=True)); return 0 if ok else 2
    pc_prov: Callable[[dict[str, Any], int], np.ndarray] | None = None
    if args.dataset:
        if pol.pc_frame == "world" and not args.robot_yaml: raise ValueError("world_frame_policy_requires_robot_yaml")
        pcs_br = load_lerobot_v3_dp3_dataset(Path(args.dataset), splits=("val", "test", "train"), n_obs_steps=pol.n_obs_steps, horizon=pol.horizon, num_points=pol.num_points, robot_yaml=Path(args.robot_yaml) if (args.robot_yaml and pol.pc_frame == "world") else None)["obs_pc"][:, -1]
        pc_prov = lambda _o, cy: pcs_br[cy % pcs_br.shape[0]]
    arm_extra: dict[str, Any] = {}
    if args.vla_pub_bind: arm_extra["pub_bind_endpoint"] = validate_zmq_endpoint(args.vla_pub_bind)
    if args.vla_pull_bind: arm_extra["pull_bind_endpoint"] = validate_zmq_endpoint(args.vla_pull_bind)
    ep = BridgeEndpoints(controller_rep=args.ctrl_rep, perception_rep=args.perc_rep, vla_pub_override=args.vla_pub_override, vla_pull_override=args.vla_pull_override, tunnel_host=args.tunnel_host)
    res = run_dp3_live_bridge_eval(pol, ep, session_id=args.session_id, lane=args.lane, num_cycles=args.cycles, operator_confirmed=args.operator_confirmed, authority_pct=args.authority_pct, ood_energy_threshold=args.ood_threshold, obs_pc_provider=pc_prov, arm_extra_payload=(arm_extra or None))
    d9_ok = (not args.perc_rep) or (res["shadow_d9_submitted"] == args.cycles)
    lane_ok = (res["pushed_chunks_ctrl"] == 0 and res["blocked_shadow_writes"] == 0 and res["q_delta_max_rad"] == 0.0) if args.lane == "SHADOW_CANARY" else (res["chunks_pushed"] == 0 or res["accepted_chunks"] > 0)
    ok = (res["reject_ticks"] == 0) and (res["runner_state"] == "IDLE") and d9_ok and lane_ok; print(json.dumps({"ok": ok, **res}, sort_keys=True)); return 0 if ok else 2
if __name__ == "__main__": raise SystemExit(main())
