"""SmolVLA 450M (Apache-2.0) + Clean-Room Post-VLM Force Branch (FoAR phi + CRAFT VIB) + RTC Adapter (V6-U8 R3)."""
from __future__ import annotations
import argparse, contextlib, importlib.metadata as _imp_md, json, math, re, time, numpy as np, pyarrow.parquet as pq
from pathlib import Path
from typing import Any, Callable
from flywheel.lerobot_converter import decode_video_frames
from flywheel.model_evaluator import _COMMERCIAL_CLEAN_LICENSES, evaluate_digital_twin_policy_gate, is_safe_perception_id
from sim.grc_urdf_generator import _eval_spec_fk, _load_package_spec, _no_symlink, compute_fk_pose_error
from sim.maniskill3_grc_contact_tasks import SUPPORTED_CONTACT_TASKS, TASK_PEG_IN_HOLE, TASK_SURFACE_WIPING, ContactManipulationGrcEnv
from sim.vla_lan_bridge import VLA_COORD_HYBRID_COMPLIANCE, VLA_MAX_HORIZON, BridgeEndpoints, VlaLanBridge, validate_zmq_endpoint
from sim.vla_rtc_controller import NetworkFaultInjector, RtcConfig, RtcController, compute_rtc_soft_mask, integrate_rtc_flow_chunk
from training.dp3_grc_adapter import _atomic_write_file, _file_sha256, _is_finite, _is_int, _num_ndarray, _safe_json_load, _sandbox_file, _strict_json, build_shadow_policy_d9_payload, compute_energy_score_joint
SMOLVLA_MODEL_ID, SMOLVLA_LICENSE_SPDX, VLA_FRAME_BASE = "lerobot/smolvla_base", "Apache-2.0", 1
SMOLVLA_DEPENDENCY_LICENSES = ["Apache-2.0", "MIT", "BSD-3-Clause", "BSD-2-Clause"]
_SHA_HEX, _FORBIDDEN_MODEL_TOKENS = frozenset("0123456789abcdef"), ("agpl", "cc-by-nc", "cc_by_nc", "non-commercial", "noncommercial", "fastsam", "sam-6d", "groot", "safevla")
_RE_LGPL = re.compile(r"(?:(?:library(?:\s+or\s+lesser)?|lesser)\s+(?:general\s+public(?:\s+license)?|gpl)|\blgpl[-_\s]?v?\.?[123]|\blgpl\b)")
_RE_PERM_NC = re.compile(r"(?<!not\s)\bcommercial\s+(?:and|or)\s+non[-_\s]?commercial\b")
_RE_FORB_LIC = re.compile(r"(?:\bagpl\b|\bagpl[-_\s]?v?\.?[123]|\baffero\b|cc[-_\s]?by[-_\s]?nc|non[-_\s]?commercial)")
_RE_STRONG_GPL = re.compile(r"(?:\bgpl\b|\bgpl[-_\s]?v?\.?[123]|gnu\s+general\s+public\s+license)")
_DEFAULT_GATE_W = np.array([0.35, 0.25, 0.20, 0.10, 0.15, 0.10, 0.20, 0.10], dtype=np.float64)
def _tensor_to_np(x: Any) -> np.ndarray:
    if hasattr(x, "detach"):
        t = x.detach(); dt = str(getattr(t, "dtype", ""))
        if hasattr(t, "float") and (dt in ("", "torch.bfloat16", "torch.float16") or dt.startswith("torch.float8")):
            t = t.float()
        return np.asarray(t.cpu().numpy())
    return np.asarray(x)
def _is_finite_real_arr(x: Any) -> bool:
    a = _tensor_to_np(x)
    return a.dtype != np.bool_ and (np.issubdtype(a.dtype, np.floating) or np.issubdtype(a.dtype, np.integer)) and bool(np.all(np.isfinite(a)))
def _collect_installed_licenses() -> list[tuple[str, str]]:
    rows: list[tuple[str, str]] = []; seen: set[tuple[str, str]] = set()
    for d in _imp_md.distributions():
        if (md := d.metadata) is None or not (nm := str(md.get("Name") or "").strip()): continue
        parts = [str(md.get("License-Expression") or ""), str(md.get("License") or "")[:512], *(c for c in (md.get_all("Classifier") or ()) if c.startswith("License ::"))]
        lic = " | ".join(p.strip() for p in parts if p and p.strip())
        if (key := (nm.lower(), lic)) not in seen: seen.add(key); rows.append((nm, lic))
    return rows
def audit_smolvla_runtime_env(installed_packages: list[tuple[str, str]] | None = None, *, allow_lgpl_rd: bool = False) -> dict[str, Any]:
    """Fail-closed Cloud GPU runtime license audit: forbid AGPL/GPL/CC-BY-NC unconditionally; flag LGPL/num2words."""
    if not isinstance(allow_lgpl_rd, bool): raise ValueError("invalid_allow_lgpl_rd")
    pkgs = _collect_installed_licenses() if installed_packages is None else installed_packages
    if not isinstance(pkgs, list) or any(not (isinstance(it, (tuple, list)) and len(it) == 2 and isinstance(it[0], str) and it[0].strip() and isinstance(it[1], str)) for it in pkgs):
        raise ValueError("invalid_installed_packages")
    forbidden: list[dict[str, str]] = []; lgpl: list[dict[str, str]] = []; num2words_inst = False
    for name, lic in sorted(pkgs, key=lambda x: x[0].lower()):
        nm_l, lic_l = name.strip().lower(), lic.lower(); is_n2w = nm_l == "num2words"; num2words_inst = num2words_inst or is_n2w
        is_lgpl = is_n2w or bool(_RE_LGPL.search(lic_l)); lic_clean = _RE_PERM_NC.sub(" ", lic_l)
        if _RE_FORB_LIC.search(lic_clean) or _RE_STRONG_GPL.search(_RE_LGPL.sub(" ", lic_clean)): forbidden.append({"name": name, "license": lic[:160]})
        if is_lgpl: lgpl.append({"name": name, "license": lic[:160] or "LGPL-2.1 (known package)"})
    live_empty = (installed_packages is None) and (len(pkgs) == 0)
    return {"ok": (not live_empty) and (not forbidden) and (allow_lgpl_rd or not lgpl), "commercial_clean": (not live_empty) and (not forbidden) and (not lgpl), "allow_lgpl_rd": allow_lgpl_rd, "packages_scanned": len(pkgs), "num2words_installed": num2words_inst, "forbidden_packages": forbidden, "lgpl_packages": lgpl}
def audit_smolvla_license_manifest(model_id: str = SMOLVLA_MODEL_ID, license_spdx: str = SMOLVLA_LICENSE_SPDX, dependency_licenses: list[str] | None = None) -> dict[str, Any]:
    deps = SMOLVLA_DEPENDENCY_LICENSES if dependency_licenses is None else dependency_licenses
    if not isinstance(model_id, str) or not (3 <= len(model_id) <= 128) or any(tok in model_id.lower() for tok in _FORBIDDEN_MODEL_TOKENS): raise ValueError("forbidden_or_invalid_smolvla_model_id")
    if license_spdx not in _COMMERCIAL_CLEAN_LICENSES or not isinstance(deps, list) or not deps or any(not isinstance(d, str) or d not in _COMMERCIAL_CLEAN_LICENSES for d in deps): raise ValueError("forbidden_or_unknown_smolvla_license")
    return {"model_id": model_id, "license_spdx": license_spdx, "dependency_licenses": list(deps), "commercial_clean": True}
def compute_vib_kl_loss(mu: np.ndarray, logvar: np.ndarray) -> float:
    m, lv = _num_ndarray(mu, "invalid_vib_mu"), _num_ndarray(logvar, "invalid_vib_logvar")
    if m.shape != lv.shape or m.size == 0 or not (np.all(np.isfinite(m)) and np.all(np.isfinite(lv))): raise ValueError("invalid_vib_tensors")
    lv_c = np.clip(lv, -20.0, 20.0); return max(0.0, 0.5 * float(np.mean(np.sum(-lv_c + m * m + np.exp(lv_c) - 1.0, axis=-1))))
def vib_curriculum_beta(epoch: int, total_epochs: int, *, beta_start: float = 1.0, beta_end: float = 0.05) -> float:
    if not (_is_int(epoch) and _is_int(total_epochs) and total_epochs >= 1 and 0 <= epoch < total_epochs and _is_finite(beta_start) and _is_finite(beta_end) and 0.0 < float(beta_end) <= float(beta_start) <= 100.0): raise ValueError("invalid_vib_curriculum_args")
    return float(beta_start) if total_epochs == 1 else float(beta_start) * ((float(beta_end) / float(beta_start)) ** (float(epoch) / float(total_epochs - 1)))
def extract_ft_history_features(wrench_history: np.ndarray) -> np.ndarray:
    wh = _num_ndarray(wrench_history, "invalid_wrench_history")
    if wh.ndim != 2 or wh.shape[0] < 1 or wh.shape[1] != 6 or not np.all(np.isfinite(wh)): raise ValueError("invalid_wrench_history")
    f_mag, t_mag = np.linalg.norm(wh[:, :3], axis=1), np.linalg.norm(wh[:, 3:], axis=1); df = float(np.linalg.norm(wh[-1, :3] - wh[-2, :3])) if wh.shape[0] >= 2 else 0.0
    return np.array([float(f_mag[-1]), float(np.mean(f_mag)), float(np.max(f_mag)), df, float(wh[-1, 2]), float(np.mean(wh[:, 2])), float(t_mag[-1]), float(np.mean(t_mag))], dtype=np.float64)
def compute_contact_gate_phi(wrench_history: np.ndarray, weights: np.ndarray | None = None, bias: float = -2.2) -> float:
    feat, w = extract_ft_history_features(wrench_history), (_DEFAULT_GATE_W if weights is None else _num_ndarray(weights, "invalid_contact_gate_weights").reshape(-1))
    if w.shape != (8,) or not np.all(np.isfinite(w)) or not _is_finite(bias): raise ValueError("invalid_contact_gate_weights")
    return float(1.0 / (1.0 + math.exp(-float(np.clip(float(np.dot(w, feat)) + float(bias), -60.0, 60.0)))))
def apply_contact_force_gate(raw_wrench_d: np.ndarray | list[float], contact_phi: float, *, phi_threshold: float = 0.5, active_axis_mask: int = 0x04, max_force_n: float = 45.0, max_torque_nm: float = 10.0) -> tuple[np.ndarray, int]:
    w6 = _num_ndarray(raw_wrench_d, "invalid_raw_wrench_d").reshape(6).copy()
    if not (np.all(np.isfinite(w6)) and _is_finite(contact_phi) and 0.0 <= float(contact_phi) <= 1.0 and _is_finite(phi_threshold) and 0.0 <= float(phi_threshold) <= 1.0 and _is_int(active_axis_mask) and 0 <= active_axis_mask <= 63 and _is_finite(max_force_n) and float(max_force_n) > 0.0 and _is_finite(max_torque_nm) and float(max_torque_nm) > 0.0): raise ValueError("invalid_contact_force_gate_args")
    if float(contact_phi) <= float(phi_threshold) or active_axis_mask == 0: return np.zeros(6, dtype=np.float64), 0
    w6 *= np.array([(active_axis_mask >> i) & 1 for i in range(6)], dtype=np.float64)
    if (fn := float(np.linalg.norm(w6[:3]))) > float(max_force_n): w6[:3] *= float(max_force_n) / fn
    if (tn := float(np.linalg.norm(w6[3:]))) > float(max_torque_nm): w6[3:] *= float(max_torque_nm) / tn
    return w6, int(active_axis_mask)
def _rgb_descriptor(wrist_rgb: np.ndarray, front_rgb: np.ndarray) -> np.ndarray:
    w, f = _num_ndarray(wrist_rgb, "invalid_rgb_frame", np.float64), _num_ndarray(front_rgb, "invalid_rgb_frame", np.float64)
    if w.ndim != 3 or w.shape[2] != 3 or f.ndim != 3 or f.shape[2] != 3 or not (np.all(np.isfinite(w)) and np.all(np.isfinite(f))): raise ValueError("invalid_rgb_frame")
    wn, fn = w / 255.0, f / 255.0
    _cen = lambda sal: np.zeros(2, dtype=np.float64) if (tot := float(np.sum(sal))) <= 1e-8 else np.array([float(np.sum(sal * np.linspace(-1.0, 1.0, sal.shape[1])[None, :]) / tot), float(np.sum(sal * np.linspace(-1.0, 1.0, sal.shape[0])[:, None]) / tot)], dtype=np.float64)
    return np.concatenate([_cen(np.maximum(fn[..., 1] - fn[..., 2], 0.0) ** 2), _cen(np.maximum(wn[..., 1] - wn[..., 2], 0.0) ** 2), _cen(np.maximum(fn[..., 2] - fn[..., 0], 0.0) ** 2), wn.mean(axis=(0, 1)), fn.mean(axis=(0, 1))]).astype(np.float64)
def load_lerobot_v3_smolvla_force_dataset(dataset_dir: Path, *, splits: tuple[str, ...] = ("train",), horizon: int = 16, wrench_history_steps: int = 20) -> dict[str, Any]:
    if not splits or any(s not in ("train", "val", "test") for s in splits) or not (_is_int(horizon) and 2 <= horizon <= VLA_MAX_HORIZON and _is_int(wrench_history_steps) and 2 <= wrench_history_steps <= 200): raise ValueError("invalid_smolvla_window_args")
    if not (droot := Path(dataset_dir)).is_dir() or not _no_symlink(droot): raise ValueError("invalid_or_symlink_dataset_dir")
    dres = droot.resolve(); info_p, stats_p, prov_p, ep_p, data_p = (_sandbox_file(droot, dres, r) for r in ("meta/info.json", "meta/stats.json", "dataset_provenance.json", "meta/episodes/chunk-000/file-000.parquet", "data/chunk-000/file-000.parquet"))
    info, stats, prov = _safe_json_load(info_p), _safe_json_load(stats_p), _safe_json_load(prov_p)
    if not (isinstance(info, dict) and isinstance(stats, dict) and isinstance(prov, dict) and info.get("codebase_version") == "v3.0" and prov.get("schema_version") == "lerobot-v3-provenance/0.1"): raise ValueError("unsupported_lerobot_dataset_version")
    gm, feats, arts = info.get("grc_metadata"), info.get("features"), prov.get("artifacts")
    if not (isinstance(gm, dict) and gm.get("information_hiding_enforced") is True and isinstance(feats, dict) and isinstance(arts, dict)): raise ValueError("invalid_lerobot_metadata")
    if not (_is_int(dof := gm.get("active_joints")) and 3 <= dof <= 11 and (fps := info.get("fps")) in (15, 30, 50)): raise ValueError("invalid_lerobot_dof_or_fps")
    for ak, fp in (("info", info_p), ("stats", stats_p), ("episodes", ep_p), ("data", data_p)):
        if not isinstance(arts.get(ak), dict) or _file_sha256(fp) != arts[ak].get("sha256"): raise ValueError(f"dataset_artifact_sha256_mismatch:{ak}")
    vframes: dict[str, np.ndarray] = {}
    for vk in ("observation.images.wrist", "observation.images.front"):
        if vk not in feats or not isinstance(feats[vk].get("info"), dict): raise ValueError(f"missing_rgb_video_feature:{vk}")
        vi, vp = feats[vk]["info"], _sandbox_file(droot, dres, f"videos/{vk}/chunk-000/file-000.mp4"); vw, vh = vi.get("video.width"), vi.get("video.height")
        if not (_is_int(vw) and vw >= 2 and _is_int(vh) and vh >= 2) or not isinstance(arts.get(f"video:{vk}"), dict) or _file_sha256(vp) != arts[f"video:{vk}"].get("sha256"): raise ValueError(f"dataset_artifact_sha256_mismatch:video:{vk}")
        vframes[vk] = decode_video_frames(vp, int(vw), int(vh), is_depth=False)
    ep_tbl, d_tbl = pq.read_table(ep_p, use_threads=False), pq.read_table(data_p, use_threads=False); n_fr = int(d_tbl.num_rows)
    if not (_is_int(info.get("total_frames")) and _is_int(info.get("total_episodes")) and n_fr == info["total_frames"] and int(ep_tbl.num_rows) == info["total_episodes"] and all(vf.shape[0] == n_fr for vf in vframes.values())): raise ValueError("rgb_video_frame_count_mismatch")
    if not {"observation.state", "action", "observation.wrench", "observation.wrench_history", "safety_verdict"}.issubset(d_tbl.column_names) or not {"split", "episode_tier", "dataset_from_index", "dataset_to_index"}.issubset(ep_tbl.column_names): raise ValueError("missing_required_contact_columns")
    states, actions, wrenches, whists, verdicts = (np.asarray(d_tbl[c].to_pylist(), dtype=dt) for c, dt in (("observation.state", np.float32), ("action", np.float32), ("observation.wrench", np.float32), ("observation.wrench_history", np.float32), ("safety_verdict", np.int64)))
    if states.shape != (n_fr, dof) or actions.shape != (n_fr, dof) or wrenches.shape != (n_fr, 6) or whists.shape != (n_fr, wrench_history_steps, 6) or not all(np.all(np.isfinite(a)) for a in (states, actions, wrenches, whists)): raise ValueError("corrupt_or_non_finite_contact_tensors")
    vis_l, q_l, wh_l, act_l, wd_l, cl_l, ep_ids, keep_idx = [], [], [], [], [], [], [], []; ep_loaded = quar_excl = 0
    for ep in ep_tbl.to_pylist():
        sp_n, tier = str(ep.get("split", "")), str(ep.get("episode_tier", ""))
        if sp_n in ("train", "val", "test") and tier != "clean": raise ValueError("quarantine_leak_in_clean_split")
        if sp_n == "quarantine" or tier != "clean": quar_excl += 1; continue
        if sp_n not in splits: continue
        rf0, rf1 = ep.get("dataset_from_index"), ep.get("dataset_to_index")
        if not (_is_int(rf0) and _is_int(rf1) and 0 <= rf0 < rf1 <= n_fr): raise ValueError("invalid_episode_index_bounds")
        f0, f1 = int(rf0), int(rf1)
        if np.any(verdicts[f0:f1] >= 2): raise ValueError("safety_reject_frame_in_clean_episode")
        for t in range(f1 - f0):
            gi = f0 + t; idx_h = [min(f1 - 1, gi + k) for k in range(horizon)]; w_tgt = np.mean(wrenches[idx_h], axis=0)
            vis_l.append(_rgb_descriptor(vframes["observation.images.wrist"][gi], vframes["observation.images.front"][gi])); q_l.append(states[gi]); wh_l.append(whists[gi]); act_l.append(actions[idx_h]); wd_l.append(w_tgt); cl_l.append(1.0 if float(np.linalg.norm(w_tgt[:3])) > 3.0 else 0.0); ep_ids.append(ep_loaded); keep_idx.append(gi)
        ep_loaded += 1
    if ep_loaded == 0: raise ValueError("no_clean_episodes_in_split")
    return {"vis_feat": np.stack(vis_l).astype(np.float32), "obs_state": np.stack(q_l).astype(np.float32), "obs_wrench_hist": np.stack(wh_l).astype(np.float32), "actions": np.stack(act_l).astype(np.float32), "target_wrench": np.stack(wd_l).astype(np.float32), "contact_labels": np.asarray(cl_l, dtype=np.float32), "ep_ids": np.asarray(ep_ids, dtype=np.int32), "active_joints": int(dof), "fps": int(fps), "wrench_history_steps": int(whists.shape[1]), "episodes_loaded": ep_loaded, "quarantine_excluded": quar_excl, "dataset_info_sha256": _file_sha256(info_p), "wrist_rgb": vframes["observation.images.wrist"][keep_idx], "front_rgb": vframes["observation.images.front"][keep_idx]}
def _import_smolvla_torch() -> tuple[Any, Any]:
    try: import torch; from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    except ImportError as exc: raise ImportError("smolvla_lerobot_torch_requires_linux_gpu_env: install training/requirements-gpu.txt on Linux GPU") from exc
    return torch, SmolVLAPolicy
def _is_num2words_err(exc: BaseException) -> bool:
    cur: BaseException | None = exc; seen: set[int] = set()
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        if "num2words" in str(cur).lower(): return True
        cur = cur.__cause__ if cur.__cause__ is not None else cur.__context__
    return False
def _load_smolvla_base_model(policy_cls: Any, model_id: str, dev: str) -> Any:
    try: return policy_cls.from_pretrained(model_id).to(dev)
    except (ImportError, RuntimeError) as exc:
        if _is_num2words_err(exc): raise ImportError(f"smolvla_num2words_lgpl21_required:{exc}") from exc
        raise
def _build_autotokenizer_preproc(cfg: Any, dev: str) -> Callable[[dict[str, Any]], dict[str, Any]] | None:
    vlm_name = getattr(cfg, "vlm_model_name", None)
    if not isinstance(vlm_name, str) or not vlm_name.strip(): return None
    if any(tok in vlm_name.lower() for tok in _FORBIDDEN_MODEL_TOKENS): raise ValueError("forbidden_or_invalid_smolvla_model_id")
    try: from transformers import AutoTokenizer
    except ImportError as exc:
        if _is_num2words_err(exc) or getattr(exc, "name", None) in ("transformers", None): return None
        raise
    try: tok = AutoTokenizer.from_pretrained(vlm_name)
    except (ImportError, RuntimeError) as exc:
        if _is_num2words_err(exc): return None
        raise
    if getattr(tok, "pad_token", None) is None and getattr(tok, "eos_token", None) is not None: tok.pad_token = tok.eos_token
    raw_ml = getattr(cfg, "tokenizer_max_length", 48); mlen = max(4, min(128, int(raw_ml) if _is_int(raw_ml) else 48))
    def _pre(obs: dict[str, Any]) -> dict[str, Any]:
        raw_t = obs.get("task", [""]); t_list = [str(t) for t in (raw_t if isinstance(raw_t, list) else [raw_t])] or [""]
        enc = tok(t_list, padding="max_length", truncation=True, max_length=mlen, return_tensors="pt")
        am = enc["attention_mask"].bool() if hasattr(enc["attention_mask"], "bool") else enc["attention_mask"]
        return {**obs, "observation.language.tokens": enc["input_ids"].to(dev), "observation.language.attention_mask": am.to(dev)}
    return _pre
def _load_smolvla_processors(model_id: str, model: Any, dev: str) -> tuple[Any, Any]:
    if (cfg := getattr(model, "config", None)) is None: return None, None
    try: from lerobot.policies.factory import make_pre_post_processors
    except (ImportError, RuntimeError) as exc:
        if _is_num2words_err(exc):
            if (pre := _build_autotokenizer_preproc(cfg, dev)) is not None: return pre, None
            raise ImportError(f"smolvla_num2words_lgpl21_required:{exc}") from exc
        if isinstance(exc, ImportError) and getattr(exc, "name", None) in ("lerobot.policies.factory", "lerobot.policies", "lerobot"):
            return _build_autotokenizer_preproc(cfg, dev), None
        raise
    try: return make_pre_post_processors(cfg, pretrained_path=model_id, preprocessor_overrides={"device_processor": {"device": str(dev)}})
    except (ImportError, RuntimeError) as exc:
        if _is_num2words_err(exc):
            if (pre := _build_autotokenizer_preproc(cfg, dev)) is not None: return pre, None
            raise ImportError(f"smolvla_num2words_lgpl21_required:{exc}") from exc
        raise
def _smolvla_base_predict(torch: Any, model: Any, wrist_rgb: np.ndarray, front_rgb: np.ndarray, q_cur: np.ndarray, task_str: str, horizon: int, dof: int, dev: str, preproc: Any = None, postproc: Any = None) -> tuple[np.ndarray, dict[str, Any]]:
    _chw = lambda im: torch.from_numpy((np.transpose(np.asarray(im, dtype=np.float32), (2, 0, 1))[None, ...] / 255.0).copy()).to(dev)
    cfg = getattr(model, "config", None); img_f = getattr(cfg, "image_features", None); ikeys = (list(img_f.keys()) if isinstance(img_f, dict) else list(img_f)) if img_f else ["observation.images.wrist", "observation.images.front"]
    w_t, f_t, st_f = _chw(wrist_rgb), _chw(front_rgb), getattr(cfg, "robot_state_feature", None); exp_s = int(st_f.shape[0]) if (st_f is not None and getattr(st_f, "shape", None)) else int(q_cur.shape[0])
    q_in = q_cur[:exp_s] if q_cur.shape[0] >= exp_s else np.pad(q_cur, (0, exp_s - q_cur.shape[0])); obs_t: dict[str, Any] = {**{k: (w_t if i == 0 else f_t) for i, k in enumerate(ikeys)}, "observation.state": torch.from_numpy(q_in.astype(np.float32)[None, :]).to(dev), "task": [task_str]}
    if preproc is not None: obs_t = {k: (v.to(dev) if hasattr(v, "to") else v) for k, v in preproc(obs_t).items()}
    elif "observation.language.tokens" not in obs_t:
        mlen = max(4, min(128, int(getattr(cfg, "tokenizer_max_length", 16)))); tb, am, raw_b = np.zeros((1, mlen), dtype=np.int64), np.zeros((1, mlen), dtype=np.bool_), (task_str.encode("ascii", "ignore")[:mlen] or b"t")
        tb[0, :len(raw_b)], am[0, :len(raw_b)] = list(raw_b), True; obs_t["observation.language.tokens"], obs_t["observation.language.attention_mask"] = torch.from_numpy(tb).to(dev), torch.from_numpy(am).to(dev)
    raw = model.predict_action_chunk(obs_t) if hasattr(model, "predict_action_chunk") else model.select_action(obs_t); raw = postproc(raw) if postproc is not None else raw
    return _coerce_torch_chunk(_tensor_to_np(raw), horizon, dof), obs_t
def _build_post_vlm_force_head(torch: Any, horizon: int, dof: int, dev: str) -> Any:
    class _PostVlmForceVibHead(torch.nn.Module):
        def __init__(self) -> None: super().__init__(); self.vib = torch.nn.Linear(12, 12); self.core = torch.nn.Sequential(torch.nn.Linear(14 + dof, 64), torch.nn.ReLU(), torch.nn.Linear(64, 1 + 6 + horizon * dof))
        def forward(self, vis_x: Any, q_x: Any, ft_x: Any) -> tuple[Any, Any, Any, Any, Any]:
            vb = self.vib(vis_x); mu, lv = vb[:, :6], torch.clamp(vb[:, 6:], -10.0, 10.0); z = mu + torch.exp(0.5 * lv) * torch.randn_like(mu) if self.training else mu; y = self.core(torch.cat([z, q_x, ft_x], dim=-1))
            return torch.sigmoid(y[:, :1]), y[:, 1:7], y[:, 7:], mu, lv
    return _PostVlmForceVibHead().to(dev)
def _coerce_torch_chunk(raw_arr: np.ndarray, horizon: int, dof: int) -> np.ndarray:
    a = np.asarray(raw_arr, dtype=np.float64); a = a[0] if (a.ndim == 3 and a.shape[0] == 1) else a
    if a.ndim == 1 and a.shape[0] >= 1: a = np.repeat(a[None, :], horizon, axis=0)
    if a.ndim != 2 or a.shape[0] < 1 or a.shape[1] < 1 or not np.all(np.isfinite(a)): raise ValueError("non_finite_or_bad_smolvla_prediction")
    if a.shape[0] != horizon: a = a[:horizon] if a.shape[0] > horizon else np.vstack([a, np.repeat(a[-1:], horizon - a.shape[0], axis=0)])
    if a.shape[1] != dof: a = a[:, :dof] if a.shape[1] > dof else np.hstack([a, np.zeros((horizon, dof - a.shape[1]), dtype=np.float64)])
    return a
class SmolVlaForcePolicy:
    """Unified SmolVLA 450M (Apache-2.0) + Clean-Room Post-VLM Force-VIB Policy with RTC Flow Matching."""
    def __init__(self, *, backend: str, policy_id: str, policy_version: str, policy_sha256: str, active_joints: int, horizon: int, execute_horizon_s: int, wrench_history_steps: int, task: str = TASK_SURFACE_WIPING, active_axis_mask: int = 0x04, force_fusion_stage: str = "post_vlm", phi_threshold: float = 0.5, max_desired_force_n: float = 45.0, model_id: str = SMOLVLA_MODEL_ID, flow_state: dict[str, Any] | None = None, torch_bundle: dict[str, Any] | None = None, checkpoint_path: str = "") -> None:
        if backend not in ("smolvla-lerobot-torch", "smoke-force-flow"): raise ValueError(f"unsupported_smolvla_backend:{backend}")
        if force_fusion_stage != "post_vlm": raise ValueError("force_fusion_must_be_post_vlm")
        audit_smolvla_license_manifest(model_id, SMOLVLA_LICENSE_SPDX, SMOLVLA_DEPENDENCY_LICENSES)
        if not (is_safe_perception_id(policy_id) and is_safe_perception_id(policy_version) and len(policy_version) <= 64 and isinstance(policy_sha256, str) and len(policy_sha256) == 64 and set(policy_sha256).issubset(_SHA_HEX) and _is_int(active_joints) and 3 <= active_joints <= 11 and _is_int(horizon) and 2 <= horizon <= VLA_MAX_HORIZON and _is_int(execute_horizon_s) and 1 <= execute_horizon_s <= horizon and _is_int(wrench_history_steps) and 2 <= wrench_history_steps <= 200 and task in SUPPORTED_CONTACT_TASKS and _is_int(active_axis_mask) and 0 <= active_axis_mask <= 63 and _is_finite(phi_threshold) and 0.0 <= float(phi_threshold) <= 1.0 and _is_finite(max_desired_force_n) and float(max_desired_force_n) > 0.0): raise ValueError("invalid_smolvla_policy_args")
        self.backend, self.policy_id, self.policy_version, self.policy_sha256, self.active_joints, self.horizon, self.execute_horizon_s, self.wrench_history_steps = backend, policy_id, policy_version, policy_sha256, active_joints, horizon, execute_horizon_s, wrench_history_steps
        self.task, self.active_axis_mask, self.force_fusion_stage, self.phi_threshold, self.max_desired_force_n, self.model_id, self.license_spdx, self.dependency_licenses, self.checkpoint_path, self._flow, self._tb = task, active_axis_mask, force_fusion_stage, float(phi_threshold), float(max_desired_force_n), model_id, SMOLVLA_LICENSE_SPDX, list(SMOLVLA_DEPENDENCY_LICENSES), checkpoint_path, flow_state, torch_bundle
    @property
    def policy_meta(self) -> dict[str, Any]: return {"policy_id": self.policy_id, "policy_version": self.policy_version, "policy_sha256": self.policy_sha256, "license_spdx": self.license_spdx, "dependency_licenses": list(self.dependency_licenses)}
    def predict_hybrid_chunks(self, wrist_rgb: np.ndarray, front_rgb: np.ndarray, agent_pos: np.ndarray, wrench_history: np.ndarray, *, num_samples: int = 4, prev_tail: np.ndarray | None = None, rtc_mask: np.ndarray | None = None, num_flow_steps: int = 10, beta: float = 5.0, seed: int | None = None) -> dict[str, Any]:
        if not (_is_int(num_samples) and 1 <= num_samples <= 16 and _is_int(num_flow_steps) and 1 <= num_flow_steps <= 100 and _is_finite(beta) and 0.0 < float(beta) <= 1e6 and (seed is None or _is_int(seed))): raise ValueError("invalid_smolvla_predict_args")
        if (q_cur := _num_ndarray(agent_pos, "invalid_agent_pos").reshape(-1)).shape != (self.active_joints,) or not np.all(np.isfinite(q_cur)): raise ValueError("invalid_agent_pos")
        vis_d, ft_d = _rgb_descriptor(wrist_rgb, front_rgb), extract_ft_history_features(wrench_history)
        rng, mask, x0, vjp_cb, vel_factory = np.random.default_rng(seed), (np.zeros(self.horizon) if rtc_mask is None else _num_ndarray(rtc_mask, "invalid_rtc_mask")), np.repeat(q_cur[None, :], self.horizon, axis=0), None, (lambda tgt, xs: (lambda _x, _t: tgt - xs))
        if self.backend == "smolvla-lerobot-torch":
            if self._tb is None: raise RuntimeError("torch_model_not_loaded")
            torch, model, fhead, dev, pre, post, cal = self._tb["torch"], self._tb["model"], self._tb["force_head"], self._tb["device"], self._tb.get("preproc"), self._tb.get("postproc"), self._tb.get("ood_calib")
            if seed is not None: torch.manual_seed(int(seed))
            with torch.no_grad():
                base_q, obs_t = _smolvla_base_predict(torch, model, wrist_rgb, front_rgb, q_cur, self.task, self.horizon, self.active_joints, dev, pre, post)
                phi_t, wd_t, dq_t, _, _ = fhead(torch.from_numpy(vis_d.astype(np.float32)[None, :]).to(dev), torch.from_numpy(q_cur.astype(np.float32)[None, :]).to(dev), torch.from_numpy(ft_d.astype(np.float32)[None, :]).to(dev))
                phi, raw_w6, dq_np = float(np.clip(float(_tensor_to_np(phi_t).reshape(-1)[0]), 0.0, 1.0)), np.asarray(_tensor_to_np(wd_t), dtype=np.float64).reshape(6), np.asarray(_tensor_to_np(dq_t), dtype=np.float64).reshape(self.horizon, self.active_joints)
                z_ood = float(np.linalg.norm((np.concatenate([vis_d, q_cur, ft_d]) - cal["mu"]) / cal["sd"])) if cal else 0.0
                mu_q, spread = base_q + dq_np, np.full((self.horizon, self.active_joints), 0.005 + (max(0.0, z_ood - max(2.0 * cal["p95"], 2.5)) * 0.5 if cal else 0.0))
            has_fv = hasattr(model, "flow_velocity")
            if has_fv:
                def _fv_ng(xn: np.ndarray, t: float) -> np.ndarray:
                    with torch.no_grad(): return _coerce_torch_chunk(_tensor_to_np(model.flow_velocity(torch.from_numpy(xn.astype(np.float32)).to(dev), t, obs_t)), self.horizon, self.active_joints)
                vel_factory = lambda tgt, _xs: (lambda xn, t, off=(dq_np + (tgt - mu_q)): _fv_ng(xn, t) + off)
            if hasattr(torch, "autograd") and hasattr(torch.autograd, "grad"):
                mu_t, x0_t, dq_tr, eg_ctx = torch.from_numpy(mu_q.astype(np.float32)).to(dev), torch.from_numpy(x0.astype(np.float32)).to(dev), torch.from_numpy(dq_np.astype(np.float32)).to(dev), (torch.enable_grad if hasattr(torch, "enable_grad") else contextlib.nullcontext)
                def _torch_vjp(x_np: np.ndarray, tau: float, err_np: np.ndarray) -> np.ndarray:
                    with eg_ctx():
                        xt = torch.from_numpy(x_np.astype(np.float32)).to(dev).requires_grad_(True); vt = (model.flow_velocity(xt, tau, obs_t) + dq_tr) if has_fv else (mu_t - x0_t)
                        g = torch.autograd.grad(xt + (1.0 - float(tau)) * vt, xt, grad_outputs=torch.from_numpy(err_np.astype(np.float32)).to(dev), allow_unused=True)[0]
                        return err_np if g is None else np.asarray(_tensor_to_np(g), dtype=np.float64)
                vjp_cb = _torch_vjp
        else:
            if self._flow is None: raise RuntimeError("smoke_flow_model_not_loaded")
            feat = (np.concatenate([vis_d @ self._flow["vib_w"] + self._flow["vib_b"], q_cur, ft_d]) - self._flow["f_mean"]) / self._flow["f_std"]
            f_bank, a_bank, w_bank, ep_ids = self._flow["f_bank"], self._flow["a_bank"], self._flow["w_bank"], self._flow.get("ep_ids")
            dists = np.linalg.norm(f_bank - feat[None, :], axis=1); d_min = float(np.min(dists))
            uniq_ep = np.unique(ep_ids) if (ep_ids is not None and ep_ids.size == f_bank.shape[0]) else None
            if uniq_ep is not None and uniq_ep.size >= 2:
                d_ph = 1.5 * np.linalg.norm(f_bank[:, 2:6] - feat[None, 2:6], axis=1) + np.linalg.norm(f_bank[:, 7:] - feat[None, 7:], axis=1); top_i = np.array([int(np.flatnonzero(ep_ids == e)[int(np.argmin(d_ph[ep_ids == e]))]) for e in uniq_ep], dtype=np.int64)
                v_nb, y_nb, wn_nb = f_bank[top_i, :2], a_bank[top_i], w_bank[top_i]; d_v = np.linalg.norm(v_nb - feat[None, :2], axis=1); w = np.exp(-(d_v - float(np.min(d_v))) / 3.0); w /= float(np.sum(w))
                v_bar, y_bar, w_bar = np.tensordot(w, v_nb, axes=(0, 0)), np.tensordot(w, y_nb, axes=(0, 0)).astype(np.float64), np.tensordot(w, wn_nb, axes=(0, 0)).astype(np.float64)
                dv, dy = v_nb - v_bar[None, :], np.concatenate([(y_nb - y_bar[None, ...]).reshape(int(top_i.size), -1), wn_nb - w_bar[None, :]], axis=1); wv = dv * w[:, None]
                delta_y, n_a = (feat[:2] - v_bar) @ np.linalg.solve(dv.T @ wv + 0.15 * np.eye(2), wv.T @ dy), self.horizon * self.active_joints
                mu_q, raw_w6, loc_std = np.clip(y_bar + delta_y[:n_a].reshape(y_bar.shape), np.min(y_nb, axis=0) - 0.02, np.max(y_nb, axis=0) + 0.02), np.clip(w_bar + delta_y[n_a:], np.min(w_bank, axis=0), np.max(w_bank, axis=0)), np.sqrt(np.tensordot(w, (y_nb - y_bar[None, ...]) ** 2, axes=(0, 0)) + 1e-8)
            else:
                k = min(4, int(dists.shape[0])); top_i = np.argpartition(dists, k - 1)[:k]; w = np.exp(-(dists[top_i] - float(np.min(dists[top_i]))) / max(0.15, 0.12 * float(self._flow["nn_p95"]))); w /= float(np.sum(w))
                mu_q, raw_w6 = np.tensordot(w, a_bank[top_i], axes=(0, 0)).astype(np.float64), np.tensordot(w, w_bank[top_i], axes=(0, 0)).astype(np.float64); loc_std = np.sqrt(np.tensordot(w, (a_bank[top_i] - mu_q[None, ...]) ** 2, axes=(0, 0)) + 1e-8)
            spread, phi = (0.005 + 0.08 * loc_std) + (max(0.0, d_min - max(2.5 * float(self._flow["nn_p95"]), 2.8)) * 2.2), compute_contact_gate_phi(wrench_history, self._flow["gate_w"], float(self._flow["gate_b"]))
        n_s = max(5, num_flow_steps // 2)
        eval_q = integrate_rtc_flow_chunk(vel_factory(mu_q, x0), x0, prev_tail, mask, num_steps=max(5, num_flow_steps), beta=beta, vjp_fn=vjp_cb)
        smps = np.stack([integrate_rtc_flow_chunk(vel_factory(mu_q + rng.normal(0.0, 1.0, size=mu_q.shape) * spread, x_s := x0 + rng.normal(0.0, 0.002, size=mu_q.shape)), x_s, prev_tail, mask, num_steps=n_s, beta=beta, vjp_fn=vjp_cb) for _ in range(num_samples)], axis=0)
        w_gated, fmask = apply_contact_force_gate(raw_w6, phi, phi_threshold=self.phi_threshold, active_axis_mask=self.active_axis_mask, max_force_n=self.max_desired_force_n)
        return {"eval_chunk": eval_q.astype(np.float32), "samples": smps.astype(np.float32), "wrench_d": w_gated.astype(np.float32), "force_axis_mask": int(fmask), "contact_phi": float(phi), "wrench_frame": VLA_FRAME_BASE, "coord_mode": VLA_COORD_HYBRID_COMPLIANCE}
def train_smolvla_force_policy(dataset_dir: Path, checkpoint_path: Path, *, backend: str = "smolvla-lerobot-torch", task: str = TASK_SURFACE_WIPING, model_id: str = SMOLVLA_MODEL_ID, policy_id: str = "smolvla_force_grc", policy_version: str = "v0_1_0", horizon: int = 16, execute_horizon_s: int = 8, epochs: int = 20, lr: float = 1e-4, seed: int = 42, device: str = "auto") -> tuple[SmolVlaForcePolicy, dict[str, Any]]:
    audit_smolvla_license_manifest(model_id, SMOLVLA_LICENSE_SPDX, SMOLVLA_DEPENDENCY_LICENSES)
    if backend not in ("smolvla-lerobot-torch", "smoke-force-flow") or task not in SUPPORTED_CONTACT_TASKS or not (is_safe_perception_id(policy_id) and is_safe_perception_id(policy_version) and len(policy_version) <= 64 and _is_int(horizon) and 2 <= horizon <= VLA_MAX_HORIZON and _is_int(execute_horizon_s) and 1 <= execute_horizon_s <= horizon and _is_int(epochs) and 1 <= epochs <= 10000 and _is_finite(lr) and 0.0 < float(lr) <= 1.0 and _is_int(seed)): raise ValueError("invalid_smolvla_train_args")
    out_p, tmp_p = Path(checkpoint_path), Path(checkpoint_path).with_name(Path(checkpoint_path).name + ".tmp")
    if (backend == "smoke-force-flow" and out_p.suffix != ".npz") or (backend == "smolvla-lerobot-torch" and out_p.suffix != ".pt"): raise ValueError("checkpoint_suffix_backend_mismatch")
    if not (_no_symlink(out_p) and _no_symlink(tmp_p)): raise ValueError("refuse_symlink_output")
    ds = load_lerobot_v3_smolvla_force_dataset(dataset_dir, splits=("train",), horizon=horizon); dof, n_win, wh_s, amask = ds["active_joints"], int(ds["actions"].shape[0]), ds["wrench_history_steps"], (0x07 if task == TASK_PEG_IN_HOLE else 0x04)
    meta: dict[str, Any] = {"schema_version": "smolvla-force-ckpt/0.1", "backend": backend, "model_id": model_id, "policy_id": policy_id, "policy_version": policy_version, "license_spdx": SMOLVLA_LICENSE_SPDX, "dependency_licenses": list(SMOLVLA_DEPENDENCY_LICENSES), "force_fusion_stage": "post_vlm", "task": task, "active_joints": dof, "horizon": horizon, "execute_horizon_s": execute_horizon_s, "wrench_history_steps": wh_s, "active_axis_mask": amask, "dataset_info_sha256": ds["dataset_info_sha256"]}
    out_p.parent.mkdir(parents=True, exist_ok=True); ft_m = np.stack([extract_ft_history_features(ds["obs_wrench_hist"][i]) for i in range(n_win)], axis=0); flow_st = tb = None; final_vib = 0.0
    if backend == "smolvla-lerobot-torch":
        torch, SmolVLAPolicy = _import_smolvla_torch(); dev = ("cuda" if torch.cuda.is_available() else "cpu") if device == "auto" else device; torch.manual_seed(seed)
        base_model, head_wrap = _load_smolvla_base_model(SmolVLAPolicy, model_id, dev), _build_post_vlm_force_head(torch, horizon, dof, dev); base_model.eval(); pre, post = _load_smolvla_processors(model_id, base_model, dev)
        for p in (base_model.parameters() if hasattr(base_model, "parameters") else ()): p.requires_grad = False
        with torch.no_grad(): base_q_all = np.stack([_smolvla_base_predict(torch, base_model, ds["wrist_rgb"][i], ds["front_rgb"][i], ds["obs_state"][i].astype(np.float64), task, horizon, dof, dev, pre, post)[0] for i in range(n_win)], axis=0)
        c_arr = np.concatenate([ds["vis_feat"].astype(np.float64), ds["obs_state"].astype(np.float64), ft_m], axis=1); c_mu, c_sd = np.mean(c_arr, axis=0), np.maximum(np.std(c_arr, axis=0), 0.05); c_p95 = max(float(np.quantile(np.linalg.norm((c_arr - c_mu) / c_sd, axis=1), 0.95)), 1.0); meta["ood_calib"] = {"mu": c_mu.tolist(), "sd": c_sd.tolist(), "p95": c_p95}
        opt, dq_tgt = torch.optim.AdamW(head_wrap.parameters(), lr=lr), (ds["actions"] - base_q_all).reshape(n_win, horizon * dof).astype(np.float32); vis_t, q_t, ft_t, y_c, y_w, y_dq = (torch.from_numpy(a).to(dev) for a in (ds["vis_feat"], ds["obs_state"], ft_m.astype(np.float32), ds["contact_labels"][:, None], ds["target_wrench"], dq_tgt))
        for ep in range(epochs):
            beta_e = vib_curriculum_beta(ep, epochs); opt.zero_grad(set_to_none=True); p_phi, p_w, p_dq, v_mu, v_lv = head_wrap(vis_t, q_t, ft_t)
            loss = torch.nn.functional.binary_cross_entropy(p_phi, y_c) + torch.nn.functional.l1_loss(p_w, y_w) + torch.nn.functional.l1_loss(p_dq, y_dq) + beta_e * (0.5 * (-v_lv + v_mu * v_mu + torch.exp(v_lv) - 1.0).sum(dim=-1).mean())
            if not math.isfinite(float(loss.item())): raise RuntimeError("non_finite_smolvla_training_loss")
            final_vib = beta_e * compute_vib_kl_loss(_tensor_to_np(v_mu), _tensor_to_np(v_lv)); loss.backward(); opt.step()
        head_wrap.eval(); tb = {"torch": torch, "model": base_model, "force_head": head_wrap, "device": dev, "preproc": pre, "postproc": post, "ood_calib": {"mu": c_mu, "sd": c_sd, "p95": c_p95}}
        sha = _atomic_write_file(out_p, tmp_p, lambda tp: torch.save({"meta": meta, "force_head_state_dict": {k: v.detach().cpu() for k, v in head_wrap.state_dict().items()}}, tp))
    else:
        vis_m = ds["vis_feat"].astype(np.float64); vis_mu, vis_sd = np.mean(vis_m, axis=0), np.maximum(np.std(vis_m, axis=0), 1e-3); vib_w = np.zeros((vis_m.shape[1], 6), dtype=np.float64); vib_w[:6, :6] = np.diag(1.0 / vis_sd[:6]); vib_b = -(vis_mu[:6] / vis_sd[:6]); gate_w, gate_b = _DEFAULT_GATE_W.copy(), -2.2
        for ep in range(epochs): beta_e = vib_curriculum_beta(ep, epochs); mu_z = vis_m @ vib_w + vib_b; final_vib = beta_e * compute_vib_kl_loss(mu_z, np.full_like(mu_z, -1.0)); vib_w *= (1.0 - 0.002 * beta_e)
        for _ in range(min(40, epochs * 4)): err = (1.0 / (1.0 + np.exp(-np.clip(ft_m @ gate_w + gate_b, -40.0, 40.0)))) - ds["contact_labels"].astype(np.float64); gate_w -= 0.02 * (ft_m.T @ err) / float(n_win); gate_b -= 0.05 * float(np.mean(err))
        feats = np.concatenate([vis_m @ vib_w + vib_b, ds["obs_state"].astype(np.float64), ft_m], axis=1); std_fl = np.array([0.05] * (6 + dof) + [15.0] * 6 + [1.0, 1.0], dtype=np.float64); f_mu, f_std = np.mean(feats, axis=0), np.maximum(np.std(feats, axis=0), std_fl); f_bank = (feats - f_mu) / f_std
        nn_p95 = max(float(np.quantile([float(np.min(np.delete(np.linalg.norm(f_bank - f_bank[i], axis=1), i))) for i in range(n_win)], 0.95)) if n_win >= 2 else 1.0, 0.25)
        flow_st = {"vib_w": vib_w, "vib_b": vib_b, "gate_w": gate_w, "gate_b": float(gate_b), "f_mean": f_mu, "f_std": f_std, "f_bank": f_bank, "a_bank": ds["actions"].astype(np.float64), "w_bank": ds["target_wrench"].astype(np.float64), "ep_ids": ds["ep_ids"].astype(np.int32), "nn_p95": nn_p95}
        def _write_npz(tp: Path) -> None:
            with tp.open("wb") as fh: np.savez_compressed(fh, meta_json=np.array(json.dumps(meta, sort_keys=True, allow_nan=False)), vib_w=vib_w, vib_b=vib_b, gate_w=gate_w, gate_b=np.array([gate_b]), f_mean=f_mu, f_std=f_std, f_bank=f_bank, a_bank=flow_st["a_bank"], w_bank=flow_st["w_bank"], ep_ids=flow_st["ep_ids"], nn_p95=np.array([nn_p95]))
        sha = _atomic_write_file(out_p, tmp_p, _write_npz)
    return SmolVlaForcePolicy(backend=backend, policy_id=policy_id, policy_version=policy_version, policy_sha256=sha, active_joints=dof, horizon=horizon, execute_horizon_s=execute_horizon_s, wrench_history_steps=wh_s, task=task, active_axis_mask=amask, model_id=model_id, flow_state=flow_st, torch_bundle=tb, checkpoint_path=str(out_p)), {"backend": backend, "epochs": epochs, "windows": n_win, "final_vib_kl": round(final_vib, 6), "policy_sha256": sha, "episodes_loaded": ds["episodes_loaded"], "quarantine_excluded": ds["quarantine_excluded"]}
def load_smolvla_force_policy(checkpoint_path: Path, *, device: str = "auto") -> SmolVlaForcePolicy:
    if not (cp := Path(checkpoint_path)).is_file() or not _no_symlink(cp): raise ValueError("invalid_or_symlink_checkpoint")
    if cp.suffix not in (".npz", ".pt"): raise ValueError("unsupported_checkpoint_suffix")
    sha, flow_st, tb = _file_sha256(cp), None, None
    def _chk(m: Any, exp_bk: str) -> tuple[dict[str, Any], int, int, int, int, int]:
        if not isinstance(m, dict) or m.get("schema_version") != "smolvla-force-ckpt/0.1" or m.get("backend") != exp_bk or m.get("force_fusion_stage") != "post_vlm" or m.get("task") not in SUPPORTED_CONTACT_TASKS or not (is_safe_perception_id(m.get("policy_id")) and is_safe_perception_id(m.get("policy_version")) and len(str(m.get("policy_version", ""))) <= 64): raise ValueError("invalid_smolvla_checkpoint_metadata")
        audit_smolvla_license_manifest(str(m.get("model_id", "")), str(m.get("license_spdx", "")), m.get("dependency_licenses"))
        dims = tuple(m.get(k) for k in ("active_joints", "horizon", "execute_horizon_s", "wrench_history_steps", "active_axis_mask"))
        if not all(_is_int(x) for x in dims) or not (3 <= int(dims[0]) <= 11 and 2 <= int(dims[1]) <= VLA_MAX_HORIZON and 1 <= int(dims[2]) <= int(dims[1]) and 2 <= int(dims[3]) <= 200 and 0 <= int(dims[4]) <= 63): raise ValueError("invalid_smolvla_checkpoint_metadata")
        return m, int(dims[0]), int(dims[1]), int(dims[2]), int(dims[3]), int(dims[4])  # type: ignore[arg-type]
    if cp.suffix == ".npz":
        with np.load(cp, allow_pickle=False) as zf:
            if not {"meta_json", "vib_w", "vib_b", "gate_w", "gate_b", "f_mean", "f_std", "f_bank", "a_bank", "w_bank", "nn_p95"}.issubset(zf.files): raise ValueError("corrupt_smolvla_checkpoint_tensors")
            m, dof, h, es, whs, am = _chk(_strict_json(str(zf["meta_json"].item())), "smoke-force-flow")
            st: dict[str, Any] = {k: _num_ndarray(zf[k], "corrupt_smolvla_checkpoint_tensors") for k in ("vib_w", "vib_b", "gate_w", "f_mean", "f_std", "f_bank", "a_bank", "w_bank")}
            gb_a, p95_a = _num_ndarray(zf["gate_b"], "corrupt_smolvla_checkpoint_tensors").reshape(-1), _num_ndarray(zf["nn_p95"], "corrupt_smolvla_checkpoint_tensors").reshape(-1)
            fdim, n_rows = 14 + dof, st["f_bank"].shape[0] if st["f_bank"].ndim == 2 else 0
            if gb_a.size != 1 or p95_a.size != 1 or n_rows < 1 or st["vib_w"].shape != (12, 6) or st["vib_b"].shape != (6,) or st["gate_w"].shape != (8,) or st["f_mean"].shape != (fdim,) or st["f_std"].shape != (fdim,) or st["f_bank"].shape != (n_rows, fdim) or st["a_bank"].shape != (n_rows, h, dof) or st["w_bank"].shape != (n_rows, 6) or not (math.isfinite(float(gb_a[0])) and math.isfinite(float(p95_a[0])) and float(p95_a[0]) > 0.0 and np.all(st["f_std"] > 0.0) and all(np.all(np.isfinite(v)) for v in st.values())): raise ValueError("corrupt_smolvla_checkpoint_tensors")
            st["gate_b"], st["nn_p95"] = float(gb_a[0]), float(p95_a[0])
            if "ep_ids" in zf.files:
                if (ep_r := np.asarray(zf["ep_ids"])).dtype == np.bool_ or not np.issubdtype(ep_r.dtype, np.integer) or ep_r.shape != (n_rows,) or np.any(ep_r < 0): raise ValueError("corrupt_smolvla_checkpoint_tensors")
                st["ep_ids"] = ep_r.astype(np.int32)
            bk, flow_st = "smoke-force-flow", st
    else:
        torch, SmolVLAPolicy = _import_smolvla_torch(); dev = ("cuda" if torch.cuda.is_available() else "cpu") if device == "auto" else device; blob = torch.load(cp, map_location=dev, weights_only=True)
        if not isinstance(blob, dict) or not isinstance(sd := blob.get("force_head_state_dict"), dict) or not sd or not all(_is_finite_real_arr(v) for v in sd.values()): raise ValueError("corrupt_smolvla_checkpoint_tensors")
        m, dof, h, es, whs, am = _chk(blob.get("meta"), "smolvla-lerobot-torch")
        if not isinstance(cm := m.get("ood_calib"), dict): raise ValueError("corrupt_smolvla_checkpoint_tensors")
        cmu, csd = _num_ndarray(cm.get("mu"), "corrupt_smolvla_checkpoint_tensors"), _num_ndarray(cm.get("sd"), "corrupt_smolvla_checkpoint_tensors")
        if cmu.shape != (20 + dof,) or csd.shape != (20 + dof,) or not (np.all(np.isfinite(cmu)) and np.all(np.isfinite(csd)) and np.all(csd > 0.0) and _is_finite(cm.get("p95")) and float(cm["p95"]) > 0.0): raise ValueError("corrupt_smolvla_checkpoint_tensors")
        cal = {"mu": cmu, "sd": csd, "p95": float(cm["p95"])}
        base_model, hw = _load_smolvla_base_model(SmolVLAPolicy, m["model_id"], dev), _build_post_vlm_force_head(torch, h, dof, dev); hw.load_state_dict(sd); hw = hw.to(dev); hw.eval(); base_model.eval(); pre, post = _load_smolvla_processors(m["model_id"], base_model, dev)
        bk, tb = "smolvla-lerobot-torch", {"torch": torch, "model": base_model, "force_head": hw, "device": dev, "preproc": pre, "postproc": post, "ood_calib": cal}
    return SmolVlaForcePolicy(backend=bk, policy_id=m["policy_id"], policy_version=m["policy_version"], policy_sha256=sha, active_joints=dof, horizon=h, execute_horizon_s=es, wrench_history_steps=whs, task=m["task"], active_axis_mask=am, model_id=m["model_id"], flow_state=flow_st, torch_bundle=tb, checkpoint_path=str(cp))
def evaluate_smolvla_contact_digital_twin(policy: SmolVlaForcePolicy, robot_yaml: Path, output_root: Path, *, num_episodes: int = 10, sim_backend: str = "kinematic-cpu", img_size: int = 64, fps: int = 30, steps_per_episode: int = 42, latency_ms_range: tuple[float, float] = (40.0, 150.0), drop_prob: float = 0.0, drop_after_step: int | None = None, seed: int = 1042, min_success_rate: float = 0.80) -> dict[str, Any]:
    if not (_is_int(num_episodes) and 1 <= num_episodes <= 200 and _is_int(steps_per_episode) and 2 <= steps_per_episode <= 500 and fps in (15, 30, 50) and _is_int(seed) and _is_finite(min_success_rate) and 0.0 <= float(min_success_rate) <= 1.0): raise ValueError("invalid_smolvla_eval_sim_args")
    root, gate_p = Path(output_root), Path(output_root) / "digital_twin_policy_gate.json"
    if not (_no_symlink(root) and _no_symlink(gate_p)): raise ValueError("refuse_symlink_output")
    root.mkdir(parents=True, exist_ok=True); pkg_spec = _load_package_spec(Path(robot_yaml)); env = ContactManipulationGrcEnv(robot_yaml, root / "urdf", task=policy.task, backend=sim_backend, img_size=img_size, seed=seed)
    if env.dof != policy.active_joints: raise ValueError("policy_robot_dof_mismatch")
    dt_ns = int(round(1e9 / fps)); rtc_cfg = RtcConfig(horizon=policy.horizon, execute_horizon_s=policy.execute_horizon_s, action_dt_ns=dt_ns, max_lease_ns=550_000_000, max_silence_ns=450_000_000, max_obs_age_ns=400_000_000, max_step_rad=0.08)
    rollout_eps: list[dict[str, Any]] = []; tot_coast = tot_stop2 = 0; max_pen_all = 0.0
    for ep in range(num_episodes):
        obs, rtc, inj = env.reset(seed=seed + ep), RtcController(rtc_cfg), NetworkFaultInjector(latency_ms_range=latency_ms_range, drop_prob=drop_prob, drop_after_step=drop_after_step, seed=seed + ep)
        sim_ns, replan_idx, rej_cnt, max_ood, last_ok, pending, next_replan_si = 1_720_000_000_000_000_000 + ep * 10_000_000_000, 0, 0, 0.0, False, None, 0
        max_fk = compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0]
        for si in range(steps_per_episode):
            if pending is not None and sim_ns >= int(pending["arrive_ns"]) and not rtc.stop2_latched:
                p_obs_ts, p_pred, p_cs, p_lsi = int(pending["obs_ts_ns"]), pending["pred"], int(pending["s_launch"]), int(pending["launch_si"])
                rtc.inpaint_and_prepare_chunk(obs["q"], p_pred["eval_chunk"], obs_ts_ns=p_obs_ts, now_ns=sim_ns, delay_ns=max(0, sim_ns - p_obs_ts), raw_wrench_d=p_pred["wrench_d"], force_axis_mask=p_pred["force_axis_mask"], contact_phi=p_pred["contact_phi"], contact_phi_threshold=policy.phi_threshold, consumed_steps=p_cs, record_delay=False, blend_prev_tail=False)
                pending, next_replan_si = None, max(si + 1, p_lsi + max(1, policy.execute_horizon_s - rtc.est_delay_d))
            if pending is None and si >= next_replan_si and not rtc.stop2_latched:
                delivered, delay_ns = inj.sample(replan_idx); replan_idx += 1
                if delivered:
                    d_est = rtc.record_delay_ns(delay_ns); s_launch = max(1, int((sim_ns - rtc.active_obs_ts_ns) // dt_ns)) if rtc.active_q is not None else policy.execute_horizon_s
                    tail = rtc.get_prev_tail(s_launch); mask = compute_rtc_soft_mask(policy.horizon, max(1, min(policy.horizon, policy.horizon - (0 if tail is None else int(tail.shape[0])))), d_est)
                    pred = policy.predict_hybrid_chunks(obs["wrist_rgb"], obs["front_rgb"], obs["q"], obs["wrench_history"], num_samples=4, prev_tail=tail, rtc_mask=mask, seed=seed + ep * 1000 + si); max_ood = max(max_ood, compute_energy_score_joint(pred["samples"], pred["eval_chunk"])["ood_energy_score"])
                    if si == 0: rtc.inpaint_and_prepare_chunk(obs["q"], pred["eval_chunk"], obs_ts_ns=sim_ns, now_ns=sim_ns, delay_ns=delay_ns, raw_wrench_d=pred["wrench_d"], force_axis_mask=pred["force_axis_mask"], contact_phi=pred["contact_phi"], contact_phi_threshold=policy.phi_threshold, record_delay=False, blend_prev_tail=False); next_replan_si = max(1, policy.execute_horizon_s - rtc.est_delay_d)
                    else: pending = {"obs_ts_ns": sim_ns, "arrive_ns": sim_ns + delay_ns, "pred": pred, "s_launch": s_launch, "launch_si": si}
                else: next_replan_si = si + max(1, policy.execute_horizon_s - rtc.est_delay_d)
            cmd = rtc.step_consumer(sim_ns, obs["q"]); obs, last_ok = env.step(cmd["q_cmd"], wrench_d=cmd["wrench_d"], force_axis_mask=cmd["force_axis_mask"], dt_s=1.0 / fps)
            if env.last_limit_violated or env.overload_latched: rej_cnt += 1
            max_fk = max(max_fk, compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0]); sim_ns += dt_ns
        tot_coast += rtc.tail_coast_ticks; tot_stop2 += rtc.stop2_triggers; max_pen_all = max(max_pen_all, env.max_observed_pen_m)
        rollout_eps.append({"episode_id": f"smolvla_{policy.task}_{ep:03d}", "success": bool(last_ok and rej_cnt == 0), "safety_reject_count": rej_cnt, "fk_parity_max_err_m": max_fk, "ood_max_energy_score": round(max_ood, 6), "max_contact_force_n": round(env.max_observed_force_n, 4), "steps": steps_per_episode, "shadow_push_attempts": 0, "uses_noncommercial_assets": False})
    return {"episodes": rollout_eps, "digital_twin_gate": evaluate_digital_twin_policy_gate(policy.policy_meta, rollout_eps, gate_p, min_episodes=min(num_episodes, 10), min_success_rate=min_success_rate), "sensor_source": env.sensor_source, "tail_coast_ticks": tot_coast, "stop2_triggers": tot_stop2, "max_penetration_m": round(max_pen_all, 6)}
def run_smolvla_live_bridge_eval(policy: SmolVlaForcePolicy, endpoints: BridgeEndpoints, *, session_id: str, lane: str = "SHADOW_CANARY", branch: str = "BRANCH_5A", enable_contact_wall: bool = True, contact_wall_preset: str = "HARD_STEEL", wall_offset_z_mm: float = -0.12, num_cycles: int = 8, num_samples: int = 4, ood_energy_threshold: float = 5.0, operator_confirmed: bool = False, weld_arc_locked_off: bool = True, authority_pct: int = 80, latency_ms_range: tuple[float, float] = (40.0, 120.0), drop_after_cycle: int | None = None, obs_frame_provider: Callable[[dict[str, Any], int], tuple[np.ndarray, np.ndarray, np.ndarray | None]] | None = None, arm_extra_payload: dict[str, Any] | None = None, seed: int = 42) -> dict[str, Any]:
    if lane not in ("SHADOW_CANARY", "ACTIVE_LEAF_SKILL") or branch not in ("BRANCH_5A", "BRANCH_5B"): raise ValueError("invalid_smolvla_bridge_lane_or_branch")
    if not (is_safe_perception_id(session_id) and _is_int(num_cycles) and 1 <= num_cycles <= 500 and _is_int(num_samples) and 1 <= num_samples <= 16 and _is_finite(ood_energy_threshold) and 0.0 <= ood_energy_threshold <= 1e9 and isinstance(operator_confirmed, bool) and isinstance(weld_arc_locked_off, bool) and isinstance(enable_contact_wall, bool) and _is_int(authority_pct) and 1 <= authority_pct <= 100 and _is_int(seed) and _is_finite(wall_offset_z_mm)): raise ValueError("invalid_smolvla_bridge_eval_args")
    if lane == "ACTIVE_LEAF_SKILL" and not operator_confirmed: raise PermissionError("active_leaf_skill_requires_operator_confirmed")
    if lane == "ACTIVE_LEAF_SKILL" and obs_frame_provider is None: raise ValueError("active_leaf_skill_requires_obs_frame_provider")
    inj, rtc = NetworkFaultInjector(latency_ms_range=latency_ms_range, drop_after_step=drop_after_cycle, seed=seed), RtcController(RtcConfig(horizon=policy.horizon, execute_horizon_s=policy.execute_horizon_s, action_dt_ns=20_000_000, max_lease_ns=1_000_000_000, max_silence_ns=900_000_000, max_obs_age_ns=900_000_000, max_step_rad=0.012))
    arm_ex = {**(arm_extra_payload or {}), **({"enable_contact_wall": True, "contact_wall_preset": contact_wall_preset, "wall_offset_z_mm": float(wall_offset_z_mm)} if enable_contact_wall else {})}
    def _obs_q(o: dict[str, Any]) -> np.ndarray:
        if (qv := _num_ndarray(o["q11"][:policy.active_joints], "invalid_live_daemon_q11", np.float64)).shape != (policy.active_joints,) or not np.all(np.isfinite(qv)): raise ValueError("invalid_live_daemon_q11")
        return qv
    with VlaLanBridge(endpoints, lane=lane) as br:
        br.arm(branch=branch, operator_confirmed=operator_confirmed, weld_arc_locked_off=weld_arc_locked_off, trusted_authority_cap_pct=authority_pct, max_lease_ms=1000, max_silence_ms=900, max_obs_age_ms=900, extra_payload=arm_ex)
        body_exc = dropped_triggered = drop_reached_idle = False; captured_st: dict[str, Any] = {}
        try:
            if int((obs0 := br.recv_latest_observation())["active_joints"]) != policy.active_joints: raise ValueError("live_daemon_dof_mismatch")
            q0, wh, ood_scores, ood_blocked, hybrid_pushed, max_phi, q_delta_max = _obs_q(obs0), np.zeros((policy.wrench_history_steps, 6), dtype=np.float32), [], 0, 0, 0.0, 0.0
            for cy in range(num_cycles):
                obs = obs0 if cy == 0 else br.recv_latest_observation(); q_cur = _obs_q(obs); q_delta_max = max(q_delta_max, float(np.max(np.abs(q_cur - q0))))
                w_obs = _num_ndarray(obs.get("ft_wrench_tcp_n_nm", [0.0] * 6), "invalid_live_daemon_wrench", np.float32).reshape(1, 6)
                if not np.all(np.isfinite(w_obs)): raise ValueError("invalid_live_daemon_wrench")
                wh = np.vstack([wh[1:], w_obs])
                w_rgb, f_rgb, wh_ovr = obs_frame_provider(obs, cy) if obs_frame_provider is not None else (np.full((32, 32, 3), 64, dtype=np.uint8), np.full((32, 32, 3), 48, dtype=np.uint8), None); wh_use = wh if wh_ovr is None else _num_ndarray(wh_ovr, "invalid_wrench_history", np.float32)
                delivered, delay_ns = inj.sample(cy)
                if lane == "ACTIVE_LEAF_SKILL" and not delivered:
                    dropped_triggered, dl_drop = True, time.monotonic() + 12.0
                    while time.monotonic() < dl_drop:
                        if (cur_st := br.send_ctrl("GET_VLA_STREAM_STATE", f"u8-drop-{cy}")["payload"]).get("runner_state") == "IDLE": captured_st, drop_reached_idle = cur_st, True; break
                        time.sleep(0.02)
                    break
                if lane == "ACTIVE_LEAF_SKILL" and delay_ns > 0: time.sleep(min(delay_ns * 1e-9, 0.16))
                d_est = rtc.record_delay_ns(delay_ns if lane == "ACTIVE_LEAF_SKILL" else 20_000_000); tail = rtc.get_prev_tail(policy.execute_horizon_s)
                mask = compute_rtc_soft_mask(policy.horizon, max(1, min(policy.horizon, policy.horizon - (0 if tail is None else int(tail.shape[0])))), d_est)
                pred = policy.predict_hybrid_chunks(w_rgb, f_rgb, q_cur, wh_use, num_samples=num_samples, prev_tail=tail, rtc_mask=mask, seed=seed + cy); max_phi = max(max_phi, float(pred["contact_phi"]))
                es = compute_energy_score_joint(np.round(pred["samples"].astype(np.float64), 6), np.round(pred["eval_chunk"].astype(np.float64), 6))["ood_energy_score"]; ood_scores.append(es)
                if lane == "ACTIVE_LEAF_SKILL":
                    if es > ood_energy_threshold: ood_blocked += 1
                    else:
                        obs_ts = int(obs["obs_ts_ns"]); prep = rtc.inpaint_and_prepare_chunk(q_cur, pred["eval_chunk"], obs_ts_ns=obs_ts, now_ns=obs_ts + delay_ns, delay_ns=delay_ns, raw_wrench_d=pred["wrench_d"], force_axis_mask=pred["force_axis_mask"], contact_phi=pred["contact_phi"], contact_phi_threshold=policy.phi_threshold, record_delay=False, blend_prev_tail=False)
                        if prep["ok"]: br.push_action_chunk(obs, prep["q_waypoints"].tolist(), authority_pct=authority_pct, action_dt_ns=20_000_000, lease_ns=1_000_000_000, execute_horizon_s=policy.execute_horizon_s, est_delay_d=int(prep["est_delay_d"]), wrench_n_nm=prep["wrench_d"].tolist(), force_axis_mask=int(prep["force_axis_mask"]), wrench_frame=VLA_FRAME_BASE); hybrid_pushed += 1
                if endpoints.perception_rep: br.submit_shadow_d9(build_shadow_policy_d9_payload(policy, session_id=session_id, proposal_id=f"smolvla_{lane.lower()}_{cy:03d}", samples=pred["samples"], eval_chunk=pred["eval_chunk"], ood_energy_threshold=ood_energy_threshold), f"u8-d9-{cy:03d}", sync_controller_d1=(lane == "SHADOW_CANARY"))
            if not dropped_triggered: q_delta_max = max(q_delta_max, float(np.max(np.abs(_obs_q(br.recv_latest_observation()) - q0))))
        except BaseException: body_exc = True; raise
        finally:
            try: br.disarm()
            except Exception:
                if not body_exc: raise
        if not (st := captured_st if drop_reached_idle else {}):
            dl = time.monotonic() + 5.0
            while time.monotonic() < dl and (st := br.send_ctrl("GET_VLA_STREAM_STATE", "u8-eval-final")["payload"]).get("runner_state") != "IDLE": time.sleep(0.01)
        return {"lane": lane, "branch": branch, "policy_id": policy.policy_id, "policy_sha256": policy.policy_sha256, "chunks_pushed": br.chunks_sent, "hybrid_chunks_pushed": int(hybrid_pushed), "ood_blocked_chunks": int(ood_blocked), "shadow_d9_submitted": br.shadow_d9_submitted, "max_contact_phi": round(max_phi, 6), "ood_scores": [round(x, 6) for x in ood_scores], "q_delta_max_rad": round(q_delta_max, 6), "packet_drop_triggered": dropped_triggered, "accepted_chunks": int(st.get("accepted_chunks", 0)), "pushed_chunks_ctrl": int(st.get("pushed_chunks", 0)), "reject_ticks": int(st.get("reject_ticks", 0)), "blocked_shadow_writes": int(st.get("blocked_shadow_writes", 0)), "contact_overload_latched": bool(st.get("contact_overload_latched", False)), "contact_normal_force_n": float(st.get("contact_normal_force_n", 0.0)), "last_reject_reason": str(st.get("last_reject_reason", "")), "last_stop_reason": str(st.get("last_stop_reason", "")), "runner_state": str(st.get("runner_state", "")), "phase": str(st.get("phase", ""))}
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="SmolVLA 450M (Apache-2.0) + Force Clean-Room + RTC CLI (V6-U8 R3)"); sub = ap.add_subparsers(dest="cmd", required=True)
    p_tr = sub.add_parser("train"); p_tr.add_argument("--dataset", required=True); p_tr.add_argument("--checkpoint", required=True); p_tr.add_argument("--backend", default="smolvla-lerobot-torch", choices=["smolvla-lerobot-torch", "smoke-force-flow"]); p_tr.add_argument("--task", default=TASK_SURFACE_WIPING, choices=list(SUPPORTED_CONTACT_TASKS)); p_tr.add_argument("--horizon", type=int, default=16); p_tr.add_argument("--execute-horizon", type=int, default=8); p_tr.add_argument("--epochs", type=int, default=20); p_tr.add_argument("--seed", type=int, default=42)
    p_ev = sub.add_parser("eval-sim"); p_ev.add_argument("--checkpoint", required=True); p_ev.add_argument("--robot-yaml", required=True); p_ev.add_argument("--output", required=True); p_ev.add_argument("--sim-backend", default="kinematic-cpu", choices=["kinematic-cpu", "maniskill3"]); p_ev.add_argument("--num-episodes", type=int, default=10); p_ev.add_argument("--img-size", type=int, default=64); p_ev.add_argument("--latency-min-ms", type=float, default=40.0); p_ev.add_argument("--latency-max-ms", type=float, default=150.0); p_ev.add_argument("--seed", type=int, default=1042)
    p_br = sub.add_parser("eval-bridge"); p_br.add_argument("--checkpoint", required=True); p_br.add_argument("--ctrl-rep", required=True); p_br.add_argument("--perc-rep", default=""); p_br.add_argument("--dataset", default=""); p_br.add_argument("--vla-pub-bind", default=""); p_br.add_argument("--vla-pull-bind", default=""); p_br.add_argument("--vla-pub-override", default=""); p_br.add_argument("--vla-pull-override", default=""); p_br.add_argument("--tunnel-host", default=""); p_br.add_argument("--session-id", required=True); p_br.add_argument("--lane", default="SHADOW_CANARY", choices=["SHADOW_CANARY", "ACTIVE_LEAF_SKILL"]); p_br.add_argument("--branch", default="BRANCH_5A", choices=["BRANCH_5A", "BRANCH_5B"]); p_br.add_argument("--cycles", type=int, default=8); p_br.add_argument("--operator-confirmed", action="store_true", default=False); p_br.add_argument("--authority-pct", type=int, default=80); p_br.add_argument("--ood-threshold", type=float, default=5.0); p_br.add_argument("--latency-min-ms", type=float, default=40.0); p_br.add_argument("--latency-max-ms", type=float, default=120.0); p_br.add_argument("--drop-after-cycle", type=int, default=-1)
    p_au = sub.add_parser("audit-env"); p_au.add_argument("--allow-lgpl-rd", action="store_true", default=False)
    args = ap.parse_args(argv)
    if args.cmd == "audit-env":
        aud = audit_smolvla_runtime_env(allow_lgpl_rd=bool(args.allow_lgpl_rd)); print(json.dumps(aud, sort_keys=True)); return 0 if aud["ok"] else 2
    if args.cmd == "train": _, summ = train_smolvla_force_policy(Path(args.dataset), Path(args.checkpoint), backend=args.backend, task=args.task, horizon=args.horizon, execute_horizon_s=args.execute_horizon, epochs=args.epochs, seed=args.seed); print(json.dumps(summ, sort_keys=True)); return 0
    pol = load_smolvla_force_policy(Path(args.checkpoint))
    if args.cmd == "eval-sim": res = evaluate_smolvla_contact_digital_twin(pol, Path(args.robot_yaml), Path(args.output), num_episodes=args.num_episodes, sim_backend=args.sim_backend, img_size=args.img_size, latency_ms_range=(args.latency_min_ms, args.latency_max_ms), seed=args.seed); ok = bool(res["digital_twin_gate"]["digital_twin_gate_passed"]); print(json.dumps({"ok": ok, "success_rate": res["digital_twin_gate"]["success_rate"], "max_penetration_m": res["max_penetration_m"]}, sort_keys=True)); return 0 if ok else 2
    fr_prov: Callable[[dict[str, Any], int], tuple[np.ndarray, np.ndarray, np.ndarray | None]] | None = None
    if args.dataset: ds_br = load_lerobot_v3_smolvla_force_dataset(Path(args.dataset), splits=("val", "test", "train"), horizon=pol.horizon, wrench_history_steps=pol.wrench_history_steps); fr_prov = lambda _o, cy: (ds_br["wrist_rgb"][cy % ds_br["wrist_rgb"].shape[0]], ds_br["front_rgb"][cy % ds_br["front_rgb"].shape[0]], ds_br["obs_wrench_hist"][cy % ds_br["obs_wrench_hist"].shape[0]])
    arm_ex: dict[str, Any] = {**({"pub_bind_endpoint": validate_zmq_endpoint(args.vla_pub_bind)} if args.vla_pub_bind else {}), **({"pull_bind_endpoint": validate_zmq_endpoint(args.vla_pull_bind)} if args.vla_pull_bind else {})}; ep = BridgeEndpoints(controller_rep=args.ctrl_rep, perception_rep=args.perc_rep, vla_pub_override=args.vla_pub_override, vla_pull_override=args.vla_pull_override, tunnel_host=args.tunnel_host)
    res = run_smolvla_live_bridge_eval(pol, ep, session_id=args.session_id, lane=args.lane, branch=args.branch, num_cycles=args.cycles, operator_confirmed=args.operator_confirmed, authority_pct=args.authority_pct, ood_energy_threshold=args.ood_threshold, latency_ms_range=(args.latency_min_ms, args.latency_max_ms), drop_after_cycle=(None if args.drop_after_cycle < 0 else int(args.drop_after_cycle)), obs_frame_provider=fr_prov, arm_extra_payload=(arm_ex or None))
    d9_ok = (not args.perc_rep) or (res["shadow_d9_submitted"] == args.cycles) or res["packet_drop_triggered"]; lane_ok = (res["pushed_chunks_ctrl"] == 0 and res["blocked_shadow_writes"] == 0 and res["q_delta_max_rad"] == 0.0) if args.lane == "SHADOW_CANARY" else (res["chunks_pushed"] == 0 or res["accepted_chunks"] > 0)
    ok = (res["reject_ticks"] == 0) and (not res["contact_overload_latched"]) and (res["runner_state"] == "IDLE") and d9_ok and lane_ok; print(json.dumps({"ok": ok, **res}, sort_keys=True)); return 0 if ok else 2
if __name__ == "__main__": raise SystemExit(main())
