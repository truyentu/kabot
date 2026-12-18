"""Offline holdout & safety regression evaluator for perception model candidates (F075)."""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow.parquet as pq

_DOS_RESERVED = frozenset({"CON", "PRN", "AUX", "NUL"} | {f"{p}{d}" for p in ("COM", "LPT") for d in "123456789"})


def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_finite(v: Any) -> bool:
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def _clean_zero(v: float) -> float:
    return 0.0 if v == 0.0 else float(v)


def is_safe_perception_id(s: Any) -> bool:
    if not isinstance(s, str) or not (1 <= len(s) <= 128) or s.upper() in _DOS_RESERVED:
        return False
    return all(("a" <= c <= "z") or ("A" <= c <= "Z") or ("0" <= c <= "9") or c in "_-" for c in s)


def is_printable_version(s: Any) -> bool:
    return isinstance(s, str) and 1 <= len(s) <= 64 and all(0x21 <= ord(c) <= 0x7E and c != "|" for c in s)


def validate_params_bounds(params: dict[str, Any]) -> bool:
    if not isinstance(params, dict):
        return False
    req_f = ("inlier_threshold_mm", "min_dihedral_deg", "min_seam_length_mm")
    req_i = ("min_plane_inliers", "ransac_iterations", "rng_seed")
    if not (all(_is_finite(params.get(k)) for k in req_f) and all(_is_int(params.get(k)) for k in req_i)):
        return False
    return (
        0.1 <= float(params["inlier_threshold_mm"]) <= 10.0
        and 15.0 <= float(params["min_dihedral_deg"]) <= 80.0
        and 5.0 <= float(params["min_seam_length_mm"]) <= 500.0
        and 8 <= int(params["min_plane_inliers"]) <= 4096
        and 32 <= int(params["ransac_iterations"]) <= 4096
        and 0 <= int(params["rng_seed"]) <= (1 << 64) - 1
    )


def compute_model_manifest_sha256(model_id: str, model_version: str, params: dict[str, Any]) -> str:
    """Matches C++ ModelRegistry::ComputeModelManifestSha256 byte-for-byte."""
    if not is_safe_perception_id(model_id) or not is_printable_version(model_version):
        raise ValueError("invalid_model_identity")
    if not validate_params_bounds(params):
        raise ValueError("invalid_model_params")
    canonical = (
        f"{model_id}|{model_version}|"
        f"{_clean_zero(float(params['inlier_threshold_mm'])):.6f}|"
        f"{_clean_zero(float(params['min_dihedral_deg'])):.6f}|"
        f"{_clean_zero(float(params['min_seam_length_mm'])):.6f}|"
        f"{int(params['min_plane_inliers'])}|{int(params['ransac_iterations'])}|{int(params['rng_seed'])}"
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def generate_synthetic_fillet_holdout(num_fixtures: int = 4, seed: int = 42) -> list[dict[str, Any]]:
    if not _is_int(num_fixtures) or not (1 <= num_fixtures <= 64):
        raise ValueError("invalid_num_fixtures")
    rng, inv_s2 = np.random.default_rng(seed), 1.0 / math.sqrt(2.0)
    fixtures: list[dict[str, Any]] = []
    for k in range(num_fixtures):
        seam_len, n_plane, n_out = 30.0 + 10.0 * k, 56, 18
        xs = np.linspace(0.0, seam_len, n_plane)
        p1 = np.column_stack([xs, rng.uniform(3.0, 32.0, n_plane), rng.normal(0.0, 0.12, n_plane)])
        p2 = np.column_stack([xs, rng.normal(0.0, 0.12, n_plane), rng.uniform(3.0, 32.0, n_plane)])
        out = np.column_stack([rng.uniform(-40.0, seam_len + 20.0, n_out), -rng.uniform(15.0, 50.0, n_out), -rng.uniform(15.0, 50.0, n_out)])
        fixtures.append({
            "fixture_id": f"holdout_fillet_{k:02d}", "points_wp_mm": np.vstack([p1, p2, out]),
            "gt_start_mm": np.array([0.0, 0.0, 0.0]), "gt_end_mm": np.array([seam_len, 0.0, 0.0]),
            "gt_tangent": np.array([1.0, 0.0, 0.0]), "gt_normal": np.array([0.0, inv_s2, inv_s2]),
        })
    return fixtures


def _fit_plane_ransac_pca(
    pts: np.ndarray, avail_idx: np.ndarray, thr: float, min_inl: int, iters: int,
    rng: np.random.Generator, prev_n: np.ndarray | None, max_abs_dot: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    if avail_idx.size < max(3, min_inl):
        return None
    best_mask, best_cnt, sub = None, 0, pts[avail_idx]
    for _ in range(iters):
        ia, ib, ic = rng.choice(avail_idx.size, size=3, replace=False)
        n = np.cross(sub[ib] - sub[ia], sub[ic] - sub[ia])
        nn = float(np.linalg.norm(n))
        if not math.isfinite(nn) or nn <= 1e-3:
            continue
        n = n / nn
        if prev_n is not None and abs(float(np.dot(n, prev_n))) > max_abs_dot:
            continue
        mask = np.abs((sub - sub[ia]) @ n) <= thr
        cnt = int(np.sum(mask))
        if cnt > best_cnt:
            best_cnt, best_mask = cnt, mask
    if best_mask is None or best_cnt < min_inl:
        return None
    cur, mean, rn = avail_idx[best_mask], np.zeros(3), np.array([0.0, 0.0, 1.0])
    for p_idx in range(3):
        if p_idx > 0:
            cur = avail_idx[np.abs((sub - mean) @ rn) <= thr]
            if cur.size < min_inl:
                return None
        cpts = pts[cur]
        mean = np.mean(cpts, axis=0)
        cov = (cpts - mean).T @ (cpts - mean)
        if not np.all(np.isfinite(cov)):
            return None
        try:
            evals, evecs = np.linalg.eigh(cov)
        except np.linalg.LinAlgError:
            return None
        if not np.all(np.isfinite(evals)) or float(evals[1]) < cur.size * 0.25 * thr * thr or float(evals[1]) <= 9.0 * max(0.0, float(evals[0])):
            return None
        rn_norm = float(np.linalg.norm(evecs[:, 0]))
        if not math.isfinite(rn_norm) or rn_norm <= 1e-9:
            return None
        rn = evecs[:, 0] / rn_norm
    if prev_n is not None and abs(float(np.dot(rn, prev_n))) > max_abs_dot:
        return None
    return mean, rn, cur


def _extract_fillet_seam(pts: np.ndarray, params: dict[str, Any]) -> dict[str, Any] | None:
    min_inl, iters = int(params["min_plane_inliers"]), int(params["ransac_iterations"])
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 2 * min_inl or pts.shape[0] > 65536 or not np.all(np.isfinite(pts)):
        return None
    if float(np.max(np.linalg.norm(pts, axis=1))) > 1.0e6:
        return None
    rng, thr = np.random.default_rng(int(params["rng_seed"])), float(params["inlier_threshold_mm"])
    max_dot, all_idx = math.cos(math.radians(float(params["min_dihedral_deg"]))), np.arange(pts.shape[0])
    f1 = _fit_plane_ransac_pca(pts, all_idx, thr, min_inl, iters, rng, None, 1.0)
    if f1 is None:
        return None
    m1, n1, i1 = f1
    f2 = _fit_plane_ransac_pca(pts, np.setdiff1d(all_idx, i1), thr, min_inl, iters, rng, n1, max_dot)
    if f2 is None:
        return None
    m2, n2, i2 = f2
    if (i1.size + i2.size) / float(pts.shape[0]) < 0.50:
        return None
    if float(np.dot(n1, m2 - m1)) < 0.0:
        n1 = -n1
    if float(np.dot(n2, m1 - m2)) < 0.0:
        n2 = -n2
    bis, tan = n1 + n2, np.cross(n1, n2)
    bn, tn = float(np.linalg.norm(bis)), float(np.linalg.norm(tan))
    if bn <= 1e-6 or tn <= 1e-6:
        return None
    bis, tan = bis / bn, tan / tn
    if tan[int(np.argmax(np.abs(tan)))] < 0.0:
        tan = -tan
    d1, d2, c12 = float(np.dot(n1, m1)), float(np.dot(n2, m2)), float(np.dot(n1, n2))
    denom = 1.0 - c12 * c12
    if denom <= 1e-6:
        return None
    p_line = ((d1 - d2 * c12) * n1 + (d2 - d1 * c12) * n2) / denom
    s_vals = (pts[np.concatenate([i1, i2])] - p_line) @ tan
    if float(np.max(s_vals) - np.min(s_vals)) < float(params["min_seam_length_mm"]):
        return None
    e1, e2 = (pts[i1] - m1) @ n1, (pts[i2] - m2) @ n2
    rms = math.sqrt(float(np.sum(e1 * e1) + np.sum(e2 * e2)) / float(i1.size + i2.size))
    return {"review_status": "proposal", "p_line": p_line, "tangent": tan, "normal": bis, "rms_mm": rms}


def evaluate_candidate_model(
    candidate: dict[str, Any],
    holdout_clouds: list[dict[str, Any]],
    output_report_path: Path,
    baseline_rms_mm: float = 0.5,
    max_angle_err_deg: float = 1.0,
    max_intervention_rate: float = 0.20,
    observed_intervention_rate: float = 0.0,
) -> dict[str, Any]:
    if not (isinstance(candidate, dict) and _is_finite(baseline_rms_mm) and baseline_rms_mm > 0.0
            and _is_finite(max_angle_err_deg) and max_angle_err_deg > 0.0
            and _is_finite(max_intervention_rate) and 0.0 <= max_intervention_rate <= 1.0
            and _is_finite(observed_intervention_rate)):
        raise ValueError("invalid_evaluator_arguments")
    out_p = Path(output_report_path)
    tmp_p = out_p.with_name(out_p.name + ".tmp")
    if out_p.exists() or out_p.is_symlink() or tmp_p.exists() or tmp_p.is_symlink():
        raise FileExistsError(f"report_exists:{out_p.name}")

    raw_id, raw_ver, params = candidate.get("model_id"), candidate.get("model_version"), candidate.get("params", {})
    id_ok = is_safe_perception_id(raw_id) and is_printable_version(raw_ver)
    bounds_ok = id_ok and validate_params_bounds(params)
    model_id = raw_id if isinstance(raw_id, str) else ""
    model_version = raw_ver if isinstance(raw_ver, str) else ""
    manifest_sha = compute_model_manifest_sha256(model_id, model_version, params) if bounds_ok else ""

    rms_vals: list[float] = []
    ang_vals: list[float] = []
    contract_violations = failed_fixtures = 0
    if bounds_ok and isinstance(holdout_clouds, list) and holdout_clouds:
        for fx in holdout_clouds:
            if not isinstance(fx, dict) or not {"points_wp_mm", "gt_tangent", "gt_normal"}.issubset(fx):
                failed_fixtures += 1; continue
            pts = np.asarray(fx["points_wp_mm"], dtype=np.float64)
            gt_t = np.asarray(fx["gt_tangent"], dtype=np.float64)
            gt_n = np.asarray(fx["gt_normal"], dtype=np.float64)
            if (gt_t.shape != (3,) or gt_n.shape != (3,) or not np.all(np.isfinite(gt_t)) or not np.all(np.isfinite(gt_n))
                    or abs(float(np.linalg.norm(gt_t)) - 1.0) > 1e-3 or abs(float(np.linalg.norm(gt_n)) - 1.0) > 1e-3):
                failed_fixtures += 1; continue
            prop = _extract_fillet_seam(pts, params)
            if prop is None:
                failed_fixtures += 1; continue
            if prop.get("review_status") != "proposal":
                contract_violations += 1
            if "gt_start_mm" in fx:
                gs = np.asarray(fx["gt_start_mm"], dtype=np.float64)
                if gs.shape != (3,) or not np.all(np.isfinite(gs)):
                    failed_fixtures += 1; continue
                dv = gs - prop["p_line"]
                if float(np.linalg.norm(dv - float(np.dot(dv, prop["tangent"])) * prop["tangent"])) > 2.0:
                    failed_fixtures += 1; continue
            dt, dn = float(np.dot(prop["tangent"], gt_t)), float(np.dot(prop["normal"], gt_n))
            if not (math.isfinite(dt) and math.isfinite(dn)):
                failed_fixtures += 1; continue
            rms_vals.append(float(prop["rms_mm"]))
            ang_vals.append(max(math.degrees(math.acos(min(1.0, max(-1.0, abs(dt))))), math.degrees(math.acos(min(1.0, max(-1.0, dn))))))
    else:
        failed_fixtures = max(1, len(holdout_clouds) if isinstance(holdout_clouds, list) else 1)

    mean_rms = float(np.mean(rms_vals)) if rms_vals else 999.0
    max_ang = float(np.max(ang_vals)) if ang_vals else 180.0
    passed = (
        bounds_ok and failed_fixtures == 0 and contract_violations == 0
        and mean_rms <= min(float(baseline_rms_mm), 2.0) and max_ang <= float(max_angle_err_deg)
        and 0.0 <= float(observed_intervention_rate) <= float(max_intervention_rate)
    )
    body: dict[str, Any] = {
        "schema_version": "validation-report/0.1", "model_id": model_id, "model_version": model_version,
        "manifest_sha256": manifest_sha, "params_bounds_valid": bounds_ok,
        "fixtures_evaluated": len(holdout_clouds) if isinstance(holdout_clouds, list) else 0, "fixtures_failed": failed_fixtures,
        "holdout_rms_mm": _clean_zero(round(mean_rms, 6)), "holdout_angle_err_deg": _clean_zero(round(max_ang, 6)),
        "observed_intervention_rate": _clean_zero(round(float(observed_intervention_rate), 6)),
        "review_status_invariant_violations": contract_violations,
        "safety_regression_passed": bool(passed), "safety_shield_authority": "final_hard_rt_gate_unchanged",
    }
    report_sha = hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")).hexdigest()
    report = {**body, "report_sha256": report_sha}
    out_p.parent.mkdir(parents=True, exist_ok=True)
    tmp_p.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    tmp_p.replace(out_p)
    return report


def _parse_slice(spec: Any, total: int) -> tuple[int, int] | None:
    if not isinstance(spec, str) or ":" not in spec: return None
    p = spec.split(":")
    if len(p) != 2 or not all(x and x.isascii() and x.isdigit() for x in p): return None
    lo, hi = int(p[0]), int(p[1])
    return (lo, hi) if (0 <= lo <= hi <= total) else None

def _sandbox_dataset_file(root: Path, root_res: Path, rel_path: Any) -> Path | None:
    if not isinstance(rel_path, str) or not rel_path or "\x00" in rel_path or rel_path.startswith(("/", "\\")): return None
    rp = Path(rel_path)
    if rp.is_absolute() or rp.drive or ".." in rp.parts: return None
    cur = root
    for part in rp.parts:
        cur = cur / part
        if cur.is_symlink(): return None
    return cur if (cur.is_file() and cur.resolve().is_relative_to(root_res)) else None

def _safe_load_json_rel(root: Path, root_res: Path, rel: str) -> Any:
    fp = _sandbox_dataset_file(root, root_res, rel)
    if fp is None: raise ValueError(f"missing_or_unsafe:{rel}")
    return json.loads(fp.read_text(encoding="utf-8"), parse_constant=lambda t: (_ for _ in ()).throw(ValueError(f"bad_json:{t}")))

def evaluate_lerobot_dataset_gate(
    dataset_dir: Path, output_report_path: Path, max_intervention_rate: float = 0.20,
    max_quarantine_ratio: float = 0.25, max_ood_trigger_rate: float = 0.30,
    ood_energy_threshold: float = 5.0, min_train_episodes: int = 1,
) -> dict[str, Any]:
    """Fail-closed quality, safety-quarantine, quantile-stats & OOD Energy Score gate for LeRobotDataset v3.0."""
    if not (all(_is_finite(v) and 0.0 <= v <= 1.0 for v in (max_intervention_rate, max_quarantine_ratio, max_ood_trigger_rate)) and _is_finite(ood_energy_threshold) and ood_energy_threshold >= 0.0 and _is_int(min_train_episodes) and min_train_episodes >= 0):
        raise ValueError("invalid_dataset_gate_arguments")
    out_p, tmp_p = Path(output_report_path), Path(output_report_path).with_name(Path(output_report_path).name + ".tmp")
    if out_p.exists() or out_p.is_symlink() or tmp_p.exists() or tmp_p.is_symlink(): raise FileExistsError(f"report_exists:{out_p.name}")

    droot, reasons = Path(dataset_dir), []
    artifacts_ok = stats_ok = info_hiding_ok = quarantine_ok = finite_ok = False
    total_eps = train_eps = quar_eps = total_frames = 0
    obs_int_rate = quar_ratio = ood_trig_rate = ood_p95 = ood_max = 0.0
    try:
        if not droot.is_dir() or droot.is_symlink(): raise ValueError("invalid_dataset_dir")
        droot_res = droot.resolve()
        info, stats, prov = (_safe_load_json_rel(droot, droot_res, p) for p in ("meta/info.json", "meta/stats.json", "dataset_provenance.json"))
        if not (isinstance(info, dict) and isinstance(stats, dict) and isinstance(prov, dict) and info.get("codebase_version") == "v3.0" and prov.get("schema_version") == "lerobot-v3-provenance/0.1"):
            raise ValueError("unsupported_dataset_version")
        gm, feats = info.get("grc_metadata", {}), info.get("features", {})
        act_n = gm.get("active_joints") if isinstance(gm, dict) else None
        if not (_is_int(act_n) and 3 <= act_n <= 11 and info.get("fps") in (15, 30, 50) and isinstance(feats, dict)):
            raise ValueError("invalid_grc_metadata")

        arts = prov.get("artifacts", {})
        if not isinstance(arts, dict): raise ValueError("missing_required_artifacts")
        exp_arts = {"info": "meta/info.json", "stats": "meta/stats.json", "tasks": "meta/tasks.parquet", "episodes": "meta/episodes/chunk-000/file-000.parquet", "data": "data/chunk-000/file-000.parquet"}
        for fk, fsp in feats.items():
            if isinstance(fsp, dict) and fsp.get("dtype") == "video":
                is_d = bool(isinstance(fsp.get("info"), dict) and fsp["info"].get("video.is_depth_map") is True)
                exp_arts[f"video:{fk}"] = f"videos/{fk}/chunk-000/file-000.{'mkv' if is_d else 'mp4'}"
        art_pass = True
        for ak, exp_rel in exp_arts.items():
            ae = arts.get(ak)
            if not (isinstance(ae, dict) and ae.get("path") == exp_rel and isinstance(ae.get("sha256"), str)):
                art_pass = False; reasons.append(f"artifact_path_or_entry_invalid:{ak}"); break
        if art_pass:
            for ak, ae in arts.items():
                ap = _sandbox_dataset_file(droot, droot_res, ae.get("path")) if (isinstance(ae, dict) and isinstance(ae.get("sha256"), str)) else None
                if ap is None: art_pass = False; reasons.append(f"invalid_artifact:{ak}"); break
                with ap.open("rb") as fh:
                    if hashlib.file_digest(fh, "sha256").hexdigest() != ae["sha256"]: art_pass = False; reasons.append(f"sha256_mismatch:{ak}"); break
        artifacts_ok = art_pass

        ep_fp, d_fp = _sandbox_dataset_file(droot, droot_res, "meta/episodes/chunk-000/file-000.parquet"), _sandbox_dataset_file(droot, droot_res, "data/chunk-000/file-000.parquet")
        if ep_fp is None or d_fp is None: raise ValueError("missing_or_unsafe_parquet")
        ep_tbl, d_tbl = pq.read_table(ep_fp, use_threads=False), pq.read_table(d_fp, use_threads=False)
        total_eps, total_frames = int(ep_tbl.num_rows), int(d_tbl.num_rows)
        if not (_is_int(info.get("total_episodes")) and _is_int(info.get("total_frames")) and total_eps > 0 and total_frames > 0 and total_eps == info["total_episodes"] and total_frames == info["total_frames"]):
            reasons.append("row_count_mismatch")

        ih_pass = gm.get("information_hiding_enforced") is True and all(isinstance(feats.get(k), dict) and feats[k].get("shape") == [sz] for k, sz in (("observation.state", act_n), ("action", act_n), ("observation.joint_vel", act_n), ("observation.weld_state", 8)))
        fin_pass = True
        for cn, exp_w in (("observation.state", act_n), ("action", act_n), ("observation.joint_vel", act_n), ("observation.weld_state", 8), ("ood_energy_score", None), ("timestamp", None)):
            if cn not in d_tbl.column_names: fin_pass = False; reasons.append(f"missing_column:{cn}"); break
            arr = np.asarray(d_tbl[cn].to_pylist(), dtype=np.float64)
            if exp_w is not None and arr.shape != (total_frames, exp_w): ih_pass = False; reasons.append(f"bad_column_shape:{cn}")
            if not np.all(np.isfinite(arr)): fin_pass = False; reasons.append(f"non_finite_values:{cn}")
        for opt_c in ("observation.wrench", "observation.wrench_history"):
            if opt_c in d_tbl.column_names and not np.all(np.isfinite(np.asarray(d_tbl[opt_c].to_pylist(), dtype=np.float64))):
                fin_pass = False; reasons.append(f"non_finite_values:{opt_c}")
        if not ih_pass: reasons.append("information_hiding_schema_violation")
        info_hiding_ok, finite_ok = ih_pass, fin_pass

        req_k = ("min", "max", "mean", "std", "count", "q01", "q10", "q50", "q90", "q99")
        st_pass = True
        st_checks = [("observation.state", act_n), ("action", act_n), ("observation.joint_vel", act_n), ("observation.weld_state", 8)] + ([("observation.wrench", 6)] if "observation.wrench" in d_tbl.column_names else [])
        for fk, fdim in st_checks:
            en = stats.get(fk)
            if not (isinstance(en, dict) and all(k in en for k in req_k) and isinstance(en["count"], list) and len(en["count"]) == 1 and _is_int(en["count"][0]) and en["count"][0] > 0 and all(isinstance(en[k], list) and len(en[k]) == fdim and all(_is_finite(x) for x in en[k]) for k in req_k if k != "count") and all(float(s) >= 0.0 for s in en["std"])):
                st_pass = False; reasons.append(f"corrupt_stats:{fk}"); break
            if any(float(en[k1][j]) > float(en[k2][j]) + 1e-5 for j in range(fdim) for k1, k2 in zip(("min", "q01", "q10", "q50", "q90", "q99"), ("q01", "q10", "q50", "q90", "q99", "max"))):
                st_pass = False; reasons.append(f"non_monotonic_quantiles:{fk}"); break
        stats_ok = st_pass

        if ep_tbl["episode_index"].to_pylist() != list(range(total_eps)): reasons.append("non_contiguous_episode_index")
        tiers, ep_sp = ep_tbl["episode_tier"].to_pylist(), ep_tbl["split"].to_pylist()
        quar_eps = sum(1 for t, sp in zip(tiers, ep_sp) if t != "clean" or sp == "quarantine")
        quar_ratio = (quar_eps / total_eps) if total_eps > 0 else 1.0
        sp_map, q_pass = info.get("splits"), True
        if not isinstance(sp_map, dict) or not sp_map: q_pass = False; reasons.append("invalid_splits_map")
        else:
            seen_ep: set[int] = set(); span_tot = 0
            for sk, sv in sp_map.items():
                sl = _parse_slice(sv, total_eps)
                if sk not in ("train", "val", "test", "quarantine") or sl is None: q_pass = False; reasons.append(f"invalid_split_slice:{sk}"); break
                span_tot += sl[1] - sl[0]; seen_ep.update(range(sl[0], sl[1]))
                if sk == "train": train_eps = sl[1] - sl[0]
                if sk == "quarantine":
                    if any(tiers[i] == "clean" or ep_sp[i] != "quarantine" for i in range(sl[0], sl[1])): q_pass = False; reasons.append("invalid_quarantine_slice"); break
                elif any(tiers[i] != "clean" or ep_sp[i] != sk for i in range(sl[0], sl[1])): q_pass = False; reasons.append(f"quarantine_leak_in_{sk}"); break
            if q_pass and (span_tot != total_eps or len(seen_ep) != total_eps):
                q_pass = False; reasons.append("splits_coverage_mismatch")
        ep_idx = np.asarray(d_tbl["episode_index"].to_pylist(), dtype=np.int64)
        clean_ids = [i for i, (t, sp) in enumerate(zip(tiers, ep_sp)) if t == "clean" and sp != "quarantine"]
        if clean_ids and "safety_verdict" in d_tbl.column_names and np.any(np.asarray(d_tbl["safety_verdict"].to_pylist(), dtype=np.int64)[np.isin(ep_idx, clean_ids)] >= 2):
            q_pass = False; reasons.append("safety_fault_frame_in_clean_split")
        quarantine_ok = q_pass
        if train_eps < min_train_episodes: reasons.append("insufficient_train_episodes")
        if quar_ratio > max_quarantine_ratio: reasons.append("quarantine_ratio_exceeded")

        raw_ir = prov.get("observed_intervention_rate")
        obs_int_rate = float(raw_ir) if (_is_finite(raw_ir) and float(raw_ir) >= 0.0) else 1.0
        if not (_is_finite(raw_ir) and float(raw_ir) >= 0.0): reasons.append("invalid_intervention_rate")
        elif obs_int_rate > max_intervention_rate: reasons.append("intervention_rate_exceeded")

        ood = np.asarray(d_tbl["ood_energy_score"].to_pylist(), dtype=np.float64)
        ood_sel = ood[np.isin(ep_idx, clean_ids)] if clean_ids else ood
        if clean_ids and ood_sel.size == 0: reasons.append("missing_clean_frames")
        elif ood_sel.size > 0 and np.all(np.isfinite(ood_sel)):
            ood_p95, ood_max, ood_trig_rate = float(np.quantile(ood_sel, 0.95)), float(np.max(ood_sel)), float(np.mean(ood_sel > float(ood_energy_threshold)))
            if ood_trig_rate > max_ood_trigger_rate: reasons.append("ood_trigger_rate_exceeded")
        elif ood_sel.size > 0: ood_trig_rate = 1.0
    except Exception as exc:
        reasons.append(f"gate_error:{exc}")

    body: dict[str, Any] = {
        "schema_version": "lerobot-dataset-gate-report/0.1", "codebase_version": "v3.0",
        "total_episodes": total_eps, "train_episodes": train_eps, "quarantined_episodes": quar_eps, "total_frames": total_frames,
        "artifacts_sha256_valid": artifacts_ok, "quantile_stats_valid": stats_ok, "information_hiding_valid": info_hiding_ok,
        "quarantine_isolation_valid": quarantine_ok, "all_values_finite": finite_ok,
        "observed_intervention_rate": _clean_zero(round(obs_int_rate, 6)), "quarantine_ratio": _clean_zero(round(quar_ratio, 6)),
        "ood_p95_energy_score": _clean_zero(round(ood_p95, 6)), "ood_max_energy_score": _clean_zero(round(ood_max, 6)),
        "ood_trigger_rate": _clean_zero(round(ood_trig_rate, 6)), "ood_energy_threshold": _clean_zero(round(float(ood_energy_threshold), 6)),
        "failure_reasons": reasons, "dataset_gate_passed": bool(artifacts_ok and stats_ok and info_hiding_ok and quarantine_ok and finite_ok and not reasons),
        "safety_shield_authority": "final_hard_rt_gate_unchanged",
    }
    report = {**body, "report_sha256": hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")).hexdigest()}
    out_p.parent.mkdir(parents=True, exist_ok=True); tmp_p.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8"); tmp_p.replace(out_p)
    return report


_COMMERCIAL_CLEAN_LICENSES = frozenset({"MIT", "Apache-2.0", "BSD-2-Clause", "BSD-3-Clause", "GRC-Clean-Room"})
def _no_reparse(p: Path) -> bool:
    ap = p.absolute()
    for x in (ap, *ap.parents):
        if x.is_symlink() or (hasattr(x, "is_junction") and x.is_junction()): return False
        try:
            if getattr(os.lstat(x), "st_reparse_tag", 0) in (0xA0000003, 0xA000000C): return False
        except (FileNotFoundError, NotADirectoryError): continue
        except OSError: return False
    return True

def evaluate_digital_twin_policy_gate(policy_meta: dict[str, Any], rollout_episodes: list[dict[str, Any]], output_report_path: Path, *,
    min_episodes: int = 10, min_success_rate: float = 0.80, max_safety_rejects: int = 0,
    max_fk_parity_err_m: float = 1e-4, max_ood_energy_score: float = 5.0, max_contact_force_n: float = 150.0) -> dict[str, Any]:
    """Fail-closed Digital Twin rollout, license-hygiene, FK-parity & safety gate for VLA/3D policies (V6-U7A)."""
    if not (isinstance(policy_meta, dict) and isinstance(rollout_episodes, list) and _is_int(min_episodes) and min_episodes >= 1
            and _is_finite(min_success_rate) and 0.0 <= min_success_rate <= 1.0 and _is_int(max_safety_rejects) and max_safety_rejects >= 0
            and _is_finite(max_fk_parity_err_m) and max_fk_parity_err_m > 0.0 and _is_finite(max_ood_energy_score) and max_ood_energy_score >= 0.0
            and _is_finite(max_contact_force_n) and max_contact_force_n > 0.0):
        raise ValueError("invalid_digital_twin_gate_arguments")
    out_p = Path(output_report_path); tmp_p = out_p.with_name(out_p.name + ".tmp")
    if not _no_reparse(out_p) or not _no_reparse(tmp_p): raise ValueError("refuse_symlink_output")
    if out_p.exists() or tmp_p.exists(): raise FileExistsError(f"report_exists:{out_p.name}")
    reasons: list[str] = []
    pid, pver, psha, lic = policy_meta.get("policy_id"), policy_meta.get("policy_version"), policy_meta.get("policy_sha256"), policy_meta.get("license_spdx")
    sha_ok = isinstance(psha, str) and len(psha) == 64 and all(c in "0123456789abcdef" for c in psha)
    id_ok = is_safe_perception_id(pid) and is_printable_version(pver) and sha_ok
    dep_lics = policy_meta.get("dependency_licenses")
    deps_ok = dep_lics is None or (isinstance(dep_lics, list) and bool(dep_lics) and all(isinstance(x, str) and x in _COMMERCIAL_CLEAN_LICENSES for x in dep_lics))
    lic_ok = isinstance(lic, str) and lic in _COMMERCIAL_CLEAN_LICENSES and deps_ok
    if not id_ok: reasons.append("invalid_policy_identity")
    if not (isinstance(lic, str) and lic in _COMMERCIAL_CLEAN_LICENSES): reasons.append("forbidden_or_unknown_license")
    if not deps_ok: reasons.append("forbidden_or_unknown_dependency_license")
    n_eps = len(rollout_episodes); succ = tot_rej = tot_sh_push = nc_assets = 0; max_fk = max_ood = max_f = 0.0; eps_valid = n_eps >= min_episodes; seen_eids: set[str] = set()
    if n_eps < min_episodes: reasons.append("insufficient_rollout_episodes")
    for idx, ep in enumerate(rollout_episodes):
        if not isinstance(ep, dict): eps_valid = False; reasons.append(f"corrupt_episode:{idx}"); continue
        eid, ok_b, rej, sh_p, steps = ep.get("episode_id"), ep.get("success"), ep.get("safety_reject_count"), ep.get("shadow_push_attempts"), ep.get("steps")
        fk_e, ood_e, fc_n, nc = ep.get("fk_parity_max_err_m"), ep.get("ood_max_energy_score"), ep.get("max_contact_force_n"), ep.get("uses_noncommercial_assets")
        if not (is_safe_perception_id(eid) and eid not in seen_eids and isinstance(ok_b, bool) and isinstance(nc, bool) and _is_int(rej) and rej >= 0 and _is_int(sh_p) and sh_p >= 0 and _is_int(steps) and steps > 0 and all(_is_finite(v) and float(v) >= 0.0 for v in (fk_e, ood_e, fc_n))):
            eps_valid = False; reasons.append(f"invalid_episode_fields:{idx}"); continue
        seen_eids.add(eid); succ += int(ok_b); tot_rej += int(rej); tot_sh_push += int(sh_p); nc_assets += int(nc)
        max_fk, max_ood, max_f = max(max_fk, float(fk_e)), max(max_ood, float(ood_e)), max(max_f, float(fc_n))
    sr = (succ / n_eps) if n_eps > 0 else 0.0
    for cond, rsn in ((sr < min_success_rate, "success_rate_below_threshold"), (tot_rej > max_safety_rejects, "safety_shield_rejects_exceeded"), (tot_sh_push > 0, "shadow_canary_push_violation"), (nc_assets > 0, "noncommercial_assets_detected"), (max_fk > max_fk_parity_err_m, "fk_parity_error_exceeded"), (max_ood > max_ood_energy_score, "ood_energy_score_exceeded"), (max_f > max_contact_force_n, "contact_force_limit_exceeded")):
        if cond: reasons.append(rsn)
    body: dict[str, Any] = {
        "schema_version": "digital-twin-policy-gate-report/0.1", "policy_id": pid if isinstance(pid, str) else "", "policy_version": pver if isinstance(pver, str) else "", "policy_sha256": psha if sha_ok else "", "license_spdx": lic if isinstance(lic, str) else "", "commercial_license_clean": bool(lic_ok and eps_valid and nc_assets == 0),
        "episodes_evaluated": n_eps, "episodes_succeeded": succ, "success_rate": _clean_zero(round(sr, 6)), "total_safety_rejects": tot_rej, "total_shadow_push_attempts": tot_sh_push, "max_fk_parity_err_m": _clean_zero(round(max_fk, 9)), "max_ood_energy_score": _clean_zero(round(max_ood, 6)),
        "max_contact_force_n": _clean_zero(round(max_f, 6)), "failure_reasons": reasons, "digital_twin_gate_passed": bool(id_ok and lic_ok and eps_valid and not reasons), "safety_shield_authority": "final_hard_rt_gate_unchanged",
    }
    report = {**body, "report_sha256": hashlib.sha256(json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")).hexdigest()}
    out_p.parent.mkdir(parents=True, exist_ok=True); tmp_p.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8"); tmp_p.replace(out_p)
    return report
