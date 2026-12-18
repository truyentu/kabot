"""Clean-room GRC URDF generator & FK verifier (0 external meshes, 0 CC BY-NC assets, V6-U7A)."""
from __future__ import annotations
import argparse, hashlib, math, os, xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any
import numpy as np, yaml

_LEGACY_RADII_MM, _COL_KEYS = (50.0, 45.0, 40.0, 38.0, 32.0, 28.0), frozenset({"capsule_radii_mm", "track_radius_mm", "flange_radius_mm", "torch_radius_mm"})
_FORBIDDEN_TOKENS = ("cc by-nc", "cc-by-nc", "cc_by_nc", "non-commercial", "noncommercial", "agpl", "package://", "file://", "http://", "https://", "partnet", "ycb", "mani_skill/assets")
def _fin(v: Any) -> bool: return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))
def _safe_name(s: Any) -> bool: return isinstance(s, str) and 1 <= len(s) <= 96 and all(c.isalnum() or c in "_-" for c in s)
def _no_symlink(p: Path) -> bool:
    ap = p.absolute()
    for x in (ap, *ap.parents):
        if x.is_symlink() or (hasattr(x, "is_junction") and x.is_junction()): return False
        try:
            if getattr(os.lstat(x), "st_reparse_tag", 0) in (0xA0000003, 0xA000000C): return False
        except (FileNotFoundError, NotADirectoryError): continue
        except OSError: return False
    return True
def _fmt3(vals: tuple[float, float, float]) -> str: return " ".join(f"{0.0 if abs(v) < 1e-15 else v:.15g}" for v in vals)
def _vec3(v: Any) -> tuple[float, float, float]:
    if not isinstance(v, (list, tuple)) or len(v) != 3 or not all(_fin(x) for x in v): raise ValueError("invalid_vec3")
    return float(v[0]), float(v[1]), float(v[2])
def _num_arr(q: Any) -> np.ndarray:
    if (isinstance(q, (list, tuple)) and any(isinstance(x, bool) for x in q)) or (a := np.asarray(q)).dtype == np.bool_: raise ValueError("invalid_joint_vector")
    if not np.all(np.isfinite(qv := np.asarray(a, dtype=np.float64).reshape(-1))): raise ValueError("invalid_joint_vector")
    return qv
def _rot_rpy(rpy: tuple[float, float, float]) -> np.ndarray:
    r, p, y = rpy; cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]], dtype=np.float64)
def _tf_pose(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64); t[:3, :3] = _rot_rpy(rpy); t[:3, 3] = xyz; return t
def extract_rpy_zyx(rot: np.ndarray) -> tuple[float, float, float]:
    """Extract ZYX RPY matching repo-core-kernel UrdfForwardKinematics.cpp & NdofCellSupport.cpp."""
    r = np.asarray(rot, dtype=np.float64)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)): raise ValueError("invalid_rotation_matrix")
    cp = math.hypot(float(r[0, 0]), float(r[1, 0])); pitch = math.atan2(-float(r[2, 0]), cp)
    if cp > 1e-9: return (math.atan2(float(r[2, 1]), float(r[2, 2])), pitch, math.atan2(float(r[1, 0]), float(r[0, 0])))
    return (math.atan2(float(r[0, 1]), float(r[1, 1])) if -float(r[2, 0]) >= 0.0 else math.atan2(-float(r[0, 1]), float(r[1, 1])), pitch, 0.0)
def _rot_axis(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    u = np.asarray(axis, dtype=np.float64); n = float(np.linalg.norm(u))
    if not math.isfinite(n) or n <= 1e-12: raise ValueError("zero_joint_axis")
    ux, uy, uz = (u / n).tolist(); c, s, v = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.array([[c + ux * ux * v, ux * uy * v - uz * s, ux * uz * v + uy * s], [uy * ux * v + uz * s, c + uy * uy * v, uy * uz * v - ux * s], [uz * ux * v - uy * s, uz * uy * v + ux * s, c + uz * uz * v]], dtype=np.float64)
def _align_z_rpy(v: np.ndarray) -> tuple[float, float, float]:
    if (n := float(np.linalg.norm(v))) <= 1e-12: return (0.0, 0.0, 0.0)
    z = v / n; x = np.cross(np.array([1.0, 0.0, 0.0]) if abs(float(z[0])) < 0.9 else np.array([0.0, 1.0, 0.0]), z); x /= float(np.linalg.norm(x))
    return extract_rpy_zyx(np.column_stack([x, np.cross(z, x), z]))

class _StrictYamlLoader(yaml.SafeLoader): pass
def _no_dup_map(ld: yaml.SafeLoader, nd: yaml.MappingNode, deep: bool = False) -> dict[Any, Any]:
    out: dict[Any, Any] = {}
    for kn, vn in nd.value:
        if (k := ld.construct_object(kn, deep=deep)) in out: raise ValueError(f"duplicate_yaml_key:{k}")
        out[k] = ld.construct_object(vn, deep=deep)
    return out
_StrictYamlLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _no_dup_map)
def _load_package_spec(yaml_path: Path) -> dict[str, Any]:
    if not (yp := Path(yaml_path)).is_file() or not _no_symlink(yp): raise ValueError(f"invalid_package_yaml:{yp}")
    if not (0 < len(raw := yp.read_bytes()) <= 524288) or b"\x00" in raw: raise ValueError("corrupt_robot_package_yaml")
    doc = yaml.load(raw.decode("utf-8-sig"), Loader=_StrictYamlLoader)
    if not isinstance(doc, dict) or not isinstance(doc.get("kinematics"), dict): raise ValueError("corrupt_robot_package_yaml")
    name, kin = doc.get("name"), doc["kinematics"]
    if not _safe_name(name): raise ValueError("invalid_robot_name")
    if any(v not in (None, [], {}) for v in (doc.get("external_axes"), kin.get("external_axes"))): raise ValueError("external_axes_not_supported")
    conv, joints_in = kin.get("convention"), kin.get("joints")
    if conv not in ("standard_dh", "urdf_ndof") or not isinstance(joints_in, list) or not (3 <= len(joints_in) <= 11): raise ValueError("unsupported_kinematics_convention")
    n_j = len(joints_in)
    tcp_xyz, tcp_rpy = tuple(v * 1e-3 for v in _vec3(kin.get("tcp_xyz_mm", [0.0, 0.0, 0.0]))), tuple(math.radians(v) for v in _vec3(kin.get("tcp_rpy_deg", [0.0, 0.0, 0.0])))
    col = doc["collision"] if "collision" in doc else {}
    if "collision" in doc and (not isinstance(col, dict) or not col or not set(col).issubset(_COL_KEYS)): raise ValueError("invalid_collision_config")
    if "capsule_radii_mm" in col:
        raw_r = col["capsule_radii_mm"]
        if not isinstance(raw_r, list) or len(raw_r) != n_j or not all(_fin(r) and 1e-3 <= float(r) <= 1000.0 for r in raw_r): raise ValueError("invalid_collision_capsule_radii_mm")
        radii_m = [float(r) * 1e-3 for r in raw_r]
    else: radii_m = [r * 1e-3 for r in _LEGACY_RADII_MM] if (conv == "standard_dh" and n_j == 6) else [max(26.0, 48.0 - 4.0 * i) * 1e-3 for i in range(n_j)]
    raw_fr, raw_tr, raw_tk = col.get("flange_radius_mm", 26.0), col.get("torch_radius_mm", 18.0), col.get("track_radius_mm", 45.0)
    if not all(_fin(x) and 1e-3 <= float(x) <= 1000.0 for x in (raw_fr, raw_tr, raw_tk)): raise ValueError("invalid_flange_or_torch_radius")
    flange_r, torch_r, joints, seen_jn = float(raw_fr) * 1e-3, float(raw_tr) * 1e-3, [], set()
    def _chk_jn(j: dict[str, Any], i: int) -> str:
        jn = j.get("name", f"j{i + 1}")
        if not _safe_name(jn) or jn.startswith("gripper_") or jn in seen_jn: raise ValueError(f"invalid_joint_name:{jn}")
        seen_jn.add(jn); return jn
    if conv == "standard_dh":
        if n_j != 6: raise ValueError("standard_dh_requires_6_joints")
        home_list = kin.get("home_position_deg")
        if home_list is not None and (not isinstance(home_list, list) or len(home_list) != n_j or not all(_fin(x) for x in home_list)): raise ValueError("invalid_home_position")
        dh_rows = []
        for i, j in enumerate(joints_in):
            if not isinstance(j, dict) or j.get("revolute") is not True or not isinstance(j.get("dh"), dict) or not isinstance(j.get("limits"), dict): raise ValueError(f"invalid_dh_joint:{i}")
            jn, d, lim = _chk_jn(j, i), j["dh"], j["limits"]
            vals = (d.get("a_mm"), d.get("alpha_deg"), d.get("d_mm"), d.get("theta_offset_deg"), d.get("sign"), lim.get("q_min_deg"), lim.get("q_max_deg"), lim.get("max_velocity_deg_s"))
            if not all(_fin(x) for x in vals) or float(d["sign"]) not in (-1.0, 1.0) or float(lim["q_min_deg"]) >= float(lim["q_max_deg"]) or float(lim["max_velocity_deg_s"]) <= 0.0: raise ValueError(f"invalid_dh_params:{i}")
            qmin, qmax, hq = math.radians(float(lim["q_min_deg"])), math.radians(float(lim["q_max_deg"])), math.radians(float(home_list[i])) if home_list is not None else 0.0
            if not (qmin <= hq <= qmax): raise ValueError(f"home_out_of_limits:{i}")
            dh_rows.append({"name": jn, "a_m": float(d["a_mm"]) * 1e-3, "d_m": float(d["d_mm"]) * 1e-3, "alpha": math.radians(float(d["alpha_deg"])), "theta_off": math.radians(float(d["theta_offset_deg"])), "sign": float(d["sign"]), "q_min": qmin, "q_max": qmax, "v_max": math.radians(float(lim["max_velocity_deg_s"])), "home_q": hq})
        for i, cur in enumerate(dh_rows):
            if i == 0: xyz, rpy = (0.0, 0.0, 0.0), (0.0, 0.0, cur["theta_off"])
            else: prev = dh_rows[i - 1]; ca, sa, ct, st = math.cos(prev["alpha"]), math.sin(prev["alpha"]), math.cos(cur["theta_off"]), math.sin(cur["theta_off"]); xyz, rpy = (prev["a_m"], 0.0, prev["d_m"]), extract_rpy_zyx(np.array([[ct, -st, 0.0], [ca * st, ca * ct, -sa], [sa * st, sa * ct, ca]], dtype=np.float64))
            joints.append({"name": cur["name"], "type": "revolute", "xyz": xyz, "rpy": rpy, "axis": (0.0, 0.0, cur["sign"]), "q_min": cur["q_min"], "q_max": cur["q_max"], "v_max": cur["v_max"], "home_q": cur["home_q"], "radius_m": radii_m[i]})
        flange_xyz, flange_rpy = (dh_rows[-1]["a_m"], 0.0, dh_rows[-1]["d_m"]), (dh_rows[-1]["alpha"], 0.0, 0.0)
    else:
        if "urdf" in kin and not isinstance(kin["urdf"], dict): raise ValueError("invalid_urdf_config")
        u_top = kin.get("urdf") or {}
        flange_xyz, flange_rpy = tuple(v * 1e-3 for v in _vec3(u_top.get("flange_xyz_mm", [0.0, 0.0, 0.0]))), tuple(math.radians(v) for v in _vec3(u_top.get("flange_rpy_deg", [0.0, 0.0, 0.0])))
        for i, j in enumerate(joints_in):
            if not isinstance(j, dict) or j.get("type") not in ("revolute", "prismatic") or not isinstance(j.get("urdf"), dict) or not isinstance(j.get("limits"), dict): raise ValueError(f"invalid_urdf_joint:{i}")
            jn, uj, lim, jt = _chk_jn(j, i), j["urdf"], j["limits"], str(j["type"])
            xyz, rpy = tuple(v * 1e-3 for v in _vec3(uj.get("origin_xyz_mm", [0.0, 0.0, 0.0]))), tuple(math.radians(v) for v in _vec3(uj.get("origin_rpy_deg", [0.0, 0.0, 0.0])))
            ax = np.asarray(_vec3(uj.get("axis")), dtype=np.float64); an, sign = float(np.linalg.norm(ax)), uj.get("sign", 1.0)
            if not _fin(sign) or float(sign) not in (-1.0, 1.0) or an <= 1e-9: raise ValueError(f"invalid_urdf_axis_or_sign:{i}")
            klo, khi, kv, kh, bad_kh, sc = (("q_min_deg", "q_max_deg", "max_velocity_deg_s", "home_deg", "home_mm", math.pi / 180.0) if jt == "revolute" else (("q_min_mm", "q_max_mm", "max_velocity_mm_s", "home_mm", "home_deg", 1e-3) if "q_min_mm" in lim else ("q_min_m", "q_max_m", "max_velocity_m_s", "home_m", "home_deg", 1.0)))
            if bad_kh in j or not all(_fin(lim.get(k)) for k in (klo, khi, kv)) or (kh in j and not _fin(j[kh])): raise ValueError(f"invalid_urdf_limits:{i}")
            qmin, qmax, vmax = float(lim[klo]) * sc, float(lim[khi]) * sc, float(lim[kv]) * sc
            hq = float(j[kh]) * sc if kh in j else (0.0 if (qmin <= 0.0 <= qmax) else 0.5 * (qmin + qmax))
            if qmin >= qmax or vmax <= 0.0 or not (qmin <= hq <= qmax): raise ValueError(f"invalid_urdf_limits:{i}")
            joints.append({"name": jn, "type": jt, "xyz": xyz, "rpy": rpy, "axis": tuple((float(sign) * (ax / an)).tolist()), "q_min": qmin, "q_max": qmax, "v_max": vmax, "home_q": hq, "radius_m": radii_m[i]})
    return {"name": name, "convention": conv, "source_sha256": hashlib.sha256(raw).hexdigest(), "joints": joints, "flange_xyz": flange_xyz, "flange_rpy": flange_rpy, "tcp_xyz": tcp_xyz, "tcp_rpy": tcp_rpy, "flange_radius_m": flange_r, "torch_radius_m": torch_r, "dh_rows": dh_rows if conv == "standard_dh" else None}
def _add_capsule_link(robot: ET.Element, name: str, seg: tuple[float, float, float], r_m: float, mass: float, rgba: str) -> None:
    link = ET.SubElement(robot, "link", name=name); v = np.asarray(seg, dtype=np.float64); ln = float(np.linalg.norm(v)); mid = tuple((0.5 * v).tolist()); irpy = _align_z_rpy(v) if ln >= 1e-4 else (0.0, 0.0, 0.0)
    inert = ET.SubElement(link, "inertial"); ET.SubElement(inert, "origin", xyz=_fmt3(mid), rpy=_fmt3(irpy)); ET.SubElement(inert, "mass", value=f"{mass:.6g}")
    ixy, izz = mass * (0.25 * r_m * r_m + (ln * ln) / 12.0) + 1e-4, 0.5 * mass * r_m * r_m + 1e-4
    ET.SubElement(inert, "inertia", ixx=f"{ixy:.6g}", ixy="0", ixz="0", iyy=f"{ixy:.6g}", iyz="0", izz=f"{izz:.6g}")
    shapes = ([("cylinder", mid, irpy, {"radius": f"{r_m:.6g}", "length": f"{ln:.6g}"}), ("sphere", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {"radius": f"{r_m:.6g}"}), ("sphere", seg, (0.0, 0.0, 0.0), {"radius": f"{r_m:.6g}"})] if ln >= 1e-4 else [("sphere", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), {"radius": f"{r_m:.6g}"})])
    for tag in ("visual", "collision"):
        for idx, (kind, oxyz, orpy, attrs) in enumerate(shapes):
            node = ET.SubElement(link, tag); ET.SubElement(node, "origin", xyz=_fmt3(oxyz), rpy=_fmt3(orpy)); ET.SubElement(ET.SubElement(node, "geometry"), kind, **attrs)
            if tag == "visual": ET.SubElement(ET.SubElement(node, "material", name=f"mat_{name}_{idx}"), "color", rgba=rgba)
def generate_urdf_from_package_yaml(yaml_path: Path, output_urdf_path: Path, *, include_gripper: bool = False) -> dict[str, Any]:
    """Generate clean-room primitive/capsule URDF XML from GRC RobotPackage YAML (0 external meshes)."""
    spec = _load_package_spec(Path(yaml_path)); out_p = Path(output_urdf_path); tmp_p = out_p.with_name(out_p.name + ".tmp")
    if not _no_symlink(out_p) or not _no_symlink(tmp_p): raise ValueError("refuse_symlink_output")
    robot, joints = ET.Element("robot", name=spec["name"]), spec["joints"]
    _add_capsule_link(robot, "base_link", joints[0]["xyz"], max(joints[0]["radius_m"], 0.06), 8.0, "0.28 0.30 0.34 1.0")
    for i, j in enumerate(joints):
        child, parent = f"link_{i + 1}", ("base_link" if i == 0 else f"link_{i}")
        _add_capsule_link(robot, child, joints[i + 1]["xyz"] if i + 1 < len(joints) else spec["flange_xyz"], j["radius_m"], max(1.5, 5.0 - 0.5 * i), "0.86 0.44 0.12 1.0")
        je = ET.SubElement(robot, "joint", name=j["name"], type=j["type"])
        ET.SubElement(je, "parent", link=parent); ET.SubElement(je, "child", link=child); ET.SubElement(je, "origin", xyz=_fmt3(j["xyz"]), rpy=_fmt3(j["rpy"])); ET.SubElement(je, "axis", xyz=_fmt3(j["axis"]))
        ET.SubElement(je, "limit", lower=f"{j['q_min']:.15g}", upper=f"{j['q_max']:.15g}", effort="200", velocity=f"{j['v_max']:.15g}")
    for jn, par, ch, s_vec, rad, mass, rgba, oxyz, orpy in (("flange_joint", f"link_{len(joints)}", "flange_link", spec["tcp_xyz"], spec["flange_radius_m"], 0.8, "0.22 0.24 0.28 1.0", spec["flange_xyz"], spec["flange_rpy"]), ("tcp_joint", "flange_link", "tcp_link", (0.0, 0.0, 0.0), spec["torch_radius_m"], 0.25, "0.15 0.62 0.85 1.0", spec["tcp_xyz"], spec["tcp_rpy"])):
        _add_capsule_link(robot, ch, s_vec, rad, mass, rgba); fj = ET.SubElement(robot, "joint", name=jn, type="fixed")
        ET.SubElement(fj, "parent", link=par); ET.SubElement(fj, "child", link=ch); ET.SubElement(fj, "origin", xyz=_fmt3(oxyz), rpy=_fmt3(orpy))
    if include_gripper:
        for side, sgn in (("left", 1.0), ("right", -1.0)):
            ln = f"gripper_{side}_finger"; _add_capsule_link(robot, ln, (0.0, 0.0, max(0.04, spec["tcp_xyz"][2] * 0.7)), 0.012, 0.15, "0.20 0.22 0.25 1.0"); gj = ET.SubElement(robot, "joint", name=f"gripper_{side}_joint", type="prismatic")
            ET.SubElement(gj, "parent", link="flange_link"); ET.SubElement(gj, "child", link=ln); ET.SubElement(gj, "origin", xyz=_fmt3((0.0, sgn * 0.045, 0.01)), rpy="0 0 0"); ET.SubElement(gj, "axis", xyz=_fmt3((0.0, -sgn, 0.0))); ET.SubElement(gj, "limit", lower="0.0", upper="0.04", effort="60", velocity="0.2")
    ET.indent(robot, space="  ")
    xml_text = f'<?xml version="1.0" encoding="utf-8"?>\n<!-- Clean-room GRC URDF ({spec["name"]}, {spec["convention"]}, src_sha256={spec["source_sha256"][:16]}) | Primitives/capsules only | 0 external meshes | Commercial-clean -->\n' + ET.tostring(robot, encoding="unicode") + "\n"
    out_p.parent.mkdir(parents=True, exist_ok=True); tmp_p.write_text(xml_text, encoding="utf-8"); tmp_p.replace(out_p)
    return {"robot_name": spec["name"], "convention": spec["convention"], "active_joints": len(joints), "joint_names": [j["name"] for j in joints], "home_q": [j["home_q"] for j in joints], "urdf_path": str(out_p), "urdf_sha256": hashlib.sha256(xml_text.encode("utf-8")).hexdigest(), "include_gripper": bool(include_gripper), "license": "GRC-Clean-Room-Primitives-Only"}
def _pos_float(s: str | None) -> bool:
    try: v = float(s or "nan"); return math.isfinite(v) and v > 0.0
    except ValueError: return False
def _valid_inertia(ie: ET.Element) -> bool:
    try: ixx, ixy, ixz, iyy, iyz, izz = (float(ie.attrib.get(k, "nan")) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
    except ValueError: return False
    if not all(math.isfinite(v) for v in (ixx, ixy, ixz, iyy, iyz, izz)): return False
    ev = np.linalg.eigvalsh(np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64))
    return bool(np.all(np.isfinite(ev)) and ev[0] > 0.0 and (ev[0] + ev[1]) >= ev[2] - 1e-12)
def _valid_prim(el: ET.Element, tag: str) -> bool:
    return _pos_float(el.attrib.get("radius")) if tag == "sphere" else ((_pos_float(el.attrib.get("radius")) and _pos_float(el.attrib.get("length"))) if tag == "cylinder" else (len(p := (el.attrib.get("size") or "").split()) == 3 and all(_pos_float(x) for x in p)))
def _parse_xml_vec3(raw: str) -> tuple[float, float, float]:
    try: vals = tuple(float(x) for x in raw.split())
    except ValueError as exc: raise ValueError("corrupt_urdf_vec3") from exc
    if len(vals) != 3 or not all(math.isfinite(v) for v in vals): raise ValueError("corrupt_urdf_vec3")
    return vals
def verify_urdf_cleanroom(urdf_path: Path) -> dict[str, Any]:
    """Audit serialized URDF XML: 0 <mesh>, 0 non-commercial refs, SPD inertia, valid positive primitives."""
    if not (up := Path(urdf_path)).is_file() or not _no_symlink(up): raise ValueError(f"invalid_urdf_path:{up}")
    raw = up.read_text(encoding="utf-8"); forbidden = [tok for tok in _FORBIDDEN_TOKENS if tok in raw.lower()]
    root = ET.fromstring(raw); meshes, prims, prims_ok = [], [], True
    for el in root.iter():
        t = el.tag.rsplit("}", 1)[-1].lower()
        if t == "mesh": meshes.append(el)
        elif t in ("cylinder", "sphere", "box"): prims.append(t); prims_ok = prims_ok and _valid_prim(el, t)
    links = list(root.findall("link"))
    inert_ok = bool(links) and all((m := lk.find("inertial/mass")) is not None and (ie := lk.find("inertial/inertia")) is not None and _pos_float(m.attrib.get("value")) and _valid_inertia(ie) for lk in links)
    return {"cleanroom_passed": (not meshes and not forbidden and bool(prims) and prims_ok and inert_ok), "mesh_count": len(meshes), "primitive_count": len(prims), "forbidden_tokens": forbidden, "all_links_positive_inertia": inert_ok, "link_count": len(links)}
def parse_urdf_file(urdf_path: Path, *, require_cleanroom: bool = True) -> dict[str, Any]:
    """Parse serialized URDF XML into a validated kinematic tree suitable for exact SI FK evaluation."""
    if not (up := Path(urdf_path)).is_file() or not _no_symlink(up): raise ValueError(f"invalid_urdf_path:{up}")
    if require_cleanroom and not (audit := verify_urdf_cleanroom(up))["cleanroom_passed"]: raise ValueError(f"urdf_cleanroom_audit_failed:{audit}")
    root = ET.fromstring(up.read_text(encoding="utf-8"))
    link_names = {lk.attrib["name"] for lk in root.findall("link") if "name" in lk.attrib}
    by_child: dict[str, dict[str, Any]] = {}; actuated: list[dict[str, Any]] = []
    for je in root.findall("joint"):
        jn, jt, orig, ax_el, lim, par_el, ch_el = je.attrib.get("name"), je.attrib.get("type"), je.find("origin"), je.find("axis"), je.find("limit"), je.find("parent"), je.find("child")
        if not jn or jt not in ("fixed", "revolute", "prismatic") or par_el is None or ch_el is None: raise ValueError("corrupt_urdf_joint")
        par_l, ch_l = par_el.attrib.get("link"), ch_el.attrib.get("link")
        if par_l not in link_names or ch_l not in link_names or ch_l in by_child: raise ValueError("corrupt_urdf_joint_links")
        xyz, rpy = (_parse_xml_vec3(orig.attrib.get("xyz", "0 0 0")) if orig is not None else (0.0, 0.0, 0.0)), (_parse_xml_vec3(orig.attrib.get("rpy", "0 0 0")) if orig is not None else (0.0, 0.0, 0.0))
        axis = _parse_xml_vec3(ax_el.attrib.get("xyz", "0 0 1")) if ax_el is not None else (0.0, 0.0, 1.0)
        if jt in ("revolute", "prismatic") and float(np.linalg.norm(axis)) <= 1e-9: raise ValueError("zero_joint_axis")
        lo, hi, vel = (float(lim.attrib["lower"]) if lim is not None and "lower" in lim.attrib else -math.inf), (float(lim.attrib["upper"]) if lim is not None and "upper" in lim.attrib else math.inf), (float(lim.attrib["velocity"]) if lim is not None and "velocity" in lim.attrib else 1.0)
        if math.isnan(lo) or math.isnan(hi) or lo >= hi or not (math.isfinite(vel) and vel > 0.0) or (jt != "fixed" and not (math.isfinite(lo) and math.isfinite(hi))): raise ValueError("corrupt_urdf_joint_limits")
        rec = {"name": jn, "type": jt, "parent": par_l, "child": ch_l, "xyz": xyz, "rpy": rpy, "axis": axis, "lower": lo, "upper": hi, "velocity": vel}
        by_child[ch_l] = rec
        if jt in ("revolute", "prismatic") and not jn.startswith("gripper_"): actuated.append(rec)
    return {"name": root.attrib.get("name", ""), "links": link_names, "joints_by_child": by_child, "actuated_joints": actuated}
def compute_urdf_fk(urdf_model: dict[str, Any], q: list[float] | np.ndarray, target_link: str = "tcp_link") -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Evaluate exact SI-meter forward kinematics directly from parsed URDF XML."""
    act, qv = urdf_model["actuated_joints"], _num_arr(q)
    if qv.size < len(act): raise ValueError("invalid_joint_vector")
    if target_link not in urdf_model.get("links", set()): raise ValueError(f"unknown_target_link:{target_link}")
    q_map, chain, cur, seen, by_child = {j["name"]: float(qv[i]) for i, j in enumerate(act)}, [], target_link, set(), urdf_model["joints_by_child"]
    while cur in by_child:
        if cur in seen: raise ValueError("urdf_kinematic_cycle")
        seen.add(cur); chain.append(by_child[cur]); cur = by_child[cur]["parent"]
    chain.reverse(); tf = np.eye(4, dtype=np.float64)
    for j in chain:
        tf = tf @ _tf_pose(j["xyz"], j["rpy"]); tm = np.eye(4, dtype=np.float64)
        if j["type"] == "revolute": tm[:3, :3] = _rot_axis(j["axis"], q_map.get(j["name"], 0.0)); tf = tf @ tm
        elif j["type"] == "prismatic":
            if not math.isfinite(un := float(np.linalg.norm(u := np.asarray(j["axis"], dtype=np.float64)))) or un <= 1e-12: raise ValueError("zero_joint_axis")
            tm[:3, 3] = (u / un) * q_map.get(j["name"], 0.0); tf = tf @ tm
    return tf, tf[:3, 3].copy(), np.array(extract_rpy_zyx(tf[:3, :3]), dtype=np.float64)
def compute_fk_pose_error(xyz_a_m: np.ndarray, rpy_a_rad: np.ndarray, xyz_b_m: np.ndarray, rpy_b_rad: np.ndarray) -> tuple[float, float]:
    """Return (position_error_m, SO(3)_geodesic_error_rad) using exact atan2 formula."""
    pa, pb, ra, rb = (_num_arr(x) for x in (xyz_a_m, xyz_b_m, rpy_a_rad, rpy_b_rad))
    if any(v.size != 3 for v in (pa, pb, ra, rb)): raise ValueError("invalid_pose_vec3")
    rel = _rot_rpy(tuple(float(x) for x in ra)).T @ _rot_rpy(tuple(float(x) for x in rb))
    sn = 0.5 * math.sqrt((rel[2, 1] - rel[1, 2]) ** 2 + (rel[0, 2] - rel[2, 0]) ** 2 + (rel[1, 0] - rel[0, 1]) ** 2)
    return float(np.linalg.norm(pa - pb)), abs(math.atan2(sn, 0.5 * (float(np.trace(rel)) - 1.0)))
def _eval_spec_fk(spec: dict[str, Any], q: list[float] | np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    qv = _num_arr(q)
    if qv.size < len(spec["joints"]): raise ValueError("invalid_joint_vector")
    tf = np.eye(4, dtype=np.float64)
    if spec["dh_rows"] is not None:
        for i, d in enumerate(spec["dh_rows"]):
            th = d["sign"] * float(qv[i]) + d["theta_off"]; ct, st, ca, sa = math.cos(th), math.sin(th), math.cos(d["alpha"]), math.sin(d["alpha"])
            tf = tf @ np.array([[ct, -st * ca, st * sa, d["a_m"] * ct], [st, ct * ca, -ct * sa, d["a_m"] * st], [0.0, sa, ca, d["d_m"]], [0.0, 0.0, 0.0, 1.0]], dtype=np.float64)
    else:
        for i, j in enumerate(spec["joints"]):
            tf = tf @ _tf_pose(j["xyz"], j["rpy"]); tm = np.eye(4, dtype=np.float64)
            if j["type"] == "revolute": tm[:3, :3] = _rot_axis(j["axis"], float(qv[i]))
            else: u = np.asarray(j["axis"], dtype=np.float64); tm[:3, 3] = (u / float(np.linalg.norm(u))) * float(qv[i])
            tf = tf @ tm
        tf = tf @ _tf_pose(spec["flange_xyz"], spec["flange_rpy"])
    tf = tf @ _tf_pose(spec["tcp_xyz"], spec["tcp_rpy"])
    return tf[:3, 3].copy(), np.array(extract_rpy_zyx(tf[:3, :3]), dtype=np.float64)
def compute_package_reference_fk(yaml_path: Path, q: list[float] | np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Independent direct Standard-DH / package-YAML reference FK (SI m, ZYX RPY) for URDF parity verification."""
    return _eval_spec_fk(_load_package_spec(Path(yaml_path)), q)
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Clean-room GRC RobotPackage YAML -> URDF generator")
    ap.add_argument("--yaml", required=True); ap.add_argument("--output", required=True); ap.add_argument("--include-gripper", action="store_true", default=False)
    args = ap.parse_args(argv); meta = generate_urdf_from_package_yaml(Path(args.yaml), Path(args.output), include_gripper=args.include_gripper); audit = verify_urdf_cleanroom(Path(args.output))
    print(f"URDF_OK robot={meta['robot_name']} dof={meta['active_joints']} primitives={audit['primitive_count']} meshes={audit['mesh_count']}")
    return 0 if audit["cleanroom_passed"] else 2
if __name__ == "__main__": raise SystemExit(main())
