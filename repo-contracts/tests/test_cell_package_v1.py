#!/usr/bin/env python3
"""Offline Draft 2020-12, semantic rules, weldstudio.fp/1, FK, capability & kernel_projection tests for cell_package/1."""
from __future__ import annotations

from decimal import Decimal, ROUND_HALF_EVEN
import copy
import hashlib
import json
import math
import os
import struct
import sys
import unittest
from pathlib import Path
from typing import Any

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_olp_ipc_schemas import OlpIpcSchemaConformanceTests  # noqa: E402,F401

from jsonschema import Draft202012Validator
from referencing import Registry, Resource
from referencing.exceptions import NoSuchResource
from referencing.jsonschema import DRAFT202012

REPO_ROOT = Path(__file__).resolve().parent.parent
CELL_SCHEMA_DIR = Path(os.environ.get("GRC_CELL_SCHEMAS_DIR", str(REPO_ROOT / "schemas" / "cell_package" / "v1")))
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures" / "cell_package" / "v1"

MAX_INT53_EXACT = 9007199254740992
MAX_U32 = 0xFFFFFFFF
RT_MIN_JOINTS, RT_MAX_JOINTS = 3, 11
GOLDEN_BINDING_KEY_SHA256 = "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e"
CORPUS_CASES = ("CP01_fixed", "CP02_rail", "CP03_rz", "CP04_ryrz", "CP05_combined", "CP06_dual")

PINNED_56_SHA256: dict[str, str] = {
    "cell.schema.json": "2f5e092b97f82726826b1682c2adc43cbfbe34241d33b283267b4971132be0c3",
    "semantic_rules.json": "66151553150d9279841d067db6f4f697c3d301f311dc9e55794c37e54ecd1eda",
    "conformance/CP01_fixed/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP01_fixed/cell.json": "1f0f182ef5629e4dc8b8fed60ab44cff668b9cfff3c60c08fa4f16888a2d98c1",
    "conformance/CP01_fixed/expected/binding_keys.json": "4f1db368af4ae083041a6c0b8ef3f851aea1939217090d4f781787397edaaf43",
    "conformance/CP01_fixed/expected/capabilities.json": "262a0b749ab19ff74dcc43187f889e1cd75d2338a83c9276f93516397c190440",
    "conformance/CP01_fixed/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP01_fixed/expected/fk_all_links.json": "bc0164aeb8f969b13d275c678ddc1e0975ee266ebe20b7764b65c89fe81f0dac",
    "conformance/CP01_fixed/expected/graph.json": "297c4827fe021f08d19d4c9dd6aa71c7ddb8d594766be490bb26b4f4e494d231",
    "conformance/CP01_fixed/expected/kernel_projection.json": "fd6ca0fa22de712d82d71736a3d097ce7a5a1850a647f3b8b479b61125017b18",
    "conformance/CP01_fixed/manifest.sha256": "0772591079596a6e26f533c40adc083ddf5d68b033f975ad11e0625d19e01109",
    "conformance/CP02_rail/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP02_rail/cell.json": "108e430090a416550de1ebe7ea3bee7f729f962e0d9558eb5140e3672fc78f5b",
    "conformance/CP02_rail/expected/binding_keys.json": "4f1db368af4ae083041a6c0b8ef3f851aea1939217090d4f781787397edaaf43",
    "conformance/CP02_rail/expected/capabilities.json": "28087f4e7b16f8ba66c5fe26fd1efb8a9dd78be16f05cf2e4ec7bfaef4d1fc13",
    "conformance/CP02_rail/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP02_rail/expected/fk_all_links.json": "6893959195da38109bca1c967b70fdaf0bd56b5716126cefbcfcbaa292cdc450",
    "conformance/CP02_rail/expected/graph.json": "537025b910b2e826e64079f281e6fb1e13985fff4ec4969c318a226170fc3d36",
    "conformance/CP02_rail/expected/kernel_projection.json": "7b50931e4c07afd42c35a2ea2192d15fd2db04f92fdc02536a0fe3ad4ff59c1b",
    "conformance/CP02_rail/manifest.sha256": "387ca5070429cba6a1d5baf2eb9c3641bd40b77c6cf85b0a069139ff2bb3412c",
    "conformance/CP03_rz/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP03_rz/cell.json": "7fd9238c310f9bd51958239e6630ef8aec9421c7b6802eb18cb08fc803a6efb2",
    "conformance/CP03_rz/expected/binding_keys.json": "4f1db368af4ae083041a6c0b8ef3f851aea1939217090d4f781787397edaaf43",
    "conformance/CP03_rz/expected/capabilities.json": "28087f4e7b16f8ba66c5fe26fd1efb8a9dd78be16f05cf2e4ec7bfaef4d1fc13",
    "conformance/CP03_rz/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP03_rz/expected/fk_all_links.json": "f13edb1724de5e474aab4edb9ea3fd300ef4cd9568c17a17f4157c7ae7955121",
    "conformance/CP03_rz/expected/graph.json": "f199bd2fcba568e48b4011576433a75f3e5d897d8e30d8a8a6ab463b1a11dd0e",
    "conformance/CP03_rz/expected/kernel_projection.json": "772ea0f47f69746d382cef315385c8be856a11e32320cd76cd80272edab058c6",
    "conformance/CP03_rz/manifest.sha256": "89347c06b7a44e8fcff1d490960b56ad2deac6e7448f0c669192b588f35c2540",
    "conformance/CP04_ryrz/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP04_ryrz/cell.json": "d2b59b5b1bd3f2709de5246ffeeea5e4ba44cec552e9121c8fa4ff21a1000a2c",
    "conformance/CP04_ryrz/expected/binding_keys.json": "4f1db368af4ae083041a6c0b8ef3f851aea1939217090d4f781787397edaaf43",
    "conformance/CP04_ryrz/expected/capabilities.json": "28087f4e7b16f8ba66c5fe26fd1efb8a9dd78be16f05cf2e4ec7bfaef4d1fc13",
    "conformance/CP04_ryrz/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP04_ryrz/expected/fk_all_links.json": "010dfec010d054bb5ecc75817b0e22b959457078aeb4831fd3de983d72014080",
    "conformance/CP04_ryrz/expected/graph.json": "381b13f0d83d441c38124a4c0e956fca7a9168871fe6f48b1c5c00d04a81cfd9",
    "conformance/CP04_ryrz/expected/kernel_projection.json": "f24e39be0f209738dbd3106983fb32c81c1f5bd3db3b7bf469a6bbaaadd1aa4e",
    "conformance/CP04_ryrz/manifest.sha256": "4daf3a9fa6dd49dc792d81b2106eff75ce932b88aaee6a8dfab77a90c75319cd",
    "conformance/CP05_combined/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP05_combined/cell.json": "08d6660ac0873257757485aa1256e3f3e967ec07e208c818549ab5dd8d9373e6",
    "conformance/CP05_combined/expected/binding_keys.json": "4f1db368af4ae083041a6c0b8ef3f851aea1939217090d4f781787397edaaf43",
    "conformance/CP05_combined/expected/capabilities.json": "28087f4e7b16f8ba66c5fe26fd1efb8a9dd78be16f05cf2e4ec7bfaef4d1fc13",
    "conformance/CP05_combined/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP05_combined/expected/fk_all_links.json": "8b44536a03fb2924f8a3853fc1bfa99a87de875835edf8f4af41ee601a08992e",
    "conformance/CP05_combined/expected/graph.json": "9b3b56e5eed8568790ecd1257c966ec6dce41859e554ecbcddc2fd23296030cd",
    "conformance/CP05_combined/expected/kernel_projection.json": "01ca1647c0a166c680157949c29c545218db4fd3ae1f1698654f3af96a590ef4",
    "conformance/CP05_combined/manifest.sha256": "674f53bf1c66d6b910268e438d0fdd0a8bb3fb4eece41a8a766b66ac6d1fae9c",
    "conformance/CP06_dual/assets/col_bounds.json": "6f026631f7cbb9d5a5536ebe0fefc13337b3af73cac68ee1030d3987605636b6",
    "conformance/CP06_dual/cell.json": "7daf5a5bb38637156184346c4004f5496a36f60af6c389adc06caec4219465b1",
    "conformance/CP06_dual/expected/binding_keys.json": "3611500cad56b2f4d30541ed37eacbf1595c2cce008667a8a3bf9dc68a6f4507",
    "conformance/CP06_dual/expected/capabilities.json": "3b5c9c822ecb6728f6af7e3d3326d3d6806ac96a387cfa389fbd83f26e4da300",
    "conformance/CP06_dual/expected/diagnostics.json": "37517e5f3dc66819f61f5a7bb8ace1921282415f10551d2defa5c3eb0985b570",
    "conformance/CP06_dual/expected/fk_all_links.json": "ab08e5a681c7f29c62f8f019cd405d96a26defdd0a408cc590c3598ee420c5b3",
    "conformance/CP06_dual/expected/graph.json": "9aa6544c2d04be1855774b3a68b4343d3e0b19de9c7ce31d92cf5f02888def8e",
    "conformance/CP06_dual/expected/kernel_projection.json": "45d2769fd4786a0cb30ae50b99111e62bc4ef03787c9fc402d2b3e3260d4b89b",
    "conformance/CP06_dual/manifest.sha256": "f97b1e2fef1f7c2e45893f4aecc91da86241c49744e4f6363aec025d709b3c88",
}


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _no_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in pairs:
        if k in out:
            raise ValueError(f"Duplicate JSON key: {k!r}")
        out[k] = v
    return out


def _verify_parsed_values(val: Any) -> None:
    if isinstance(val, str):
        if "\x00" in val or any(0xD800 <= ord(c) <= 0xDFFF for c in val):
            raise ValueError("NUL or lone surrogate rejected")
    elif type(val) is int:
        if abs(val) > MAX_INT53_EXACT:
            raise ValueError("Integer outside +/-2^53 rejected (CELL-001)")
    elif type(val) is float:
        if not math.isfinite(val) or abs(val) > float(MAX_INT53_EXACT):
            raise ValueError("Non-finite or >2^53 float rejected (CELL-001)")
    elif isinstance(val, dict):
        for k, v in val.items():
            _verify_parsed_values(k)
            _verify_parsed_values(v)
    elif isinstance(val, list):
        for item in val:
            _verify_parsed_values(item)


def strict_loads(raw: bytes) -> Any:
    if not raw or not raw.strip() or raw.startswith(b"\xef\xbb\xbf") or b"\x00" in raw:
        raise ValueError("Empty, UTF-8 BOM, or NUL JSON rejected (CELL-001)")

    def _bad_const(tok: str) -> Any:
        raise ValueError(f"Non-finite JSON constant rejected: {tok}")

    obj = json.loads(raw.decode("utf-8", errors="strict"), object_pairs_hook=_no_duplicate_keys, parse_constant=_bad_const)
    _verify_parsed_values(obj)
    return obj


def build_offline_validator(schema: dict[str, Any]) -> Draft202012Validator:
    def _deny_retrieve(uri: str) -> Resource:
        raise NoSuchResource(ref=uri)

    Draft202012Validator.check_schema(schema)
    schema_id = str(schema.get("$id", "urn:grc:cell-package:1.0"))
    reg = Registry(retrieve=_deny_retrieve).with_resources(
        [(schema_id, Resource.from_contents(schema, default_specification=DRAFT202012))]
    )
    return Draft202012Validator(schema, registry=reg)


def fp_v1(node: Any, domain: str) -> str:
    out = bytearray(b"weldstudio.fp/1\x00" + domain.encode("ascii") + b"\x00")

    def enc(val: Any) -> None:
        if val is None:
            out.extend(b"n")
        elif val is False:
            out.extend(b"f")
        elif val is True:
            out.extend(b"t")
        elif type(val) is int:
            if abs(val) > MAX_INT53_EXACT:
                raise ValueError("Integer out of IEEE-754 exact int53 range")
            out.extend(b"d" + struct.pack(">d", 0.0 if val == 0 else float(val)))
        elif type(val) is float:
            if not math.isfinite(val) or abs(val) > float(MAX_INT53_EXACT):
                raise ValueError("Float out of IEEE-754 exact int53 range")
            out.extend(b"d" + struct.pack(">d", 0.0 if val == 0.0 else val))
        elif isinstance(val, str):
            raw = val.encode("utf-8")
            if len(raw) > MAX_U32:
                raise ValueError("String exceeds uint32 length")
            out.extend(b"s" + struct.pack(">I", len(raw)) + raw)
        elif isinstance(val, list):
            if len(val) > MAX_U32:
                raise ValueError("Array exceeds uint32 length")
            out.extend(b"a" + struct.pack(">I", len(val)))
            for item in val:
                enc(item)
        elif isinstance(val, dict):
            keys = sorted(val.keys())
            if len(keys) > MAX_U32:
                raise ValueError("Object exceeds uint32 key count")
            out.extend(b"o" + struct.pack(">I", len(keys)))
            for k in keys:
                kb = k.encode("utf-8")
                if len(kb) > MAX_U32:
                    raise ValueError("Key exceeds uint32 length")
                out.extend(b"s" + struct.pack(">I", len(kb)) + kb)
                enc(val[k])
        else:
            raise TypeError(f"Unsupported type {type(val)!r}")

    enc(node)
    return sha256_bytes(bytes(out))


def quantize_half_even(x: float, decimals: int) -> float:
    if abs(x) < 1e-15:
        return 0.0
    q = Decimal(f"1e-{decimals}")
    r = float(Decimal(str(float(x))).quantize(q, rounding=ROUND_HALF_EVEN))
    return 0.0 if abs(r) < 1e-15 else r


def _quat_norm_ltr(q: list[float]) -> float:
    return math.sqrt(((q[0] * q[0] + q[1] * q[1]) + q[2] * q[2]) + q[3] * q[3])


def _canonical_quat(q: list[float]) -> list[float]:
    nrm = _quat_norm_ltr(q)
    if nrm < 1e-12:
        return q
    u = [c / nrm for c in q]
    for c in (u[3], u[0], u[1], u[2]):
        if abs(c) > 1e-12:
            if c < 0.0:
                u = [-x for x in u]
            break
    return [0.0 if abs(x) < 1e-15 else x for x in u]


def canon_cell_node(node: Any, key: str | None = None) -> Any:
    if isinstance(node, dict):
        return {k: canon_cell_node(v, k) for k, v in node.items()}
    if isinstance(node, list):
        if key == "translation_mm" and len(node) == 3 and all(type(v) in (int, float) for v in node):
            return [quantize_half_even(float(v), 6) for v in node]
        if key == "rotation_xyzw" and len(node) == 4 and all(type(v) in (int, float) for v in node):
            u = _canonical_quat([float(v) for v in node])
            return [quantize_half_even(c, 12) for c in u]
        return [canon_cell_node(v) for v in node]
    return node


def compute_cell_content_sha256(cell: dict[str, Any]) -> str:
    stripped = {k: canon_cell_node(v, k) for k, v in cell.items() if k != "content_sha256"}
    return fp_v1(stripped, "robotcontroller.cell_package/1")


def _q_mul(a: list[float], b: list[float]) -> list[float]:
    return [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]


def _q_rot(q: list[float], v: list[float]) -> list[float]:
    tx = 2.0 * (q[1] * v[2] - q[2] * v[1])
    ty = 2.0 * (q[2] * v[0] - q[0] * v[2])
    tz = 2.0 * (q[0] * v[1] - q[1] * v[0])
    return [
        v[0] + q[3] * tx + (q[1] * tz - q[2] * ty),
        v[1] + q[3] * ty + (q[2] * tx - q[0] * tz),
        v[2] + q[3] * tz + (q[0] * ty - q[1] * tx),
    ]


def _tf_compose(a: tuple[list[float], list[float]], b: tuple[list[float], list[float]]) -> tuple[list[float], list[float]]:
    r = _q_rot(a[1], b[0])
    return ([a[0][0] + r[0], a[0][1] + r[1], a[0][2] + r[2]], _q_mul(a[1], b[1]))


def compute_fk_all_links(cell: dict[str, Any]) -> dict[str, dict[str, list[float]]]:
    joints = {j["joint_id"]: j for j in cell["joints"]}
    children: dict[str, list[dict[str, Any]]] = {}
    for e in cell["edges"]:
        children.setdefault(e["parent_frame"], []).append(e)
    poses: dict[str, tuple[list[float], list[float]]] = {"world": ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])}
    stack = ["world"]
    while stack:
        pf = stack.pop()
        for e in children.get(pf, ()):
            tpj = ([float(x) for x in e["T_parent_from_joint"]["translation_mm"]], _canonical_quat([float(x) for x in e["T_parent_from_joint"]["rotation_xyzw"]]))
            tjc_raw = e.get("T_joint_from_child")
            tjc = ([float(x) for x in tjc_raw["translation_mm"]], _canonical_quat([float(x) for x in tjc_raw["rotation_xyzw"]])) if tjc_raw else ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
            j = joints[e["joint_id"]]
            if j["kind"] == "fixed":
                jm = ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
            else:
                ax = [float(x) for x in j["axis"]]
                an = math.sqrt((ax[0] * ax[0] + ax[1] * ax[1]) + ax[2] * ax[2])
                ux, uy, uz = ax[0] / an, ax[1] / an, ax[2] / an
                sgn = float(j["sign"])
                if j["kind"] == "prismatic":
                    d = sgn * float(j["home_mm"])
                    jm = ([d * ux, d * uy, d * uz], [0.0, 0.0, 0.0, 1.0])
                else:
                    ang = 0.5 * sgn * float(j["home_rad"])
                    s = math.sin(ang)
                    jm = ([0.0, 0.0, 0.0], [ux * s, uy * s, uz * s, math.cos(ang)])
            poses[e["child_frame"]] = _tf_compose(poses[pf], _tf_compose(_tf_compose(tpj, jm), tjc))
            stack.append(e["child_frame"])
    return {
        fid: {
            "translation_mm": [0.0 if abs(x) < 1e-12 else round(x, 6) for x in poses[fid][0]],
            "rotation_xyzw": [round(c, 12) for c in _canonical_quat(poses[fid][1])],
        }
        for fid in sorted(poses)
    }


def evaluate_capabilities_and_safety(cell: dict[str, Any], case_dir: Path) -> tuple[dict[str, Any], dict[str, bool]]:
    if "hardware_validated" in cell or "live_arc_execution_authorized" in cell or "execution_authorized" in cell:
        raise ValueError("Self-declared execution/hardware authority flags forbidden in cell_package/1")
    safety = {
        "hardware_validated": False,
        "live_arc_execution_authorized": False,
        "execution_authorized": False,
    }
    models = {m["model_id"]: m["kind"] for m in cell["models"]}
    robot_insts = [i for i in cell["instances"] if models[i["model_id"]] == "robot"]
    is_dual = len(cell["motion_groups"]) > 1 or len(cell["robot_bindings"]) > 1 or len(robot_insts) > 1
    moving = [j for j in cell["joints"] if j["kind"] != "fixed"]
    any_pris = any(j["kind"] == "prismatic" for j in moving)
    has_col = False
    all_col_ver = True
    for g in cell["geometries"]:
        if g["role"] == "collision":
            has_col = True
            p = case_dir / g["path"]
            if not p.is_file() or sha256_bytes(p.read_bytes()) != g["sha256"] or g["format"] not in ("primitive", "convex", "stl"):
                all_col_ver = False
    has_ver_col = has_col and all_col_ver
    out: dict[str, Any] = {}
    for mg in cell["motion_groups"]:
        fixed_6r = (not is_dual) and (not any_pris) and len(moving) == 6 and len(mg["arm_joint_ids"]) == 6 and not mg["track_joint_ids"] and mg["positioner_group_id"] is None
        reasons: list[str] = []
        if not fixed_6r:
            plan_st = "UNSUPPORTED"
            reasons.append("EVALUATE_STATIC_SNAPSHOT_ONLY")
        elif not has_col:
            plan_st = "UNSUPPORTED"
            reasons.append("COLLISION_GEOMETRY_INCOMPLETE")
        elif not has_ver_col:
            plan_st = "UNKNOWN"
            reasons.append("COLLISION_ASSETS_UNVERIFIED")
        else:
            plan_st = "SUPPORTED"
        reasons.append("OFFLINE_DRY_RUN_NO_EXECUTION_AUTHORITY")
        out[mg["group_id"]] = {
            "is_fixed_6r": fixed_6r,
            "tiers": {
                "SCHEMA_VALID": "SUPPORTED",
                "RENDERABLE": "SUPPORTED",
                "KINEMATICALLY_SUPPORTED": "SUPPORTED",
                "COLLISION_CHECKABLE": "SUPPORTED" if has_ver_col else "UNKNOWN",
                "PLANNABLE": plan_st,
                "STAGEABLE": plan_st,
                "EXECUTION_AUTHORIZED": "UNSUPPORTED",
            },
            "reasons": reasons,
        }
    return out, safety


def project_kernel_si(cell: dict[str, Any]) -> list[dict[str, Any]]:
    joints = {j["joint_id"]: j for j in cell["joints"]}
    pos_groups = {p["positioner_group_id"]: p for p in cell.get("positioner_groups", [])}
    bindings = sorted(cell["controller_bindings"], key=lambda b: (b["group_id"], b["slot"]))
    out: list[dict[str, Any]] = []
    for mg in cell["motion_groups"]:
        gid = mg["group_id"]
        g_bind = [b for b in bindings if b["group_id"] == gid]
        mask = 0
        si_list: list[dict[str, Any]] = []
        for idx, b in enumerate(g_bind):
            if b["slot"] != idx:
                raise ValueError(f"Non-contiguous slot in {gid} (CELL-016)")
            j = joints[b["joint_id"]]
            is_pris = j["kind"] == "prismatic"
            expected_wire = "m" if is_pris else "rad"
            if b["wire_unit"] != expected_wire:
                raise ValueError(f"Invalid wire_unit {b['wire_unit']} for {j['joint_id']} (CELL-011)")
            if is_pris:
                mask |= 1 << idx
            scale = 1e-3 if is_pris else 1.0
            u = "mm" if is_pris else "rad"
            lim = j["limits"]
            jerk_raw = lim.get(f"jerk_{u}_s3")
            si_list.append({
                "slot": idx,
                "joint_id": j["joint_id"],
                "unit": expected_wire,
                "home": round(scale * float(j[f"home_{u}"]), 9),
                "min": round(scale * float(lim[f"min_{u}"]), 9),
                "max": round(scale * float(lim[f"max_{u}"]), 9),
                "velocity": round(scale * float(lim[f"velocity_{u}_s"]), 9),
                "acceleration": round(scale * float(lim[f"acceleration_{u}_s2"]), 9),
                "jerk": None if jerk_raw is None else round(scale * float(jerk_raw), 9),
            })
        expected_dof = len(mg["arm_joint_ids"]) + len(mg["track_joint_ids"])
        if mg.get("positioner_group_id"):
            expected_dof += len(pos_groups[mg["positioner_group_id"]]["joint_ids"])
        if len(si_list) != expected_dof or not (RT_MIN_JOINTS <= len(si_list) <= RT_MAX_JOINTS):
            raise ValueError(f"Invalid controller slot count {len(si_list)} outside ADR-009 3..11 (CELL-017)")
        out.append({
            "group_id": gid,
            "slot_count": len(si_list),
            "joint_kind_mask11": mask,
            "joint_kind_mask11_hex": f"0x{mask:03x}",
            "joints_si": si_list,
        })
    return out


class CellPackageV1ConformanceTests(unittest.TestCase):
    def test_all_56_pinned_sha256_digests_and_r1_safety_policy(self) -> None:
        self.assertEqual(len(PINNED_56_SHA256), 56)
        for rel, exp_sha in PINNED_56_SHA256.items():
            target = (FIXTURES_DIR / rel[len("conformance/"):]) if rel.startswith("conformance/") else (CELL_SCHEMA_DIR / rel)
            self.assertTrue(target.is_file(), f"Missing {target}")
            self.assertEqual(sha256_bytes(target.read_bytes()), exp_sha, f"SHA-256 mismatch on {rel}")

        rules = strict_loads((CELL_SCHEMA_DIR / "semantic_rules.json").read_bytes())
        rule_ids = [r["id"] for r in rules["semantic_rules"]]
        self.assertEqual(len(rule_ids), 22)
        self.assertEqual((rule_ids[0], rule_ids[-1]), ("CELL-001", "CELL-022"))
        policy = rules["r1_policy"]
        self.assertIs(policy["fixed_6r_plannable"], True)
        self.assertIs(policy["external_axis_plannable"], False)
        self.assertIs(policy["dual_robot_plannable"], False)
        self.assertIs(policy["execution_authorized_allowed"], False)

    def test_golden_binding_key_and_fp_v1_int53_minus_zero_guards(self) -> None:
        got = fp_v1(["A", "0" * 64, 1], "robotcontroller.binding-key/1")
        self.assertEqual(got, GOLDEN_BINDING_KEY_SHA256)
        self.assertEqual(fp_v1(-0.0, "test.zero/1"), fp_v1(0.0, "test.zero/1"))
        self.assertEqual(fp_v1(MAX_INT53_EXACT, "test.int53/1"), fp_v1(float(MAX_INT53_EXACT), "test.int53/1"))
        for bad_num in (MAX_INT53_EXACT + 1, -(MAX_INT53_EXACT + 1), 10**400, float("nan"), float("inf"), -float("inf")):
            with self.assertRaises(ValueError):
                fp_v1(bad_num, "test.int53/1")

    def test_conformance_corpus_cp01_to_cp06_all_expected_outputs(self) -> None:
        schema = strict_loads((CELL_SCHEMA_DIR / "cell.schema.json").read_bytes())
        validator = build_offline_validator(schema)

        for case_name in CORPUS_CASES:
            case_dir = FIXTURES_DIR / case_name
            for line in (case_dir / "manifest.sha256").read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                exp_sha, rel_path = line.strip().split(None, 1)
                self.assertEqual(sha256_bytes((case_dir / rel_path.strip()).read_bytes()), exp_sha.lower())

            cell = strict_loads((case_dir / "cell.json").read_bytes())
            validator.validate(cell)
            self.assertEqual(compute_cell_content_sha256(cell), cell["content_sha256"], case_name)

            exp_graph = strict_loads((case_dir / "expected" / "graph.json").read_bytes())
            self.assertEqual(exp_graph["content_sha256"], cell["content_sha256"])
            self.assertEqual(exp_graph["frame_count"], len(cell["frames"]))

            exp_diags = strict_loads((case_dir / "expected" / "diagnostics.json").read_bytes())
            self.assertEqual(exp_diags, [])

            exp_proj = strict_loads((case_dir / "expected" / "kernel_projection.json").read_bytes())
            self.assertEqual(project_kernel_si(cell), exp_proj, case_name)

            exp_bk = strict_loads((case_dir / "expected" / "binding_keys.json").read_bytes())
            gv = exp_bk["golden_math_vector"]
            self.assertEqual(
                fp_v1([gv["robot_instance_id"], gv["hardware_serial_digest"], gv["mount_revision"]], "robotcontroller.binding-key/1"),
                gv["binding_key_sha256"],
            )
            self.assertEqual(len(exp_bk["robot_bindings"]), len(cell["robot_bindings"]))

            exp_fk = strict_loads((case_dir / "expected" / "fk_all_links.json").read_bytes())["all_links"]
            got_fk = compute_fk_all_links(cell)
            self.assertEqual(set(got_fk.keys()), set(exp_fk.keys()))
            for fid, gpose in got_fk.items():
                rpose = exp_fk[fid]
                pos_err = math.sqrt(sum((a - b) ** 2 for a, b in zip(gpose["translation_mm"], rpose["translation_mm"])))
                q_dot = min(1.0, abs(sum(a * b for a, b in zip(gpose["rotation_xyzw"], rpose["rotation_xyzw"]))))
                rot_err = 2.0 * math.acos(q_dot)
                self.assertLessEqual(pos_err, 1e-3, f"{case_name}/{fid} pos_err={pos_err}")
                self.assertLessEqual(rot_err, 1e-5, f"{case_name}/{fid} rot_err={rot_err}")

            exp_caps = strict_loads((case_dir / "expected" / "capabilities.json").read_bytes())
            got_caps, safety = evaluate_capabilities_and_safety(cell, case_dir)
            self.assertIs(safety["hardware_validated"], False)
            self.assertIs(safety["live_arc_execution_authorized"], False)
            self.assertIs(safety["execution_authorized"], False)
            self.assertEqual(got_caps, exp_caps, case_name)
            for grp_cap in got_caps.values():
                self.assertEqual(grp_cap["tiers"]["EXECUTION_AUTHORIZED"], "UNSUPPORTED")
                self.assertIn("OFFLINE_DRY_RUN_NO_EXECUTION_AUTHORITY", grp_cap["reasons"])

    def test_negative_safety_self_claims_unit_mixing_slots_and_strict_json(self) -> None:
        schema = strict_loads((CELL_SCHEMA_DIR / "cell.schema.json").read_bytes())
        validator = build_offline_validator(schema)
        base = strict_loads((FIXTURES_DIR / "CP02_rail" / "cell.json").read_bytes())

        for forbidden_key, val in (
            ("hardware_validated", True),
            ("hardware_validated", False),
            ("live_arc_execution_authorized", True),
            ("live_arc_execution_authorized", False),
            ("execution_authorized", True),
            ("unexpected_field", True),
        ):
            bad_claim = copy.deepcopy(base)
            bad_claim[forbidden_key] = val
            self.assertFalse(validator.is_valid(bad_claim), f"{forbidden_key}={val} must fail closed")

        bad_unit = copy.deepcopy(base)
        bad_unit["units"]["cartesian_length"] = "m"
        self.assertFalse(validator.is_valid(bad_unit))

        bad_joint_mix = copy.deepcopy(base)
        rail_j = next(j for j in bad_joint_mix["joints"] if j["joint_id"] == "j_rail_x")
        rail_j["home_rad"] = 0.0
        self.assertFalse(validator.is_valid(bad_joint_mix))

        bad_slot = copy.deepcopy(base)
        bad_slot["controller_bindings"][0]["slot"] = 11
        self.assertFalse(validator.is_valid(bad_slot))

        bad_wire = copy.deepcopy(base)
        next(b for b in bad_wire["controller_bindings"] if b["joint_id"] == "j_rail_x")["wire_unit"] = "rad"
        with self.assertRaises(ValueError):
            project_kernel_si(bad_wire)

        for raw_bad in (b'{"a": 1, "a": 2}', b'{"a": NaN}', b'{"a": 9007199254740993}', b'\xef\xbb\xbf{"a": 1}'):
            with self.assertRaises(ValueError):
                strict_loads(raw_bad)


if __name__ == "__main__":
    unittest.main(verbosity=2)
