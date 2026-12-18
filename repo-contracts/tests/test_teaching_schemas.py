#!/usr/bin/env python3
"""Offline JSON Schema Draft 2020-12 & semantic conformance tests for AI-TEACH-01."""
from __future__ import annotations

import copy, hashlib, json, math, os, re, socket, sys, unittest
from pathlib import Path
from unittest import mock

from jsonschema import Draft202012Validator, ValidationError
from jsonschema.exceptions import _RefResolutionError
from referencing import Registry, Resource
from referencing.exceptions import NoSuchResource, PointerToNowhere, Unresolvable
from referencing.jsonschema import DRAFT202012

REPO_ROOT = Path(__file__).resolve().parent.parent
SCHEMAS_DIR = Path(os.environ.get("GRC_TEACHING_SCHEMAS_DIR", str(REPO_ROOT / "schemas")))
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures" / "teaching"
DRAFT202012_URI = "https://json-schema.org/draft/2020-12/schema"
TYPES_URN, WORLD_URN = "urn:grc:teaching-types:1.0", "urn:grc:semantic-world:1.0"
CATALOG_URN, FLOW_URN = "urn:grc:skill-catalog:1.0", "urn:grc:semantic-skill-flow:1.0"
DIAGNOSTIC_URN = "urn:grc:preview-diagnostic:1.0"
SCHEMA_MANIFEST = {TYPES_URN: "common/teaching-types-1.0.schema.json", WORLD_URN: "world/semantic-world-1.0.schema.json"}
ALL_SCHEMA_MANIFEST = {
    **SCHEMA_MANIFEST,
    CATALOG_URN: "skills/skill-catalog-1.0.schema.json",
    FLOW_URN: "skills/semantic-skill-flow-1.0.schema.json",
}
CS03_SCHEMA_MANIFEST = {**ALL_SCHEMA_MANIFEST, DIAGNOSTIC_URN: "verification/preview-diagnostic-1.0.schema.json"}
FIXTURE_MANIFEST = {
    "world_b22": "semantic-world-b22.json",
    "catalog_welding": "skill-catalog-welding.json",
    "flow_b22": "semantic-flow-b22.json",
    "diag_pass": "diagnostic-pass.json",
    "diag_collision": "diagnostic-collision.json",
}
REFERENCE_DIGESTS = {
    TYPES_URN: "0adfff5ada82d17158a9072f3741c80d37fcd28a95391571062991b3a81d37d2",
    WORLD_URN: "08c74e690f79458d595a594162ec707174952f56aa8abae66a4b9ebbce5aeb33",
    "world_b22": "0aef4f1e2fdb5632ad6b66de1c97b9eb5818e622ac57921d270f4cd6845466ef",
    CATALOG_URN: "6c1d2e05c364170f8d87763485ee54b004a1e18d2806b4794e997a8c782a72af",
    FLOW_URN: "9869878b4d402a8a41d8bce8c3be6e9f0147b10666ecad33a399d75ff929f745",
    "catalog_welding": "656da7636ea07f4efcc9679fe429313615a340afb79b2638e0e4f78d58535aec",
    "flow_b22": "14c6aff4f9ab4e5938749b9bf12f2b323010c9526bcd22fcbc0b633802414c0b",
    DIAGNOSTIC_URN: "de93f8a5e1be0fc9f83bb3fe388828c9b98a5ee8b760fb7aeea6d0c8ec4bf1f9",
    "diag_pass": "26f912b6eca0242848459fb2ac86d3032c304689ee21c624aab3bd8bbf85d910",
    "diag_collision": "41c9e2de51a0ff2964d6c473e4b64979b789d3661380cf348420f828eb97c77c",
}
UINT64_MAX, MAX_COORD_MM, MAX_HALF_EXTENT_MM = (1 << 64) - 1, 1.0e6, 20000.0
ID_RE, SHA256_RE = re.compile(r"^[A-Za-z0-9_-]{1,128}\Z"), re.compile(r"^[a-f0-9]{64}\Z")
NODE_ID_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,23}\Z")
DIAG_CODE_RE = re.compile(r"^[A-Z0-9_]{1,96}\Z")
MANDATORY_CHECK_KEYS = frozenset({"ik", "reachability", "singularity", "collision",
                                  "workspace_zones", "t1_velocity", "submit_io", "shield"})
CONFIRMED_COLLISION_VERDICTS = frozenset({"FLOOR_COLLISION", "SELF_COLLISION", "OBB_COLLISION"})
UNCOMPUTED_COLLISION_VERDICTS = frozenset({"NOT_RUN", "SCENE_PARSE_ERROR", "SCENE_STALE"})
KNOWN_FAILURE_DIAGNOSTIC_CODES = frozenset({
    "INVALID_CONFIG", "EMPTY_BURST", "INVALID_START_Q11", "INVALID_PAYLOAD_DERATING",
    "START_Q_OUT_OF_LIMITS", "WEAVE_FORBIDDEN_ON_SPLINE_OR_RTCP", "INVALID_WEAVE_CONFIG",
    "INVALID_SEGMENT_SPEED", "T1_SPEED_LIMIT_EXCEEDED", "ARC_SWITCH_LIMIT_EXCEEDED",
    "DYNAMIC_OBB_FK_FAILED", "COLLISION_REJECTED", "WORKSPACE_ZONE_REJECTED",
    "FK_FAILED", "SAFETY_SHIELD_REJECTED", "T1_TCP_SPEED_EXCEEDED",
    "IK_UNREACHABLE_OR_DISCONTINUOUS", "CART_IK_UNREACHABLE", "VELOCITY_OR_T1_EXCEEDED",
    "SUBMIT_IO_CONFLICT", "SINGULARITY_CHECK_UNAVAILABLE", "WORLD_REQUIRED", "WORLD_EMPTY",
    "WORLD_STALE", "WORLD_REVISION_MISMATCH", "WORLD_PROVENANCE_INVALID",
    "WORLD_CLOCK_MISMATCH", "WORLD_GEOMETRY_MISMATCH", "WORLD_CALIBRATION_MISMATCH",
    "WORLD_REQUIRED_OBJECT_MISSING",
})
FAILURE_CODE_TOKENS = (
    "REJECTED", "FAILED", "EXCEEDED", "CONFLICT", "UNREACHABLE", "INVALID", "EMPTY",
    "FORBIDDEN", "OUT_OF_LIMITS", "STALE", "MISSING", "MISMATCH", "UNAVAILABLE", "ERROR",
)
DOS_DEVICES = frozenset({"CON", "PRN", "AUX", "NUL", *(f"COM{i}" for i in range(1, 10)), *(f"LPT{i}" for i in range(1, 10))})
EXPECTED_SKILL_CATALOG_MAP = {
    "SelectSeam": {
        "input_schema": "SelectSeamArgs", "output_schema": "SeamBinding",
        "required_capabilities": frozenset({"SEMANTIC_WORLD"}),
        "resource_footprint": frozenset({"WORLD_READ"}),
        "preconditions": frozenset({"WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED"}),
        "expected_effects": frozenset({"SEAM_BOUND"}),
    },
    "MoveToApprovedPose": {
        "input_schema": "MovePoseArgs", "output_schema": "PoseResult",
        "required_capabilities": frozenset({"CARTESIAN_LIN", "COLLISION_PREFLIGHT"}),
        "resource_footprint": frozenset({"WORLD_READ", "SIM_ARM_EXCLUSIVE"}),
        "preconditions": frozenset({"WORLD_VALID", "POSE_APPROVED"}),
        "expected_effects": frozenset({"POSE_REACHED"}),
    },
    "FollowSeam": {
        "input_schema": "FollowSeamArgs", "output_schema": "SeamTrace",
        "required_capabilities": frozenset({"CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"}),
        "resource_footprint": frozenset({"WORLD_READ", "SIM_ARM_EXCLUSIVE", "SIM_WELD_PROCESS_EXCLUSIVE"}),
        "preconditions": frozenset({"SEAM_SELECTED", "AT_SEAM_ENTRY", "RECIPE_APPROVED"}),
        "expected_effects": frozenset({"SEAM_TRACE_GENERATED"}),
    },
}
FORBIDDEN_LLM_FIELDS = (
    "target_q_rad", "target_q_deg", "ext_q_rad", "target_xyz_rpy_mm_rad", "aux_xyz_rpy_mm_rad",
    "speed_mm_s", "vel_scale", "c_dis_mm", "use_rtcp", "ex_ax_ignore_mask",
    "wire_feed_mm_min", "voltage_v", "current_a", "travel_speed_mm_s",
    "pattern", "amplitude_mm", "wavelength_mm", "triggers", "out_pin", "out_val",
    "isr_subroutines", "mastership_token", "auto_start", "dry_run", "avoid_clamp",
    "relative_motion", "spline", "weld_timing_ms", "trim", "digital_mask", "loop",
    "condition", "interrupt", "transform_parent_to_frame", "half_extents_mm", "obstacle_edits",
    "safety_margin_mm", "bypass_safety", "speed_override", "allowed_pose_envelope", "user_role",
    "preview_3d_confirmed", "execution_backend", "ipc_type", "type", "recipe_id", "program_id",
    "module_name", "unknown_extra_field",
)


def canonical_sha256(obj: object) -> str:
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(",", ":"),
                                     ensure_ascii=False, allow_nan=False).encode("utf-8")).hexdigest()

def _no_duplicate_keys(pairs: list[tuple[str, object]]) -> dict[str, object]:
    out: dict[str, object] = {}
    for k, v in pairs:
        if k in out:
            raise ValueError(f"Duplicate JSON key: {k!r}")
        out[k] = v
    return out

def _verify_parsed_values(val: object) -> None:
    if isinstance(val, str):
        if "\x00" in val or any(0xD800 <= ord(c) <= 0xDFFF for c in val):
            raise ValueError("NUL or lone surrogate rejected")
    elif type(val) is float and not math.isfinite(val):
        raise ValueError("Non-finite float rejected")
    elif isinstance(val, dict):
        for k, v in val.items():
            _verify_parsed_values(k)
            _verify_parsed_values(v)
    elif isinstance(val, list):
        for item in val:
            _verify_parsed_values(item)

def load_strict(raw: bytes) -> object:
    if not raw or not raw.strip() or raw.startswith(b"\xef\xbb\xbf") or b"\x00" in raw:
        raise ValueError("Empty, BOM, or NUL JSON input rejected")
    def _bad_const(tok: str) -> None:
        raise ValueError(f"Non-finite constant rejected: {tok}")
    obj = json.loads(raw.decode("utf-8", errors="strict"),
                     object_pairs_hook=_no_duplicate_keys, parse_constant=_bad_const)
    _verify_parsed_values(obj)
    return obj

def load_strict_file(path: Path) -> object:
    return load_strict(path.read_bytes())

def build_registry(schemas_dir: Path = SCHEMAS_DIR, manifest: dict[str, str] | None = None) -> tuple[Registry, dict[str, dict], list[str]]:
    calls: list[str] = []
    def deny_retrieve(uri: str) -> Resource:
        calls.append(uri)
        raise NoSuchResource(ref=uri)
    schemas, resources = {}, []
    for urn, rel in (manifest or SCHEMA_MANIFEST).items():
        doc = load_strict_file(schemas_dir / rel)
        if not isinstance(doc, dict) or doc.get("$id") != urn:
            raise ValueError(f"Schema $id mismatch for {rel}")
        schemas[urn] = doc
        resources.append((urn, Resource.from_contents(doc, default_specification=DRAFT202012)))
    return Registry(retrieve=deny_retrieve).with_resources(resources), schemas, calls

def collect_refs(node: object) -> list[str]:
    if isinstance(node, dict):
        refs = [node["$ref"]] if isinstance(node.get("$ref"), str) else []
        for v in node.values():
            refs.extend(collect_refs(v))
        return refs
    return [r for item in node for r in collect_refs(item)] if isinstance(node, list) else []

def require_safe_id(val: object, label: str) -> str:
    if not isinstance(val, str) or not ID_RE.fullmatch(val) or val.upper() in DOS_DEVICES:
        raise ValueError(f"Invalid/reserved ID for {label}: {val!r}")
    return val

def require_uint64(val: object, label: str) -> int:
    if type(val) is not int or val < 1 or val > UINT64_MAX:
        raise ValueError(f"Invalid uint64 for {label}: {val!r}")
    return val

def require_sha256(val: object, label: str) -> str:
    if not isinstance(val, str) or not SHA256_RE.fullmatch(val):
        raise ValueError(f"Invalid sha256 for {label}: {val!r}")
    return val

def _finite_num(val: object, label: str) -> float:
    if type(val) not in (int, float):
        raise ValueError(f"Invalid number for {label}: {val!r}")
    try:
        f = float(val)
    except OverflowError as exc:
        raise ValueError(f"Overflow converting {label} to float") from exc
    if not math.isfinite(f):
        raise ValueError(f"Non-finite number for {label}: {val!r}")
    return f

def _mul_se3(a: list[float], b: list[float]) -> list[float]:
    return [
        a[r * 4 + 0] * b[0 * 4 + c] + a[r * 4 + 1] * b[1 * 4 + c]
        + a[r * 4 + 2] * b[2 * 4 + c] + a[r * 4 + 3] * b[3 * 4 + c]
        for r in range(4) for c in range(4)
    ]


def validate_se3(tf_raw: object, label: str = "transform") -> None:
    if not isinstance(tf_raw, list) or len(tf_raw) != 16:
        raise ValueError(f"SE(3) {label} requires 16 elements")
    tf = [_finite_num(v, f"{label}[{i}]") for i, v in enumerate(tf_raw)]
    if math.hypot(tf[3], math.hypot(tf[7], tf[11])) > MAX_COORD_MM:
        raise ValueError(f"SE(3) {label} translation > {MAX_COORD_MM} mm")
    if max(abs(tf[12]), abs(tf[13]), abs(tf[14]), abs(tf[15] - 1.0)) > 1e-9:
        raise ValueError(f"SE(3) {label} invalid bottom row")
    for i in range(3):
        for j in range(3):
            dot = tf[0 * 4 + i] * tf[0 * 4 + j] + tf[1 * 4 + i] * tf[1 * 4 + j] + tf[2 * 4 + i] * tf[2 * 4 + j]
            if not math.isfinite(dot) or abs(dot - (1.0 if i == j else 0.0)) > 1e-6:
                raise ValueError(f"SE(3) {label} rotation not orthonormal")
    det = (tf[0] * (tf[5] * tf[10] - tf[6] * tf[9]) - tf[1] * (tf[4] * tf[10] - tf[6] * tf[8])
           + tf[2] * (tf[4] * tf[9] - tf[5] * tf[8]))
    if not math.isfinite(det) or abs(det - 1.0) > 1e-6:
        raise ValueError(f"SE(3) {label} det invalid: {det}")
    inv = [
        tf[0], tf[4], tf[8], -(tf[0] * tf[3] + tf[4] * tf[7] + tf[8] * tf[11]),
        tf[1], tf[5], tf[9], -(tf[1] * tf[3] + tf[5] * tf[7] + tf[9] * tf[11]),
        tf[2], tf[6], tf[10], -(tf[2] * tf[3] + tf[6] * tf[7] + tf[10] * tf[11]),
        0.0, 0.0, 0.0, 1.0,
    ]
    p1, p2 = _mul_se3(tf, inv), _mul_se3(inv, tf)
    for r in range(4):
        for c in range(4):
            exp = 1.0 if r == c else 0.0
            e1, e2 = abs(p1[r * 4 + c] - exp), abs(p2[r * 4 + c] - exp)
            if not math.isfinite(e1) or not math.isfinite(e2) or max(e1, e2) > 1e-6:
                raise ValueError(f"SE(3) {label} inverse residual > 1e-6")


def validate_quat_wxyz(q_raw: object, label: str = "quat_wxyz") -> None:
    if not isinstance(q_raw, list) or len(q_raw) != 4:
        raise ValueError(f"{label} requires 4 elements")
    q = [_finite_num(v, f"{label}[{i}]") for i, v in enumerate(q_raw)]
    n = math.hypot(math.hypot(q[0], q[1]), math.hypot(q[2], q[3]))
    if not math.isfinite(n) or abs(n - 1.0) > 1e-3:
        raise ValueError(f"{label} norm out of tolerance: {n}")


def validate_obb(obb: dict, known_frames: set[str]) -> str:
    oid, fid = require_safe_id(obb["obstacle_id"], "obstacle_id"), require_safe_id(obb["frame_id"], "obb.frame_id")
    if fid not in known_frames:
        raise ValueError(f"OBB {oid} references unknown frame {fid}")
    c = [_finite_num(v, f"{oid}.center[{i}]") for i, v in enumerate(obb["center_mm"])]
    if math.hypot(c[0], math.hypot(c[1], c[2])) > MAX_COORD_MM:
        raise ValueError(f"OBB {oid} center > {MAX_COORD_MM} mm")
    for i, v in enumerate(obb["half_extents_mm"]):
        he = _finite_num(v, f"{oid}.he[{i}]")
        if he <= 0.0 or he > MAX_HALF_EXTENT_MM:
            raise ValueError(f"OBB {oid} half_extent out of range: {he}")
    validate_quat_wxyz(obb["quat_wxyz"], f"{oid}.quat_wxyz")
    return oid


def validate_world(world: dict, *, require_sim_phase1: bool = False) -> None:
    """Validate CS01 structural, portable IEEE-754 geometry, and internal referential invariants.
    Server-side provenance, CALIBRATED_SCAN quality, and approved-asset resolution belong to CF01+.
    """
    require_safe_id(world["world_id"], "world_id")
    rev = require_uint64(world["revision"], "revision")
    require_uint64(world["calibration_revision"], "calibration_revision")
    prov, snap = world["provenance"], world["snapshot"]
    require_safe_id(prov["source_id"], "provenance.source_id")
    if "model_sha256" in prov:
        require_sha256(prov["model_sha256"], "provenance.model_sha256")
    require_uint64(snap["ts_ns"], "snapshot.ts_ns")
    snap_rev = require_uint64(snap["scene_revision"], "snapshot.scene_revision")
    require_safe_id(snap["producer"], "snapshot.producer")
    if rev != snap_rev:
        raise ValueError(f"revision ({rev}) != scene_revision ({snap_rev})")

    edges: dict[str, str] = {}
    for frame in snap["frames"]:
        fid = require_safe_id(frame["frame_id"], "frame.frame_id")
        pid = require_safe_id(frame["parent_id"], "frame.parent_id")
        if fid == "base":
            raise ValueError("Cannot redefine implicit root frame 'base'")
        if fid == pid or fid in edges:
            raise ValueError(f"Invalid/duplicate frame edge: {fid}->{pid}")
        validate_se3(frame["transform_parent_to_frame"], f"frame:{fid}")
        edges[fid] = pid
    for fid in edges:
        cur, hops = fid, 0
        while cur != "base":
            if cur not in edges or hops > len(edges):
                raise ValueError(f"Orphan/cyclic frame graph at {fid}")
            cur, hops = edges[cur], hops + 1
    known_frames = {"base", *edges.keys()}

    obs_by_id: dict[str, dict] = {}
    for obb in snap["obstacles"]:
        oid = validate_obb(obb, known_frames)
        if oid in obs_by_id:
            raise ValueError(f"Duplicate obstacle_id: {oid}")
        obs_by_id[oid] = obb

    seen_objects, wp_frames = set(), {}
    for field, exp_kind in (("workpieces", "workpiece"), ("fixtures", "fixture"), ("clamps", "keepout")):
        for obj in world[field]:
            oid = require_safe_id(obj["object_id"], f"{field}.object_id")
            fid = require_safe_id(obj["frame_id"], f"{field}.frame_id")
            ob_id = require_safe_id(obj["obstacle_id"], f"{field}.obstacle_id")
            if oid in seen_objects or fid not in known_frames or ob_id not in obs_by_id:
                raise ValueError(f"Duplicate/unresolved binding for {oid}")
            if obs_by_id[ob_id]["kind"] != exp_kind or obs_by_id[ob_id]["frame_id"] != fid:
                raise ValueError(f"Obstacle kind/frame mismatch for {oid}")
            seen_objects.add(oid)
            if field == "workpieces":
                wp_frames[oid] = fid

    seen_seams: set[str] = set()
    for seam in world["seams"]:
        sid = require_safe_id(seam["seam_id"], "seam.seam_id")
        wid = require_safe_id(seam["workpiece_id"], "seam.workpiece_id")
        fid = require_safe_id(seam["frame_id"], "seam.frame_id")
        for ref_key in ("path_ref", "entry_pose_ref", "exit_pose_ref"):
            require_safe_id(seam[ref_key], f"seam.{ref_key}")
        if sid in seen_seams or wid not in wp_frames or fid != wp_frames[wid]:
            raise ValueError(f"Invalid seam binding for {sid}")
        seen_seams.add(sid)
        seen_r: set[str] = set()
        for rid in seam["approved_recipe_ids"]:
            require_safe_id(rid, "seam.approved_recipe_ids")
            if rid in seen_r:
                raise ValueError(f"Duplicate recipe_id {rid}")
            seen_r.add(rid)

    if require_sim_phase1 and (world["world_kind"] != "sim" or prov["clock_domain"] != "SIMULATION"):
        raise ValueError("Phase 1 requires world_kind=sim and clock_domain=SIMULATION")


def validate_catalog(catalog: dict) -> None:
    """Validate skill-catalog/1.0 fixed 3-skill MVP semantic invariants."""
    require_safe_id(catalog["catalog_id"], "catalog_id")
    require_uint64(catalog["revision"], "catalog.revision")
    skills = catalog["skills"]
    if len(skills) != 3:
        raise ValueError(f"Expected exactly 3 MVP skills, got {len(skills)}")
    seen: set[str] = set()
    for skill in skills:
        sid = skill["skill_id"]
        if sid not in EXPECTED_SKILL_CATALOG_MAP or sid in seen:
            raise ValueError(f"Unexpected or duplicate skill_id: {sid!r}")
        seen.add(sid)
        exp = EXPECTED_SKILL_CATALOG_MAP[sid]
        if (skill["version"] != "1.0" or skill["preview_required"] is not True
                or skill["recovery_policy"] != "STOP_AND_REPORT"):
            raise ValueError(f"Invalid policy/version for {sid}")
        t_ms = skill["timeout_ms"]
        if type(t_ms) is not int or t_ms < 1 or t_ms > 60000:
            raise ValueError(f"Invalid timeout_ms for {sid}: {t_ms!r}")
        if skill["input_schema"] != exp["input_schema"] or skill["output_schema"] != exp["output_schema"]:
            raise ValueError(f"Input/output schema mismatch for {sid}")
        for field in ("required_capabilities", "resource_footprint", "preconditions", "expected_effects"):
            vals = skill[field]
            if len(vals) != len(set(vals)) or frozenset(vals) != exp[field]:
                raise ValueError(f"Semantic mapping mismatch on {sid}.{field}: {vals!r}")


def validate_flow(flow: dict, world: dict, catalog: dict) -> None:
    """Validate semantic-skill-flow/1.0 bindings against validated SIM world and catalog.
    Physical path/pose geometry and native lowering belong to controller units CF03/CF04.
    """
    validate_world(world, require_sim_phase1=True)
    validate_catalog(catalog)
    wid = require_safe_id(flow["world_id"], "flow.world_id")
    wrev = require_uint64(flow["world_revision"], "flow.world_revision")
    cid = require_safe_id(flow["catalog_id"], "flow.catalog_id")
    crev = require_uint64(flow["catalog_revision"], "flow.catalog_revision")
    if (wid, wrev) != (world["world_id"], world["revision"]) or (cid, crev) != (catalog["catalog_id"], catalog["revision"]):
        raise ValueError("World or catalog ID/revision mismatch")
    nodes = flow["nodes"]
    if not (4 <= len(nodes) <= 32) or len(nodes) % 4 != 0:
        raise ValueError(f"Node count must be 4..32 and multiple of 4, got {len(nodes)}")
    seams_by_id = {s["seam_id"]: s for s in world["seams"]}
    seen_nodes: set[str] = set()
    seen_seams: set[str] = set()
    bound_wp: str | None = None
    expected_order = ("SelectSeam", "MoveToApprovedPose", "FollowSeam", "MoveToApprovedPose")
    for idx in range(0, len(nodes), 4):
        grp = nodes[idx:idx + 4]
        for node, exp_skill in zip(grp, expected_order):
            nid = node["node_id"]
            if not isinstance(nid, str) or not NODE_ID_RE.fullmatch(nid):
                raise ValueError(f"Invalid node_id: {nid!r}")
            require_safe_id(nid, "node_id")
            if nid in seen_nodes:
                raise ValueError(f"Duplicate node_id: {nid}")
            seen_nodes.add(nid)
            if node["skill_id"] != exp_skill or node["version"] != "1.0":
                raise ValueError(f"Expected {exp_skill}@1.0 at node {nid}, got {node['skill_id']}@{node['version']}")
        a0, a1, a2, a3 = (n["args"] for n in grp)
        wp_ref = require_safe_id(a0["workpiece_ref"], "workpiece_ref")
        seam_ref = require_safe_id(a0["seam_ref"], "seam_ref")
        rec_ref = require_safe_id(a0["recipe_ref"], "recipe_ref")
        entry_ref = require_safe_id(a1["pose_ref"], "entry_pose_ref")
        follow_ref = require_safe_id(a2["seam_ref"], "follow_seam_ref")
        exit_ref = require_safe_id(a3["pose_ref"], "exit_pose_ref")
        if seam_ref not in seams_by_id or seam_ref in seen_seams:
            raise ValueError(f"Unknown or repeated seam_ref: {seam_ref}")
        seam = seams_by_id[seam_ref]
        if seam["workpiece_id"] != wp_ref or (bound_wp is not None and bound_wp != wp_ref):
            raise ValueError(f"Workpiece mismatch or multi-workpiece operation: {wp_ref}")
        if rec_ref not in seam["approved_recipe_ids"]:
            raise ValueError(f"Unapproved recipe_ref {rec_ref} for seam {seam_ref}")
        if entry_ref != seam["entry_pose_ref"] or follow_ref != seam_ref or exit_ref != seam["exit_pose_ref"]:
            raise ValueError(f"Entry/follow/exit mismatch for seam {seam_ref}")
        bound_wp = wp_ref
        seen_seams.add(seam_ref)


def _require_exact_int(val: object, lo: int, hi: int, label: str, *, allow_none: bool = False) -> int | None:
    if allow_none and val is None:
        return None
    if type(val) is not int or val < lo or val > hi:
        raise ValueError(f"Invalid exact integer for {label}: {val!r}")
    return val


def validate_diagnostic(diag: dict, *, for_llm_projection: bool = False, require_pass: bool = False) -> None:
    """Validate preview-diagnostic/1.0 scalar, clearance, PASS predicate, and projection invariants.
    §2.4.6 live immutable-context pin verification belongs to controller units CF07B/SH09.
    """
    require_safe_id(diag["operation_id"], "operation_id")
    require_safe_id(diag["world_id"], "world_id")
    require_uint64(diag["world_revision"], "world_revision")
    require_sha256(diag["draft_sha256"], "draft_sha256")
    if diag["preview_hash"] is not None:
        require_sha256(diag["preview_hash"], "preview_hash")
    code = diag["diagnostic_code"]
    if not isinstance(code, str) or not DIAG_CODE_RE.fullmatch(code):
        raise ValueError(f"Invalid diagnostic_code: {code!r}")
    src = diag["source"]
    for key in ("semantic_node_id", "native_node_id"):
        if src[key] is not None:
            require_safe_id(src[key], f"source.{key}")
    _require_exact_int(src["sample_index"], 0, UINT64_MAX, "source.sample_index", allow_none=True)
    checks = diag["checks"]
    if set(checks.keys()) != MANDATORY_CHECK_KEYS or any(v not in {"PASS", "FAIL", "NOT_RUN", "UNAVAILABLE"} for v in checks.values()):
        raise ValueError(f"Invalid checks map: {checks!r}")
    col = diag["collision"]
    if col["obstacle_id"] is not None:
        require_safe_id(col["obstacle_id"], "collision.obstacle_id")
    _require_exact_int(col["link_index"], 0, UINT64_MAX, "collision.link_index", allow_none=True)
    mc_raw = col["min_clearance_mm"]
    mc = None if mc_raw is None else _finite_num(mc_raw, "collision.min_clearance_mm")
    verdict, scope = col["verdict"], col["clearance_scope"]
    if verdict == "CLEAR":
        if scope != "FULL_TRAJECTORY" or mc is None or mc < 0.0 or mc >= 1.0e9:
            raise ValueError(f"CLEAR requires FULL_TRAJECTORY and clearance in [0, 1e9), got {(scope, mc)!r}")
    elif verdict in CONFIRMED_COLLISION_VERDICTS:
        if checks["collision"] != "FAIL" or scope != "CHECKED_PREFIX" or mc is None or mc >= 0.0 or mc <= -1.0e9:
            raise ValueError(f"{verdict} requires checks.collision=FAIL, CHECKED_PREFIX, clearance in (-1e9, 0)")
    elif verdict in UNCOMPUTED_COLLISION_VERDICTS:
        if scope != "NOT_COMPUTED" or mc is not None or checks["collision"] == "PASS":
            raise ValueError(f"{verdict} requires NOT_COMPUTED, null clearance, and non-PASS collision check")
    else:
        if checks["collision"] == "PASS" or scope == "FULL_TRAJECTORY":
            raise ValueError(f"{verdict} cannot have PASS check or FULL_TRAJECTORY scope")
    if scope == "NOT_COMPUTED" and mc is not None:
        raise ValueError("NOT_COMPUTED clearance_scope requires null min_clearance_mm")
    if scope in ("FULL_TRAJECTORY", "CHECKED_PREFIX") and (mc is None or abs(mc) >= 1.0e9):
        raise ValueError(f"Computed clearance_scope {scope} requires finite non-sentinel clearance, got {mc!r}")
    wz = diag["workspace_zone"]
    _require_exact_int(wz["zone_id"], 0, 255, "workspace_zone.zone_id", allow_none=True)
    _require_exact_int(wz["axis_index"], 0, 10, "workspace_zone.axis_index", allow_none=True)
    _require_exact_int(wz["violating_step"], 0, UINT64_MAX, "workspace_zone.violating_step", allow_none=True)
    t1 = diag["t1_velocity"]
    _require_exact_int(t1["limit_mm_s"], 250, 250, "t1_velocity.limit_mm_s")
    obs_raw = t1["max_observed_mm_s"]
    obs = None if obs_raw is None else _finite_num(obs_raw, "t1_velocity.max_observed_mm_s")
    if obs is not None and obs < 0.0:
        raise ValueError(f"Negative max_observed_mm_s: {obs}")
    sh = diag["shield"]
    _require_exact_int(sh["violation_code"], 0, 65535, "shield.violation_code", allow_none=True)
    if sh["verdict"] == "ACCEPT" and sh["violation_code"] not in (None, 0):
        raise ValueError(f"ACCEPT shield verdict contradicts violation_code={sh['violation_code']!r}")
    if sh["verdict"] in ("CLAMP", "REJECT") and checks["shield"] != "FAIL":
        raise ValueError(f"Shield {sh['verdict']} requires checks.shield=FAIL")
    if sh["violation_code"] == 5 and (checks["singularity"] != "FAIL" or checks["shield"] != "FAIL"):
        raise ValueError("Shield singularity violation (5) requires singularity=FAIL and shield=FAIL")
    code_fail_checks = {
        "SUBMIT_IO_CONFLICT": ("submit_io", "FAIL"), "START_Q_OUT_OF_LIMITS": ("ik", "FAIL"),
        "CART_IK_UNREACHABLE": ("reachability", "FAIL"), "T1_SPEED_LIMIT_EXCEEDED": ("t1_velocity", "FAIL"),
        "T1_TCP_SPEED_EXCEEDED": ("t1_velocity", "FAIL"), "WORKSPACE_ZONE_REJECTED": ("workspace_zones", "FAIL"),
        "COLLISION_REJECTED": ("collision", "FAIL"), "SAFETY_SHIELD_REJECTED": ("shield", "FAIL"),
        "SINGULARITY_CHECK_UNAVAILABLE": ("singularity", "UNAVAILABLE"),
    }
    if code in code_fail_checks:
        chk_key, exp_val = code_fail_checks[code]
        if checks[chk_key] != exp_val:
            raise ValueError(f"{code} requires checks.{chk_key}={exp_val}")
    if code == "IK_UNREACHABLE_OR_DISCONTINUOUS" and checks["ik"] != "FAIL" and checks["reachability"] != "FAIL":
        raise ValueError("IK_UNREACHABLE_OR_DISCONTINUOUS requires ik=FAIL or reachability=FAIL")
    if sh["reason"] is not None and (not isinstance(sh["reason"], str) or len(sh["reason"]) > 96):
        raise ValueError("Invalid shield.reason")
    env = diag["envelope"]
    if type(env["nominal_checked"]) is not bool or type(env["all_clear"]) is not bool or type(diag["repairable"]) is not bool:
        raise ValueError("Envelope/repairable booleans must be exact bool")
    _require_exact_int(env["corners_checked"], 0, 64, "envelope.corners_checked")
    _require_exact_int(env["failed_corner_index"], -1, 63, "envelope.failed_corner_index")
    if diag["visual_trace_ref"] is not None:
        require_safe_id(diag["visual_trace_ref"], "visual_trace_ref")
    if for_llm_projection and diag["visual_trace_ref"] is not None:
        raise ValueError("LLM projection requires visual_trace_ref=null")
    is_failure_code = code in KNOWN_FAILURE_DIAGNOSTIC_CODES or any(tok in code for tok in FAILURE_CODE_TOKENS)
    pass_eligible = (
        diag["failed_stage"] == "NONE" and not is_failure_code
        and all(v == "PASS" for v in checks.values())
        and verdict == "CLEAR" and scope == "FULL_TRAJECTORY" and mc is not None and 0.0 <= mc < 1.0e9
        and col["obstacle_id"] is None and col["link_index"] is None
        and wz["zone_id"] is None and wz["axis_index"] is None and wz["violating_step"] is None
        and sh["verdict"] == "ACCEPT" and sh["violation_code"] in (None, 0) and sh["reason"] is None
        and env["nominal_checked"] is True and env["corners_checked"] == 64
        and env["failed_corner_index"] == -1 and env["all_clear"] is True
        and diag["preview_hash"] is not None and obs is not None and 0.0 <= obs <= 250.0
    )
    if (diag["result"] == "PASS") != pass_eligible:
        raise ValueError(f"result={diag['result']!r} contradicts §2.4.6 PASS predicate ({pass_eligible})")
    if require_pass and diag["result"] != "PASS":
        raise ValueError(f"PASS diagnostic required, got {diag['result']!r}")


def _set_path(doc: object, path: tuple, value: object) -> None:
    cur = doc
    for key in path[:-1]:
        cur = cur[key]
    cur[path[-1]] = value


class _SchemaTestBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.registry, cls.schemas, _ = build_registry(manifest=CS03_SCHEMA_MANIFEST)
        cls.world_validator = Draft202012Validator(cls.schemas[WORLD_URN], registry=cls.registry)
        cls.catalog_validator = Draft202012Validator(cls.schemas[CATALOG_URN], registry=cls.registry)
        cls.flow_validator = Draft202012Validator(cls.schemas[FLOW_URN], registry=cls.registry)
        cls.diag_validator = Draft202012Validator(cls.schemas[DIAGNOSTIC_URN], registry=cls.registry)
        cls.world_golden = load_strict_file(FIXTURES_DIR / FIXTURE_MANIFEST["world_b22"])
        cls.catalog_golden = load_strict_file(FIXTURES_DIR / FIXTURE_MANIFEST["catalog_welding"])
        cls.flow_golden = load_strict_file(FIXTURES_DIR / FIXTURE_MANIFEST["flow_b22"])
        cls.diag_pass_golden = load_strict_file(FIXTURES_DIR / FIXTURE_MANIFEST["diag_pass"])
        cls.diag_collision_golden = load_strict_file(FIXTURES_DIR / FIXTURE_MANIFEST["diag_collision"])

    def clone_world(self, path: tuple | None = None, value: object = None) -> dict:
        doc = copy.deepcopy(self.world_golden)
        if path is not None:
            _set_path(doc, path, value)
        return doc

    def assert_schema_invalid(self, doc: dict, vname: str, path_tail: object | None = None,
                              validator: Draft202012Validator | None = None) -> None:
        errors = list((validator or self.world_validator).iter_errors(doc))
        matched = [e for e in errors if e.validator == vname and (
            path_tail is None or list(e.absolute_path)[-1:] == [path_tail])]
        self.assertTrue(matched, f"Expected ({vname}, {path_tail}), got {[(e.validator, list(e.absolute_path)) for e in errors]}")

    def assert_world_semantic_invalid(self, doc: dict, *, require_sim_phase1: bool = False) -> None:
        self.world_validator.validate(doc)
        with self.assertRaises(ValueError):
            validate_world(doc, require_sim_phase1=require_sim_phase1)


class RegistryTests(_SchemaTestBase):
    def test_parity_and_metaschemas(self) -> None:
        for urn, schema in self.schemas.items():
            self.assertEqual((schema["$schema"], schema["$id"]), (DRAFT202012_URI, urn))
            self.assertEqual(canonical_sha256(schema), REFERENCE_DIGESTS[urn])
            Draft202012Validator.check_schema(schema)
        self.assertEqual(canonical_sha256(self.world_golden), REFERENCE_DIGESTS["world_b22"])

    def test_all_local_refs(self) -> None:
        registry, schemas, calls = build_registry()
        refs = [r for urn, s in schemas.items() for r in collect_refs(s)
                if registry.resolver(base_uri=urn).lookup(r).contents is not None]
        self.assertEqual((len(refs), len(set(refs)), calls), (32, 11, []))

    def test_all_four_local_refs(self) -> None:
        registry, schemas, calls = build_registry(manifest=ALL_SCHEMA_MANIFEST)
        refs = [r for urn, s in schemas.items() for r in collect_refs(s)
                if registry.resolver(base_uri=urn).lookup(r).contents is not None]
        self.assertEqual((len(schemas), len(refs), len(set(refs)), calls), (4, 54, 19, []))

    def test_all_five_local_refs(self) -> None:
        registry, schemas, calls = build_registry(manifest=CS03_SCHEMA_MANIFEST)
        refs = [r for urn, s in schemas.items() for r in collect_refs(s)
                if registry.resolver(base_uri=urn).lookup(r).contents is not None]
        self.assertEqual((len(schemas), len(refs), len(set(refs)), calls), (5, 77, 23, []))

    def test_offline_fail_closed(self) -> None:
        registry, _, calls = build_registry()
        bad_uris = ("https://example.com/e.json", "http://example.com/e.json",
                    "file:///etc/passwd", "urn:grc:unknown:1.0", f"{TYPES_URN}#/$defs/missing")
        with mock.patch.object(socket, "create_connection", side_effect=AssertionError("net")), \
                mock.patch.object(socket, "getaddrinfo", side_effect=AssertionError("dns")):
            for uri in bad_uris:
                with self.subTest(uri=uri), self.assertRaises((_RefResolutionError, Unresolvable, NoSuchResource, PointerToNowhere)):
                    Draft202012Validator({"$ref": uri}, registry=registry).validate("x")
        self.assertEqual(len(calls), 4)

    def test_shared_check_enum(self) -> None:
        v = Draft202012Validator({"$ref": f"{TYPES_URN}#/$defs/check"}, registry=self.registry)
        for ok in ("PASS", "FAIL", "NOT_RUN", "UNAVAILABLE"):
            v.validate(ok)
        for bad in ("OK", "pass", "", None, 1, True):
            with self.subTest(bad=bad), self.assertRaises(ValidationError):
                v.validate(bad)


class StrictJsonTests(unittest.TestCase):
    def test_malformed_json(self) -> None:
        for name, raw in (("empty", b""), ("ws", b" \r\n\t "), ("trunc", b'{"a":1'),
                          ("comma", b'{"a":1,}'), ("trail", b'{"a":1}{"b":2}'), ("esc", rb'{"a":"\q"}')):
            with self.subTest(case=name), self.assertRaises(ValueError):
                load_strict(raw)

    def test_encoding(self) -> None:
        self.assertEqual(load_strict('{"ok": "hàn"}'.encode("utf-8")), {"ok": "hàn"})
        for name, raw in (("bad", b'{"a":"\xff"}'), ("trunc", b'{"a":"\xe2\x82"}'), ("bom", b'\xef\xbb\xbf{"a":1}'),
                          ("nul", b'{"a":"\x00"}'), ("escnul", rb'{"a":"\u0000"}'), ("surr", rb'{"a":"\ud800"}')):
            with self.subTest(case=name), self.assertRaises((UnicodeDecodeError, ValueError)):
                load_strict(raw)

    def test_duplicate_keys(self) -> None:
        for name, raw in (("root", b'{"a":1,"a":2}'), ("prov", b'{"provenance":{"source":"CAD","source":"SIM_FIXTURE"}}'),
                          ("obb", b'{"obstacles":[{"kind":"fixture","kind":"keepout"}]}'), ("esc", rb'{"a":1,"\u0061":2}')):
            with self.subTest(case=name), self.assertRaises(ValueError):
                load_strict(raw)

    def test_nonfinite(self) -> None:
        self.assertEqual(load_strict(b'{"v": 1.25}'), {"v": 1.25})
        for tok in (b"NaN", b"Infinity", b"-Infinity", b"1e999", b"-1e999"):
            with self.subTest(tok=tok), self.assertRaises(ValueError):
                load_strict(b'{"v": ' + tok + b"}")


class WorldSchemaTests(_SchemaTestBase):
    def test_golden(self) -> None:
        self.world_validator.validate(self.world_golden)
        validate_world(self.world_golden, require_sim_phase1=True)
        self.assertEqual((self.world_golden["revision"], self.world_golden["snapshot"]["scene_revision"],
                          self.world_golden["calibration_revision"], self.world_golden["snapshot"]["ts_ns"],
                          len(self.world_golden["snapshot"]["frames"]), len(self.world_golden["snapshot"]["obstacles"]),
                          self.world_golden["seams"][0]["seam_id"]), (42, 42, 7, 1000000000, 1, 3, "S1"))

    def test_uint64(self) -> None:
        fields = (("revision",), ("calibration_revision",), ("snapshot", "ts_ns"), ("snapshot", "scene_revision"))
        for val in (1, (1 << 53) + 1, 1 << 63, UINT64_MAX):
            doc = self.clone_world()
            for p in fields:
                _set_path(doc, p, val)
            self.world_validator.validate(doc)
            validate_world(doc, require_sim_phase1=True)
        for p in fields:
            for bad, vname in ((0, "minimum"), (-1, "minimum"), (UINT64_MAX + 1, "maximum"),
                               (True, "type"), ("42", "type"), (None, "type"), (1.5, "type")):
                with self.subTest(path=p, bad=bad):
                    self.assert_schema_invalid(self.clone_world(p, bad), vname, p[-1])
            with self.subTest(path=p, bad="integral_float"):
                self.assert_world_semantic_invalid(self.clone_world(p, 42.0))

    def test_ids_and_sha256(self) -> None:
        for ok_id in ("a", "A" * 128, "cell_b22-09"):
            self.world_validator.validate(self.clone_world(("world_id",), ok_id))
        for bad_id in ("", "a" * 129, "part A", "a/b", "a.b", "hàn"):
            with self.subTest(bad_id=bad_id):
                self.assert_schema_invalid(self.clone_world(("world_id",), bad_id), "pattern", "world_id")
        with self.assertRaises(ValueError):
            validate_world(self.clone_world(("world_id",), "cell_b22\n"))
        ok_sha = self.clone_world(("provenance", "model_sha256"), "a" * 64)
        self.world_validator.validate(ok_sha)
        validate_world(ok_sha)
        for bad_sha in ("a" * 63, "a" * 65, "A" * 64, "g" * 64):
            with self.subTest(bad_sha=bad_sha):
                self.assert_schema_invalid(self.clone_world(("provenance", "model_sha256"), bad_sha), "pattern", "model_sha256")
        with self.assertRaises(ValueError):
            validate_world(self.clone_world(("provenance", "model_sha256"), ("a" * 64) + "\n"))

    def test_versions_units_enums(self) -> None:
        for wk, src, clk in (("static", "CAD", "MONOTONIC"), ("belief", "CALIBRATED_SCAN", "MONOTONIC"),
                             ("sim", "SIM_FIXTURE", "SIMULATION")):
            doc = self.clone_world()
            doc["world_kind"], doc["provenance"]["source"], doc["provenance"]["clock_domain"] = wk, src, clk
            self.world_validator.validate(doc)
        for kind in ("table", "fixture", "workpiece", "keepout"):
            self.world_validator.validate(self.clone_world(("snapshot", "obstacles", 0, "kind"), kind))
        for path, bad, vname in (
            (("schema_version",), "semantic-world/2.0", "const"), (("snapshot", "schema_version"), "world-snapshot/0.2", "const"),
            (("snapshot", "units"), {"length": "m", "angle": "rad"}, "const"),
            (("snapshot", "units"), {"length": "mm", "angle": "deg"}, "const"),
            (("snapshot", "units"), {"length": "mm"}, "const"),
            (("snapshot", "units"), {"length": "mm", "angle": "rad", "extra": 1}, "const"),
            (("world_kind",), "live", "enum"), (("provenance", "source"), "LLM", "enum"),
            (("provenance", "clock_domain"), "WALL", "enum"), (("snapshot", "obstacles", 0, "kind"), "clamp", "enum"),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_schema_invalid(self.clone_world(path, bad), vname, path[-1])

    def test_numeric_shapes(self) -> None:
        for c in (0, 0.5, 1):
            self.world_validator.validate(self.clone_world(("provenance", "confidence"), c))
        for path, bad, vname in (
            (("snapshot", "obstacles", 0, "center_mm"), [1, 2], "minItems"),
            (("snapshot", "obstacles", 0, "center_mm"), [1, 2, 3, 4], "maxItems"),
            (("snapshot", "obstacles", 0, "center_mm"), [1, True, 3], "type"),
            (("snapshot", "obstacles", 0, "half_extents_mm"), [1, 2], "minItems"),
            (("snapshot", "obstacles", 0, "half_extents_mm"), [0, 1, 1], "exclusiveMinimum"),
            (("snapshot", "obstacles", 0, "half_extents_mm"), [-1, 1, 1], "exclusiveMinimum"),
            (("snapshot", "obstacles", 0, "half_extents_mm"), [20001, 1, 1], "maximum"),
            (("snapshot", "obstacles", 0, "quat_wxyz"), [1, 0, 0], "minItems"),
            (("snapshot", "obstacles", 0, "quat_wxyz"), [1, 0, 0, 0, 0], "maxItems"),
            (("snapshot", "frames", 0, "transform_parent_to_frame"), [1] * 15, "minItems"),
            (("snapshot", "frames", 0, "transform_parent_to_frame"), [1] * 17, "maxItems"),
            (("snapshot", "frames", 0, "transform_parent_to_frame"), [[1, 0, 0, 0]] * 4, "minItems"),
            (("provenance", "confidence"), -0.01, "minimum"), (("provenance", "confidence"), 1.01, "maximum"),
            (("provenance", "confidence"), False, "type"),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_schema_invalid(self.clone_world(path, bad), vname)

    def test_array_bounds(self) -> None:
        for path, lo, hi, sample in (
            (("snapshot", "frames"), 0, 32, self.world_golden["snapshot"]["frames"][0]),
            (("snapshot", "obstacles"), 1, 64, self.world_golden["snapshot"]["obstacles"][0]),
            (("workpieces",), 1, 16, self.world_golden["workpieces"][0]),
            (("fixtures",), 0, 32, self.world_golden["fixtures"][0]),
            (("clamps",), 0, 32, self.world_golden["clamps"][0]),
            (("seams",), 1, 64, self.world_golden["seams"][0]),
        ):
            for n in (lo, hi):
                self.world_validator.validate(self.clone_world(path, [copy.deepcopy(sample) for _ in range(n)]))
            if lo > 0:
                self.assert_schema_invalid(self.clone_world(path, []), "minItems", path[-1])
            self.assert_schema_invalid(self.clone_world(path, [copy.deepcopy(sample) for _ in range(hi + 1)]), "maxItems", path[-1])

    def test_recipe_ids(self) -> None:
        for ok in (["r1"], [f"r{i}" for i in range(16)]):
            self.world_validator.validate(self.clone_world(("seams", 0, "approved_recipe_ids"), ok))
        for bad, vname in (([], "minItems"), ([f"r{i}" for i in range(17)], "maxItems"),
                           (["r1", "r1"], "uniqueItems"), (["bad recipe"], "pattern")):
            with self.subTest(bad=bad):
                self.assert_schema_invalid(self.clone_world(("seams", 0, "approved_recipe_ids"), bad), vname)

    def test_closed_objects(self) -> None:
        self.assertNotIn("confidence", self.world_golden["provenance"])
        self.assertNotIn("model_sha256", self.world_golden["provenance"])
        for path in ((), ("provenance",), ("snapshot",), ("snapshot", "frames", 0),
                     ("snapshot", "obstacles", 0), ("workpieces", 0), ("seams", 0)):
            doc = self.clone_world()
            cur = doc
            for k in path:
                cur = cur[k]
            for req_key in list(cur.keys()):
                with self.subTest(missing=(path, req_key)):
                    d2 = self.clone_world()
                    c2 = d2
                    for k in path:
                        c2 = c2[k]
                    del c2[req_key]
                    self.assert_schema_invalid(d2, "required")
            cur["unexpected_field"] = 1
            self.assert_schema_invalid(doc, "additionalProperties")


class WorldGeometryTests(_SchemaTestBase):
    def _f(self, fid: str, pid: str, tx: float = 0.0) -> dict:
        return {"frame_id": fid, "parent_id": pid,
                "transform_parent_to_frame": [1, 0, 0, tx, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]}

    def test_frame_graph(self) -> None:
        rebased = self.clone_world(("snapshot", "frames"), [])
        rebased["snapshot"]["obstacles"][0]["frame_id"] = rebased["workpieces"][0]["frame_id"] = rebased["seams"][0]["frame_id"] = "base"
        self.world_validator.validate(rebased)
        validate_world(rebased)
        chained = self.clone_world(("snapshot", "frames"), [self._f("wp_b22", "table_f", 400.0), self._f("table_f", "base", 10.0)])
        self.world_validator.validate(chained)
        validate_world(chained)
        bad_base = self.clone_world(("snapshot", "frames"), [self._f("base", "wp_b22"), self._f("wp_b22", "base")])
        self.world_validator.validate(bad_base)
        with self.assertRaisesRegex(ValueError, "implicit root frame 'base'"):
            validate_world(bad_base)
        for name, frames in (
            ("self", [self._f("wp_b22", "wp_b22")]),
            ("dup", [self._f("wp_b22", "base"), self._f("wp_b22", "base")]),
            ("cyc2", [self._f("wp_b22", "f2"), self._f("f2", "wp_b22")]),
            ("cyc3", [self._f("wp_b22", "f2"), self._f("f2", "f3"), self._f("f3", "wp_b22")]),
            ("orphan", [self._f("wp_b22", "missing_parent")]),
        ):
            with self.subTest(case=name):
                self.assert_world_semantic_invalid(self.clone_world(("snapshot", "frames"), frames))
        self.assert_world_semantic_invalid(self.clone_world(("snapshot", "obstacles", 1, "frame_id"), "ghost_frame"))

    def test_se3(self) -> None:
        for tf_ok in ([0, -1, 0, 1e6, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                      [1, 2e-9, 0, 400, 0, 1, 0, 500, 0, 0, 1, 0, 0, 0, 0, 1]):
            ok = self.clone_world(("snapshot", "frames", 0, "transform_parent_to_frame"), tf_ok)
            self.world_validator.validate(ok); validate_world(ok)
        for name, tf in (
            ("reflect", [-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
            ("scale", [2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
            ("shear", [1, 0.1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
            ("tx", [1, 0, 0, 1e6 + 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
            ("bot", [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1e-8, 1]),
            ("inv", [1.00000001, 0, 0, 400, 0, 1, 0, 0, 0, 0, 1, 500, 0, 0, 0, 1]),
            ("inv_cpp", [1, 4.99999999e-10, 0, 1500, 0, 1, 0, 2000, 0, 0, 1, 0, 0, 0, 0, 1]),
            ("big_int", [1, 0, 0, 10**309, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]),
        ):
            with self.subTest(case=name):
                self.assert_world_semantic_invalid(self.clone_world(("snapshot", "frames", 0, "transform_parent_to_frame"), tf))
        with self.assertRaises(ValueError):
            validate_se3([math.nan] + [0.0] * 14 + [1.0])

    def test_obb(self) -> None:
        ok = self.clone_world(("snapshot", "obstacles", 1, "center_mm"), [1e6, 0, 0])
        ok["snapshot"]["obstacles"][1]["half_extents_mm"] = [1e-6, 10, 20000]
        self.world_validator.validate(ok)
        validate_world(ok)
        self.assert_world_semantic_invalid(self.clone_world(("snapshot", "obstacles", 1, "center_mm"), [1e6, 1, 0]))
        bad_dup = self.clone_world()
        bad_dup["snapshot"]["obstacles"].append(copy.deepcopy(bad_dup["snapshot"]["obstacles"][0]))
        self.assert_world_semantic_invalid(bad_dup)
        self.assert_world_semantic_invalid(self.clone_world(("snapshot", "obstacles", 1, "center_mm"), [10**309, 0, 0]))
        with self.assertRaises(ValueError):
            validate_obb({**self.world_golden["snapshot"]["obstacles"][1], "half_extents_mm": [math.inf, 1, 1]}, {"base"})

    def test_quaternion(self) -> None:
        s2 = math.sqrt(0.5)
        for q in ([1, 0, 0, 0], [s2, 0, 0, s2], [-1, 0, 0, 0], [1.0005, 0, 0, 0]):
            doc = self.clone_world(("snapshot", "obstacles", 0, "quat_wxyz"), q)
            self.world_validator.validate(doc); validate_world(doc)
        for q in ([0, 0, 0, 0], [0.998, 0, 0, 0], [1.002, 0, 0, 0], [10**309, 0, 0, 0]):
            with self.subTest(bad_q=q):
                self.assert_world_semantic_invalid(self.clone_world(("snapshot", "obstacles", 0, "quat_wxyz"), q))
        with self.assertRaises(ValueError):
            validate_quat_wxyz([math.nan, 0.0, 0.0, 0.0])


class WorldSemanticTests(_SchemaTestBase):
    def test_safe_ids(self) -> None:
        expected_dos = ("CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7",
                        "COM8", "COM9", "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9")
        for ok_id in ("COM0", "COM10", "LPT0", "CON_A"):
            doc = self.clone_world(("world_id",), ok_id)
            self.world_validator.validate(doc); validate_world(doc)
        for dos in expected_dos:
            for variant in (dos, dos.lower()):
                with self.subTest(dos=variant):
                    self.assert_world_semantic_invalid(self.clone_world(("world_id",), variant))
        for path in (("provenance", "source_id"), ("snapshot", "producer"), ("snapshot", "frames", 0, "frame_id"),
                     ("snapshot", "frames", 0, "parent_id"), ("snapshot", "obstacles", 1, "obstacle_id"),
                     ("workpieces", 0, "object_id"), ("fixtures", 0, "object_id"), ("clamps", 0, "object_id"),
                     ("seams", 0, "seam_id"), ("seams", 0, "path_ref"), ("seams", 0, "entry_pose_ref"),
                     ("seams", 0, "exit_pose_ref"), ("seams", 0, "approved_recipe_ids", 0)):
            with self.subTest(path=path):
                self.assert_world_semantic_invalid(self.clone_world(path, "PrN"))

    def test_revision_binding(self) -> None:
        ok = self.clone_world(("calibration_revision",), 1)
        ok["revision"] = ok["snapshot"]["scene_revision"] = UINT64_MAX
        self.world_validator.validate(ok)
        validate_world(ok)
        for w_rev, s_rev in ((42, 43), (43, 42)):
            doc = self.clone_world(("revision",), w_rev)
            doc["snapshot"]["scene_revision"] = s_rev
            self.assert_world_semantic_invalid(doc)

    def test_object_bindings(self) -> None:
        for name, path, val in (
            ("missing_obb", ("workpieces", 0, "obstacle_id"), "obb_missing"),
            ("wrong_wp", ("workpieces", 0, "obstacle_id"), "obb_fixture_B"),
            ("wrong_clamp", ("clamps", 0, "obstacle_id"), "obb_fixture_B"),
            ("wrong_fix", ("fixtures", 0, "obstacle_id"), "obb_clamp_C"),
            ("frame_mismatch", ("workpieces", 0, "frame_id"), "base"),
            ("dup_cross", ("fixtures", 0, "object_id"), "part_A"),
        ):
            with self.subTest(case=name):
                self.assert_world_semantic_invalid(self.clone_world(path, val))
        dup_same = self.clone_world()
        dup_same["fixtures"].append(copy.deepcopy(dup_same["fixtures"][0]))
        self.assert_world_semantic_invalid(dup_same)

    def test_seam_and_context(self) -> None:
        for name, mutate in (
            ("dup_seam", lambda d: d["seams"].append(copy.deepcopy(d["seams"][0]))),
            ("missing_wp", lambda d: d["seams"][0].__setitem__("workpiece_id", "part_X")),
            ("wrong_frame", lambda d: d["seams"][0].__setitem__("frame_id", "base")),
        ):
            with self.subTest(case=name):
                doc = self.clone_world()
                mutate(doc)
                self.assert_world_semantic_invalid(doc)
        for wk, src, clk in (("static", "CAD", "MONOTONIC"), ("belief", "CALIBRATED_SCAN", "MONOTONIC"),
                             ("sim", "SIM_FIXTURE", "MONOTONIC"), ("static", "CAD", "SIMULATION"),
                             ("belief", "CALIBRATED_SCAN", "SIMULATION")):
            with self.subTest(wk=wk, clk=clk):
                doc = self.clone_world()
                doc["world_kind"], doc["provenance"]["source"], doc["provenance"]["clock_domain"] = wk, src, clk
                self.world_validator.validate(doc)
                validate_world(doc, require_sim_phase1=False)
                self.assert_world_semantic_invalid(doc, require_sim_phase1=True)


class SkillCatalogTests(_SchemaTestBase):
    def clone_catalog(self, path: tuple | None = None, value: object = None) -> dict:
        doc = copy.deepcopy(self.catalog_golden)
        if path is not None:
            _set_path(doc, path, value)
        return doc

    def assert_catalog_semantic_invalid(self, doc: dict) -> None:
        self.catalog_validator.validate(doc)
        with self.assertRaises(ValueError):
            validate_catalog(doc)

    def test_golden(self) -> None:
        self.assertEqual(canonical_sha256(self.catalog_golden), REFERENCE_DIGESTS["catalog_welding"])
        self.catalog_validator.validate(self.catalog_golden)
        validate_catalog(self.catalog_golden)
        self.assertEqual((self.catalog_golden["catalog_id"], self.catalog_golden["revision"],
                          [s["skill_id"] for s in self.catalog_golden["skills"]]),
                         ("welding_mvp", 1, ["SelectSeam", "MoveToApprovedPose", "FollowSeam"]))

    def test_shape_versions_and_policy(self) -> None:
        for path, bad, vname in (
            (("schema_version",), "skill-catalog/2.0", "const"), (("skills", 0, "version"), "2.0", "const"),
            (("skills", 0, "preview_required"), False, "const"), (("skills", 0, "recovery_policy"), "RETRY", "const"),
            (("skills", 0, "skill_id"), "LocateWorkpiece", "enum"), (("skills", 0, "input_schema"), "RawArgs", "enum"),
            (("skills", 0, "output_schema"), "RawOut", "enum"), (("skills", 0, "required_capabilities"), [], "minItems"),
            (("skills", 0, "required_capabilities"), ["SEMANTIC_WORLD", "SEMANTIC_WORLD"], "uniqueItems"),
            (("skills", 0, "resource_footprint"), ["HW_ARM"], "enum"),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_schema_invalid(self.clone_catalog(path, bad), vname, validator=self.catalog_validator)
        for path in ((), ("skills", 0)):
            doc = self.clone_catalog()
            cur = doc if not path else doc["skills"][0]
            for req in list(cur.keys()):
                d2 = self.clone_catalog()
                del (d2 if not path else d2["skills"][0])[req]
                self.assert_schema_invalid(d2, "required", validator=self.catalog_validator)
            cur["extra"] = 1
            self.assert_schema_invalid(doc, "additionalProperties", validator=self.catalog_validator)

    def test_ids_and_revision(self) -> None:
        ok = self.clone_catalog(("revision",), UINT64_MAX)
        self.catalog_validator.validate(ok); validate_catalog(ok)
        for bad, vname in ((0, "minimum"), (-1, "minimum"), (UINT64_MAX + 1, "maximum"), (True, "type"), (1.5, "type")):
            self.assert_schema_invalid(self.clone_catalog(("revision",), bad), vname, "revision", self.catalog_validator)
        self.assert_catalog_semantic_invalid(self.clone_catalog(("revision",), 1.0))
        self.assert_schema_invalid(self.clone_catalog(("catalog_id",), "bad id"), "pattern", "catalog_id", self.catalog_validator)
        with self.assertRaises(ValueError):
            validate_catalog(self.clone_catalog(("catalog_id",), "welding_mvp\n"))
        self.assert_catalog_semantic_invalid(self.clone_catalog(("catalog_id",), "COM1"))

    def test_timeout_bounds(self) -> None:
        for ok_t in (1, 60000):
            doc = self.clone_catalog(("skills", 0, "timeout_ms"), ok_t)
            self.catalog_validator.validate(doc); validate_catalog(doc)
        for bad, vname in ((0, "minimum"), (-5, "minimum"), (60001, "maximum"), (True, "type"), (10.5, "type")):
            self.assert_schema_invalid(self.clone_catalog(("skills", 0, "timeout_ms"), bad), vname, "timeout_ms", self.catalog_validator)
        self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", 0, "timeout_ms"), 1000.0))

    def test_skill_cardinality_and_uniqueness(self) -> None:
        d2 = self.clone_catalog(); d2["skills"].pop()
        self.assert_schema_invalid(d2, "minItems", "skills", self.catalog_validator)
        d4 = self.clone_catalog(); d4["skills"].append(copy.deepcopy(d4["skills"][0]))
        self.assert_schema_invalid(d4, "maxItems", "skills", self.catalog_validator)
        dup = self.clone_catalog(); dup["skills"][2] = copy.deepcopy(dup["skills"][0])
        self.assert_catalog_semantic_invalid(dup)

    def test_fixed_mapping(self) -> None:
        enums = {
            "required_capabilities": ("SEMANTIC_WORLD", "CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"),
            "resource_footprint": ("WORLD_READ", "SIM_ARM_EXCLUSIVE", "SIM_WELD_PROCESS_EXCLUSIVE"),
            "preconditions": ("WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED", "POSE_APPROVED", "SEAM_SELECTED", "AT_SEAM_ENTRY"),
            "expected_effects": ("SEAM_BOUND", "POSE_REACHED", "SEAM_TRACE_GENERATED"),
        }
        in_alt = ("MovePoseArgs", "FollowSeamArgs", "SelectSeamArgs")
        out_alt = ("PoseResult", "SeamTrace", "SeamBinding")
        for idx, skill in enumerate(self.catalog_golden["skills"]):
            with self.subTest(skill=skill["skill_id"], mut="io"):
                self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", idx, "input_schema"), in_alt[idx]))
                self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", idx, "output_schema"), out_alt[idx]))
            for field, all_vals in enums.items():
                cur = list(skill[field])
                if len(cur) > 1:
                    with self.subTest(skill=skill["skill_id"], field=field, mut="subset"):
                        self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", idx, field), cur[:-1]))
                extra = next((v for v in all_vals if v not in cur), None)
                if extra is not None:
                    with self.subTest(skill=skill["skill_id"], field=field, mut="superset"):
                        self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", idx, field), cur + [extra]))
                    with self.subTest(skill=skill["skill_id"], field=field, mut="substitution"):
                        self.assert_catalog_semantic_invalid(self.clone_catalog(("skills", idx, field), cur[:-1] + [extra]))


class SemanticFlowTests(_SchemaTestBase):
    def clone_flow(self, path: tuple | None = None, value: object = None) -> dict:
        doc = copy.deepcopy(self.flow_golden)
        if path is not None:
            _set_path(doc, path, value)
        return doc

    def _build_multi(self, n_groups: int) -> tuple[dict, dict]:
        world = self.clone_world()
        world["seams"] = [
            {"seam_id": f"S{i}", "workpiece_id": "part_A", "frame_id": "wp_b22", "path_ref": f"path_S{i}_v1",
             "entry_pose_ref": f"S{i}_entry", "exit_pose_ref": f"S{i}_exit", "approved_recipe_ids": ["mig_steel"]}
            for i in range(1, n_groups + 1)
        ]
        flow = self.clone_flow()
        flow["nodes"] = [
            node for i in range(1, n_groups + 1) for node in (
                {"node_id": f"g{i}_1", "skill_id": "SelectSeam", "version": "1.0",
                 "args": {"workpiece_ref": "part_A", "seam_ref": f"S{i}", "recipe_ref": "mig_steel"}},
                {"node_id": f"g{i}_2", "skill_id": "MoveToApprovedPose", "version": "1.0", "args": {"pose_ref": f"S{i}_entry"}},
                {"node_id": f"g{i}_3", "skill_id": "FollowSeam", "version": "1.0", "args": {"seam_ref": f"S{i}"}},
                {"node_id": f"g{i}_4", "skill_id": "MoveToApprovedPose", "version": "1.0", "args": {"pose_ref": f"S{i}_exit"}},
            )
        ]
        return world, flow

    def assert_node_oneof_invalid(self, doc: dict, idx: int, sub_validator: str, *,
                                  branch_idx: int | None = None, path_tail: object | None = None) -> None:
        errs = [e for e in self.flow_validator.iter_errors(doc) if e.validator == "oneOf" and list(e.absolute_path) == ["nodes", idx]]
        self.assertTrue(errs, f"Expected oneOf error at nodes[{idx}]")
        matched = [
            sub for sub in errs[0].context
            if sub.validator == sub_validator
            and (branch_idx is None or list(sub.schema_path)[:1] == [branch_idx])
            and (path_tail is None or list(sub.absolute_path)[-1:] == [path_tail])
        ]
        self.assertTrue(matched, f"Expected ({sub_validator}, branch={branch_idx}, tail={path_tail}), got "
                        f"{[(s.validator, list(s.schema_path)[:2], list(s.absolute_path)) for s in errs[0].context]}")

    def assert_flow_semantic_invalid(self, flow: dict, world: dict | None = None, catalog: dict | None = None) -> None:
        self.flow_validator.validate(flow)
        with self.assertRaises(ValueError):
            validate_flow(flow, world or self.world_golden, catalog or self.catalog_golden)

    def test_golden(self) -> None:
        self.assertEqual(canonical_sha256(self.flow_golden), REFERENCE_DIGESTS["flow_b22"])
        self.flow_validator.validate(self.flow_golden)
        validate_flow(self.flow_golden, self.world_golden, self.catalog_golden)

    def test_versions_skills_and_args(self) -> None:
        self.assert_schema_invalid(self.clone_flow(("schema_version",), "semantic-skill-flow/2.0"), "const", "schema_version", self.flow_validator)
        self.assert_node_oneof_invalid(self.clone_flow(("nodes", 0, "version"), "2.0"), 0, "const", branch_idx=0, path_tail="version")
        self.assert_node_oneof_invalid(self.clone_flow(("nodes", 0, "skill_id"), "InspectBead"), 0, "const", branch_idx=0, path_tail="skill_id")
        self.assert_node_oneof_invalid(self.clone_flow(("nodes", 1, "args"), {"seam_ref": "S1"}), 1, "required", branch_idx=1, path_tail="args")
        d_miss = self.clone_flow(); del d_miss["nodes"][0]["args"]["recipe_ref"]
        self.assert_node_oneof_invalid(d_miss, 0, "required", branch_idx=0, path_tail="args")

    def test_forbidden_fields(self) -> None:
        bool_keys = {"auto_start", "dry_run", "avoid_clamp", "use_rtcp", "bypass_safety", "preview_3d_confirmed", "relative_motion"}
        arr_keys = {"target_q_rad", "target_q_deg", "ext_q_rad", "target_xyz_rpy_mm_rad", "aux_xyz_rpy_mm_rad", "half_extents_mm"}
        str_keys = {"type", "recipe_id", "program_id", "module_name", "mastership_token", "user_role", "execution_backend", "ipc_type"}
        node_branches = (0, 1, 2, 1)
        for key in FORBIDDEN_LLM_FIELDS:
            val: object = True if key in bool_keys else ([0] * 6 if key in arr_keys else ("x" if key in str_keys else 1))
            with self.subTest(key=key):
                d_root = self.clone_flow(); d_root[key] = val
                self.assert_schema_invalid(d_root, "additionalProperties", validator=self.flow_validator)
                for idx, b_idx in enumerate(node_branches):
                    d_node = self.clone_flow(); d_node["nodes"][idx][key] = val
                    self.assert_node_oneof_invalid(d_node, idx, "additionalProperties", branch_idx=b_idx, path_tail=idx)
                    d_arg = self.clone_flow(); d_arg["nodes"][idx]["args"][key] = val
                    self.assert_node_oneof_invalid(d_arg, idx, "additionalProperties", branch_idx=b_idx, path_tail="args")

    def test_node_ids(self) -> None:
        for ok_nid in ("a", "A" + "9_" * 11 + "z"):
            doc = self.clone_flow(("nodes", 0, "node_id"), ok_nid)
            self.flow_validator.validate(doc); validate_flow(doc, self.world_golden, self.catalog_golden)
        for bad_nid in ("", "1s", "_s", "a-b", "a" * 25, "nội"):
            with self.subTest(bad_nid=bad_nid):
                self.assert_node_oneof_invalid(self.clone_flow(("nodes", 0, "node_id"), bad_nid), 0, "pattern")
        with self.assertRaises(ValueError):
            validate_flow(self.clone_flow(("nodes", 0, "node_id"), "s1\n"), self.world_golden, self.catalog_golden)
        self.assert_flow_semantic_invalid(self.clone_flow(("nodes", 0, "node_id"), "CON"))
        self.assert_flow_semantic_invalid(self.clone_flow(("nodes", 1, "node_id"), "s1"))
        w2, f2 = self._build_multi(2)
        f2["nodes"][4]["node_id"] = f2["nodes"][0]["node_id"]
        self.assert_flow_semantic_invalid(f2, w2)

    def test_node_counts_and_eight_groups(self) -> None:
        for n_grp in (1, 2, 8):
            w, f = self._build_multi(n_grp)
            self.world_validator.validate(w); self.flow_validator.validate(f); validate_flow(f, w, self.catalog_golden)
        self.assert_schema_invalid(self.clone_flow(("nodes",), self.flow_golden["nodes"][:3]), "minItems", "nodes", self.flow_validator)
        w9, f9 = self._build_multi(9)
        self.assert_schema_invalid(f9, "maxItems", "nodes", self.flow_validator)
        w8, f8 = self._build_multi(8)
        for bad_len in (5, 6, 7, 31):
            with self.subTest(bad_len=bad_len):
                self.assert_flow_semantic_invalid(self.clone_flow(("nodes",), f8["nodes"][:bad_len]), w8)

    def test_world_catalog_binding(self) -> None:
        w, c, f = self.clone_world(), copy.deepcopy(self.catalog_golden), self.clone_flow()
        w["revision"] = w["snapshot"]["scene_revision"] = f["world_revision"] = UINT64_MAX
        c["revision"] = f["catalog_revision"] = UINT64_MAX
        self.flow_validator.validate(f); validate_flow(f, w, c)
        for path, bad in ((("world_id",), "other_cell"), (("world_revision",), 43), (("world_revision",), 42.0),
                          (("catalog_id",), "other_cat"), (("catalog_revision",), 2), (("catalog_revision",), 1.0)):
            with self.subTest(path=path, bad=bad):
                self.assert_flow_semantic_invalid(self.clone_flow(path, bad))
        hi_a, hi_b = 1 << 53, (1 << 53) + 1
        w_hi = self.clone_world(); w_hi["revision"] = w_hi["snapshot"]["scene_revision"] = hi_a
        self.assert_flow_semantic_invalid(self.clone_flow(("world_revision",), hi_b), world=w_hi)
        c_hi = copy.deepcopy(self.catalog_golden); c_hi["revision"] = hi_a
        self.assert_flow_semantic_invalid(self.clone_flow(("catalog_revision",), hi_b), catalog=c_hi)
        bad_cat = copy.deepcopy(self.catalog_golden)
        bad_cat["skills"][2]["preconditions"] = ["SEAM_SELECTED", "RECIPE_APPROVED"]
        self.catalog_validator.validate(bad_cat)
        self.assert_flow_semantic_invalid(self.clone_flow(), catalog=bad_cat)
        non_sim = self.clone_world(("world_kind",), "static")
        non_sim["provenance"]["source"], non_sim["provenance"]["clock_domain"] = "CAD", "MONOTONIC"
        self.assert_flow_semantic_invalid(self.clone_flow(), world=non_sim)

    def test_group_order_and_completeness(self) -> None:
        swapped_order = self.clone_flow()
        swapped_order["nodes"][1], swapped_order["nodes"][2] = swapped_order["nodes"][2], swapped_order["nodes"][1]
        self.assert_flow_semantic_invalid(swapped_order)
        swapped_head = self.clone_flow()
        swapped_head["nodes"][0], swapped_head["nodes"][1] = swapped_head["nodes"][1], swapped_head["nodes"][0]
        self.assert_flow_semantic_invalid(swapped_head)

    def test_seam_recipe_and_poses(self) -> None:
        w2, _ = self._build_multi(2)
        w2["seams"][0]["approved_recipe_ids"] = ["mig_steel", "mig_steel_alt"]
        w2["seams"][1]["approved_recipe_ids"] = ["mig_alu"]
        w2["snapshot"]["obstacles"].append(
            {"obstacle_id": "obb_part_B", "frame_id": "wp_b22", "kind": "workpiece",
             "center_mm": [80, 0, -10], "half_extents_mm": [20, 20, 8], "quat_wxyz": [1, 0, 0, 0]})
        w2["workpieces"].append({"object_id": "part_B", "frame_id": "wp_b22", "obstacle_id": "obb_part_B"})
        self.world_validator.validate(w2); validate_world(w2, require_sim_phase1=True)
        alt_ok = self.clone_flow(("nodes", 0, "args", "recipe_ref"), "mig_steel_alt")
        self.flow_validator.validate(alt_ok); validate_flow(alt_ok, w2, self.catalog_golden)
        for path, bad in (
            (("nodes", 0, "args", "workpiece_ref"), "part_B"), (("nodes", 0, "args", "seam_ref"), "S9"),
            (("nodes", 0, "args", "recipe_ref"), "mig_alu"), (("nodes", 0, "args", "recipe_ref"), "mig_steel_default"),
            (("nodes", 1, "args", "pose_ref"), "S2_entry"), (("nodes", 1, "args", "pose_ref"), "S1_exit"),
            (("nodes", 2, "args", "seam_ref"), "S2"), (("nodes", 3, "args", "pose_ref"), "S2_exit"),
            (("nodes", 3, "args", "pose_ref"), "S1_entry"),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_flow_semantic_invalid(self.clone_flow(path, bad), world=w2)
        full_swap = self.clone_flow()
        full_swap["nodes"][1]["args"]["pose_ref"], full_swap["nodes"][3]["args"]["pose_ref"] = "S1_exit", "S1_entry"
        self.assert_flow_semantic_invalid(full_swap, world=w2)

    def test_single_workpiece_and_no_repeat(self) -> None:
        w2, f2 = self._build_multi(2)
        f2["nodes"][4]["args"]["seam_ref"] = f2["nodes"][6]["args"]["seam_ref"] = "S1"
        f2["nodes"][5]["args"]["pose_ref"], f2["nodes"][7]["args"]["pose_ref"] = "S1_entry", "S1_exit"
        self.assert_flow_semantic_invalid(f2, w2)
        w_two, f_two = self._build_multi(2)
        w_two["snapshot"]["obstacles"].append(
            {"obstacle_id": "obb_part_B", "frame_id": "wp_b22", "kind": "workpiece",
             "center_mm": [80, 0, -10], "half_extents_mm": [20, 20, 8], "quat_wxyz": [1, 0, 0, 0]})
        w_two["workpieces"].append({"object_id": "part_B", "frame_id": "wp_b22", "obstacle_id": "obb_part_B"})
        w_two["seams"][1]["workpiece_id"] = "part_B"
        f_two["nodes"][4]["args"]["workpiece_ref"] = "part_B"
        self.world_validator.validate(w_two); validate_world(w_two, require_sim_phase1=True)
        self.assert_flow_semantic_invalid(f_two, w_two)


class DiagnosticTests(_SchemaTestBase):
    def clone_diag(self, path: tuple | None = None, value: object = None, *, collision: bool = False) -> dict:
        doc = copy.deepcopy(self.diag_collision_golden if collision else self.diag_pass_golden)
        if path is not None:
            _set_path(doc, path, value)
        return doc

    def assert_diag_semantic_invalid(self, doc: dict, **kwargs: bool) -> None:
        self.diag_validator.validate(doc)
        with self.assertRaises(ValueError):
            validate_diagnostic(doc, **kwargs)

    def test_golden_pass(self) -> None:
        self.assertEqual(canonical_sha256(self.diag_pass_golden), REFERENCE_DIGESTS["diag_pass"])
        self.diag_validator.validate(self.diag_pass_golden)
        validate_diagnostic(self.diag_pass_golden, require_pass=True)
        self.assertEqual((self.diag_pass_golden["operation_id"], self.diag_pass_golden["world_id"],
                          self.diag_pass_golden["world_revision"], self.diag_pass_golden["result"]),
                         ("op_b22_0001", "cell_b22_sim", 42, "PASS"))

    def test_golden_collision(self) -> None:
        self.assertEqual(canonical_sha256(self.diag_collision_golden), REFERENCE_DIGESTS["diag_collision"])
        self.diag_validator.validate(self.diag_collision_golden)
        validate_diagnostic(self.diag_collision_golden)
        self.assertEqual((self.diag_collision_golden["failed_stage"], self.diag_collision_golden["collision"]["obstacle_id"],
                          self.diag_collision_golden["collision"]["min_clearance_mm"], self.diag_collision_golden["source"]["native_node_id"]),
                         ("P4_COLLISION", "obb_clamp_C", -3.2, "s3_001"))

    def test_required_and_closed(self) -> None:
        for path in ((), ("source",), ("checks",), ("collision",), ("workspace_zone",),
                     ("t1_velocity",), ("shield",), ("envelope",)):
            doc = self.clone_diag()
            cur = doc
            for k in path:
                cur = cur[k]
            for req in list(cur.keys()):
                d2 = self.clone_diag()
                c2 = d2
                for k in path:
                    c2 = c2[k]
                del c2[req]
                self.assert_schema_invalid(d2, "required", validator=self.diag_validator)
            cur["unexpected"] = 1
            self.assert_schema_invalid(doc, "additionalProperties", validator=self.diag_validator)

    def test_version_enums_and_bounds(self) -> None:
        for path, bad, vname in (
            (("schema_version",), "preview-diagnostic/2.0", "const"), (("result",), "OK", "enum"),
            (("failed_stage",), "P9_OTHER", "enum"), (("checks", "ik"), "SKIPPED", "enum"),
            (("collision", "verdict"), "UNKNOWN", "enum"), (("collision", "clearance_scope"), "PARTIAL", "enum"),
            (("workspace_zone", "zone_id"), -1, "minimum"), (("workspace_zone", "zone_id"), 256, "maximum"),
            (("workspace_zone", "axis_index"), -1, "minimum"), (("workspace_zone", "axis_index"), 11, "maximum"),
            (("workspace_zone", "violating_step"), -1, "minimum"), (("t1_velocity", "limit_mm_s"), 300, "const"),
            (("t1_velocity", "max_observed_mm_s"), -0.1, "minimum"), (("shield", "verdict"), "ALLOW", "enum"),
            (("shield", "violation_code"), -1, "minimum"), (("shield", "violation_code"), 65536, "maximum"),
            (("shield", "reason"), "x" * 97, "maxLength"), (("envelope", "corners_checked"), -1, "minimum"),
            (("envelope", "corners_checked"), 65, "maximum"), (("envelope", "failed_corner_index"), -2, "minimum"),
            (("envelope", "failed_corner_index"), 64, "maximum"), (("repairable",), "no", "type"),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_schema_invalid(self.clone_diag(path, bad), vname, validator=self.diag_validator)

    def test_ids_and_revision(self) -> None:
        for val in (1, (1 << 53) + 1, UINT64_MAX):
            doc = self.clone_diag(("world_revision",), val)
            self.diag_validator.validate(doc); validate_diagnostic(doc, require_pass=True)
        for bad, vname in ((0, "minimum"), (-1, "minimum"), (UINT64_MAX + 1, "maximum"), (True, "type"), (1.5, "type")):
            self.assert_schema_invalid(self.clone_diag(("world_revision",), bad), vname, "world_revision", self.diag_validator)
        for path in (("operation_id",), ("world_id",), ("source", "semantic_node_id"),
                     ("source", "native_node_id"), ("collision", "obstacle_id"), ("visual_trace_ref",)):
            with self.subTest(dos_path=path):
                self.assert_diag_semantic_invalid(self.clone_diag(path, "AuX", collision=True))
            with self.subTest(nl_path=path):
                with self.assertRaises(ValueError):
                    validate_diagnostic(self.clone_diag(path, "id_ok\n", collision=True))

    def test_hashes_and_code(self) -> None:
        for bad in ("a" * 63, "a" * 65, "A" * 64, "g" * 64):
            self.assert_schema_invalid(self.clone_diag(("draft_sha256",), bad), "pattern", "draft_sha256", self.diag_validator)
            self.assert_schema_invalid(self.clone_diag(("preview_hash",), bad), "oneOf", "preview_hash", self.diag_validator)
        with self.assertRaises(ValueError):
            validate_diagnostic(self.clone_diag(("draft_sha256",), ("a" * 64) + "\n"))
        with self.assertRaises(ValueError):
            validate_diagnostic(self.clone_diag(("preview_hash",), ("b" * 64) + "\n"))
        for ok_code in ("A", "A" * 96, "PREVIEW_PASS_01"):
            doc = self.clone_diag(("diagnostic_code",), ok_code)
            self.diag_validator.validate(doc); validate_diagnostic(doc, require_pass=True)
        for bad_code in ("", "A" * 97, "lower_case", "BAD-CODE"):
            self.assert_schema_invalid(self.clone_diag(("diagnostic_code",), bad_code), "pattern", "diagnostic_code", self.diag_validator)
        with self.assertRaises(ValueError):
            validate_diagnostic(self.clone_diag(("diagnostic_code",), "PREVIEW_PASS\n"))

    def test_exact_integers(self) -> None:
        int_paths = (
            (("world_revision",), 42.0), (("source", "sample_index"), 1.0), (("collision", "link_index"), 2.0),
            (("workspace_zone", "zone_id"), 1.0), (("workspace_zone", "axis_index"), 0.0),
            (("workspace_zone", "violating_step"), 5.0), (("t1_velocity", "limit_mm_s"), 250.0),
            (("shield", "violation_code"), 7.0), (("envelope", "corners_checked"), 0.0), (("envelope", "failed_corner_index"), -1.0),
        )
        for path, flt_val in int_paths:
            with self.subTest(path=path, kind="bool"):
                self.assert_schema_invalid(self.clone_diag(path, True, collision=True), "type" if path != ("t1_velocity", "limit_mm_s") else "const", validator=self.diag_validator)
                with self.assertRaises(ValueError):
                    validate_diagnostic(self.clone_diag(path, True, collision=True))
            with self.subTest(path=path, kind="integral_float"):
                self.assert_diag_semantic_invalid(self.clone_diag(path, flt_val, collision=True))
        with self.assertRaises(ValueError):
            validate_diagnostic(self.clone_diag(("source", "sample_index"), UINT64_MAX + 1, collision=True))

    def test_finite_numbers(self) -> None:
        for path in (("collision", "min_clearance_mm"), ("t1_velocity", "max_observed_mm_s")):
            self.assert_schema_invalid(self.clone_diag(path, True), "type", validator=self.diag_validator)
            self.assert_diag_semantic_invalid(self.clone_diag(path, 10**309, collision=True))
            for bad in (math.nan, math.inf, -math.inf):
                with self.subTest(path=path, bad=bad), self.assertRaises(ValueError):
                    validate_diagnostic(self.clone_diag(path, bad, collision=True))

    def test_clearance_matrix(self) -> None:
        ok_zero = self.clone_diag(("collision", "min_clearance_mm"), 0.0)
        self.diag_validator.validate(ok_zero); validate_diagnostic(ok_zero, require_pass=True)
        self.assert_diag_semantic_invalid(self.clone_diag(("collision", "min_clearance_mm"), -3.2))
        self.assert_diag_semantic_invalid(self.clone_diag(("collision", "min_clearance_mm"), -0.001))
        ok_notrun = self.clone_diag(("collision", "verdict"), "NOT_RUN", collision=True)
        ok_notrun["diagnostic_code"], ok_notrun["checks"]["collision"] = "WORLD_REQUIRED", "NOT_RUN"
        ok_notrun["collision"]["clearance_scope"], ok_notrun["collision"]["min_clearance_mm"] = "NOT_COMPUTED", None
        self.diag_validator.validate(ok_notrun); validate_diagnostic(ok_notrun)
        for name, verdict, scope, mc in (
            ("clear_prefix", "CLEAR", "CHECKED_PREFIX", 5.0), ("clear_notcomp", "CLEAR", "NOT_COMPUTED", None),
            ("clear_null", "CLEAR", "FULL_TRAJECTORY", None), ("clear_neg", "CLEAR", "FULL_TRAJECTORY", -1.0),
            ("notrun_prefix", "NOT_RUN", "CHECKED_PREFIX", 1.0), ("notrun_zero", "NOT_RUN", "NOT_COMPUTED", 0.0),
            ("obb_notcomp_null", "OBB_COLLISION", "NOT_COMPUTED", None),
            ("obb_full_neg", "OBB_COLLISION", "FULL_TRAJECTORY", -3.2),
            ("obb_zero", "OBB_COLLISION", "CHECKED_PREFIX", 0.0),
            ("self_pos", "SELF_COLLISION", "CHECKED_PREFIX", 12.5),
            ("floor_full_neg", "FLOOR_COLLISION", "FULL_TRAJECTORY", -3.2),
            ("notcomp_zero", "SCENE_STALE", "NOT_COMPUTED", 0.0), ("notcomp_1e9", "SCENE_STALE", "NOT_COMPUTED", 1.0e9),
            ("stale_prefix_neg", "SCENE_STALE", "CHECKED_PREFIX", -3.2), ("stale_prefix_zero", "SCENE_STALE", "CHECKED_PREFIX", 0.0),
            ("parse_prefix_neg", "SCENE_PARSE_ERROR", "CHECKED_PREFIX", -3.2), ("parse_prefix_zero", "SCENE_PARSE_ERROR", "CHECKED_PREFIX", 0.0),
            ("full_1e9", "CLEAR", "FULL_TRAJECTORY", 1.0e9),
            ("prefix_null", "OBB_COLLISION", "CHECKED_PREFIX", None),
            ("prefix_1e9", "OBB_COLLISION", "CHECKED_PREFIX", 1.0e9),
            ("prefix_neg_1e9", "OBB_COLLISION", "CHECKED_PREFIX", -1.0e9),
        ):
            with self.subTest(case=name):
                doc = self.clone_diag(collision=True)
                doc["collision"]["verdict"], doc["collision"]["clearance_scope"], doc["collision"]["min_clearance_mm"] = verdict, scope, mc
                self.assert_diag_semantic_invalid(doc)
        bad_chk = self.clone_diag(("checks", "collision"), "PASS", collision=True)
        self.assert_diag_semantic_invalid(bad_chk)
        for v_uncomp in ("SCENE_PARSE_ERROR", "SCENE_STALE"):
            ok_uncomp = self.clone_diag(("collision", "verdict"), v_uncomp, collision=True)
            ok_uncomp["collision"]["clearance_scope"], ok_uncomp["collision"]["min_clearance_mm"] = "NOT_COMPUTED", None
            self.diag_validator.validate(ok_uncomp); validate_diagnostic(ok_uncomp)

    def test_all_eight_checks(self) -> None:
        for key in sorted(MANDATORY_CHECK_KEYS):
            for bad in ("FAIL", "NOT_RUN", "UNAVAILABLE"):
                with self.subTest(check=key, bad=bad):
                    self.assert_diag_semantic_invalid(self.clone_diag(("checks", key), bad))
        sing_rej = self.clone_diag(collision=True)
        sing_rej["diagnostic_code"], sing_rej["shield"]["verdict"], sing_rej["shield"]["violation_code"] = "SAFETY_SHIELD_REJECTED", "REJECT", 5
        sing_rej["checks"]["singularity"], sing_rej["checks"]["shield"] = "PASS", "PASS"
        self.assert_diag_semantic_invalid(sing_rej)
        sing_rej["checks"]["shield"] = "FAIL"
        self.assert_diag_semantic_invalid(sing_rej)
        for code, bad_chk in (("SUBMIT_IO_CONFLICT", "submit_io"), ("START_Q_OUT_OF_LIMITS", "ik"),
                              ("CART_IK_UNREACHABLE", "reachability"), ("T1_TCP_SPEED_EXCEEDED", "t1_velocity"),
                              ("WORKSPACE_ZONE_REJECTED", "workspace_zones")):
            with self.subTest(code=code, bad_chk=bad_chk):
                doc = self.clone_diag(("diagnostic_code",), code, collision=True)
                doc["checks"][bad_chk] = "PASS"
                self.assert_diag_semantic_invalid(doc)

    def test_pass_stage_collision_shield_hash(self) -> None:
        for path, bad in (
            (("failed_stage",), "P4_COLLISION"), (("collision", "verdict"), "OBB_COLLISION"),
            (("shield", "verdict"), "CLAMP"), (("shield", "verdict"), "REJECT"),
            (("shield", "verdict"), "NOT_RUN"), (("shield", "violation_code"), 5),
            (("shield", "violation_code"), 8), (("shield", "violation_code"), 10),
            (("shield", "reason"), "ESTOP_ACTIVE"), (("preview_hash",), None),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_diag_semantic_invalid(self.clone_diag(path, bad))
        for code in sorted(KNOWN_FAILURE_DIAGNOSTIC_CODES):
            with self.subTest(fail_code=code):
                self.assert_diag_semantic_invalid(self.clone_diag(("diagnostic_code",), code))

    def test_envelope_and_t1(self) -> None:
        for ok_spd in (0, 250):
            doc = self.clone_diag(("t1_velocity", "max_observed_mm_s"), ok_spd)
            self.diag_validator.validate(doc); validate_diagnostic(doc, require_pass=True)
        for path, bad in (
            (("envelope", "nominal_checked"), False), (("envelope", "corners_checked"), 63),
            (("envelope", "failed_corner_index"), 0), (("envelope", "all_clear"), False),
            (("t1_velocity", "max_observed_mm_s"), None), (("t1_velocity", "max_observed_mm_s"), 250.01),
        ):
            with self.subTest(path=path, bad=bad):
                self.assert_diag_semantic_invalid(self.clone_diag(path, bad))

    def test_pass_iff_and_require_pass(self) -> None:
        for bad_res in ("REJECTED", "ERROR"):
            self.assert_diag_semantic_invalid(self.clone_diag(("result",), bad_res))
        err_doc = self.clone_diag(("result",), "ERROR", collision=True)
        err_doc["failed_stage"], err_doc["diagnostic_code"] = "WORLD_VALIDATION", "WORLD_REQUIRED"
        self.diag_validator.validate(err_doc); validate_diagnostic(err_doc)
        self.assert_diag_semantic_invalid(self.clone_diag(collision=True), require_pass=True)
        self.assert_diag_semantic_invalid(err_doc, require_pass=True)

    def test_llm_projection(self) -> None:
        self.assert_diag_semantic_invalid(self.clone_diag(), for_llm_projection=True)
        self.assert_diag_semantic_invalid(self.clone_diag(collision=True), for_llm_projection=True)
        for is_col in (False, True):
            doc = self.clone_diag(("visual_trace_ref",), None, collision=is_col)
            self.diag_validator.validate(doc); validate_diagnostic(doc, for_llm_projection=True)
        omitted = self.clone_diag(); del omitted["visual_trace_ref"]
        self.assert_schema_invalid(omitted, "required", validator=self.diag_validator)


def main() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if result.testsRun <= 0 or result.skipped or not result.wasSuccessful():
        print(f"TEACHING_SCHEMA_TESTS: FAIL (run={result.testsRun}, skipped={len(result.skipped)})")
        return 1
    print(f"TEACHING_SCHEMA_TESTS: PASS ({result.testsRun}/{result.testsRun}, skipped=0)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
