#!/usr/bin/env python3
"""Offline Draft 2020-12 & semantic conformance tests for R3B-W1-CS02 OLP IPC schemas (G-06, 06-D/E, D20)."""
from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import unittest
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator
from referencing import Registry, Resource
from referencing.exceptions import NoSuchResource
from referencing.jsonschema import DRAFT202012

REPO_ROOT = Path(__file__).resolve().parent.parent
_CELL_ENV = (os.environ.get("GRC_CELL_SCHEMAS_DIR") or "").strip()
_IPC_ENV = (os.environ.get("GRC_IPC_SCHEMAS_DIR") or "").strip()
_DEFAULT_IPC_DIR = Path(_CELL_ENV).resolve().parent.parent / "ipc" if _CELL_ENV else REPO_ROOT / "schemas" / "ipc"
IPC_SCHEMA_DIR = Path(_IPC_ENV) if _IPC_ENV else _DEFAULT_IPC_DIR

MAX_INT53_EXACT = 9007199254740992
HEX64_A = "a" * 64
HEX64_B = "b" * 64
HEX64_C = "c" * 64
WEAVE_PATTERNS_7 = ("NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT")
RECEIPT_STATUSES_4 = ("COMMITTED", "COMMITTED_AUDIT_DEGRADED", "SUPERSEDED", "STALE")
CALIBRATION_KINDS_7 = (
    "TCP_XYZ_4PT",
    "TCP_ABC_ORIENT",
    "BASE_4PT",
    "HAND_EYE_AX_XB",
    "LASER_PLANE_EXTRINSICS",
    "SYNC_DELAY",
    "POSITIONER_BENCH_FRAME",
)

IPC_SCHEMA_MANIFEST: dict[str, tuple[str, str, str]] = {
    "urn:grc:ipc:active-cell-snapshot:1.0": (
        "active-cell-snapshot-1.0.schema.json",
        "robotcontroller.active_cell_snapshot/1",
        "eb67bc30f5a56958a21c522e66ab055d1274c52f3d7ebf9fe925eb21c905ce80",
    ),
    "urn:grc:ipc:stage-prepare:1.0": (
        "stage-prepare-1.0.schema.json",
        "robotcontroller.stage_prepare/1",
        "073bdc5d4e20a18b5072938479c10852a5324629e90d0e35b1a48f72f003e14b",
    ),
    "urn:grc:ipc:stage-commit:1.0": (
        "stage-commit-1.0.schema.json",
        "robotcontroller.stage_commit/1",
        "6934c406ce1ad0c5823e3f31b0c5591941ebed53a840e3c6343e30899195454f",
    ),
    "urn:grc:ipc:stage-receipt:1.0": (
        "stage-receipt-1.0.schema.json",
        "robotcontroller.stage_receipt/1",
        "c34c7c341a25e6363ca40b721fee9f4a104c08da88807ebcc36f11b9c0fefaf9",
    ),
    "urn:grc:ipc:calibration-publish:1.0": (
        "calibration-publish-1.0.schema.json",
        "robotcontroller.calibration_publish/1",
        "f5aa924d6f96070e214e149f3ad74565f0a429a956d3062e0a1e0dc84dc3668c",
    ),
}


def canonical_sha256(obj: Any) -> str:
    return hashlib.sha256(
        json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")
    ).hexdigest()


def _no_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for k, v in pairs:
        if k in out:
            raise ValueError(f"Duplicate JSON key: {k!r}")
        out[k] = v
    return out


def _verify_parsed(val: Any) -> None:
    if isinstance(val, str):
        if "\x00" in val or any(0xD800 <= ord(c) <= 0xDFFF for c in val):
            raise ValueError("NUL or lone surrogate rejected")
    elif type(val) is int:
        if abs(val) > MAX_INT53_EXACT:
            raise ValueError("Integer outside +/-2^53 rejected")
    elif type(val) is float:
        if not math.isfinite(val) or abs(val) > float(MAX_INT53_EXACT):
            raise ValueError("Non-finite or >2^53 float rejected")
    elif isinstance(val, dict):
        for k, v in val.items():
            _verify_parsed(k)
            _verify_parsed(v)
    elif isinstance(val, list):
        for item in val:
            _verify_parsed(item)


def strict_loads_file(path: Path) -> dict[str, Any]:
    raw = path.read_bytes()
    if not raw or not raw.strip() or raw.startswith(b"\xef\xbb\xbf") or b"\x00" in raw:
        raise ValueError(f"Invalid UTF-8/BOM/NUL in {path}")

    def _bad_const(tok: str) -> Any:
        raise ValueError(f"Non-finite constant: {tok}")

    obj = json.loads(raw.decode("utf-8", errors="strict"), object_pairs_hook=_no_duplicate_keys, parse_constant=_bad_const)
    _verify_parsed(obj)
    if not isinstance(obj, dict):
        raise ValueError(f"Schema root must be object in {path}")
    return obj


def load_ipc_validators() -> dict[str, Draft202012Validator]:
    def _deny_retrieve(uri: str) -> Resource:
        raise NoSuchResource(ref=uri)

    resources: list[tuple[str, Resource]] = []
    docs: dict[str, dict[str, Any]] = {}
    for urn, (fname, _, exp_sha) in IPC_SCHEMA_MANIFEST.items():
        fpath = IPC_SCHEMA_DIR / fname
        if not fpath.is_file():
            raise FileNotFoundError(f"Missing IPC schema: {fpath}")
        doc = strict_loads_file(fpath)
        got_sha = canonical_sha256(doc)
        if got_sha != exp_sha:
            raise ValueError(f"Canonical SHA-256 mismatch in {fname}: {got_sha} != {exp_sha}")
        if doc.get("$id") != urn:
            raise ValueError(f"$id mismatch in {fname}: {doc.get('$id')!r} != {urn!r}")
        Draft202012Validator.check_schema(doc)
        docs[urn] = doc
        resources.append((urn, Resource.from_contents(doc, default_specification=DRAFT202012)))
    reg = Registry(retrieve=_deny_retrieve).with_resources(resources)
    return {urn: Draft202012Validator(doc, registry=reg) for urn, doc in docs.items()}


def _valid_samples() -> dict[str, dict[str, Any]]:
    return {
        "urn:grc:ipc:active-cell-snapshot:1.0": {
            "schema": "robotcontroller.active_cell_snapshot/1",
            "ok": True,
            "controller_boot_id": "boot_20261218_0001",
            "telemetry_epoch": 7,
            "staging_revision": 27,
            "robot_config_revision": 19,
            "cell_id": "cell_cp01_fixed",
            "cell_revision": 15,
            "cell_digest": HEX64_A,
            "binding_key_sha256": "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e",
            "cell_context_sha256": HEX64_B,
            "robot_instance_id": "robot_A",
            "active_model_id": "yaskawa_ma2010",
            "motion_group_id": "group_A",
            "active_tcp_id": "torch-A",
            "tool_catalog_revision": 42,
            "tool_catalog_sha256": HEX64_C,
            "calibration_revision": 9,
            "calibration_digest": HEX64_A,
            "frame_revision": 4,
            "setup_revision": 5,
            "maintenance_revision": 31,
            "active_stage_receipt_id": "rcpt-20261218-0027",
            "active_job_id": "job-batch-001",
            "runner_state": "IDLE",
            "mastership_active": False,
            "mastership_client_kind": None,
            "hardware_validated": False,
            "live_arc_execution_authorized": False,
        },
        "urn:grc:ipc:stage-prepare:1.0": {
            "schema": "robotcontroller.stage_prepare/1",
            "request_id": "prep-20261218-0001",
            "producer_app_id": "weldstudio",
            "process_domain": "arc_welding",
            "controller_boot_id": "boot_20261218_0001",
            "expected_staging_revision": 27,
            "expected_binding_key_sha256": "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e",
            "expected_cell_context_sha256": HEX64_B,
            "execution_manifest_sha256": HEX64_A,
            "wire_payload_sha256": HEX64_C,
            "job_id": "job-batch-001",
            "weld_job_json": "{\"schema_version\":\"weld-job/0.1\"}",
            "embedded_recipe": {
                "recipe_id": "WPS-MAG-PB-01",
                "wire_feed_mm_min": 6500.0,
                "voltage_v": 21.5,
                "current_a": 185.0,
                "travel_speed_mm_s": 8.0,
                "preflow_ms": 300.0,
                "postflow_ms": 500.0,
                "crater_fill_ms": 200.0,
                "crater_wire_feed_mm_min": 4200.0,
                "crater_voltage_v": 19.0,
            },
            "embedded_weave": {
                "enabled": True,
                "pattern": "FIGURE8",
                "amplitude_mm": 1.5,
                "wavelength_mm": 4.0,
                "figure8_ratio": 0.5,
                "lateral_dir_base": [0.0, 1.0, 0.0],
                "dwell_left_ms": 50.0,
                "dwell_right_ms": 50.0,
                "weave_ownership": "controller_parametric",
            },
            "execution_intent": "DRY_RUN",
            "hardware_validated": False,
            "live_arc_execution_authorized": False,
        },
        "urn:grc:ipc:stage-commit:1.0": {
            "schema": "robotcontroller.stage_commit/1",
            "request_id": "commit-20261218-0001",
            "prepare_request_id": "prep-20261218-0001",
            "producer_app_id": "weldstudio",
            "process_domain": "arc_welding",
            "prepared_stage_id": "pstage-20261218-0001",
            "prepared_stage_digest": HEX64_A,
            "controller_boot_id": "boot_20261218_0001",
            "expected_staging_revision": 27,
            "expected_binding_key_sha256": "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e",
            "expected_cell_context_sha256": HEX64_B,
            "execution_manifest_sha256": HEX64_A,
            "expected_resolved_joint_path_digest": HEX64_B,
            "expected_motion_plan_digest": HEX64_C,
            "execution_intent": "DRY_RUN",
            "hardware_validated": False,
            "live_arc_execution_authorized": False,
        },
        "urn:grc:ipc:stage-receipt:1.0": {
            "schema": "robotcontroller.stage_receipt/1",
            "ok": True,
            "request_id": "commit-20261218-0001",
            "stage_receipt_id": "rcpt-20261218-0028",
            "staging_revision": 28,
            "controller_boot_id": "boot_20261218_0001",
            "producer_app_id": "weldstudio",
            "process_domain": "arc_welding",
            "job_id": "job-batch-001",
            "job_hash": HEX64_C,
            "content_hash": HEX64_C,
            "execution_manifest_sha256": HEX64_A,
            "binding_key_sha256": "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e",
            "cell_context_sha256": HEX64_B,
            "cell_revision": 15,
            "calibration_revision": 9,
            "frame_revision": 4,
            "resolved_joint_path_digest": HEX64_B,
            "motion_plan_digest": HEX64_C,
            "total_segments": 12,
            "weld_segments": 4,
            "scan_revision": 3,
            "upstream_ik_checked": True,
            "weave_ownership": "controller_parametric",
            "trajectory_contains_weave": False,
            "detail": "Stage committed durably",
            "receipt_status": "COMMITTED",
            "job_state": "PREFLIGHT_OK",
            "execution_intent": "DRY_RUN",
            "hardware_validated": False,
            "live_arc_execution_authorized": False,
        },
        "urn:grc:ipc:calibration-publish:1.0": {
            "schema": "robotcontroller.calibration_publish/1",
            "command_id": "cmd-cal-174",
            "proposal_id": "cp-20261218-001",
            "proposal_content_sha256": HEX64_A,
            "binding_key_sha256": "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e",
            "bundle_content_hashes": [HEX64_A, HEX64_C],
            "calibration_kind": "HAND_EYE_AX_XB",
            "mount_frame": "world_fixed",
            "expected_revision": 15,
            "expected_content_sha256": HEX64_B,
            "expected_tool_catalog_revision": 42,
            "expected_tool_catalog_sha256": HEX64_C,
            "expected_cell_digest": HEX64_A,
            "expected_setup_revision": 12,
            "expected_maintenance_revision": 31,
            "mastership_lease_id": "lease-kuka-001",
            "proposal_payload": {
                "subject_id": "cam_eye_to_hand",
                "frame_id": "world",
                "translation_mm": [120.0, -45.0, 810.0],
                "rotation_xyzw": [0.0, 0.0, 0.0, 1.0],
                "rms_error_mm": 0.14,
                "max_error_mm": 0.31,
                "inlier_count": 14,
                "sample_count": 15,
            },
            "live_acquisition": False,
            "hardware_validated": False,
            "live_arc_execution_authorized": False,
            "physical_metrology_qualified": False,
        },
    }


def _assert_all_objects_closed(node: Any, path: str = "$") -> None:
    if isinstance(node, dict):
        if node.get("type") == "object":
            if node.get("additionalProperties") is not False:
                raise AssertionError(f"Object schema at {path} missing additionalProperties: false")
        for k, v in node.items():
            _assert_all_objects_closed(v, f"{path}.{k}")
    elif isinstance(node, list):
        for i, item in enumerate(node):
            _assert_all_objects_closed(item, f"{path}[{i}]")


class OlpIpcSchemaConformanceTests(unittest.TestCase):
    def test_all_5_ipc_schemas_draft202012_canonical_sha256_and_closed(self) -> None:
        validators = load_ipc_validators()
        self.assertEqual(len(validators), 5)
        samples = _valid_samples()
        for urn, (fname, expected_schema_const, exp_sha) in IPC_SCHEMA_MANIFEST.items():
            doc = strict_loads_file(IPC_SCHEMA_DIR / fname)
            self.assertEqual(canonical_sha256(doc), exp_sha, fname)
            self.assertEqual(doc["$schema"], "https://json-schema.org/draft/2020-12/schema")
            self.assertEqual(doc["properties"]["schema"]["const"], expected_schema_const)
            _assert_all_objects_closed(doc, fname)
            validators[urn].validate(samples[urn])

    def test_safety_locks_dry_run_id_traversal_and_u53_bounds(self) -> None:
        validators = load_ipc_validators()
        samples = _valid_samples()
        for urn, sample in samples.items():
            for flag in ("hardware_validated", "live_arc_execution_authorized", "physical_metrology_qualified", "live_acquisition"):
                if flag in sample:
                    forged = copy.deepcopy(sample)
                    forged[flag] = True
                    self.assertFalse(validators[urn].is_valid(forged), f"{urn} must reject {flag}=True")
            if "execution_intent" in sample:
                for bad_intent in ("LIVE_ARC", "LIVE_WELD", "PRODUCTION", "AUT_LIVE", ""):
                    forged_intent = copy.deepcopy(sample)
                    forged_intent["execution_intent"] = bad_intent
                    self.assertFalse(validators[urn].is_valid(forged_intent), f"{urn} must reject intent {bad_intent!r}")
            extra = copy.deepcopy(sample)
            extra["unexpected_field"] = 1
            self.assertFalse(validators[urn].is_valid(extra), f"{urn} must reject extra property")

        prep_v = validators["urn:grc:ipc:stage-prepare:1.0"]
        prep_base = samples["urn:grc:ipc:stage-prepare:1.0"]
        for bad_id in (".", "..", "../escape", "a/b", "a\\b", "C:foo", "job1:$DATA", "-leading", ""):
            bad = copy.deepcopy(prep_base)
            bad["job_id"] = bad_id
            self.assertFalse(prep_v.is_valid(bad), f"job_id={bad_id!r} must be rejected")
        for bad_rev in (-1, MAX_INT53_EXACT, True):
            bad_u = copy.deepcopy(prep_base)
            bad_u["expected_staging_revision"] = bad_rev
            self.assertFalse(prep_v.is_valid(bad_u), f"revision={bad_rev!r} must be rejected")

    def test_stage_prepare_units_weaves_64k_cap_and_stage_receipt_8key_pairs(self) -> None:
        validators = load_ipc_validators()
        samples = _valid_samples()
        prep_v = validators["urn:grc:ipc:stage-prepare:1.0"]
        rcpt_v = validators["urn:grc:ipc:stage-receipt:1.0"]

        for stage_urn in ("urn:grc:ipc:stage-prepare:1.0", "urn:grc:ipc:stage-commit:1.0"):
            for cas_key in (
                "controller_boot_id",
                "expected_staging_revision",
                "expected_binding_key_sha256",
                "expected_cell_context_sha256",
            ):
                missing = copy.deepcopy(samples[stage_urn])
                del missing[cas_key]
                self.assertFalse(validators[stage_urn].is_valid(missing), f"{stage_urn} missing {cas_key}")

        # Recipe mm/min & 7 controller weave patterns + artifact_root vs 64 KiB inline cap
        no_recipe = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
        del no_recipe["embedded_recipe"]
        self.assertFalse(prep_v.is_valid(no_recipe))

        wrong_unit_recipe = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
        del wrong_unit_recipe["embedded_recipe"]["wire_feed_mm_min"]
        wrong_unit_recipe["embedded_recipe"]["wire_feed_m_min"] = 6.5
        self.assertFalse(prep_v.is_valid(wrong_unit_recipe))

        for wp in WEAVE_PATTERNS_7:
            ok_w = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
            ok_w["embedded_weave"]["pattern"] = wp
            prep_v.validate(ok_w)
        bad_w = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
        bad_w["embedded_weave"]["pattern"] = "TRAPEZOIDAL"
        self.assertFalse(prep_v.is_valid(bad_w))

        over_64k = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
        over_64k["weld_job_json"] = "x" * 62000
        self.assertFalse(prep_v.is_valid(over_64k))

        artifact_ref_only = copy.deepcopy(samples["urn:grc:ipc:stage-prepare:1.0"])
        artifact_ref_only["weld_job_json"] = None
        self.assertFalse(prep_v.is_valid(artifact_ref_only))
        artifact_ref_only["artifact_root"] = "C:/WeldStudio/stage/" + HEX64_A
        artifact_ref_only["artifact_set_sha256"] = HEX64_A
        prep_v.validate(artifact_ref_only)

        # Paired display_mesh_manifest_sha256 & stl_sha256 + receipt_status + frame_revision
        for urn, validator in (("urn:grc:ipc:stage-prepare:1.0", prep_v), ("urn:grc:ipc:stage-receipt:1.0", rcpt_v)):
            both_cad = copy.deepcopy(samples[urn])
            both_cad["display_mesh_manifest_sha256"] = HEX64_A
            both_cad["stl_sha256"] = HEX64_B
            validator.validate(both_cad)
            both_null = copy.deepcopy(samples[urn])
            both_null["display_mesh_manifest_sha256"] = None
            both_null["stl_sha256"] = None
            validator.validate(both_null)
            half_null = copy.deepcopy(both_cad)
            half_null["stl_sha256"] = None
            self.assertFalse(validator.is_valid(half_null))
            half_missing = copy.deepcopy(samples[urn])
            half_missing["display_mesh_manifest_sha256"] = HEX64_A
            self.assertFalse(validator.is_valid(half_missing))

        for st in RECEIPT_STATUSES_4:
            ok_r = copy.deepcopy(samples["urn:grc:ipc:stage-receipt:1.0"])
            ok_r["receipt_status"] = st
            rcpt_v.validate(ok_r)
        bad_r0 = copy.deepcopy(samples["urn:grc:ipc:stage-receipt:1.0"])
        bad_r0["staging_revision"] = 0
        self.assertFalse(rcpt_v.is_valid(bad_r0))
        no_frev = copy.deepcopy(samples["urn:grc:ipc:stage-receipt:1.0"])
        del no_frev["frame_revision"]
        self.assertFalse(rcpt_v.is_valid(no_frev))

    def test_06de_discriminated_calibration_kinds_dual_cas_and_mount_frames(self) -> None:
        cal_v = load_ipc_validators()["urn:grc:ipc:calibration-publish:1.0"]
        base_cal = _valid_samples()["urn:grc:ipc:calibration-publish:1.0"]

        for mf in ("flange", "world_fixed", "cell_frame"):
            ok_mf = copy.deepcopy(base_cal)
            ok_mf["mount_frame"] = mf
            cal_v.validate(ok_mf)
        for bad_mf in ("robot_base", "arbitrary", ""):
            bad = copy.deepcopy(base_cal)
            bad["mount_frame"] = bad_mf
            self.assertFalse(cal_v.is_valid(bad))

        # Empty payload rejected across ALL 7 discriminated calibration kinds
        for kind in CALIBRATION_KINDS_7:
            empty_p = copy.deepcopy(base_cal)
            empty_p["calibration_kind"] = kind
            empty_p["proposal_payload"] = {"subject_id": "subj_1", "frame_id": "world"}
            self.assertFalse(cal_v.is_valid(empty_p), f"{kind} must reject empty proposal_payload")

        # 06-D / BS-11: TCP_XYZ_4PT allows translation + base_tool_sha256, strictly forbids rotation_xyzw & rpy_rad
        tcp_xyz = copy.deepcopy(base_cal)
        tcp_xyz["calibration_kind"] = "TCP_XYZ_4PT"
        tcp_xyz["mount_frame"] = "flange"
        tcp_xyz["proposal_payload"] = {
            "subject_id": "torch-A",
            "frame_id": "flange_A",
            "translation_mm": [11.0, -15.0, 133.0],
            "base_tool_sha256": HEX64_A,
            "orientation_source_sha256": HEX64_B,
            "rms_error_mm": 0.12,
        }
        cal_v.validate(tcp_xyz)
        for forbidden_rot_key, rot_val in (("rotation_xyzw", [0.0, 0.0, 0.0, 1.0]), ("rpy_rad", [0.0, 0.0, 0.0])):
            bad_xyz = copy.deepcopy(tcp_xyz)
            bad_xyz["proposal_payload"][forbidden_rot_key] = rot_val
            self.assertFalse(cal_v.is_valid(bad_xyz), f"TCP_XYZ_4PT must reject {forbidden_rot_key}")

        # LASER_PLANE_EXTRINSICS requires normal + offset_mm
        laser_ok = copy.deepcopy(base_cal)
        laser_ok["calibration_kind"] = "LASER_PLANE_EXTRINSICS"
        laser_ok["proposal_payload"] = {
            "subject_id": "scanner_A",
            "frame_id": "cam_optical",
            "normal": [0.0, 0.0, 1.0],
            "offset_mm": -125.4,
        }
        cal_v.validate(laser_ok)
        laser_no_norm = copy.deepcopy(laser_ok)
        del laser_no_norm["proposal_payload"]["normal"]
        self.assertFalse(cal_v.is_valid(laser_no_norm))

        # SYNC_DELAY requires delay_ms; POSITIONER_BENCH_FRAME accepts axis_zero_offsets
        sync_ok = copy.deepcopy(base_cal)
        sync_ok["calibration_kind"] = "SYNC_DELAY"
        sync_ok["proposal_payload"] = {"subject_id": "scanner_A", "frame_id": "world", "delay_ms": 4.25}
        cal_v.validate(sync_ok)

        pos_ok = copy.deepcopy(base_cal)
        pos_ok["calibration_kind"] = "POSITIONER_BENCH_FRAME"
        pos_ok["proposal_payload"] = {"subject_id": "pos_1", "frame_id": "world", "axis_zero_offsets": [0.001, -0.002]}
        cal_v.validate(pos_ok)

        forged_role = copy.deepcopy(base_cal)
        forged_role["approved_by_role"] = "ADMIN"
        self.assertFalse(cal_v.is_valid(forged_role))


if __name__ == "__main__":
    unittest.main(verbosity=2)
