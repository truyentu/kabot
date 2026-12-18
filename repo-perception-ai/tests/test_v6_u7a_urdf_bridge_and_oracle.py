"""Wave 3 V6-U7A verification: Clean-room GRC URDF + Live FK Parity + 2-Daemon LAN Bridge + PickPlace Oracle -> LeRobot v3 + Gates."""
from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow.parquet as pq
import pytest
import zmq

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.lerobot_converter import export_lerobot_v3_dataset
from flywheel.model_evaluator import evaluate_digital_twin_policy_gate, evaluate_lerobot_dataset_gate
from sim.grc_urdf_generator import (
    compute_fk_pose_error,
    compute_package_reference_fk,
    compute_urdf_fk,
    generate_urdf_from_package_yaml,
    parse_urdf_file,
    verify_urdf_cleanroom,
)
from sim.maniskill3_grc_pickplace import (
    PickPlaceWorkpieceGrcEnv,
    collect_oracle_demos_to_sessions,
    run_oracle_to_lerobot_pipeline,
)
from sim.vla_lan_bridge import (
    VLA_COORD_HYBRID_COMPLIANCE,
    VLA_PACKET_SIZE,
    BridgeEndpoints,
    VlaLanBridge,
    pack_vla_chunk_v1,
    resolve_tunneled_endpoint,
    unpack_and_verify_vla_chunk_v1,
)
from tests.test_v6_u6_wave2_e2e import (
    VALID_SHA256,
    _LiveDaemon,
    _find_workspace_root,
    _home_and_balance_accepts_to_auto,
    _make_policy_payload,
    _resolve_controller_daemon_exe,
    _spawn_controller_daemon,
    _spawn_perception_daemon,
    _teardown_resources,
)


def _fixture_yaml(name: str) -> Path:
    p = _find_workspace_root() / "repo-controller-app/tests/fixtures" / name
    assert p.is_file(), f"Missing robot fixture YAML: {p}"
    return p


def _spawn_ctrl_with_model(
    base: Path, session_id: str, perc_rep_ep: str, yaml_path: Path, model_id: str, name: str,
) -> tuple[_LiveDaemon, Path]:
    exe = _resolve_controller_daemon_exe()
    pkgs, jobs, tools, data_root, pin_dir = (base / f"{name}_{s}" for s in ("pkgs", "jobs", "tools", "data", "pins"))
    for d in (pkgs, jobs, tools, data_root, pin_dir):
        d.mkdir(parents=True, exist_ok=True)
    shutil.copy2(yaml_path, pkgs / f"{model_id}.yaml")
    (pin_dir / "sim_disk_probe").write_text("1000000000000 500000000000\n", encoding="utf-8")
    import os
    env = os.environ.copy()
    env["ROBOTCONTROLLER_PERCEPTION_REP"] = perc_rep_ep
    cmd = [
        str(exe), "--rep", "tcp://127.0.0.1:0", "--pub", "tcp://127.0.0.1:0",
        "--packages-dir", str(pkgs), "--jobs-dir", str(jobs), "--tools-dir", str(tools),
        "--data-root", str(data_root), "--session-id", session_id, "--operator-id", "op_u7a",
        "--initial-model", model_id, "--ready-file", str(base / f"{name}_ready.json"),
        "--stop-file", str(base / f"{name}_stop"), "--sim-pin-dir", str(pin_dir),
        "--d1-decimation-stride", "1", "--cycle-sleep-us", "1000", "--max-runtime-ms", "60000",
    ]
    d = _LiveDaemon(cmd, base / f"{name}_ready.json", base / f"{name}_stop", base / "logs", name, env=env)
    d.start()
    return d, data_root / "sessions" / session_id


def test_cleanroom_urdf_generation_audit_and_fail_closed(tmp_path: Path) -> None:
    """Unit proof: clean-room primitive/capsule URDFs for 6R DH, 7R cobot, 5DOF PPPRR + fail-closed audits."""
    for fname, exp_dof, grip in (
        ("robot_package_e2_valid.yaml", 6, True),
        ("ndof_cobot_7r.yaml", 7, False),
        ("ndof_gantry_ppprr_5dof.yaml", 5, False),
    ):
        out_urdf = tmp_path / f"{Path(fname).stem}.urdf"
        meta = generate_urdf_from_package_yaml(_fixture_yaml(fname), out_urdf, include_gripper=grip)
        assert meta["active_joints"] == exp_dof
        audit = verify_urdf_cleanroom(out_urdf)
        assert audit["cleanroom_passed"] is True, audit
        assert audit["mesh_count"] == 0 and audit["primitive_count"] > 0 and audit["forbidden_tokens"] == []
        parsed = parse_urdf_file(out_urdf, require_cleanroom=True)
        assert len(parsed["actuated_joints"]) == exp_dof
        tf, xyz, rpy = compute_urdf_fk(parsed, meta["home_q"])
        assert tf.shape == (4, 4) and np.all(np.isfinite(xyz)) and np.all(np.isfinite(rpy))
        ref_xyz, ref_rpy = compute_package_reference_fk(_fixture_yaml(fname), meta["home_q"])
        pos_e, rot_e = compute_fk_pose_error(xyz, rpy, ref_xyz, ref_rpy)
        assert pos_e < 1e-12 and rot_e < 1e-12

    # CLI smoke check
    cli_out = tmp_path / "cli_6r.urdf"
    proc = subprocess.run(
        [sys.executable, "-m", "sim.grc_urdf_generator", "--yaml", str(_fixture_yaml("robot_package_e2_valid.yaml")), "--output", str(cli_out)],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
    )
    assert proc.returncode == 0 and "URDF_OK" in proc.stdout and "meshes=0" in proc.stdout

    # Fail-closed checks: external <mesh>, CC BY-NC ref, unknown link, non-finite q, bad bool radius
    bad_mesh = tmp_path / "bad_mesh.urdf"
    bad_mesh.write_text('<robot name="bad"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><mesh filename="package://ycb/x.stl"/></geometry></visual></link></robot>', encoding="utf-8")
    assert verify_urdf_cleanroom(bad_mesh)["cleanroom_passed"] is False
    with pytest.raises(ValueError, match="urdf_cleanroom_audit_failed"):
        parse_urdf_file(bad_mesh, require_cleanroom=True)

    parsed_6r = parse_urdf_file(cli_out)
    with pytest.raises(ValueError, match="unknown_target_link"):
        compute_urdf_fk(parsed_6r, [0.0] * 6, target_link="nonexistent_link")
    with pytest.raises(ValueError, match="invalid_joint_vector"):
        compute_urdf_fk(parsed_6r, [0.0, float("nan"), 0.0, 0.0, 0.0, 0.0])

    bad_yaml = tmp_path / "bad_bool_radius.yaml"
    bad_yaml.write_text(_fixture_yaml("robot_package_e2_valid.yaml").read_text(encoding="utf-8") + "\ncollision:\n  flange_radius_mm: true\n", encoding="utf-8")
    with pytest.raises(ValueError, match="invalid_flange_or_torch_radius"):
        generate_urdf_from_package_yaml(bad_yaml, tmp_path / "should_fail.urdf")

    # MAJOR-2 + MINOR-1/3 regressions: canonical capsule_radii_mm, default 26/18 mm, unknown/malformed collision fail-closed, inertial rpy alignment, external_axes rejection
    import xml.etree.ElementTree as ET
    root_def = ET.fromstring(cli_out.read_text(encoding="utf-8"))
    links_def = {lk.attrib["name"]: lk for lk in root_def.findall("link")}
    assert float(links_def["flange_link"].find("collision/geometry/cylinder").attrib["radius"]) == pytest.approx(0.026)  # type: ignore[union-attr]
    assert float(links_def["tcp_link"].find("collision/geometry/sphere").attrib["radius"]) == pytest.approx(0.018)  # type: ignore[union-attr]
    l1_inert_rpy = links_def["link_1"].find("inertial/origin").attrib["rpy"]  # type: ignore[union-attr]
    l1_cyl_rpy = links_def["link_1"].find("collision/origin").attrib["rpy"]  # type: ignore[union-attr]
    assert l1_inert_rpy == l1_cyl_rpy and l1_inert_rpy != "0 0 0"

    custom_col = tmp_path / "custom_col.yaml"
    custom_col.write_text(_fixture_yaml("robot_package_e2_valid.yaml").read_text(encoding="utf-8") + "\ncollision:\n  capsule_radii_mm: [61, 55, 49, 43, 37, 31]\n  track_radius_mm: 52\n  flange_radius_mm: 33\n  torch_radius_mm: 21\n", encoding="utf-8")
    custom_urdf = tmp_path / "custom_col.urdf"
    generate_urdf_from_package_yaml(custom_col, custom_urdf)
    links_c = {lk.attrib["name"]: lk for lk in ET.fromstring(custom_urdf.read_text(encoding="utf-8")).findall("link")}
    for i, exp_mm in enumerate((61, 55, 49, 43, 37, 31), start=1):
        geom = links_c[f"link_{i}"].find("collision/geometry/*")
        assert geom is not None and float(geom.attrib["radius"]) == pytest.approx(exp_mm * 1e-3)
    assert float(links_c["flange_link"].find("collision/geometry/cylinder").attrib["radius"]) == pytest.approx(0.033)  # type: ignore[union-attr]
    assert float(links_c["tcp_link"].find("collision/geometry/sphere").attrib["radius"]) == pytest.approx(0.021)  # type: ignore[union-attr]

    base_txt = _fixture_yaml("robot_package_e2_valid.yaml").read_text(encoding="utf-8")
    for tag, suffix, pat in (
        ("col_null", "\ncollision: null\n", "invalid_collision_config"),
        ("col_list", "\ncollision: [1, 2]\n", "invalid_collision_config"),
        ("col_empty", "\ncollision: {}\n", "invalid_collision_config"),
        ("col_legacy_wrong_key", "\ncollision:\n  link_radii_mm: [50, 45, 40, 38, 32, 28]\n", "invalid_collision_config"),
        ("col_unknown", "\ncollision:\n  bogus_key: 10\n", "invalid_collision_config"),
        ("col_bad_len", "\ncollision:\n  capsule_radii_mm: [50, 45, 40]\n", "invalid_collision_capsule_radii_mm"),
        ("col_caps_null", "\ncollision:\n  capsule_radii_mm: null\n", "invalid_collision_capsule_radii_mm"),
        ("col_bad_trk", "\ncollision:\n  track_radius_mm: 0.0\n", "invalid_flange_or_torch_radius"),
        ("col_dup_key", "\ncollision:\n  capsule_radii_mm: [60, 55, 50, 45, 40, 35]\n  capsule_radii_mm: [10, 10, 10, 10, 10, 10]\n", "duplicate_yaml_key"),
        ("col_dup_top", "\ncollision:\n  flange_radius_mm: 30\ncollision:\n  torch_radius_mm: 20\n", "duplicate_yaml_key"),
    ):
        yp = tmp_path / f"{tag}.yaml"; yp.write_text(base_txt + suffix, encoding="utf-8")
        with pytest.raises(ValueError, match=pat):
            generate_urdf_from_package_yaml(yp, tmp_path / f"{tag}.urdf")

    # C++ UrdfPackageValidator parity: non-zero range midpoint default home, corrupt kinematics.urdf, mismatched home unit, finite <limit> on revolute
    gantry_txt = _fixture_yaml("ndof_gantry_ppprr_5dof.yaml").read_text(encoding="utf-8")
    gantry_nz = tmp_path / "gantry_nz.yaml"
    gantry_nz.write_text("\n".join(ln for ln in gantry_txt.splitlines() if "home_mm" not in ln).replace("q_min_mm: -800", "q_min_mm: 100"), encoding="utf-8")
    assert generate_urdf_from_package_yaml(gantry_nz, tmp_path / "gantry_nz.urdf")["home_q"][0] == pytest.approx(1.05)
    cobot_txt = _fixture_yaml("ndof_cobot_7r.yaml").read_text(encoding="utf-8")
    bad_u_blk = tmp_path / "bad_u_blk.yaml"
    bad_u_blk.write_text(cobot_txt.replace("  urdf:\n    flange_xyz_mm: [0, 0, 0]\n    flange_rpy_deg: [0, 0, 0]", "  urdf: corrupt_str"), encoding="utf-8")
    with pytest.raises(ValueError, match="invalid_urdf_config"):
        generate_urdf_from_package_yaml(bad_u_blk, tmp_path / "bad_u_blk.urdf")
    bad_hm = tmp_path / "bad_hm.yaml"
    bad_hm.write_text(cobot_txt.replace("home_deg: 10.0", "home_mm: 10.0"), encoding="utf-8")
    with pytest.raises(ValueError, match="invalid_urdf_limits"):
        generate_urdf_from_package_yaml(bad_hm, tmp_path / "bad_hm.urdf")
    no_lim_urdf = tmp_path / "no_lim.urdf"
    no_lim_urdf.write_text('<robot name="r"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><sphere radius="0.1"/></geometry></visual></link><link name="tcp_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><sphere radius="0.1"/></geometry></visual></link><joint name="j1" type="revolute"><parent link="base_link"/><child link="tcp_link"/><axis xyz="0 0 1"/></joint></robot>', encoding="utf-8")
    with pytest.raises(ValueError, match="corrupt_urdf_joint_limits"):
        parse_urdf_file(no_lim_urdf, require_cleanroom=True)

    with pytest.raises(ValueError, match="external_axes_not_supported"):
        generate_urdf_from_package_yaml(_fixture_yaml("ndof_workcell_6r_track_pos_9dof.yaml"), tmp_path / "ext9.urdf")
    kin_ext = tmp_path / "kin_ext.yaml"
    kin_ext.write_text(base_txt.replace("  joints:\n", "  external_axes: [{name: trk}]\n  joints:\n", 1), encoding="utf-8")
    with pytest.raises(ValueError, match="external_axes_not_supported"):
        generate_urdf_from_package_yaml(kin_ext, tmp_path / "kin_ext.urdf")

    # Regression checks: negative/zero primitives, non-PD inertia, CC_BY_NC/AGPL comments, uppercase MESH, zero prismatic axis, bool q, unique materials
    bad_prim = tmp_path / "bad_prim.urdf"
    bad_prim.write_text('<robot name="r"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="999" ixz="0" iyy="1" iyz="0" izz="100"/></inertial><visual><geometry><cylinder radius="-5" length="0"/></geometry></visual></link></robot>', encoding="utf-8")
    assert verify_urdf_cleanroom(bad_prim)["cleanroom_passed"] is False
    bad_lic = tmp_path / "bad_lic.urdf"
    bad_lic.write_text('<!-- CC_BY_NC / AGPL-3.0 --><robot name="r"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><sphere radius="0.1"/></geometry></visual></link></robot>', encoding="utf-8")
    assert verify_urdf_cleanroom(bad_lic)["cleanroom_passed"] is False
    bad_upper_mesh = tmp_path / "bad_upper_mesh.urdf"
    bad_upper_mesh.write_text('<robot name="r"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><MESH filename="x.stl"/></geometry></visual></link></robot>', encoding="utf-8")
    assert verify_urdf_cleanroom(bad_upper_mesh)["cleanroom_passed"] is False
    bad_prism = tmp_path / "bad_prism.urdf"
    bad_prism.write_text('<robot name="r"><link name="base_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><sphere radius="0.1"/></geometry></visual></link><link name="tcp_link"><inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial><visual><geometry><sphere radius="0.1"/></geometry></visual></link><joint name="j1" type="prismatic"><parent link="base_link"/><child link="tcp_link"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>', encoding="utf-8")
    with pytest.raises(ValueError, match="zero_joint_axis"):
        parse_urdf_file(bad_prism, require_cleanroom=True)
    with pytest.raises(ValueError, match="invalid_joint_vector"):
        compute_urdf_fk(parsed_6r, [True, 0.0, 0.0, 0.0, 0.0, 0.0])
    mat_names = [m.attrib["name"] for m in root_def.iter("material")]
    assert len(mat_names) == len(set(mat_names))


@pytest.mark.parametrize("yaml_name,model_id,exp_dof", [
    ("robot_package_e2_valid.yaml", "r6_e2", 6),
    ("ndof_cobot_7r.yaml", "cobot7r", 7),
])
def test_live_fk_parity_below_1e4m_against_robotcontroller_daemon(
    tmp_path: Path, yaml_name: str, model_id: str, exp_dof: int,
) -> None:
    """Live FK Parity Proof: serialized clean-room URDF matches live robotcontroller_daemon.exe < 1e-4 m & < 1e-4 rad."""
    yaml_p = _fixture_yaml(yaml_name)
    urdf_p = tmp_path / f"{model_id}.urdf"
    generate_urdf_from_package_yaml(yaml_p, urdf_p, include_gripper=True)
    urdf_model = parse_urdf_file(urdf_p, require_cleanroom=True)

    perc: _LiveDaemon | None = None
    ctrl: _LiveDaemon | None = None
    bridge: VlaLanBridge | None = None
    body_exc = False
    max_pos_err_m = 0.0
    max_rot_err_rad = 0.0
    checked_poses = 0
    try:
        perc = _spawn_perception_daemon(tmp_path, f"perc_fk_{model_id}")
        ctrl, _ = _spawn_ctrl_with_model(tmp_path, f"sess_fk_{model_id}", perc.ready["rep_endpoint"], yaml_p, model_id, f"ctrl_fk_{model_id}")
        bridge = VlaLanBridge(BridgeEndpoints(controller_rep=ctrl.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"]), lane="ACTIVE_LEAF_SKILL")
        _home_and_balance_accepts_to_auto(bridge._ctrl_req, n_accepts=0)

        # 1. Verify home pose from GET_JOINT_POSITIONS
        jp = bridge.send_ctrl("GET_JOINT_POSITIONS", "fk-jp0")["payload"]
        assert jp["active_joints"] == exp_dof
        _, u_xyz, u_rpy = compute_urdf_fk(urdf_model, jp["q11"][:exp_dof])
        pe, re = compute_fk_pose_error(u_xyz, u_rpy, np.array(jp["tcp_xyz_mm"]) * 1e-3, np.array(jp["tcp_rpy_rad"]))
        max_pos_err_m, max_rot_err_rad = max(max_pos_err_m, pe), max(max_rot_err_rad, re)
        checked_poses += 1

        # 2. Stream multi-joint motion (including j6 sign=-1 on 6R & all 7 joints on 7R) via ACTIVE_LEAF_SKILL and check live VLA_OBSERVATION FK!
        bridge.arm(branch="BRANCH_5B", operator_confirmed=True, weld_arc_locked_off=True, trusted_authority_cap_pct=80)
        obs0 = bridge.recv_latest_observation()
        q0 = list(obs0["q11"][:exp_dof])
        deltas = [0.005, -0.004, 0.004, 0.006, -0.005, 0.008, -0.006][:exp_dof]
        for cid in range(1, 16):
            obs = bridge.recv_latest_observation()
            _, ux, ur = compute_urdf_fk(urdf_model, obs["q11"][:exp_dof])
            pe, re = compute_fk_pose_error(ux, ur, np.array(obs["tcp_xyz_mm"]) * 1e-3, np.array(obs["tcp_rpy_rad"]))
            max_pos_err_m, max_rot_err_rad = max(max_pos_err_m, pe), max(max_rot_err_rad, re)
            checked_poses += 1
            q_cur = list(obs["q11"][:exp_dof])
            wps = [[q_cur[j] + deltas[j] * (k + 1) for j in range(exp_dof)] for k in range(16)]
            bridge.push_action_chunk(obs, wps, execute_horizon_s=12)
            time.sleep(0.015)

        obs_end = bridge.recv_latest_observation()
        assert max(abs(obs_end["q11"][j] - q0[j]) for j in range(exp_dof)) > 0.015
        bridge.disarm()
        dl = time.monotonic() + 4.0
        while time.monotonic() < dl:
            if bridge.send_ctrl("GET_VLA_STREAM_STATE", "fk-idle")["payload"].get("runner_state") == "IDLE":
                break
            time.sleep(0.01)
    except BaseException:
        body_exc = True
        raise
    finally:
        if bridge is not None:
            bridge.close()
        _teardown_resources((), None, (ctrl, perc), body_exc)

    assert checked_poses >= 16
    assert max_pos_err_m < 1e-4, f"{model_id} FK position parity failed: {max_pos_err_m} m"
    assert max_rot_err_rad < 1e-4, f"{model_id} FK orientation parity failed: {max_rot_err_rad} rad"


def test_vla_chunk_packet_v1_abi_crc32c_and_tunnel_endpoints() -> None:
    """Unit proof: VlaChunkPacketV1 20,608 B CRC-32C anchoring, fail-closed checks, and LAN/Tailscale/SSH endpoint resolution."""
    pkt = pack_vla_chunk_v1(
        session_epoch=7, chunk_id=3, obs_ts_ns=123_456_789,
        q_waypoints=[[0.1, 0.2, 0.3, 0.4, 0.5, 0.6]] * 8,
        active_joints=6, authority_pct=80, execute_horizon_s=6,
        coord_mode=VLA_COORD_HYBRID_COMPLIANCE, wrench_n_nm=[0.0, 0.0, 10.0, 0.0, 0.0, 0.0],
        force_axis_mask=0x04, wrench_frame=1,
    )
    assert len(pkt) == VLA_PACKET_SIZE
    dec = unpack_and_verify_vla_chunk_v1(pkt)
    assert dec["session_epoch"] == 7 and dec["chunk_id"] == 3 and dec["t_obs_ns"] == 123_456_789
    assert dec["lease_expiry_ns"] == 123_456_789 + 300_000_000

    # Bit-flip anywhere -> fail-closed CRC mismatch
    corrupt = bytearray(pkt); corrupt[200] ^= 0x01
    with pytest.raises(ValueError, match="vla_crc32c_mismatch"):
        unpack_and_verify_vla_chunk_v1(bytes(corrupt))
    with pytest.raises(ValueError, match="invalid_vla_packet_size"):
        unpack_and_verify_vla_chunk_v1(pkt[:-1])
    with pytest.raises(ValueError, match="non_finite_or_nonzero_inactive_tail"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=100, q_waypoints=[[0.0, 0, 0, 0, 0, 0, 0.5]], active_joints=6)
    with pytest.raises(ValueError, match="hybrid_compliance_requires_wrench"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=100, q_waypoints=[[0.0] * 6], active_joints=6, coord_mode=VLA_COORD_HYBRID_COMPLIANCE)
    with pytest.raises(ValueError, match="invalid_waypoint_dof"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=100, q_waypoints=[[True, 0, 0, 0, 0, 0]], active_joints=6)
    with pytest.raises(ValueError, match="invalid_vla_lane"):
        VlaLanBridge(BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555"), lane="BYPASS")

    # LAN / Tailscale / SSH tunnel endpoint resolution & fail-closed injection rejection
    assert resolve_tunneled_endpoint("tcp://127.0.0.1:5560", tunnel_host="100.64.10.22") == "tcp://100.64.10.22:5560"
    assert resolve_tunneled_endpoint("tcp://0.0.0.0:5560", override_ep="tcp://127.0.0.1:15560") == "tcp://127.0.0.1:15560"
    assert resolve_tunneled_endpoint("tcp://127.0.0.1:5560", tunnel_host="[::1]") == "tcp://[::1]:5560"
    with pytest.raises(ValueError, match="invalid_tunnel_host"):
        resolve_tunneled_endpoint("tcp://127.0.0.1:5560", tunnel_host="evil@host/path")
    with pytest.raises(ValueError, match="invalid_zmq_endpoint"):
        resolve_tunneled_endpoint("http://127.0.0.1:5560")

    # Regression checks: C++ kMaxActionDtNs=200ms parity, lease >= t_pub, full unpack validation, overflow & strict host/endpoint checks
    with pytest.raises(ValueError, match="invalid_vla_chunk_header_args"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=1_000_000_000, q_waypoints=[[0.0] * 6], active_joints=6, action_dt_ns=300_000_000)
    p_off = pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=1_000_000_000, q_waypoints=[[0.0] * 6], active_joints=6, publish_offset_ns=500_000_000, lease_ns=300_000_000)
    d_off = unpack_and_verify_vla_chunk_v1(p_off)
    assert d_off["t_publish_ns"] == 1_500_000_000 and d_off["lease_expiry_ns"] == 1_800_000_000
    with pytest.raises(ValueError, match="invalid_wrench_values"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=1_000_000_000, q_waypoints=[[0.0] * 6], active_joints=6, wrench_n_nm=[1e40, 0.0, 0.0, 0.0, 0.0, 0.0])
    with pytest.raises(ValueError, match="vla_timestamp_uint64_overflow"):
        pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=(1 << 64) - 1, q_waypoints=[[0.0] * 6], active_joints=6)
    import struct
    from sim.vla_lan_bridge import _HDR_FMT, _WP_FMT, VLA_ABI_VERSION_V1, VLA_MAGIC_V1, crc32c
    bad_hdr = struct.pack(_HDR_FMT, VLA_MAGIC_V1, VLA_ABI_VERSION_V1, VLA_PACKET_SIZE, 0, 0, 0, 1000, 500, 100, 0, 1, 99, 99, 6, 99, 255, 0, 0, 0, 0, 0, b"\x00" * 48)
    bad_wp = struct.pack(_WP_FMT, *([0.0] * 11), *([1.0] * 6 + [0.0] * 5), *([0.0] * 11), *([0.0] * 6), 0xFFFFFFFF, 0xFF, 99, b"\x00" * 26)
    bad_raw = bytearray(bad_hdr + bad_wp + b"\x00" * (63 * 320))
    struct.pack_into("<I", bad_raw, 76, crc32c(bytes(bad_raw[:76]) + bytes(bad_raw[80:])))
    with pytest.raises(ValueError, match="invalid_vla_bounds_or_unused_tail"):
        unpack_and_verify_vla_chunk_v1(bytes(bad_raw))
    for bad_host in ("[]", "...", "a..b", "127.0.0.1-", "evil;rm", "héllo.local", "١٢٧.٠.٠.١", "999.999.999.999", "127.0.0.999", "foo.123"):
        with pytest.raises(ValueError, match="invalid_tunnel_host"):
            resolve_tunneled_endpoint("tcp://127.0.0.1:5560", tunnel_host=bad_host)
    # NumPy float32 / 2D ndarray support (DP3/PyTorch policy output) while still rejecting bool / 1D arrays
    pkt_np = pack_vla_chunk_v1(
        session_epoch=2, chunk_id=1, obs_ts_ns=1_000_000_000,
        q_waypoints=np.full((8, 6), 0.1, dtype=np.float32),  # type: ignore[arg-type]
        qd_waypoints=np.zeros((8, 6), dtype=np.float32),  # type: ignore[arg-type]
        qdd_waypoints=np.zeros((8, 6), dtype=np.float64),  # type: ignore[arg-type]
        wrench_n_nm=np.array([1.0, 2.0, 3.0, 0.0, 0.0, 0.0], dtype=np.float32),  # type: ignore[arg-type]
        active_joints=6,
    )
    assert unpack_and_verify_vla_chunk_v1(pkt_np)["horizon"] == 8
    for bad_np in (np.ones((4, 6), dtype=np.bool_), np.zeros(6, dtype=np.float32)):
        with pytest.raises(ValueError, match="invalid_waypoint_dof"):
            pack_vla_chunk_v1(session_epoch=1, chunk_id=1, obs_ts_ns=1000, q_waypoints=bad_np, active_joints=6)  # type: ignore[arg-type]
    for bad_ep in ("tcp://a", "tcp://127.0.0.1:notaport", "tcp://user@127.0.0.1:5560", "tcp://127.0.0.1:5560/path", "tcp://127.0.0.1:0"):
        with pytest.raises(ValueError, match="invalid_zmq_endpoint"):
            resolve_tunneled_endpoint(bad_ep)
    for bad_th in ("evil;rm", "héllo.local"):
        with pytest.raises(ValueError, match="invalid_tunnel_host"):
            VlaLanBridge(BridgeEndpoints(controller_rep="tcp://127.0.0.1:59999", tunnel_host=bad_th))
    with VlaLanBridge(BridgeEndpoints(controller_rep="tcp://127.0.0.1:59999"), lane="SHADOW_CANARY") as ro_br:
        with pytest.raises(AttributeError):
            ro_br.lane = "ACTIVE_LEAF_SKILL"  # type: ignore[misc]
        with pytest.raises(ValueError, match="extra_payload_must_be_dict"):
            ro_br.arm(extra_payload=[("lane", "ACTIVE_LEAF_SKILL")])  # type: ignore[arg-type]
        with pytest.raises(PermissionError, match="cannot_override_require_crc32"):
            ro_br.arm(extra_payload={"require_crc32": False})
        with pytest.raises(ValueError, match="invalid_vla_arm_args"):
            ro_br.arm(operator_confirmed="false")  # type: ignore[arg-type]


def test_live_2daemon_vla_lan_bridge_shadow_canary_0push_and_active_leaf_skill(tmp_path: Path) -> None:
    """Live 2-Daemon E2E via VlaLanBridge: hard SHADOW_CANARY 0-PUSH D9-only isolation + ACTIVE_LEAF_SKILL motion."""
    perc: _LiveDaemon | None = None
    ctrl1: _LiveDaemon | None = None
    ctrl2: _LiveDaemon | None = None
    br_sh: VlaLanBridge | None = None
    br_act: VlaLanBridge | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc_br")
        ctrl1, _ = _spawn_controller_daemon(tmp_path, "sess_u7a_shadow", perc.ready["rep_endpoint"], name="ctrl_sh")
        br_sh = VlaLanBridge(
            BridgeEndpoints(controller_rep=ctrl1.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"], tunnel_host="127.0.0.1"),
            lane="SHADOW_CANARY",
        )
        # Escalation attempt via extra_payload MUST fail closed
        with pytest.raises(PermissionError, match="cannot_override_bridge_lane"):
            br_sh.arm(extra_payload={"lane": "ACTIVE_LEAF_SKILL"})

        br_sh.arm(weld_arc_locked_off=True, trusted_authority_cap_pct=80)
        assert br_sh._push is None  # Hard 0-PUSH guarantee in SHADOW_CANARY
        obs0 = br_sh.recv_latest_observation()
        q_before = list(obs0["q11"])

        for _ in range(5):
            with pytest.raises(PermissionError, match="shadow_canary_forbids_push"):
                br_sh.push_action_chunk(obs0, [q_before[:6]] * 8)
        assert br_sh.blocked_local_pushes == 5 and br_sh.chunks_sent == 0

        br_sh.submit_shadow_d9(_make_policy_payload("u7a_sh_id", "sess_u7a_shadow", ood=False, space="joint"), "u7a-p1")
        br_sh.submit_shadow_d9(_make_policy_payload("u7a_sh_ood", "sess_u7a_shadow", ood=True, space="joint"), "u7a-p2")
        assert br_sh.shadow_d9_submitted == 2

        st_sh = br_sh.send_ctrl("GET_VLA_STREAM_STATE", "u7a-sh-st")["payload"]
        assert st_sh["pushed_chunks"] == 0 and st_sh["blocked_shadow_writes"] == 0 and st_sh["runner_state"] == "IDLE"
        assert br_sh.recv_latest_observation()["q11"] == q_before
        br_sh.disarm()
        assert br_sh.session_epoch == 0 and br_sh._sub is None and br_sh._push is None
        br_sh.close(); br_sh = None
        ctrl1.stop(expect_ok=True); ctrl1 = None

        # Active Leaf Skill via explicit fixed bind ports + vla_pub_override / vla_pull_override (simulating SSH local port-forward)
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s1, socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s2:
            s1.bind(("127.0.0.1", 0)); s2.bind(("127.0.0.1", 0))
            pub_p, pull_p = int(s1.getsockname()[1]), int(s2.getsockname()[1])
        assert pub_p != pull_p
        ctrl2, _ = _spawn_controller_daemon(tmp_path, "sess_u7a_active", perc.ready["rep_endpoint"], name="ctrl_act")
        br_act = VlaLanBridge(
            BridgeEndpoints(
                controller_rep=ctrl2.ready["rep_endpoint"],
                perception_rep=perc.ready["rep_endpoint"],
                vla_pub_override=f"tcp://127.0.0.1:{pub_p}",
                vla_pull_override=f"tcp://127.0.0.1:{pull_p}",
            ),
            lane="ACTIVE_LEAF_SKILL",
        )
        _home_and_balance_accepts_to_auto(br_act._ctrl_req, n_accepts=0)
        with pytest.raises(RuntimeError, match="bridge_not_armed"):
            br_act.push_action_chunk({"session_epoch": 1, "obs_ts_ns": 100, "active_joints": 6}, [[0.0] * 6])
        with pytest.raises(PermissionError, match="operator_confirmed"):
            br_act.arm(operator_confirmed=False)
        with pytest.raises(PermissionError, match="weld_arc_locked_off"):
            br_act.arm(operator_confirmed=True, weld_arc_locked_off=False, trusted_authority_cap_pct=80)

        br_act.arm(
            branch="BRANCH_5B", operator_confirmed=True, weld_arc_locked_off=True, trusted_authority_cap_pct=80,
            extra_payload={"pub_bind_endpoint": f"tcp://127.0.0.1:{pub_p}", "pull_bind_endpoint": f"tcp://127.0.0.1:{pull_p}"},
        )
        obs_a0 = br_act.recv_latest_observation()
        q_a0 = list(obs_a0["q11"][:6])
        br_act.submit_shadow_d9(_make_policy_payload("u7a_act_id", "sess_u7a_active", ood=False, space="joint"), "u7a-a1")
        for _ in range(18):
            ob = br_act.recv_latest_observation()
            qc = list(ob["q11"][:6])
            wps = [[qc[0] + 0.006 * (k + 1)] + qc[1:] for k in range(16)]
            br_act.push_action_chunk(ob, wps, execute_horizon_s=12)
            time.sleep(0.018)
        obs_a1 = br_act.recv_latest_observation()
        assert abs(obs_a1["q11"][0] - q_a0[0]) > 0.015
        br_act.disarm()
        dl = time.monotonic() + 4.0
        st_act: dict[str, Any] = {}
        while time.monotonic() < dl:
            st_act = br_act.send_ctrl("GET_VLA_STREAM_STATE", "u7a-act-idle")["payload"]
            if st_act.get("runner_state") == "IDLE":
                break
            time.sleep(0.01)
        assert st_act["runner_state"] == "IDLE" and st_act["phase"] == "STANDSTILL"
        assert st_act["reject_ticks"] == 0 and st_act["accepted_chunks"] >= 3 and st_act["last_stop_reason"] == "ipc_vla_disarm"
    except BaseException:
        body_exc = True
        raise
    finally:
        for br in (br_act, br_sh):
            if br is not None:
                br.close()
        _teardown_resources((), None, (ctrl2, ctrl1, perc), body_exc)

    d9_rows = [json.loads(ln) for ln in (tmp_path / "perc_br_data" / "ai_predictions.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    by_pid = {r["proposal_id"]: r for r in d9_rows}
    assert by_pid["u7a_sh_id"]["ood_energy_score"] <= 5.0 and by_pid["u7a_sh_id"]["ood_triggered"] is False
    assert by_pid["u7a_sh_ood"]["ood_energy_score"] > 5.0 and by_pid["u7a_sh_ood"]["ood_triggered"] is True
    assert by_pid["u7a_act_id"]["ood_energy_score"] <= 5.0


def test_pickplace_oracle_20demos_to_lerobot_v3_and_gates_plus_maniskill3_fail_closed(tmp_path: Path) -> None:
    """E2E Oracle Proof: 20 PickPlaceWorkpiece-GRC-v0 demos (6R) -> LeRobotDataset v3.0 (MP4+FFV1+D2) -> Both Gates 100% PASS."""
    out_6r = tmp_path / "oracle_6r"
    res = run_oracle_to_lerobot_pipeline(
        _fixture_yaml("robot_package_e2_valid.yaml"), out_6r,
        num_demos=20, fps=30, backend="kinematic-cpu", img_size=32, seed=42,
    )
    assert res["sessions"] == 20
    assert res["dataset_gate"]["dataset_gate_passed"] is True, res["dataset_gate"]
    assert res["dataset_gate"]["total_episodes"] == 20 and res["dataset_gate"]["quarantined_episodes"] == 0
    assert res["digital_twin_gate"]["digital_twin_gate_passed"] is True, res["digital_twin_gate"]
    assert res["digital_twin_gate"]["success_rate"] == 1.0 and res["digital_twin_gate"]["commercial_license_clean"] is True

    # Verify real videos (libx264 RGB .mp4 + lossless ffv1 gray12le depth .mkv), D2 wrench, and cropped 0-color point cloud
    lr_dir = out_6r / "lerobot_v3"
    assert (lr_dir / "videos/observation.images.wrist/chunk-000/file-000.mp4").is_file()
    assert (lr_dir / "videos/observation.images.front/chunk-000/file-000.mp4").is_file()
    assert (lr_dir / "videos/observation.images.wrist_depth/chunk-000/file-000.mkv").is_file()
    d_tbl = pq.read_table(lr_dir / "data/chunk-000/file-000.parquet", use_threads=False)
    assert "observation.wrench" in d_tbl.column_names
    assert max(w[2] for w in d_tbl["observation.wrench"].to_pylist()) > 3.0
    # MAJOR-1 regression: action[t] is post-step target q_{t+1} != pre-step observation.state[t], s_0 preserved, relative actions non-zero & pass gate
    st_arr = np.asarray(d_tbl["observation.state"].to_pylist(), dtype=np.float64)
    act_arr = np.asarray(d_tbl["action"].to_pylist(), dtype=np.float64)
    assert float(np.max(np.abs(act_arr - st_arr))) > 1e-3
    s0_dir = out_6r / "sessions" / "grc_pickplace_generic_6axis_e2_000"
    d1_ep0 = [json.loads(ln) for ln in (s0_dir / "joint_states.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert np.allclose(d1_ep0[0]["q"], [math.radians(v) for v in (0.0, 62.0, 115.0, 0.0, 93.0, 0.0)])
    assert float(np.max(np.abs(np.asarray(d1_ep0[0]["cmd_q"]) - np.asarray(d1_ep0[0]["q"])))) > 1e-4
    from PIL import Image
    env_chk = PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "u_chk0", backend="kinematic-cpu", img_size=32, seed=42)
    obs_chk0 = env_chk.reset(seed=42)
    assert np.array_equal(np.asarray(Image.open(s0_dir / "camera_d4/wrist_rgb_0000.png")), obs_chk0["wrist_rgb"])
    assert np.array_equal(np.asarray(Image.open(s0_dir / "camera_d4/wrist_depth_0000.png")), obs_chk0["wrist_depth_mm"])
    op_ep0 = json.loads((s0_dir / "operator_events.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert op_ep0["event"] == "operator_accept" and op_ep0["action"] == "accept_demo"
    rel_dir = tmp_path / "lerobot_v3_rel"
    sess_list = sorted((out_6r / "sessions").iterdir())
    export_lerobot_v3_dataset(sess_list, rel_dir, fps=30, task_description="pick_place_rel", robot_type="grc_cleanroom_pickplace", action_mode="relative", max_sync_skew_ns=1_000_000)
    rel_gate = evaluate_lerobot_dataset_gate(rel_dir, tmp_path / "rel_gate.json")
    assert rel_gate["dataset_gate_passed"] is True, rel_gate
    rel_tbl = pq.read_table(rel_dir / "data/chunk-000/file-000.parquet", use_threads=False)
    assert float(np.max(np.abs(np.asarray(rel_tbl["action"].to_pylist(), dtype=np.float64)))) > 1e-3

    # Secondary 7-DOF cobot oracle + cropped 0-color XYZ point cloud shape check
    env7 = PickPlaceWorkpieceGrcEnv(_fixture_yaml("ndof_cobot_7r.yaml"), tmp_path / "u7", backend="kinematic-cpu", img_size=32)
    obs7 = env7.reset(seed=9)
    assert obs7["point_cloud_xyz"].shape == (256, 3) and obs7["point_cloud_xyz"].dtype == np.float32
    with pytest.raises(ValueError, match="non_finite_joint_cmd"):
        env7.step(np.array([float("nan")] + [0.0] * 6), False)
    with pytest.raises(ValueError, match="non_finite_joint_cmd"):
        env7.step([True, False, True, False, False, False, False], False)  # type: ignore[arg-type]
    sess7, eps7, _ = collect_oracle_demos_to_sessions(_fixture_yaml("ndof_cobot_7r.yaml"), tmp_path / "oracle_7r", num_demos=2, fps=30, img_size=32)
    assert len(sess7) == 2 and all(e["success"] for e in eps7)

    # ManiSkill3 backend fails closed cleanly when mani_skill/sapien absent on Machine 1
    with pytest.raises(ImportError, match="maniskill3_backend_requires_linux_gpu_env"):
        PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "ms_fail", backend="maniskill3")

    # ManiSkill3 backend code-path verification with stubbed SAPIEN 3 (verifies ONLY cleanroom URDF + initial_pose before build_static + build_kinematic + gripper + substeps)
    import types
    loaded_urdfs: list[str] = []
    actors_built: list[tuple[str, str, Any]] = []
    actor_poses: dict[str, list[Any]] = {}
    step_calls = {"n": 0}
    last_qpos: list[np.ndarray] = []

    class _StubRobot:
        def __init__(self) -> None:
            self._q = np.zeros(8, dtype=np.float64)
        def get_qpos(self) -> np.ndarray:
            return self._q.copy()
        def set_qpos(self, q: np.ndarray) -> None:
            self._q = np.asarray(q, dtype=np.float64).copy(); last_qpos.append(self._q.copy())

    class _StubActor:
        def __init__(self, name: str, kind: str) -> None:
            self.name, self.kind = name, kind
        def set_pose(self, pose: Any) -> None:
            assert self.kind != "static", "SAPIEN 3 static actors must use initial_pose, not post-build set_pose"
            actor_poses.setdefault(self.name, []).append(pose)

    class _StubBuilder:
        def __init__(self) -> None:
            self.initial_pose: Any = None
        def add_box_collision(self, **_kw: Any) -> None: pass
        def add_box_visual(self, **_kw: Any) -> None: pass
        def build_static(self, name: str) -> _StubActor:
            assert self.initial_pose is not None; actors_built.append((name, "static", self.initial_pose)); return _StubActor(name, "static")
        def build_kinematic(self, name: str) -> _StubActor:
            assert self.initial_pose is not None; actors_built.append((name, "kinematic", self.initial_pose)); return _StubActor(name, "kinematic")
        def build(self, name: str) -> _StubActor:
            assert self.initial_pose is not None; actors_built.append((name, "dynamic", self.initial_pose)); return _StubActor(name, "dynamic")

    class _StubLoader:
        fix_root_link = False
        def load(self, path: str) -> _StubRobot:
            loaded_urdfs.append(path); return _StubRobot()

    class _StubScene:
        def set_timestep(self, _dt: float) -> None: pass
        def add_ground(self, _z: float) -> None: pass
        def create_urdf_loader(self) -> _StubLoader: return _StubLoader()
        def create_actor_builder(self) -> _StubBuilder: return _StubBuilder()
        def step(self) -> None: step_calls["n"] += 1

    stub_sapien = types.SimpleNamespace(
        Scene=_StubScene,
        Pose=lambda p: list(p),
        render=types.SimpleNamespace(RenderMaterial=lambda base_color: base_color),
    )
    orig_ms, orig_sp = sys.modules.get("mani_skill"), sys.modules.get("sapien")
    try:
        sys.modules["mani_skill"] = types.ModuleType("mani_skill")
        sys.modules["sapien"] = stub_sapien  # type: ignore[assignment]
        env_ms = PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "ms_stub", backend="maniskill3", img_size=32)
        env_ms.reset(seed=5)
        assert "steel_workpiece" in actor_poses and "target_tray" in actor_poses
        env_ms.step(env_ms.q_seed, True, dt_s=1.0 / 30.0)
        assert len(loaded_urdfs) == 1 and loaded_urdfs[0].endswith("_cleanroom.urdf")
        assert verify_urdf_cleanroom(Path(loaded_urdfs[0]))["cleanroom_passed"] is True
        assert [(nm, kd) for nm, kd, _ in actors_built] == [("worktable", "static"), ("steel_workpiece", "dynamic"), ("target_tray", "kinematic")]
        assert np.allclose(last_qpos[-1][6:8], [0.035, 0.035])
        assert step_calls["n"] == 3  # 33.3ms / 10ms = 3 physics substeps
    finally:
        if orig_ms is None: sys.modules.pop("mani_skill", None)
        else: sys.modules["mani_skill"] = orig_ms
        if orig_sp is None: sys.modules.pop("sapien", None)
        else: sys.modules["sapien"] = orig_sp

    # Regression checks: dt_s=nan rejected, num_points<2 rejected, out-of-limits policy flagged in D1/D10 & safety_reject_count
    with pytest.raises(ValueError, match="invalid_dt_s"):
        env7.step(env7.q_seed, False, dt_s=float("nan"))
    with pytest.raises(ValueError, match="invalid_num_points"):
        env7.get_cropped_point_cloud(num_points=1)
    oob_sess, oob_eps, _ = collect_oracle_demos_to_sessions(
        _fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "oob_pol", num_demos=1, fps=30, img_size=32,
        policy_fn=lambda obs: (obs["q"] + np.array([10.0, 0, 0, 0, 0, 0]), False),
    )
    assert oob_eps[0]["safety_reject_count"] == 48 and oob_eps[0]["success"] is False
    assert len((oob_sess[0] / "safety_events.jsonl").read_text(encoding="utf-8").splitlines()) == 48
    oob_op = json.loads((oob_sess[0] / "operator_events.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert oob_op["event"] == "operator_reject" and oob_op["action"] == "reject_demo"
    # Mid-episode placement followed by picking workpiece back up off goal tray MUST be marked success=False (no sticky OR)
    env_knock = PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "u_knock", backend="kinematic-cpu", img_size=32)
    env_knock.reset(seed=42)
    oracle_plan = env_knock.plan_oracle_trajectory(steps_per_phase=5)  # 40 steps -> lands on tray at step 35..39
    knock_steps = list(oracle_plan) + [(oracle_plan[-6][0], True)] * 4 + [(oracle_plan[0][0], True)] * 4  # steps 40..47 re-grasp & carry away
    idx_box = {"i": 0}
    def _knock_pol(_o: dict[str, Any]) -> tuple[np.ndarray, bool]:
        step = knock_steps[min(idx_box["i"], len(knock_steps) - 1)]; idx_box["i"] += 1; return step
    knock_sess, knock_eps, _ = collect_oracle_demos_to_sessions(
        _fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "knock_pol", num_demos=1, fps=30, img_size=32, policy_fn=_knock_pol,
    )
    assert knock_eps[0]["success"] is False
    knock_op = json.loads((knock_sess[0] / "operator_events.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert knock_op["event"] == "operator_reject" and knock_op["action"] == "reject_demo"

    # CLI smoke check for sim.maniskill3_grc_pickplace (--backend kinematic-cpu)
    cli_out = tmp_path / "cli_oracle"
    proc = subprocess.run(
        [sys.executable, "-m", "sim.maniskill3_grc_pickplace", "--robot-yaml", str(_fixture_yaml("robot_package_e2_valid.yaml")),
         "--output", str(cli_out), "--num-demos", "4", "--fps", "30", "--backend", "kinematic-cpu", "--img-size", "32"],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
    )
    assert proc.returncode == 0, proc.stderr
    cli_res = json.loads(proc.stdout.strip().splitlines()[-1])
    assert cli_res["ok"] is True and cli_res["sessions"] == 4


def test_digital_twin_policy_gate_fail_closed_and_gpu_artifacts_license_audit(tmp_path: Path) -> None:
    """Unit proof: evaluate_digital_twin_policy_gate fail-closed checks & Wave 3 GPU artifact license hygiene."""
    good_meta = {"policy_id": "dp3_pickplace_grc", "policy_version": "v1_0_0", "policy_sha256": VALID_SHA256, "license_spdx": "MIT"}
    good_ep = lambda i: {
        "episode_id": f"ep_{i}", "success": True, "safety_reject_count": 0, "fk_parity_max_err_m": 2.5e-6,
        "ood_max_energy_score": 1.2, "max_contact_force_n": 18.0, "steps": 48, "shadow_push_attempts": 0, "uses_noncommercial_assets": False,
    }
    good_eps = [good_ep(i) for i in range(10)]
    rep_ok = evaluate_digital_twin_policy_gate(good_meta, good_eps, tmp_path / "ok.json")
    assert rep_ok["digital_twin_gate_passed"] is True and len(rep_ok["report_sha256"]) == 64

    # Refuse overwrite
    with pytest.raises(FileExistsError):
        evaluate_digital_twin_policy_gate(good_meta, good_eps, tmp_path / "ok.json")

    # Reject forbidden licenses (AGPL-3.0, CC-BY-NC-4.0, All-Rights-Reserved)
    for bad_lic in ("AGPL-3.0", "CC-BY-NC-4.0", "All-Rights-Reserved", "GPL-3.0", ""):
        r = evaluate_digital_twin_policy_gate({**good_meta, "license_spdx": bad_lic}, good_eps, tmp_path / f"lic_{bad_lic or 'empty'}.json")
        assert r["digital_twin_gate_passed"] is False and r["commercial_license_clean"] is False

    # Reject noncommercial assets, safety rejects, shadow push violation, FK error > 1e-4 m, OOD > 5.0, force > 150 N, low SR
    bad_cases = [
        ("nc_asset", [{**good_ep(0), "uses_noncommercial_assets": True}] + good_eps[1:], "noncommercial_assets_detected"),
        ("safety_rej", [{**good_ep(0), "safety_reject_count": 1}] + good_eps[1:], "safety_shield_rejects_exceeded"),
        ("shadow_push", [{**good_ep(0), "shadow_push_attempts": 1}] + good_eps[1:], "shadow_canary_push_violation"),
        ("fk_err", [{**good_ep(0), "fk_parity_max_err_m": 2.0e-4}] + good_eps[1:], "fk_parity_error_exceeded"),
        ("ood_high", [{**good_ep(0), "ood_max_energy_score": 5.5}] + good_eps[1:], "ood_energy_score_exceeded"),
        ("force_high", [{**good_ep(0), "max_contact_force_n": 180.0}] + good_eps[1:], "contact_force_limit_exceeded"),
        ("low_sr", [{**good_ep(i), "success": (i < 7)} for i in range(10)], "success_rate_below_threshold"),
        ("nan_fk", [{**good_ep(0), "fk_parity_max_err_m": float("nan")}] + good_eps[1:], "invalid_episode_fields:0"),
        ("omitted_nc", [{k: v for k, v in good_ep(0).items() if k != "uses_noncommercial_assets"}] + good_eps[1:], "invalid_episode_fields:0"),
        ("omitted_sh", [{k: v for k, v in good_ep(0).items() if k != "shadow_push_attempts"}] + good_eps[1:], "invalid_episode_fields:0"),
        ("dup_eid", [{**good_ep(0), "episode_id": "ep_1"}] + good_eps[1:], "invalid_episode_fields:1"),
    ]
    for tag, eps, exp_reason in bad_cases:
        rep = evaluate_digital_twin_policy_gate(good_meta, eps, tmp_path / f"bad_{tag}.json")
        assert rep["digital_twin_gate_passed"] is False and exp_reason in rep["failure_reasons"], (tag, rep)
        if tag in ("nc_asset", "nan_fk", "omitted_nc", "omitted_sh", "dup_eid"):
            assert rep["commercial_license_clean"] is False

    # Reject bad dependency_licenses list on policy_meta
    for bad_deps in ([], ["MIT", "AGPL-3.0"], ["MIT", "CC-BY-NC-4.0"]):
        rd = evaluate_digital_twin_policy_gate({**good_meta, "dependency_licenses": bad_deps}, good_eps, tmp_path / f"deps_{len(bad_deps)}_{bad_deps[-1] if bad_deps else 'empty'}.json")
        assert rd["digital_twin_gate_passed"] is False and rd["commercial_license_clean"] is False
    rd_ok = evaluate_digital_twin_policy_gate({**good_meta, "dependency_licenses": ["MIT", "Apache-2.0", "BSD-3-Clause"]}, good_eps, tmp_path / "deps_ok.json")
    assert rd_ok["digital_twin_gate_passed"] is True and rd_ok["commercial_license_clean"] is True

    # Audit Wave 3 GPU artifacts: 0 AGPL/FastSAM/SAM-6D/download_asset, SAPIEN Apache-2.0, 0 vendored weight files
    req_txt = (REPO_ROOT / "training/requirements-gpu.txt").read_text(encoding="utf-8").lower()
    sh_txt = (REPO_ROOT / "training/run_v6_u7b_gpu.sh").read_text(encoding="utf-8")
    for forbidden in ("fastsam", "sam-6d", "download_asset", "groot-n1"):
        assert forbidden not in req_txt and forbidden not in sh_txt.lower()
    assert "sapien>=3.0.0b0" in req_txt and "apache-2.0" in req_txt.split("sapien>=3.0.0b0", 1)[1].splitlines()[0]
    assert "3D-Diffusion-Policy.git" in sh_txt and "MIT License" in sh_txt and "GRC_V6_U7B_WORK_DIR must be outside repo" in sh_txt
    assert "10#$NUM_DEMOS" in sh_txt and "^0{0,4}[1-9][0-9]{0,2}$" in sh_txt and "GRC_RUN_TAG" in sh_txt and 'ROBOT_BASE="$(basename -- "$ROBOT_YAML")"' in sh_txt
    assert not any(REPO_ROOT.rglob("*.pt")) and not any(REPO_ROOT.rglob("*.safetensors"))


def test_vla_lan_bridge_shadow_timeout_socket_isolation_and_arm_rollback() -> None:
    """MAJOR-3 + MINOR-1 regressions: submit_shadow_d9 fail-closed timeout/cancel & dedicated worker socket + arm() payload rollback."""
    import threading
    ctx = zmq.Context()
    stop_ev = threading.Event()
    perc_rep = ctx.socket(zmq.REP); perc_rep.setsockopt(zmq.LINGER, 0); perc_rep.setsockopt(zmq.RCVTIMEO, 50)
    perc_port = perc_rep.bind_to_random_port("tcp://127.0.0.1")
    hang_rep = ctx.socket(zmq.REP); hang_rep.setsockopt(zmq.LINGER, 0); hang_rep.setsockopt(zmq.RCVTIMEO, 50)
    hang_port = hang_rep.bind_to_random_port("tcp://127.0.0.1")
    ctrl_rep = ctx.socket(zmq.REP); ctrl_rep.setsockopt(zmq.LINGER, 0); ctrl_rep.setsockopt(zmq.RCVTIMEO, 50)
    ctrl_port = ctrl_rep.bind_to_random_port("tcp://127.0.0.1")

    arm_replies: list[dict[str, Any]] = [
        {"type": "VLA_STREAM_ARMED"},  # missing payload
        {"type": "VLA_STREAM_ARMED", "payload": {"session_epoch": 0, "vla_pub_endpoint": "tcp://127.0.0.1:5555"}},
        {"type": "VLA_STREAM_ARMED", "payload": {"session_epoch": True, "vla_pub_endpoint": "tcp://127.0.0.1:5555"}},
        {"type": "VLA_STREAM_ARMED", "payload": {"session_epoch": 2, "trusted_authority_cap_pct": 95, "vla_pub_endpoint": "tcp://127.0.0.1:5555"}},
        {"type": "VLA_STREAM_ARMED", "payload": {"session_epoch": 2, "lane": "ACTIVE_LEAF_SKILL", "vla_pub_endpoint": "tcp://127.0.0.1:5555"}},
        {"type": "VLA_STREAM_ARMED", "payload": {"session_epoch": 1 << 70, "vla_pub_endpoint": "tcp://127.0.0.1:5555"}},
    ]
    disarms_seen: list[str] = []
    perc_delay = {"s": 0.0}

    def _serve_perc() -> None:
        while not stop_ev.is_set():
            try: req = json.loads(perc_rep.recv_string())
            except zmq.Again: continue
            if perc_delay["s"] > 0.0: time.sleep(perc_delay["s"])
            mt = req.get("type")
            if mt == "GET_CANARY_SHADOW_STATE":
                perc_rep.send_string(json.dumps({"type": "CANARY_SHADOW_STATE", "payload": {"completed_count": 3}}))
            elif mt == "SUBMIT_SHADOW_POLICY_CHUNK":
                perc_rep.send_string(json.dumps({"type": "SHADOW_POLICY_CHUNK_ACCEPTED", "payload": {}}))
            else:
                perc_rep.send_string(json.dumps({"type": "PONG", "payload": {"echo": mt}}))

    def _serve_ctrl() -> None:
        while not stop_ev.is_set():
            try: req = json.loads(ctrl_rep.recv_string())
            except zmq.Again: continue
            mt = req.get("type")
            if mt == "ARM_VLA_STREAM":
                ctrl_rep.send_string(json.dumps(arm_replies.pop(0)))
            elif mt == "DISARM_VLA_STREAM":
                disarms_seen.append(req.get("correlation_id", ""))
                ctrl_rep.send_string(json.dumps({"type": "VLA_STREAM_DISARMED", "payload": {}}))
            else:
                ctrl_rep.send_string(json.dumps({"type": "ERR", "payload": {}}))

    t_p = threading.Thread(target=_serve_perc, daemon=True)
    t_c = threading.Thread(target=_serve_ctrl, daemon=True)
    t_p.start(); t_c.start()
    try:
        # 1. submit_shadow_d9 timeout when completed_count never advances -> TimeoutError, shadow_d9_submitted unchanged, main _perc_req intact
        with VlaLanBridge(BridgeEndpoints(controller_rep=f"tcp://127.0.0.1:{ctrl_port}", perception_rep=f"tcp://127.0.0.1:{perc_port}"), lane="SHADOW_CANARY", timeout_ms=1500) as br:
            with pytest.raises(TimeoutError, match="shadow_policy_timeout"):
                br.submit_shadow_d9({"x": 1}, "tmo-1", sync_controller_d1=False, timeout_s=0.15)
            assert br.shadow_d9_submitted == 0
            # Main-thread _perc_req must NOT be EFSM-corrupted by worker thread
            ping = br.send_perc("PING_MAIN", "m-1")
            assert ping["type"] == "PONG" and ping["payload"]["echo"] == "PING_MAIN"
            # 1b. Slow multi-RPC perception daemon MUST respect overall timeout_s budget (not ~3x timeout_s)
            perc_delay["s"] = 0.16
            t0_bud = time.monotonic()
            with pytest.raises(TimeoutError, match="shadow_policy_timeout"):
                br.submit_shadow_d9({"x": 1}, "tmo-budget", sync_controller_d1=False, timeout_s=0.22)
            assert (time.monotonic() - t0_bud) < 0.45 and br.shadow_d9_submitted == 0
            perc_delay["s"] = 0.0
            # 2. Invalid ARM_VLA_STREAM payloads (including lane mismatch & uint64 overflow) MUST fail closed & trigger DISARM_VLA_STREAM rollback
            for _ in range(6):
                with pytest.raises(ValueError, match="invalid_vla_armed_payload"):
                    br.arm(weld_arc_locked_off=True, trusted_authority_cap_pct=20)
                assert br.session_epoch == 0 and br._sub is None and br._push is None
            assert len(disarms_seen) == 6

        # 3. submit_shadow_d9 against completely silent/hanging perception REP -> fails closed promptly with TimeoutError
        with VlaLanBridge(BridgeEndpoints(controller_rep=f"tcp://127.0.0.1:{ctrl_port}", perception_rep=f"tcp://127.0.0.1:{hang_port}"), lane="SHADOW_CANARY", timeout_ms=1500) as br_h:
            with pytest.raises(TimeoutError, match="shadow_policy_timeout"):
                br_h.submit_shadow_d9({"x": 1}, "hang-1", sync_controller_d1=False, timeout_s=0.15)
            assert br_h.shadow_d9_submitted == 0
        # 4. submit_shadow_d9 with sync_controller_d1=True when controller REP is silent/hung -> worker cancelled cleanly, AND Lazy-Pirate REQ reset prevents EFSM
        with VlaLanBridge(BridgeEndpoints(controller_rep=f"tcp://127.0.0.1:{hang_port}", perception_rep=f"tcp://127.0.0.1:{perc_port}"), lane="SHADOW_CANARY", timeout_ms=150) as br_c:
            with pytest.raises(zmq.Again):
                br_c.submit_shadow_d9({"x": 1}, "ctrl-hang-1", sync_controller_d1=True, timeout_s=0.5)
            assert br_c.shadow_d9_submitted == 0
            # Subsequent send_ctrl MUST raise Again (timeout), NOT ZMQError EFSM!
            with pytest.raises(zmq.Again):
                br_c.send_ctrl("GET_VLA_STREAM_STATE", "post-hang-no-efsm")
    finally:
        stop_ev.set(); t_p.join(timeout=2.0); t_c.join(timeout=2.0)
        for s in (perc_rep, hang_rep, ctrl_rep): s.close(linger=0)
        ctx.destroy(linger=0)


def test_ntfs_junction_reparse_fail_closed(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """MAJOR-4 regression: real Windows mklink /J NTFS junctions rejected on URDF gen/parse, Oracle collector, and Digital Twin gate."""
    import os
    real_dir = tmp_path / "real_target"; real_dir.mkdir()
    shutil.copy2(_fixture_yaml("robot_package_e2_valid.yaml"), real_dir / "pkg.yaml")
    real_urdf = real_dir / "valid.urdf"
    generate_urdf_from_package_yaml(real_dir / "pkg.yaml", real_urdf)
    junc_dir = tmp_path / "junc_dir"
    created_juncs: list[Path] = []
    def _mk_junc(link_p: Path, target_p: Path) -> None:
        if sys.platform == "win32":
            r = subprocess.run(["cmd", "/c", "mklink", "/J", str(link_p), str(target_p)], capture_output=True, text=True, check=False)
            assert r.returncode == 0, r.stderr + r.stdout
        else:
            os.symlink(target_p, link_p)
        created_juncs.append(link_p)
    good_meta = {"policy_id": "dp3_junc", "policy_version": "v1_0_0", "policy_sha256": VALID_SHA256, "license_spdx": "MIT"}
    good_eps = [{"episode_id": f"ep_{i}", "success": True, "safety_reject_count": 0, "fk_parity_max_err_m": 1e-6, "ood_max_energy_score": 0.5, "max_contact_force_n": 10.0, "steps": 10, "shadow_push_attempts": 0, "uses_noncommercial_assets": False} for i in range(10)]
    try:
        _mk_junc(junc_dir, real_dir)
        # 1. URDF generator / cleanroom audit / parser through junction dir (both absolute and relative CWD inside junction)
        with pytest.raises(ValueError, match="invalid_package_yaml"):
            generate_urdf_from_package_yaml(junc_dir / "pkg.yaml", tmp_path / "out1.urdf")
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            generate_urdf_from_package_yaml(real_dir / "pkg.yaml", junc_dir / "out2.urdf")
        with pytest.raises(ValueError, match="invalid_urdf_path"):
            verify_urdf_cleanroom(junc_dir / "valid.urdf")
        with pytest.raises(ValueError, match="invalid_urdf_path"):
            parse_urdf_file(junc_dir / "valid.urdf")
        # Pre-planted junction at tmp_p for URDF output
        out3 = tmp_path / "out3.urdf"; _mk_junc(tmp_path / "out3.urdf.tmp", real_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            generate_urdf_from_package_yaml(real_dir / "pkg.yaml", out3)

        # 2. Oracle collector: junction root AND pre-planted junction at camera_d4
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            collect_oracle_demos_to_sessions(real_dir / "pkg.yaml", junc_dir / "oracle_in_junc", num_demos=1, img_size=32)
        ora_root = tmp_path / "ora_cam_junc"; s0 = ora_root / "sessions" / "grc_pickplace_generic_6axis_e2_000"; s0.mkdir(parents=True)
        _mk_junc(s0 / "camera_d4", real_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            collect_oracle_demos_to_sessions(real_dir / "pkg.yaml", ora_root, num_demos=1, img_size=32)
        # Pre-planted junction at individual PNG frame inside camera_d4 & at run_oracle_to_lerobot_pipeline output
        ora_png = tmp_path / "ora_png_junc"; c0 = ora_png / "sessions" / "grc_pickplace_generic_6axis_e2_000" / "camera_d4"; c0.mkdir(parents=True)
        _mk_junc(c0 / "wrist_rgb_0000.png", real_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            collect_oracle_demos_to_sessions(real_dir / "pkg.yaml", ora_png, num_demos=1, img_size=32)
        pipe_j = tmp_path / "pipe_lr_junc"; pipe_j.mkdir(); _mk_junc(pipe_j / "lerobot_v3", real_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            run_oracle_to_lerobot_pipeline(real_dir / "pkg.yaml", pipe_j, num_demos=1, img_size=32)

        # 3. evaluate_digital_twin_policy_gate: output inside junction, pre-planted .tmp junction, AND relative path from junction CWD
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            evaluate_digital_twin_policy_gate(good_meta, good_eps, junc_dir / "gate.json")
        gate_out = tmp_path / "gate_tmp_junc.json"; _mk_junc(tmp_path / "gate_tmp_junc.json.tmp", real_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            evaluate_digital_twin_policy_gate(good_meta, good_eps, gate_out)
        monkeypatch.chdir(junc_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            evaluate_digital_twin_policy_gate(good_meta, good_eps, Path("rel_gate.json"))
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            generate_urdf_from_package_yaml(real_dir / "pkg.yaml", Path("rel_out.urdf"))
    finally:
        monkeypatch.undo()
        for jp in reversed(created_juncs):
            try:
                if sys.platform == "win32": jp.rmdir()
                else: jp.unlink()
            except OSError: pass
