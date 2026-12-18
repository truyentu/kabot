"""Wave 3 V6-U7B verification: ManiSkill3 Vulkan/PhysX/set_qvel + DP3 (MIT) Adapter + Live 2-Daemon SHADOW_CANARY/ACTIVE_LEAF_SKILL."""
from __future__ import annotations

import json
import math
import os
import shutil
import socket
import subprocess
import sys
import types
from pathlib import Path
from typing import Any

import numpy as np
import pyarrow.parquet as pq
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.lerobot_converter import export_lerobot_v3_dataset
from sim.grc_urdf_generator import compute_urdf_fk
from sim.maniskill3_grc_pickplace import (
    _GRASP_DZ,
    PickPlaceWorkpieceGrcEnv,
    collect_oracle_demos_to_sessions,
    compute_wrist_camera_extrinsics,
    run_oracle_to_lerobot_pipeline,
    sample_cropped_xyz_fg_bg,
)
from sim.vla_lan_bridge import BridgeEndpoints
from tests.test_v6_u6_wave2_e2e import (
    _LiveDaemon,
    _find_workspace_root,
    _home_and_balance_accepts_to_auto,
    _spawn_controller_daemon,
    _spawn_perception_daemon,
    _teardown_resources,
)
from training.dp3_grc_adapter import (
    DP3_LICENSE_SPDX,
    DP3_MIT_PINNED_COMMIT,
    DP3_USE_PC_COLOR,
    Dp3GrcPolicy,
    audit_dp3_mit_repo,
    build_shadow_policy_d9_payload,
    compute_energy_score_joint,
    depth_frame_to_cropped_xyz,
    evaluate_dp3_digital_twin,
    load_dp3_policy,
    load_lerobot_v3_dp3_dataset,
    run_dp3_live_bridge_eval,
    train_dp3_policy,
    validate_xyz_point_cloud,
)


def _fixture_yaml(name: str) -> Path:
    p = _find_workspace_root() / "repo-controller-app/tests/fixtures" / name
    assert p.is_file(), f"Missing robot fixture YAML: {p}"
    return p


def _find_git_bash() -> str:
    for cand in (r"C:\Program Files\Git\bin\bash.exe", r"C:\Program Files\Git\usr\bin\bash.exe"):
        if Path(cand).is_file():
            return cand
    found = shutil.which("bash")
    assert found is not None, "Git Bash required for shell preflight verification"
    return found


def test_maniskill3_vulkan_cameras_set_qvel_and_physx_contact_sensor(tmp_path: Path) -> None:
    """Closes V6-U7A-DEBT-01 #1: full SAPIEN 3 Vulkan Color/Position cameras, set_qvel(0), and PhysX get_contacts()."""
    qvel_calls: list[np.ndarray] = []
    obj_lin_vel_calls: list[np.ndarray] = []
    obj_ang_vel_calls: list[np.ndarray] = []
    cam_poses: dict[str, list[Any]] = {}
    render_calls = {"update": 0, "take": 0}
    render_snap: dict[str, Any] = {}
    lights: list[str] = []
    contact_mode = {"kind": "valid"}
    cam_mode = {"kind": "normal"}

    class _Pose:
        def __init__(self, p: Any, q: Any = (1.0, 0.0, 0.0, 0.0)) -> None:
            self.p = list(p)
            self.q = list(q)

    class _Link:
        def __init__(self, name: str) -> None:
            self.name = name
            self.entity = self

    class _StubJoint:
        def __init__(self, idx: int) -> None:
            self.idx = idx
            self.drive_props: list[tuple[float, float]] = []
            self.drive_targets: list[float] = []
            self.drive_vel_targets: list[float] = []
        def set_drive_property(self, stiffness: float, damping: float, **_kw: Any) -> None:
            self.drive_props.append((float(stiffness), float(damping)))
        def set_drive_target(self, target: float) -> None:
            self.drive_targets.append(float(target))
        def set_drive_velocity_target(self, target: float) -> None:
            self.drive_vel_targets.append(float(target))

    class _StubRobot:
        def __init__(self) -> None:
            self._q = np.zeros(8, dtype=np.float64)
            self._links = [_Link("base_link"), _Link("tcp_link"), _Link("gripper_left_finger")]
            self._joints = [_StubJoint(i) for i in range(8)]
        def get_qpos(self) -> np.ndarray: return self._q.copy()
        def set_qpos(self, q: np.ndarray) -> None: self._q = np.asarray(q, dtype=np.float64).copy()
        def set_qvel(self, qv: np.ndarray) -> None: qvel_calls.append(np.asarray(qv, dtype=np.float64).copy())
        def get_links(self) -> list[_Link]: return list(self._links)
        def get_active_joints(self) -> list[_StubJoint]: return list(self._joints)

    class _StubDynComp:
        def __init__(self, kin: bool = False) -> None: self.kinematic = kin
        def set_linear_velocity(self, v: np.ndarray) -> None:
            assert not self.kinematic, "kinematic component must not have velocity set"
            obj_lin_vel_calls.append(np.asarray(v, dtype=np.float64).copy())
        def set_angular_velocity(self, v: np.ndarray) -> None:
            assert not self.kinematic, "kinematic component must not have velocity set"
            obj_ang_vel_calls.append(np.asarray(v, dtype=np.float64).copy())

    class _StubActor:
        """Faithful SAPIEN 3 ECS Entity: velocity setters live on PhysxRigidDynamicComponent, NOT on Entity!"""
        def __init__(self, name: str, kind: str) -> None:
            self.name, self.kind, self.entity, self.pose = name, kind, self, None
            self._dyn = _StubDynComp(kin=(kind == "kinematic")) if kind != "static" else None
            self.components = [self._dyn] if self._dyn is not None else []
        def set_pose(self, pose: Any) -> None:
            assert self.kind != "static"
            self.pose = pose
        def find_component_by_type(self, cls: Any) -> Any:
            return self._dyn if (self._dyn is not None and cls is _StubDynComp) else None

    class _StubCamera:
        def __init__(self, name: str, width: int, height: int) -> None:
            self.name, self.w, self.h = name, width, height
            self.entity = types.SimpleNamespace(set_pose=lambda pose: cam_poses.setdefault(name, []).append(pose))
        def take_picture(self) -> None:
            render_calls["take"] += 1
        def get_model_matrix(self) -> np.ndarray:
            if cam_mode["kind"] == "nan_c2w":
                m = np.eye(4, dtype=np.float64); m[0, 3] = float("nan"); return m
            m = np.eye(4, dtype=np.float64)
            m[:3, 3] = [1.62, 0.0, 0.85]
            return m
        def get_picture(self, tex: str) -> np.ndarray:
            if tex == "Color":
                if cam_mode["kind"] == "bad_color_dtype":
                    return np.zeros((self.h, self.w, 3), dtype=np.int64)
                if cam_mode["kind"] == "nan_color":
                    a = np.full((self.h, self.w, 4), 0.5, dtype=np.float32); a[0, 0, 0] = float("nan"); return a
                val = (0.8, 0.2, 0.1, 1.0) if self.name == "wrist" else (0.1, 0.4, 0.9, 1.0)
                return np.full((self.h, self.w, 4), val, dtype=np.float32)
            assert tex == "Position"
            if cam_mode["kind"] == "bad_pos_shape":
                return np.zeros((self.h, self.w, 3), dtype=np.float32)
            pos = np.zeros((self.h, self.w, 4), dtype=np.float32)
            pos[..., 3] = 1.0  # sky/far plane default
            if cam_mode["kind"] == "empty_crop":
                pos[2:6, 2:6] = [10.0, 10.0, -0.50, 0.5]  # valid depth, outside workspace box
                return pos
            if cam_mode["kind"] == "mixed_fg_bg":
                # 200 background table pixels (world z = 0.85 - 0.35 = 0.50 m) + 20 workpiece FG pixels (world z = 0.85 - 0.29 = 0.56 m)
                pos[1:15, 1:15] = [0.00, 0.00, -0.35, 0.5]
                pos[6:10, 6:11] = [0.01, -0.02, -0.29, 0.5]
                return pos
            # Valid workspace pixels (depth 0.32 m -> world z = 0.85 - 0.32 = 0.53 m inside [0.48, 0.90])
            pos[4:12, 4:12] = [0.01, -0.02, -0.32, 0.5]
            # Out-of-range near/far & NaN pixels must map to depth=0 and be excluded from point cloud
            pos[0, 0] = [0.0, 0.0, -0.05, 0.1]
            pos[0, 1] = [0.0, 0.0, -3.50, 0.8]
            pos[0, 2] = [float("nan"), 0.0, -0.40, 0.5]
            return pos

    class _ContactPt:
        def __init__(self, imp: list[float], pos: list[float] | None = None) -> None:
            self.impulse = np.array(imp, dtype=np.float64)
            self.position = np.array(pos, dtype=np.float64) if pos is not None else None

    class _Contact:
        def __init__(self, b0: Any, b1: Any, pts: list[_ContactPt]) -> None:
            self.bodies = (b0, b1)
            self.points = pts

    built_actors: dict[str, _StubActor] = {}
    built_robot: list[_StubRobot] = []

    class _StubBuilder:
        def __init__(self) -> None: self.initial_pose: Any = None
        def add_box_collision(self, **_kw: Any) -> None: pass
        def add_box_visual(self, **_kw: Any) -> None: pass
        def _mk(self, name: str, kind: str) -> _StubActor:
            a = _StubActor(name, kind); built_actors[name] = a; return a
        def build_static(self, name: str) -> _StubActor: return self._mk(name, "static")
        def build_kinematic(self, name: str) -> _StubActor: return self._mk(name, "kinematic")
        def build(self, name: str) -> _StubActor: return self._mk(name, "dynamic")

    class _StubLoader:
        fix_root_link = False
        def load(self, _path: str) -> _StubRobot:
            r = _StubRobot(); built_robot.append(r); return r

    class _StubScene:
        def set_timestep(self, _dt: float) -> None: pass
        def add_ground(self, _z: float) -> None: pass
        def set_ambient_light(self, _rgb: list[float]) -> None: lights.append("ambient")
        def add_directional_light(self, _d: list[float], _rgb: list[float]) -> None: lights.append("dir")
        def create_urdf_loader(self) -> _StubLoader: return _StubLoader()
        def create_actor_builder(self) -> _StubBuilder: return _StubBuilder()
        def add_camera(self, name: str, width: int, height: int, **_kw: Any) -> _StubCamera:
            if cam_mode["kind"] == "vulkan_init_fail":
                raise RuntimeError("vulkan_icd_missing")
            return _StubCamera(name, width, height)
        def update_render(self) -> None:
            render_calls["update"] += 1
            if built_robot and "steel_workpiece" in built_actors:
                render_snap["q"] = built_robot[0]._q.copy()
                render_snap["obj_p"] = list(built_actors["steel_workpiece"].pose.p) if built_actors["steel_workpiece"].pose is not None else None
        def step(self) -> None:
            # Simulate gravity droop & solver drift during physics substeps; step() MUST re-sync before update_render()!
            if built_robot:
                built_robot[0]._q = built_robot[0]._q + 0.25
            if "steel_workpiece" in built_actors:
                built_actors["steel_workpiece"].pose = _Pose([9.0, 9.0, 0.1])
        def get_contacts(self) -> list[_Contact]:
            if contact_mode["kind"] == "nan_impulse":
                return [_Contact(built_robot[0]._links[2], built_actors["steel_workpiece"], [_ContactPt([float("nan"), 0.0, 0.1])])]
            if contact_mode["kind"] == "ghost_only":
                return [
                    _Contact(built_robot[0]._links[0], _Link("ground"), [_ContactPt([0.0, 0.0, 2.0], [0.0, 0.0, 0.0])]),  # base_link vs ground -> ignored
                    _Contact(built_actors["steel_workpiece"], built_actors["worktable"], [_ContactPt([0.0, 0.0, 0.5], [1.62, -0.08, 0.50])]),  # untouched workpiece -> ignored
                    _Contact(built_robot[0]._links[1], built_robot[0]._links[2], [_ContactPt([0.0, 0.5, 0.0], [1.72, 0.02, 0.80])]),  # internal EE self-contact -> ignored
                ]
            if contact_mode["kind"] == "reversed_and_bg":
                return [
                    _Contact(built_actors["worktable"], _Link("ground"), [_ContactPt([9.0, 9.0, 9.0])]),
                    _Contact(built_actors["steel_workpiece"], built_robot[0]._links[2], [_ContactPt([0.0, 0.0, -0.12])]),  # EE is bodies[1] -> sgn=-1 -> +12 N
                ]
            if contact_mode["kind"] == "grasped_tray":
                return [
                    _Contact(built_robot[0]._links[2], built_actors["steel_workpiece"], [_ContactPt([0.0, 0.8, 0.0])]),  # internal grasp squeeze -> canceled!
                    _Contact(built_actors["steel_workpiece"], built_actors["target_tray"], [_ContactPt([0.0, 0.0, 0.09], [1.65, 0.08, 0.51])]),  # external tray reaction -> +9 N
                ]
            return [
                _Contact(built_actors["worktable"], _Link("ground"), [_ContactPt([50.0, 0.0, 0.0])]),
                _Contact(built_robot[0]._links[0], _Link("ground"), [_ContactPt([0.0, 0.0, 3.0], [0.0, 0.0, 0.0])]),
                _Contact(built_robot[0]._links[2], built_actors["steel_workpiece"], [_ContactPt([0.02, -0.01, 0.15], [1.62, 0.10, 0.55])]),
            ]

    stub_sapien = types.SimpleNamespace(
        Scene=_StubScene, Pose=_Pose,
        physx=types.SimpleNamespace(PhysxRigidDynamicComponent=_StubDynComp),
        render=types.SimpleNamespace(RenderMaterial=lambda base_color: base_color),
    )
    orig_ms, orig_sp = sys.modules.get("mani_skill"), sys.modules.get("sapien")
    try:
        sys.modules["mani_skill"] = types.ModuleType("mani_skill")
        sys.modules["sapien"] = stub_sapien  # type: ignore[assignment]

        env = PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "ms_full", backend="maniskill3", img_size=16)
        assert env.sensor_source == "maniskill3_vulkan_physx"
        assert lights == ["ambient", "dir"]
        assert "front" in cam_poses and abs(float(np.linalg.norm(cam_poses["front"][0].q)) - 1.0) < 1e-9

        obs0 = env.reset(seed=7)
        assert len(qvel_calls) == 1 and np.all(qvel_calls[-1] == 0.0)
        assert len(obj_lin_vel_calls) == 1 and len(obj_ang_vel_calls) == 1
        assert np.allclose(obs0["wrench"], 0.0)  # Fresh reset must NOT read stale contacts from prior episode
        # Real Vulkan RGB & Depth (not synthetic gray 48,52,58)
        assert tuple(int(c) for c in obs0["wrist_rgb"][0, 0]) == (204, 51, 26)
        assert tuple(int(c) for c in obs0["front_rgb"][0, 0]) == (26, 102, 230)
        assert int(obs0["wrist_depth_mm"][6, 6]) == 320
        assert int(obs0["wrist_depth_mm"][0, 0]) == 0 and int(obs0["wrist_depth_mm"][0, 1]) == 0 and int(obs0["wrist_depth_mm"][0, 2]) == 0
        # Cropped world XYZ point cloud from Vulkan Position + model_matrix (0 color)
        pc0 = obs0["point_cloud_xyz"]
        assert pc0.shape == (256, 3) and pc0.dtype == np.float32 and np.allclose(pc0[0], [1.63, -0.02, 0.53], atol=1e-5)

        # Verify zero self-occlusion of wrist camera ray against ALL robot wrist/flange/finger links
        tf_s, _, _ = compute_urdf_fk(env.urdf, env.q_seed)
        c_pos, r_sap, c2w_ext = compute_wrist_camera_extrinsics(tf_s)
        ray_w = r_sap[:, 0]
        for lk_nm, rad in (("link_5", 0.032), ("link_6", 0.028), ("flange_link", 0.026), ("tcp_link", 0.018)):
            _, p_lk, _ = compute_urdf_fk(env.urdf, env.q_seed, lk_nm)
            t_p = float(np.dot(p_lk - c_pos, ray_w))
            perp = float(np.linalg.norm((p_lk - c_pos) - t_p * ray_w))
            assert not (0.0 < t_p < 0.28 and perp < rad), (lk_nm, t_p, perp, rad)
        # Verify < 2 mm 3D world-frame parity between OpenGL Position @ c2w and depth_frame_to_cropped_xyz(..., c2w_opengl=c2w)
        sz_p = 32; f_p = 0.5 * sz_p / math.tan(0.5 * math.radians(60.0))
        p_true = np.array([1.63, -0.05, 0.56], dtype=np.float64)
        p_gl = (p_true - c_pos) @ c2w_ext[:3, :3]; d_true = -float(p_gl[2])
        u_i = int(round(0.5 * (sz_p - 1) + f_p * float(p_gl[0]) / d_true))
        v_i = int(round(0.5 * (sz_p - 1) - f_p * float(p_gl[1]) / d_true))
        p_gl_pix = np.array([(u_i - 0.5 * (sz_p - 1)) * d_true / f_p, -(v_i - 0.5 * (sz_p - 1)) * d_true / f_p, -d_true])
        p_vk_w = p_gl_pix @ c2w_ext[:3, :3].T + c2w_ext[:3, 3]
        d_grid = np.zeros((sz_p, sz_p), dtype=np.float64); d_grid[v_i, u_i] = d_true
        pc_rec = depth_frame_to_cropped_xyz(d_grid, num_points=4, c2w_opengl=c2w_ext)
        assert float(np.linalg.norm(pc_rec[0] - p_vk_w)) < 1e-4

        # Verify PD drive property configured on all active joints in _init_maniskill3_cleanroom
        assert len(built_robot[0]._joints) == 8
        assert all(j.drive_props == [(1e4, 1e3)] for j in built_robot[0]._joints)
        # Verify zero initial overlap between steel_workpiece and target_tray, and goal sits ON target_tray top (tz + 0.010 + 0.030)
        assert abs(float(obs0["obj_xyz"][2]) - (env.ws["table_z"] + 0.030)) < 1e-9
        assert abs(float(obs0["goal_xyz"][2]) - (env.ws["table_z"] + 0.040)) < 1e-9
        assert abs(float(obs0["goal_xyz"][1] - obs0["obj_xyz"][1])) >= 0.10 - 1e-9

        # Step: PD drive_target, post-step re-sync defeats gravity droop before update_render(), real PhysX force = [2, -1, 15] N
        obs1, _ = env.step(env.q_seed, True, dt_s=1.0 / 30.0)
        assert len(qvel_calls) == 3 and all(np.all(v == 0.0) for v in qvel_calls)
        assert render_calls["update"] == 2 and render_calls["take"] == 4
        assert np.allclose(render_snap["q"][:6], obs1["q"], atol=1e-12)
        assert np.allclose(render_snap["obj_p"], obs1["obj_xyz"], atol=1e-12)
        assert all(abs(built_robot[0]._joints[k].drive_targets[-1] - float(obs1["q"][k])) < 1e-12 for k in range(6))
        assert np.allclose(obs1["wrench"][:3], [2.0, -1.0, 15.0], atol=1e-6)
        assert float(np.linalg.norm(obs1["wrench"][3:])) > 0.0

        # Base-ground, untouched workpiece-table, and internal EE self-contact MUST report exact 0 N / 0 Nm
        contact_mode["kind"] = "ghost_only"
        obs_ghost, _ = env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        assert np.allclose(obs_ghost["wrench"], 0.0, atol=1e-9)

        # Reversed body pair (steel_workpiece, gripper_left_finger) flips sign cleanly while bg still ignored
        contact_mode["kind"] = "reversed_and_bg"
        obs2, _ = env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        assert np.allclose(obs2["wrench"][:3], [0.0, 0.0, 12.0], atol=1e-6)

        # While grasped: gripper fingers close to 0.003 (exact 60 mm workpiece width, 0 mm penetration), tcp_link stays >= 10 mm clear
        # of workpiece top (_GRASP_DZ = 0.058), and internal squeeze cancels while external workpiece<->tray contact reads +9 N
        env.grasped = True; contact_mode["kind"] = "grasped_tray"
        obs_gr, _ = env.step(env.q_seed, True, dt_s=1.0 / 30.0)
        assert np.allclose(obs_gr["wrench"][:3], [0.0, 0.0, 9.0], atol=1e-6)
        assert np.allclose(render_snap["q"][6:8], [0.003, 0.003], atol=1e-12)
        assert all(abs(built_robot[0]._joints[k].drive_targets[-1] - 0.003) < 1e-12 for k in (6, 7))
        assert float(obs_gr["tcp_xyz"][2] - obs_gr["obj_xyz"][2]) >= _GRASP_DZ - 1e-9
        # Release over target_tray -> workpiece sits on tray top (table_z + 0.040), zero penetration!
        env.obj_xyz = env.goal_xyz.copy()
        q_over_goal, _ = env.plan_oracle_trajectory(steps_per_phase=2)[-4]
        env.grasped = True
        obs_rel, _ = env.step(q_over_goal, False, dt_s=1.0 / 30.0)
        assert not env.grasped and abs(float(obs_rel["obj_xyz"][2]) - (env.ws["table_z"] + 0.040)) < 1e-9

        # Mixed Vulkan frame (200 table BG pixels @ z=0.50 + 20 workpiece FG pixels @ z=0.56):
        # MUST yield exact deterministic 75% FG / 25% BG parity with depth_frame_to_cropped_xyz (Spec/Code MAJOR-2)!
        cam_mode["kind"] = "mixed_fg_bg"
        obs_mix, _ = env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        pc_vk = env.get_cropped_point_cloud(num_points=64)
        pc_vk2 = env.get_cropped_point_cloud(num_points=64)
        assert np.array_equal(pc_vk, pc_vk2)
        fg_cnt = int(np.sum(pc_vk[:, 2] > 0.505))
        assert fg_cnt == 48 and (64 - fg_cnt) == 16, f"Expected 48/16 (75%/25%) FG/BG, got {fg_cnt}/{64 - fg_cnt}"
        assert np.array_equal(pc_vk, sample_cropped_xyz_fg_bg(env._ms_last_pc_world, 64, world_frame=True))
        # Also reject excessive dt_s > 1.0 fail-closed (Code MINOR-5) and bool point cloud in sample_cropped_xyz_fg_bg
        for bad_dt in (1.5, 1e9, True, -0.01):
            with pytest.raises(ValueError, match="invalid_dt_s"):
                env.step(env.q_seed, False, dt_s=bad_dt)  # type: ignore[arg-type]
        with pytest.raises(ValueError, match="invalid_point_cloud_shape"):
            sample_cropped_xyz_fg_bg(np.ones((10, 3), dtype=np.bool_), 8)

        # Verify 7R (ndof_cobot_7r) reset + full Oracle trajectory has ZERO table/workpiece/tray penetration
        env7 = PickPlaceWorkpieceGrcEnv(_fixture_yaml("ndof_cobot_7r.yaml"), tmp_path / "u7_clr", backend="kinematic-cpu", img_size=16)
        for sd7 in (42, 50, 55, 58, 59, 61):
            o7 = env7.reset(seed=sd7)
            assert float(o7["tcp_xyz"][2]) - 0.026 >= env7.ws["table_z"] + 0.05, (sd7, o7["tcp_xyz"])
            for qc7, gr7 in env7.plan_oracle_trajectory(steps_per_phase=6):
                o7, ok7 = env7.step(qc7, gr7, dt_s=1.0 / 30.0)
                assert float(o7["tcp_xyz"][2]) - 0.026 >= env7.ws["table_z"] - 1e-4
                dxy7 = max(abs(float(o7["tcp_xyz"][0] - o7["obj_xyz"][0])), abs(float(o7["tcp_xyz"][1] - o7["obj_xyz"][1])))
                if dxy7 < 0.056:
                    assert (float(o7["tcp_xyz"][2]) - 0.026) - (float(o7["obj_xyz"][2]) + 0.030) >= -1e-4
            assert ok7 is True

        # Empty cropped workspace -> finite zero point cloud (never crashes)
        cam_mode["kind"] = "empty_crop"
        obs_empty, _ = env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        assert obs_empty["point_cloud_xyz"].shape == (256, 3) and np.all(obs_empty["point_cloud_xyz"] == 0.0)

        # Fail-closed checks: bad color dtype, NaN color, bad Position shape, NaN model matrix, NaN PhysX impulse, Vulkan init failure
        for mode_k, match_s in (("bad_color_dtype", "invalid_vulkan_color_dtype"), ("nan_color", "non_finite_vulkan_color"),
                                ("bad_pos_shape", "invalid_vulkan_position_shape"), ("nan_c2w", "invalid_vulkan_model_matrix")):
            cam_mode["kind"] = mode_k
            with pytest.raises(ValueError, match=match_s):
                env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        cam_mode["kind"] = "normal"
        contact_mode["kind"] = "nan_impulse"
        with pytest.raises(ValueError, match="non_finite_physx_impulse"):
            env.step(env.q_seed, False, dt_s=1.0 / 30.0)
        cam_mode["kind"] = "vulkan_init_fail"
        with pytest.raises(RuntimeError, match="vulkan_icd_missing"):
            PickPlaceWorkpieceGrcEnv(_fixture_yaml("robot_package_e2_valid.yaml"), tmp_path / "ms_vk_fail", backend="maniskill3", img_size=16)
    finally:
        if orig_ms is None: sys.modules.pop("mani_skill", None)
        else: sys.modules["mani_skill"] = orig_ms
        if orig_sp is None: sys.modules.pop("sapien", None)
        else: sys.modules["sapien"] = orig_sp


def test_dp3_lerobot_v3_loader_quarantine_0color_and_energy_score_parity(tmp_path: Path) -> None:
    """Unit proof: LeRobot v3 loader quarantine isolation, tamper fail-closed, 0-color PC contract, Energy Score parity."""
    # Build dataset with 12 clean demos + 2 safety-rejected quarantined demos
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    s_clean, _, _ = collect_oracle_demos_to_sessions(yaml_6r, tmp_path / "clean_src", num_demos=12, fps=30, img_size=32, seed=10)
    s_oob, _, _ = collect_oracle_demos_to_sessions(
        yaml_6r, tmp_path / "oob_src", num_demos=2, fps=30, img_size=32, seed=90,
        policy_fn=lambda o: (o["q"] + np.array([10.0, 0, 0, 0, 0, 0]), False),
    )
    # Rename OOB session IDs uniquely before combining
    comb_sessions = list(s_clean)
    for i, sd in enumerate(s_oob):
        nd = tmp_path / f"quar_sess_{i}"
        shutil.copytree(sd, nd)
        for fn in ("meta.json", "summary.json", "operator_events.jsonl", "safety_events.jsonl"):
            p = nd / fn
            p.write_text(p.read_text(encoding="utf-8").replace(sd.name, nd.name), encoding="utf-8")
        comb_sessions.append(nd)
    lr_dir = tmp_path / "lerobot_mixed"
    export_lerobot_v3_dataset(comb_sessions, lr_dir, fps=30, task_description="pickplace_mix", robot_type="grc_6r", action_mode="absolute", max_sync_skew_ns=1_000_000)

    ds = load_lerobot_v3_dp3_dataset(lr_dir, splits=("train",), n_obs_steps=2, horizon=8, num_points=64, seed=42)
    assert ds["episodes_loaded"] >= 6 and ds["quarantine_excluded"] == 2
    assert ds["obs_pc"].shape[1:] == (2, 64, 3) and ds["obs_pc"].dtype == np.float32
    assert ds["obs_state"].shape[1:] == (2, 6) and ds["actions"].shape[1:] == (8, 6)
    assert np.all(np.isfinite(ds["obs_pc"])) and np.all(np.isfinite(ds["obs_state"])) and np.all(np.isfinite(ds["actions"]))

    # Quarantine split MUST be rejected fail-closed
    with pytest.raises(ValueError, match="invalid_or_forbidden_split"):
        load_lerobot_v3_dp3_dataset(lr_dir, splits=("quarantine",))  # type: ignore[arg-type]

    # 6-channel XYZRGB / bool / NaN point cloud MUST fail closed
    assert DP3_USE_PC_COLOR is False and DP3_LICENSE_SPDX == "MIT"
    with pytest.raises(ValueError, match="dp3_requires_xyz_0color_point_cloud"):
        validate_xyz_point_cloud(np.zeros((64, 6), dtype=np.float32))
    with pytest.raises(ValueError, match="dp3_requires_xyz_0color_point_cloud"):
        validate_xyz_point_cloud(np.ones((64, 3), dtype=np.bool_))
    with pytest.raises(ValueError, match="non_finite_point_cloud"):
        validate_xyz_point_cloud(np.full((64, 3), float("nan"), dtype=np.float32))
    with pytest.raises(ValueError, match="dp3_forbids_pc_color"):
        train_dp3_policy(lr_dir, tmp_path / "no_color.npz", backend="smoke-knn", use_pc_color=True)

    # Tampered data parquet -> SHA-256 mismatch fail-closed
    lr_tamper = tmp_path / "lerobot_tamper"
    shutil.copytree(lr_dir, lr_tamper)
    (lr_tamper / "data/chunk-000/file-000.parquet").write_bytes(b"corrupted")
    with pytest.raises(ValueError, match="dataset_artifact_sha256_mismatch:data"):
        load_lerobot_v3_dp3_dataset(lr_tamper)

    # Energy Score permutation invariance & analytic value match
    s0 = np.zeros((4, 6), dtype=np.float64)
    s1 = np.ones((4, 6), dtype=np.float64)
    s2 = np.full((4, 6), 2.0, dtype=np.float64)
    ev = np.full((4, 6), 3.0, dtype=np.float64)
    r_a = compute_energy_score_joint(np.stack([s0, s1, s2]), ev)
    r_b = compute_energy_score_joint(np.stack([s2, s0, s1]), ev)
    assert r_a["ood_energy_score"] == r_b["ood_energy_score"]
    # Analytic: ||1_6|| = sqrt(6); eval dists = [3,2,1]*sqrt(6) -> mean=2*sqrt(6); pair dists = [1,2,1]*sqrt(6) -> mean=4/3*sqrt(6); es = (2 - 2/3)*sqrt(6)
    assert r_a["ood_energy_score"] == pytest.approx((4.0 / 3.0) * math.sqrt(6.0), abs=1e-12)
    r_no_ev = compute_energy_score_joint(np.stack([s0, s1, s2]))
    assert r_no_ev["ood_energy_score"] == pytest.approx((2.0 / 3.0) * math.sqrt(6.0), abs=1e-12)
    with pytest.raises(ValueError, match="invalid_energy_score_samples"):
        compute_energy_score_joint(np.zeros((17, 4, 6)))
    with pytest.raises(ValueError, match="invalid_energy_score_samples"):
        compute_energy_score_joint(np.full((2, 4, 6), 1e12))  # > C++ kMaxJointAbs = 1e9
    with pytest.raises(ValueError, match="invalid_energy_score_samples"):
        compute_energy_score_joint([[[True, 0.0, 0.0]]])  # mixed Python bool in list
    with pytest.raises(ValueError, match="invalid_depth_frame_shape"):
        depth_frame_to_cropped_xyz(np.ones((8, 8), dtype=np.bool_))
    with pytest.raises(ValueError, match="invalid_c2w_opengl"):
        depth_frame_to_cropped_xyz(np.full((8, 8), 0.5), c2w_opengl=np.eye(4, dtype=np.bool_))


def test_dp3_smoke_knn_e2e_digital_twin_gate_and_mocked_torch_path(tmp_path: Path) -> None:
    """E2E: 20 Oracle demos -> LeRobot v3 -> DP3 smoke-knn train/reload -> Digital Twin Gate PASS + mocked dp3-mit-torch."""
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    ora_dir = tmp_path / "oracle_20"
    res_ora = run_oracle_to_lerobot_pipeline(yaml_6r, ora_dir, num_demos=20, fps=30, backend="kinematic-cpu", img_size=32, seed=42)
    assert res_ora["dataset_gate"]["dataset_gate_passed"] is True

    ckpt_p = tmp_path / "ckpts" / "dp3_smoke.npz"
    pol, tr_summ = train_dp3_policy(ora_dir / "lerobot_v3", ckpt_p, backend="smoke-knn", robot_yaml=yaml_6r, num_points=64, horizon=8, n_obs_steps=2, n_action_steps=6, seed=42)
    assert tr_summ["episodes_loaded"] >= 10 and tr_summ["quarantine_excluded"] == 0 and len(tr_summ["policy_sha256"]) == 64

    # Reload & verify deterministic prediction parity + ID vs OOD calibration
    pol2 = load_dp3_policy(ckpt_p)
    assert pol2.policy_sha256 == pol.policy_sha256 and pol2.use_pc_color is False and pol2.pc_frame == "world"
    ds_chk = load_lerobot_v3_dp3_dataset(ora_dir / "lerobot_v3", splits=("train",), n_obs_steps=2, horizon=8, num_points=64, seed=42, robot_yaml=yaml_6r)
    ev1, sm1 = pol.predict_chunks(ds_chk["obs_pc"][0], ds_chk["obs_state"][0], num_samples=6, seed=7)
    ev2, sm2 = pol2.predict_chunks(ds_chk["obs_pc"][0], ds_chk["obs_state"][0], num_samples=6, seed=7)
    assert np.array_equal(ev1, ev2) and np.array_equal(sm1, sm2)
    es_id = compute_energy_score_joint(sm1, ev1)["ood_energy_score"]
    ev_ood, sm_ood = pol2.predict_chunks(ds_chk["obs_pc"][0] + 6.0, ds_chk["obs_state"][0] + 2.5, num_samples=6, seed=7)
    es_ood = compute_energy_score_joint(sm_ood, ev_ood)["ood_energy_score"]
    assert es_id < 1.5 and es_ood > 5.0, (es_id, es_ood)

    # Closed-loop Digital Twin evaluation on BOTH training seed (42) AND unseen holdout seed (1042) -> signed gate report PASS!
    ev_res = evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "dp3_eval_sim", num_episodes=10, sim_backend="kinematic-cpu", img_size=32, seed=42)
    gate = ev_res["digital_twin_gate"]
    assert gate["digital_twin_gate_passed"] is True, gate
    assert gate["commercial_license_clean"] is True and gate["total_safety_rejects"] == 0 and gate["total_shadow_push_attempts"] == 0
    assert gate["success_rate"] >= 0.80 and gate["max_fk_parity_err_m"] < 1e-4

    # Unseen holdout seed=1042 generalization check (Spec MINOR-3 & Code MINOR-2)
    ev_hold = evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "dp3_eval_holdout", num_episodes=10, sim_backend="kinematic-cpu", img_size=32, seed=1042)
    assert ev_hold["digital_twin_gate"]["digital_twin_gate_passed"] is True, ev_hold["digital_twin_gate"]
    assert ev_hold["digital_twin_gate"]["success_rate"] >= 0.80

    # evaluate_dp3_digital_twin(..., sim_backend="maniskill3") through faithful SAPIEN 3 Vulkan/PhysX stub (Spec/Code MAJOR-2)!
    ms_actors: dict[str, Any] = {}
    class _MsPose:
        def __init__(self, p: Any, q: Any = (1.0, 0.0, 0.0, 0.0)) -> None: self.p, self.q = list(p), list(q)
    class _MsJoint:
        def set_drive_property(self, **_kw: Any) -> None: pass
        def set_drive_target(self, _t: float) -> None: pass
    class _MsRobot:
        def __init__(self) -> None: self._q = np.zeros(8, dtype=np.float64); self._j = [_MsJoint() for _ in range(8)]
        def get_qpos(self) -> np.ndarray: return self._q.copy()
        def set_qpos(self, q: np.ndarray) -> None: self._q = np.asarray(q, dtype=np.float64).copy()
        def set_qvel(self, _qv: np.ndarray) -> None: pass
        def get_active_joints(self) -> list[_MsJoint]: return self._j
        def get_links(self) -> list[Any]: return [types.SimpleNamespace(name="tcp_link")]
    class _MsActor:
        def __init__(self, name: str, pos: list[float]) -> None: self.name, self.pose = name, _MsPose(pos)
        def set_pose(self, p: Any) -> None: self.pose = p
        def set_linear_velocity(self, _v: Any) -> None: pass
        def set_angular_velocity(self, _v: Any) -> None: pass
    class _MsBuilder:
        def __init__(self) -> None: self.initial_pose = _MsPose([0.0, 0.0, 0.0])
        def add_box_collision(self, **_kw: Any) -> None: pass
        def add_box_visual(self, **_kw: Any) -> None: pass
        def _mk(self, name: str) -> _MsActor: a = _MsActor(name, self.initial_pose.p); ms_actors[name] = a; return a
        def build_static(self, name: str) -> _MsActor: return self._mk(name)
        def build_kinematic(self, name: str) -> _MsActor: return self._mk(name)
        def build(self, name: str) -> _MsActor: return self._mk(name)
    class _MsCam:
        def __init__(self, name: str, w: int, h: int) -> None:
            self.name, self.w, self.h, self._pose = name, w, h, _MsPose([0.0, 0.0, 0.0])
            self.entity = types.SimpleNamespace(set_pose=lambda p: setattr(self, "_pose", p))
        def take_picture(self) -> None: pass
        def get_model_matrix(self) -> np.ndarray:
            w, x, y, z = self._pose.q
            r_sap = np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                              [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                              [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]], dtype=np.float64)
            c2w = np.eye(4, dtype=np.float64); c2w[:3, :3] = np.column_stack([-r_sap[:, 1], r_sap[:, 2], -r_sap[:, 0]]); c2w[:3, 3] = self._pose.p
            return c2w
        def get_picture(self, tex: str) -> np.ndarray:
            if tex == "Color": return np.full((self.h, self.w, 4), (0.5, 0.5, 0.5, 1.0), dtype=np.float32)
            sz = self.h; f = 0.5 * sz / math.tan(0.5 * math.radians(60.0)); yy, xx = np.mgrid[0:sz, 0:sz]
            c2w = self.get_model_matrix(); r_gl, cp = c2w[:3, :3], c2w[:3, 3]
            ray_c = np.stack([(xx - 0.5*(sz - 1))/f, -(yy - 0.5*(sz - 1))/f, np.full((sz, sz), -1.0)], axis=-1)
            ray_w = ray_c @ r_gl.T; rz = ray_w[..., 2]; rz_s = np.where(rz < -1e-6, rz, -1.0)
            tz = 0.50; d_m = np.where((t_tab := np.where(rz < -1e-6, (tz - cp[2]) / rz_s, 0.0)) >= 0.15, np.where(t_tab <= 2.50, t_tab, 0.0), 0.0)
            obj_p, tr_p = ms_actors["steel_workpiece"].pose.p, ms_actors["target_tray"].pose.p
            for z_top, cx, cy, hxy in ((tz + 0.01, tr_p[0], tr_p[1], 0.06), (obj_p[2] + 0.03, obj_p[0], obj_p[1], 0.03)):
                tb = np.where(rz < -1e-6, (z_top - cp[2]) / rz_s, 0.0)
                m = (tb >= 0.15) & (tb <= 2.50) & (np.abs(cp[0] + tb * ray_w[..., 0] - cx) <= hxy) & (np.abs(cp[1] + tb * ray_w[..., 1] - cy) <= hxy)
                d_m[m] = tb[m]
            pos = np.zeros((sz, sz, 4), dtype=np.float32); pos[..., 3] = 1.0
            valid = d_m > 0.0; pos[valid, :3] = (ray_c * d_m[..., None])[valid].astype(np.float32); pos[valid, 3] = 0.5
            return pos
    class _MsScene:
        def set_timestep(self, _dt: float) -> None: pass
        def add_ground(self, _z: float) -> None: pass
        def create_urdf_loader(self) -> Any: return types.SimpleNamespace(fix_root_link=False, load=lambda _p: _MsRobot())
        def create_actor_builder(self) -> _MsBuilder: return _MsBuilder()
        def add_camera(self, name: str, width: int, height: int, **_kw: Any) -> _MsCam: return _MsCam(name, width, height)
        def update_render(self) -> None: pass
        def step(self) -> None: pass
        def get_contacts(self) -> list[Any]: return []
    orig_ms2, orig_sp2 = sys.modules.get("mani_skill"), sys.modules.get("sapien")
    try:
        sys.modules["mani_skill"] = types.ModuleType("mani_skill")
        sys.modules["sapien"] = types.SimpleNamespace(Scene=_MsScene, Pose=_MsPose, render=types.SimpleNamespace(RenderMaterial=lambda base_color: base_color))  # type: ignore[assignment]
        ev_ms = evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "dp3_eval_ms3", num_episodes=10, sim_backend="maniskill3", img_size=32, seed=1042)
        assert ev_ms["sensor_source"] == "maniskill3_vulkan_physx"
        assert ev_ms["digital_twin_gate"]["digital_twin_gate_passed"] is True, ev_ms["digital_twin_gate"]
        assert ev_ms["digital_twin_gate"]["success_rate"] >= 0.80
    finally:
        if orig_ms2 is None: sys.modules.pop("mani_skill", None)
        else: sys.modules["mani_skill"] = orig_ms2
        if orig_sp2 is None: sys.modules.pop("sapien", None)
        else: sys.modules["sapien"] = orig_sp2

    # Invalid fps/seed/num_samples in evaluate_dp3_digital_twin MUST fail closed (Code MINOR-4)
    for bad_fps in (0, -30, True, False, float("nan"), float("inf"), 0.5):
        with pytest.raises(ValueError, match="invalid_eval_sim_args"):
            evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "bad_fps", num_episodes=1, fps=bad_fps)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_eval_sim_args"):
        evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "bad_sd", num_episodes=1, seed=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_eval_sim_args"):
        evaluate_dp3_digital_twin(pol2, yaml_6r, tmp_path / "bad_ns", num_episodes=1, num_samples=0)
    with pytest.raises(ValueError, match="invalid_dp3_train_args"):
        train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "bad_h_none.npz", backend="smoke-knn", horizon=None)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_dp3_train_args"):
        train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "bad_sd_bool.npz", backend="smoke-knn", seed=True)  # type: ignore[arg-type]
    pol_noknn = Dp3GrcPolicy(backend="smoke-knn", policy_id="p0", policy_version="v1", policy_sha256="a"*64, active_joints=6, n_obs_steps=2, horizon=8, n_action_steps=6, num_points=64)
    with pytest.raises(RuntimeError, match="knn_model_not_loaded"):
        pol_noknn.predict_chunks(np.zeros((2, 64, 3), dtype=np.float32), np.zeros((2, 6), dtype=np.float32))
    np.savez_compressed(tmp_path / "missing_keys.npz", dummy=np.array([1]))
    with pytest.raises(ValueError, match="corrupt_knn_checkpoint_tensors"):
        load_dp3_policy(tmp_path / "missing_keys.npz")
    with np.load(ckpt_p, allow_pickle=False) as zf:
        d_fep = {k: np.array(zf[k]) for k in zf.files}
    d_fep["ep_ids"] = d_fep["ep_ids"].astype(np.float64) + 0.5
    np.savez_compressed(tmp_path / "float_ep.npz", **d_fep)
    with pytest.raises(ValueError, match="corrupt_knn_checkpoint_tensors"):
        load_dp3_policy(tmp_path / "float_ep.npz")
    with np.load(ckpt_p, allow_pickle=False) as zf:
        d_bfb = {k: np.array(zf[k]) for k in zf.files}
    d_bfb["feat_bank"] = np.ones_like(d_bfb["feat_bank"], dtype=np.bool_)
    np.savez_compressed(tmp_path / "bool_fb.npz", **d_bfb)
    with pytest.raises(ValueError, match="corrupt_knn_checkpoint_tensors"):
        load_dp3_policy(tmp_path / "bool_fb.npz")

    # Tampered checkpoint (.npz with NaN tensor, bad ep_ids length, missing policy_id -> ValueError not KeyError,
    # bad action_mode/pc_frame, out-of-range dims, unsupported suffix) + sparse ep_ids DoS protection (Code MINOR-1)
    bad_ckpt = tmp_path / "bad_nan.npz"
    with np.load(ckpt_p, allow_pickle=False) as zf:
        d = {k: np.array(zf[k]) for k in zf.files}
    d["feat_mean"][0] = float("nan")
    np.savez_compressed(bad_ckpt, **d)
    with pytest.raises(ValueError, match="corrupt_knn_checkpoint_tensors"):
        load_dp3_policy(bad_ckpt)
    with np.load(ckpt_p, allow_pickle=False) as zf:
        d2 = {k: np.array(zf[k]) for k in zf.files}
    d2["ep_ids"] = np.array([0, 1], dtype=np.int32)
    np.savez_compressed(tmp_path / "bad_ep.npz", **d2)
    with pytest.raises(ValueError, match="corrupt_knn_checkpoint_tensors"):
        load_dp3_policy(tmp_path / "bad_ep.npz")
    for tag_m, mut in (
        ("no_pid", lambda m: m.pop("policy_id", None)),
        ("bad_am", lambda m: m.__setitem__("action_mode", "bogus")),
        ("bad_pf", lambda m: m.__setitem__("pc_frame", "bogus")),
        ("bad_h", lambda m: m.__setitem__("horizon", 65)),
    ):
        with np.load(ckpt_p, allow_pickle=False) as zf:
            dm = {k: np.array(zf[k]) for k in zf.files}
        m_obj = json.loads(str(dm["meta_json"].item())); mut(m_obj)
        dm["meta_json"] = np.array(json.dumps(m_obj))
        np.savez_compressed(tmp_path / f"bad_{tag_m}.npz", **dm)
        with pytest.raises(ValueError, match="invalid_dp3_checkpoint_metadata"):
            load_dp3_policy(tmp_path / f"bad_{tag_m}.npz")
    # Direct Dp3GrcPolicy.__init__ validation: invalid mode/frame & odd horizon for dp3-mit-torch
    with pytest.raises(ValueError, match="invalid_dp3_policy_mode_or_frame"):
        Dp3GrcPolicy(backend="smoke-knn", policy_id="p1", policy_version="v1", policy_sha256="a"*64, active_joints=6, n_obs_steps=2, horizon=8, n_action_steps=6, num_points=64, action_mode="bogus")
    with pytest.raises(ValueError, match="dp3_torch_requires_even_horizon"):
        Dp3GrcPolicy(backend="dp3-mit-torch", policy_id="p1", policy_version="v1", policy_sha256="a"*64, active_joints=6, n_obs_steps=2, horizon=7, n_action_steps=5, num_points=64)
    # Sparse ep_ids [0, 50_000_000] MUST NOT allocate 50M loop (np.unique(ep_ids) fast path)
    with np.load(ckpt_p, allow_pickle=False) as zf:
        dsp = {k: np.array(zf[k]) for k in zf.files}
    dsp["ep_ids"] = np.where(dsp["ep_ids"] == 0, 0, 50_000_000).astype(np.int32)
    np.savez_compressed(tmp_path / "sparse_ep.npz", **dsp)
    pol_sp = load_dp3_policy(tmp_path / "sparse_ep.npz")
    ev_sp, _ = pol_sp.predict_chunks(ds_chk["obs_pc"][0], ds_chk["obs_state"][0], num_samples=2, seed=1)
    assert ev_sp.shape == (8, 6) and np.all(np.isfinite(ev_sp))
    # Cleanup of .tmp file on checkpoint save failure (Code MINOR-5)
    orig_savez = np.savez_compressed
    try:
        def _boom_savez(*_a: Any, **_kw: Any) -> None: raise OSError("disk_full_sim")
        np.savez_compressed = _boom_savez  # type: ignore[assignment]
        fail_ckpt = tmp_path / "boom_ckpt.npz"
        with pytest.raises(OSError, match="disk_full_sim"):
            train_dp3_policy(ora_dir / "lerobot_v3", fail_ckpt, backend="smoke-knn", robot_yaml=yaml_6r, num_points=64)
        assert not fail_ckpt.exists() and not fail_ckpt.with_name(fail_ckpt.name + ".tmp").exists()
    finally:
        np.savez_compressed = orig_savez
    bad_ext = tmp_path / "bad.txt"; bad_ext.write_text("x", encoding="utf-8")
    with pytest.raises(ValueError, match="unsupported_checkpoint_suffix"):
        load_dp3_policy(bad_ext)

    # CLI smoke: train + eval-sim
    cli_ckpt = tmp_path / "cli_dp3.npz"
    p1 = subprocess.run([sys.executable, "-m", "training.dp3_grc_adapter", "train", "--dataset", str(ora_dir / "lerobot_v3"),
                         "--checkpoint", str(cli_ckpt), "--backend", "smoke-knn", "--robot-yaml", str(yaml_6r), "--num-points", "64"], cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
    assert p1.returncode == 0, p1.stderr
    p2 = subprocess.run([sys.executable, "-m", "training.dp3_grc_adapter", "eval-sim", "--checkpoint", str(cli_ckpt),
                         "--robot-yaml", str(yaml_6r), "--output", str(tmp_path / "cli_eval"), "--num-episodes", "10", "--img-size", "32"],
                        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
    assert p2.returncode == 0 and json.loads(p2.stdout.strip().splitlines()[-1])["ok"] is True, p2.stderr

    # dp3-mit-torch repo audit fail-closed checks + real ImportError when torch absent + mocked full torch path
    fake_repo = tmp_path / "fake_dp3_repo"
    (fake_repo / "3D-Diffusion-Policy/diffusion_policy_3d/policy").mkdir(parents=True)
    (fake_repo / "3D-Diffusion-Policy/diffusion_policy_3d/model/common").mkdir(parents=True)
    (fake_repo / "LICENSE").write_text("MIT License\nCopyright (c) 2024\n", encoding="utf-8")
    (fake_repo / "3D-Diffusion-Policy/diffusion_policy_3d/policy/dp3.py").write_text("# stub\n", encoding="utf-8")
    with pytest.raises(ValueError, match="dp3_repo_missing_git_metadata"):
        audit_dp3_mit_repo(fake_repo)
    subprocess.run(["git", "init", str(fake_repo)], check=True, capture_output=True)
    subprocess.run(["git", "-C", str(fake_repo), "config", "user.email", "t@grc.local"], check=True, capture_output=True)
    subprocess.run(["git", "-C", str(fake_repo), "config", "user.name", "t"], check=True, capture_output=True)
    subprocess.run(["git", "-C", str(fake_repo), "add", "."], check=True, capture_output=True)
    subprocess.run(["git", "-C", str(fake_repo), "commit", "-m", "init"], check=True, capture_output=True)
    fake_sha = subprocess.run(["git", "-C", str(fake_repo), "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    assert audit_dp3_mit_repo(fake_repo, expected_commit=fake_sha)["license_spdx"] == "MIT"
    with pytest.raises(ValueError, match="invalid_expected_dp3_commit"):
        audit_dp3_mit_repo(fake_repo, expected_commit="")
    with pytest.raises(ValueError, match="dp3_commit_sha_mismatch"):
        audit_dp3_mit_repo(fake_repo, expected_commit=DP3_MIT_PINNED_COMMIT)
    with pytest.raises(ValueError, match="smoke_knn_requires_npz_checkpoint"):
        train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "wrong.pt", backend="smoke-knn")
    with pytest.raises(ValueError, match="dp3_torch_requires_pt_checkpoint"):
        train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "wrong.npz", backend="dp3-mit-torch", dp3_repo_dir=fake_repo)
    with pytest.raises(ValueError, match="invalid_shadow_d9_samples"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=np.full((4, 8, 6), float("nan")))
    with pytest.raises(ValueError, match="invalid_shadow_d9_samples"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=np.full((4, 8, 6), 1e12))
    with pytest.raises(ValueError, match="invalid_shadow_d9_samples"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=np.ones((2, 8, 6), dtype=np.bool_))
    with pytest.raises(ValueError, match="invalid_shadow_d9_samples"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=[[[True, 0.0, 0.0, 0.0, 0.0, 0.0]]])
    with pytest.raises(ValueError, match="invalid_shadow_d9_eval_chunk"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=np.zeros((2, 8, 6)), eval_chunk=np.ones((8, 6), dtype=np.bool_))
    with pytest.raises(ValueError, match="invalid_shadow_d9_eval_chunk"):
        build_shadow_policy_d9_payload(pol2, session_id="s1", proposal_id="p1", samples=np.zeros((2, 1, 6)), eval_chunk=[[True, 0.0, 0.0, 0.0, 0.0, 0.0]])
    # Wire-cap check on FULL JSON envelope (with default json.dumps spacing matching VlaLanBridge._ipc, Spec MINOR-1):
    # Choose cap strictly > compact payload size yet < full default-spaced envelope size to prove envelope accounting!
    import training.dp3_grc_adapter as _mod_cap
    pol_11 = Dp3GrcPolicy(backend="smoke-knn", policy_id="p11", policy_version="v1", policy_sha256="b"*64, active_joints=11, n_obs_steps=2, horizon=64, n_action_steps=8, num_points=64)
    big_s = np.full((16, 64, 11), -123456789.123456, dtype=np.float64)
    pl_ok = build_shadow_policy_d9_payload(pol_11, session_id="s1", proposal_id="p1", samples=big_s, eval_chunk=big_s[0])
    compact_len = len(json.dumps(pl_ok, separators=(",", ":"), allow_nan=False).encode("utf-8"))
    orig_cap = _mod_cap._MAX_SHADOW_IPC_BYTES
    try:
        _mod_cap._MAX_SHADOW_IPC_BYTES = compact_len + 100
        with pytest.raises(ValueError, match="shadow_d9_payload_exceeds_256kib"):
            build_shadow_policy_d9_payload(pol_11, session_id="s1", proposal_id="p1", samples=big_s, eval_chunk=big_s[0])
    finally:
        _mod_cap._MAX_SHADOW_IPC_BYTES = orig_cap
    # ood_energy_threshold > 1e9, bool seed/authority_pct rejected fail-closed BEFORE connecting in run_dp3_live_bridge_eval
    with pytest.raises(ValueError, match="invalid_live_bridge_eval_args"):
        run_dp3_live_bridge_eval(pol2, BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555"), session_id="s1", ood_energy_threshold=1e10)
    with pytest.raises(ValueError, match="invalid_live_bridge_eval_args"):
        run_dp3_live_bridge_eval(pol2, BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555"), session_id="s1", seed=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_live_bridge_eval_args"):
        run_dp3_live_bridge_eval(pol2, BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555"), session_id="s1", authority_pct=True)  # type: ignore[arg-type]
    # Dirty tracked file in DP3 repo MUST fail closed even when HEAD == pinned SHA!
    (fake_repo / "3D-Diffusion-Policy/diffusion_policy_3d/policy/dp3.py").write_text("# tampered\n", encoding="utf-8")
    with pytest.raises(ValueError, match="dp3_repo_dirty_tracked_files"):
        audit_dp3_mit_repo(fake_repo, expected_commit=fake_sha)
    (fake_repo / "3D-Diffusion-Policy/diffusion_policy_3d/policy/dp3.py").write_text("# stub\n", encoding="utf-8")
    (fake_repo / "LICENSE").write_text("GNU AGPL-3.0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="dp3_license_audit_failed"):
        audit_dp3_mit_repo(fake_repo, expected_commit=fake_sha)
    (fake_repo / "LICENSE").write_text("MIT License\nCopyright (c) 2024\n", encoding="utf-8")

    # Machine 1 without torch -> dp3-mit-torch fails closed with clear ImportError
    import training.dp3_grc_adapter as mod_ad
    orig_commit = mod_ad.DP3_MIT_PINNED_COMMIT
    try:
        mod_ad.DP3_MIT_PINNED_COMMIT = fake_sha
        with pytest.raises(ImportError, match="dp3_mit_torch_requires_linux_gpu_env"):
            train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "fail_torch.pt", backend="dp3-mit-torch", dp3_repo_dir=fake_repo, num_points=64, epochs=1)
    finally:
        mod_ad.DP3_MIT_PINNED_COMMIT = orig_commit

    # Mocked CUDA torch + diffusers + upstream DP3 verifies _AttrDict, use_pc_color=False, pytorch3d stub,
    # normalizer CUDA placement (model.to(dev) AFTER set_normalizer & load_state_dict), weights_only=True, odd horizon reject, atomic .pt save/load & inference!
    saved_blobs: dict[str, Any] = {}
    captured_cfg: dict[str, Any] = {}
    load_kwargs_seen: list[dict[str, Any]] = []

    class _FakeTensor:
        def __init__(self, arr: np.ndarray, dev: str = "cpu") -> None: self._a, self.device = np.asarray(arr, dtype=np.float32), dev
        def to(self, d: str) -> _FakeTensor: return _FakeTensor(self._a, d)
        def detach(self) -> _FakeTensor: return self
        def cpu(self) -> _FakeTensor: return _FakeTensor(self._a, "cpu")
        def numpy(self) -> np.ndarray: return self._a
        def item(self) -> float: return float(self._a.reshape(-1)[0])
        def backward(self) -> None: pass

    class _FakeNoGrad:
        def __enter__(self) -> None: pass
        def __exit__(self, *_a: Any) -> None: pass

    class _FakeOpt:
        def __init__(self, _p: Any, **_kw: Any) -> None: pass
        def zero_grad(self, **_kw: Any) -> None: pass
        def step(self) -> None: pass

    class _FakeNormalizer:
        def __init__(self) -> None: self.device = "cpu"
        def fit(self, data: dict[str, Any], **_kw: Any) -> None:
            assert set(data.keys()) == {"point_cloud", "agent_pos", "action"} and data["point_cloud"].shape[-1] == 3
            self.device = "cpu"  # Real LinearNormalizer.fit on NumPy always creates CPU tensors!

    loss_val = {"v": 0.05}

    class _FakeDP3:
        def __init__(self, **kw: Any) -> None:
            assert kw["use_pc_color"] is False
            kw["pointcloud_encoder_cfg"].in_channels = 3  # proves _AttrDict attribute assignment works!
            captured_cfg.update(kw)
            self._h, self._dof, self._dev, self._norm_dev = int(kw["horizon"]), int(kw["shape_meta"]["action"]["shape"][0]), "cpu", "cpu"
        def to(self, d: str) -> _FakeDP3: self._dev, self._norm_dev = d, d; return self
        def set_normalizer(self, n: Any) -> None: self._norm_dev = n.device
        def parameters(self) -> list[Any]: return []
        def train(self) -> None: pass
        def eval(self) -> None: pass
        def state_dict(self) -> dict[str, _FakeTensor]: return {"w": _FakeTensor(np.ones(2), self._dev)}
        def load_state_dict(self, sd: dict[str, Any]) -> None: assert "w" in sd; self._norm_dev = "cpu"
        def compute_loss(self, batch: dict[str, Any]) -> tuple[_FakeTensor, dict[str, float]]:
            assert self._dev == "cuda" and self._norm_dev == "cuda", (self._dev, self._norm_dev)
            assert batch["obs"]["point_cloud"].device == "cuda" and batch["obs"]["point_cloud"].numpy().shape[-1] == 3
            return _FakeTensor(np.array([loss_val["v"]]), self._dev), {"bc_loss": loss_val["v"]}
        def predict_action(self, obs: dict[str, Any]) -> dict[str, _FakeTensor]:
            assert self._dev == "cuda" and self._norm_dev == "cuda" and obs["point_cloud"].device == "cuda"
            bsz = obs["point_cloud"].numpy().shape[0]
            return {"action_pred": _FakeTensor(np.full((bsz, self._h, self._dof), 0.1, dtype=np.float32), self._dev)}

    def _fake_load(p: Any, **kw: Any) -> Any:
        load_kwargs_seen.append(dict(kw))
        assert kw.get("weights_only") is True, "load_dp3_policy MUST use weights_only=True"
        return saved_blobs[str(p).removesuffix(".tmp")]

    fake_torch = types.SimpleNamespace(
        cuda=types.SimpleNamespace(is_available=lambda: True),
        manual_seed=lambda _s: None,
        from_numpy=lambda a: _FakeTensor(a, "cpu"),
        no_grad=lambda: _FakeNoGrad(),
        optim=types.SimpleNamespace(AdamW=_FakeOpt),
        nn=types.SimpleNamespace(utils=types.SimpleNamespace(clip_grad_norm_=lambda _p, _m: None)),
        save=lambda obj, p: (saved_blobs.__setitem__(str(p).removesuffix(".tmp"), obj), Path(p).write_bytes(b"MOCK_PT_V1")),
        load=_fake_load,
    )
    fake_sched_mod = types.SimpleNamespace(DDIMScheduler=lambda **kw: kw)
    fake_dp3_mod = types.SimpleNamespace(DP3=_FakeDP3)
    fake_norm_mod = types.SimpleNamespace(LinearNormalizer=_FakeNormalizer)
    injected = {
        "torch": fake_torch,
        "diffusers": types.ModuleType("diffusers"),
        "diffusers.schedulers": types.ModuleType("diffusers.schedulers"),
        "diffusers.schedulers.scheduling_ddim": fake_sched_mod,
        "diffusion_policy_3d": types.ModuleType("diffusion_policy_3d"),
        "diffusion_policy_3d.policy": types.ModuleType("diffusion_policy_3d.policy"),
        "diffusion_policy_3d.policy.dp3": fake_dp3_mod,
        "diffusion_policy_3d.model": types.ModuleType("diffusion_policy_3d.model"),
        "diffusion_policy_3d.model.common": types.ModuleType("diffusion_policy_3d.model.common"),
        "diffusion_policy_3d.model.common.normalizer": fake_norm_mod,
    }
    saved_mods = {k: sys.modules.get(k) for k in (*injected, "pytorch3d", "pytorch3d.ops")}
    saved_path = list(sys.path)
    try:
        for k, v in injected.items():
            sys.modules[k] = v  # type: ignore[assignment]
        mod_ad.DP3_MIT_PINNED_COMMIT = fake_sha
        pt_p = tmp_path / "mock_dp3.pt"
        pol_t, summ_t = train_dp3_policy(ora_dir / "lerobot_v3", pt_p, backend="dp3-mit-torch", dp3_repo_dir=fake_repo, num_points=64, epochs=2, batch_size=64)
        assert summ_t["backend"] == "dp3-mit-torch" and summ_t["final_loss"] == pytest.approx(0.05)
        assert "pytorch3d.ops" in sys.modules and captured_cfg["use_pc_color"] is False
        pol_t2 = load_dp3_policy(pt_p, dp3_repo_dir=fake_repo)
        assert load_kwargs_seen and load_kwargs_seen[-1]["weights_only"] is True
        ev_t, sm_t = pol_t2.predict_chunks(ds_chk["obs_pc"][0], ds_chk["obs_state"][0], num_samples=4, seed=3)
        assert ev_t.shape == (8, 6) and sm_t.shape == (4, 8, 6) and np.allclose(ev_t, 0.1)
        with pytest.raises(ValueError, match="dp3_torch_requires_even_horizon"):
            train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "odd_h.pt", backend="dp3-mit-torch", dp3_repo_dir=fake_repo, num_points=64, horizon=7, n_action_steps=5, epochs=1)
        loss_val["v"] = float("nan")
        with pytest.raises(RuntimeError, match="non_finite_dp3_training_loss"):
            train_dp3_policy(ora_dir / "lerobot_v3", tmp_path / "nan_loss.pt", backend="dp3-mit-torch", dp3_repo_dir=fake_repo, num_points=64, epochs=1)
    finally:
        mod_ad.DP3_MIT_PINNED_COMMIT = orig_commit
        sys.path[:] = saved_path
        for k, v in saved_mods.items():
            if v is None: sys.modules.pop(k, None)
            else: sys.modules[k] = v


def test_live_2daemon_dp3_shadow_canary_d9_and_active_leaf_skill(tmp_path: Path) -> None:
    """Live 2-Daemon E2E on Machine 1: DP3 adapter SHADOW_CANARY (0-PUSH + D9 C++ parity) + ACTIVE_LEAF_SKILL (OOD block + safe motion)."""
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    # Build home-anchored LeRobot v3 dataset (matching live robotcontroller_daemon initial pose q=0) + separate PickPlace policy for proprioceptive OOD check
    from PIL import Image as _PilImg
    home_sessions: list[Path] = []
    q_home = [math.radians(v) for v in (0.0, 23.0, 6.0, 0.0, 29.0, 0.0)]  # robot_package_e2_valid.yaml home_position_deg
    dt_ns = int(round(1e9 / 30))
    for ep in range(8):
        sid = f"grc_home_leaf_{ep:03d}"
        sdir = tmp_path / "home_sess" / sid
        cdir = sdir / "camera_d4"; cdir.mkdir(parents=True)
        ts0 = 1_700_000_000_000_000_000 + ep * 10_000_000_000
        d1_l, d2_l, d4_l = [], [], []
        for si in range(20):
            ts = ts0 + si * dt_ns
            q_i = [q_home[0] + 0.008 * si + 0.0005 * ep, q_home[1] - 0.004 * si, q_home[2] + 0.004 * si, q_home[3], q_home[4] + 0.003 * si, q_home[5]]
            q_n = [q_home[0] + 0.008 * (si + 1) + 0.0005 * ep, q_home[1] - 0.004 * (si + 1), q_home[2] + 0.004 * (si + 1), q_home[3], q_home[4] + 0.003 * (si + 1), q_home[5]]
            d1_l.append(json.dumps({"schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": si + 1, "active_joints": 6, "joint_kind_mask11": 0, "safety_verdict": 0, "violation_code": 0, "q": q_i, "qd": [0.24, -0.12, 0.12, 0.0, 0.09, 0.0], "cmd_q": q_n}))
            d2_l.append(json.dumps({"schema_version": "ft-wrench-d2/0.1", "ts_ns": ts, "seq": si + 1, "frame": "base", "status": "VALID", "status_flags": 1, "wrench_tcp_comp_n_nm": [0.0, 0.0, 0.4, 0.0, 0.0, 0.0], "wrench_sensor_n_nm": [0.0, 0.0, 0.4, 0.0, 0.0, 0.0]}))
            d_img = np.full((16, 16), 450, dtype=np.uint16); d_img[6:10, 6:10] = 300
            _PilImg.fromarray(d_img).save(cdir / f"wrist_depth_{si:04d}.png")
            d4_l.append(json.dumps({"schema_version": "camera-d4/0.1", "ts_ns": ts, "camera": "wrist", "modality": "depth", "path": f"camera_d4/wrist_depth_{si:04d}.png", "depth_scale_m": 0.001}))
        ts1 = ts0 + 19 * dt_ns
        (sdir / "meta.json").write_text(json.dumps({"schema_version": "session/1.0", "session_id": sid, "started_ts_ns": ts0, "ended_ts_ns": ts1, "robot_name": "generic_6axis_e2"}) + "\n", encoding="utf-8")
        (sdir / "summary.json").write_text(json.dumps({"schema_version": "summary/1.0", "session_id": sid, "success": True}) + "\n", encoding="utf-8")
        (sdir / "joint_states.jsonl").write_text("\n".join(d1_l) + "\n", encoding="utf-8")
        (sdir / "force_d2.jsonl").write_text("\n".join(d2_l) + "\n", encoding="utf-8")
        (sdir / "camera_d4_manifest.jsonl").write_text("\n".join(d4_l) + "\n", encoding="utf-8")
        (sdir / "operator_events.jsonl").write_text(json.dumps({"schema_version": "operator-event/1.0", "ts_ns": ts1, "session_id": sid, "event": "operator_accept", "action": "accept_demo", "reason": "ok"}) + "\n", encoding="utf-8")
        (sdir / "safety_events.jsonl").write_text("", encoding="utf-8")
        home_sessions.append(sdir)
    lr_home = tmp_path / "lr_home"
    export_lerobot_v3_dataset(home_sessions, lr_home, fps=30, task_description="home_leaf_smoke", robot_type="grc_6r", action_mode="absolute", max_sync_skew_ns=1_000_000)
    ckpt_p = tmp_path / "dp3_live.npz"
    pol, _ = train_dp3_policy(lr_home, ckpt_p, backend="smoke-knn", num_points=64, horizon=8, n_obs_steps=2, n_action_steps=6, seed=42)
    ds_tr = load_lerobot_v3_dp3_dataset(lr_home, splits=("train",), n_obs_steps=2, horizon=8, num_points=64, seed=42)
    id_pc = ds_tr["obs_pc"][0, -1]

    perc: _LiveDaemon | None = None
    ctrl_sh: _LiveDaemon | None = None
    ctrl_act: _LiveDaemon | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc_u7b")
        ctrl_sh, _ = _spawn_controller_daemon(tmp_path, "sess_u7b_sh", perc.ready["rep_endpoint"], name="ctrl_u7b_sh")

        # Phase A: SHADOW_CANARY (cycles 0-1 in-distribution PC, cycles 2-3 OOD PC -> 0 PUSH, D9 C++ == Python Energy Score!)
        sh_res = run_dp3_live_bridge_eval(
            pol,
            BridgeEndpoints(controller_rep=ctrl_sh.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"], tunnel_host="127.0.0.1"),
            session_id="sess_u7b_sh", lane="SHADOW_CANARY", num_cycles=4, num_samples=6, ood_energy_threshold=5.0,
            obs_pc_provider=lambda _obs, cy: id_pc if cy < 2 else (id_pc + 6.0),
        )
        assert sh_res["pushed_chunks_ctrl"] == 0 and sh_res["chunks_pushed"] == 0 and sh_res["blocked_shadow_writes"] == 0
        assert sh_res["q_delta_max_rad"] == 0.0 and sh_res["runner_state"] == "IDLE" and sh_res["shadow_d9_submitted"] == 4
        assert sh_res["ood_scores"][0] < 5.0 and sh_res["ood_scores"][2] > 5.0

        # Verify C++ PolicyCanaryScorer D9 matches Python Energy Score with exact 0-ULP parity!
        d9_rows = [json.loads(ln) for ln in (tmp_path / "perc_u7b_data" / "ai_predictions.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
        by_pid = {r["proposal_id"]: r for r in d9_rows}
        for cy in range(4):
            row = by_pid[f"dp3_shadow_canary_{cy:03d}"]
            assert row["policy_sha256"] == pol.policy_sha256
            assert abs(round(float(row["ood_energy_score"]), 6) - float(sh_res["ood_scores"][cy])) == 0.0
            assert row["ood_triggered"] is (cy >= 2)
        # Direct unrounded 0-ULP parity probe against live C++ PolicyCanaryScorer.cpp
        from sim.vla_lan_bridge import VlaLanBridge as _UlpBr
        rng_ulp = np.random.default_rng(777)
        s_ulp = np.round(rng_ulp.uniform(-2.5, 2.5, size=(7, 8, 6)), 6)
        e_ulp = np.round(rng_ulp.uniform(-2.5, 2.5, size=(8, 6)), 6)
        py_ulp = compute_energy_score_joint(s_ulp, e_ulp)["ood_energy_score"]
        with _UlpBr(BridgeEndpoints(controller_rep=perc.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"]), lane="SHADOW_CANARY") as ubr:
            ubr.submit_shadow_d9(build_shadow_policy_d9_payload(pol, session_id="sess_u7b_sh", proposal_id="dp3_ulp_exact_00", samples=s_ulp, eval_chunk=e_ulp, ood_energy_threshold=99.0), "ulp-00", sync_controller_d1=False)
        ulp_row = [json.loads(ln) for ln in (tmp_path / "perc_u7b_data" / "ai_predictions.jsonl").read_text(encoding="utf-8").splitlines() if "dp3_ulp_exact_00" in ln][-1]
        assert float(ulp_row["ood_energy_score"]) == float(py_ulp)
        ctrl_sh.stop(expect_ok=True); ctrl_sh = None

        # Phase B: ACTIVE_LEAF_SKILL (1) fail-closed without operator_confirmed, (2) OOD fail-closed block, (3) ID safe motion via simulated SSH tunnel!
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s1, socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s2:
            s1.bind(("127.0.0.1", 0)); s2.bind(("127.0.0.1", 0))
            pub_p, pull_p = int(s1.getsockname()[1]), int(s2.getsockname()[1])
        ctrl_act, _ = _spawn_controller_daemon(tmp_path, "sess_u7b_act", perc.ready["rep_endpoint"], name="ctrl_u7b_act")
        ep_act = BridgeEndpoints(
            controller_rep=ctrl_act.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"],
            vla_pub_override=f"tcp://127.0.0.1:{pub_p}", vla_pull_override=f"tcp://127.0.0.1:{pull_p}",
        )
        with pytest.raises(PermissionError, match="operator_confirmed"):
            run_dp3_live_bridge_eval(pol, ep_act, session_id="sess_u7b_act", lane="ACTIVE_LEAF_SKILL", operator_confirmed=False)
        with pytest.raises(ValueError, match="active_leaf_skill_requires_obs_pc_provider"):
            run_dp3_live_bridge_eval(pol, ep_act, session_id="sess_u7b_act", lane="ACTIVE_LEAF_SKILL", operator_confirmed=True, obs_pc_provider=None)

        # Home controller daemon to AUTO
        from sim.vla_lan_bridge import VlaLanBridge
        with VlaLanBridge(BridgeEndpoints(controller_rep=ctrl_act.ready["rep_endpoint"]), lane="SHADOW_CANARY") as prep:
            _home_and_balance_accepts_to_auto(prep._ctrl_req, n_accepts=0)

        # B1: OOD input in ACTIVE_LEAF_SKILL MUST block all pushes fail-closed (0 motion, 0 safety reject!)
        ood_act = run_dp3_live_bridge_eval(
            pol, ep_act, session_id="sess_u7b_act", lane="ACTIVE_LEAF_SKILL", num_cycles=3, num_samples=6,
            ood_energy_threshold=5.0, operator_confirmed=True, weld_arc_locked_off=True, authority_pct=80,
            obs_pc_provider=lambda _obs, _cy: id_pc + 6.0,
            arm_extra_payload={"pub_bind_endpoint": f"tcp://127.0.0.1:{pub_p}", "pull_bind_endpoint": f"tcp://127.0.0.1:{pull_p}"},
        )
        assert ood_act["ood_blocked_chunks"] == 3 and ood_act["chunks_pushed"] == 0
        assert ood_act["q_delta_max_rad"] == 0.0 and ood_act["reject_ticks"] == 0 and ood_act["runner_state"] == "IDLE"

        # B2: In-distribution DP3 inference in ACTIVE_LEAF_SKILL -> smooth safe motion, 0 SafetyShield v2 rejects!
        id_act = run_dp3_live_bridge_eval(
            pol, ep_act, session_id="sess_u7b_act", lane="ACTIVE_LEAF_SKILL", num_cycles=14, num_samples=4,
            ood_energy_threshold=5.0, operator_confirmed=True, weld_arc_locked_off=True, authority_pct=80,
            obs_pc_provider=lambda _obs, _cy: id_pc,
            arm_extra_payload={"pub_bind_endpoint": f"tcp://127.0.0.1:{pub_p}", "pull_bind_endpoint": f"tcp://127.0.0.1:{pull_p}"},
        )
        assert id_act["chunks_pushed"] == 14 and id_act["ood_blocked_chunks"] == 0 and id_act["shadow_d9_submitted"] == 14
        assert id_act["accepted_chunks"] >= 3 and id_act["reject_ticks"] == 0 and id_act["q_delta_max_rad"] > 0.01
        assert id_act["runner_state"] == "IDLE" and id_act["phase"] == "STANDSTILL" and id_act["last_stop_reason"] == "ipc_vla_disarm"

        # B3: CLI smoke tests for eval-bridge with --vla-pub-bind/--vla-pull-bind/--vla-pub-override/--vla-pull-override
        # on BOTH SHADOW_CANARY & ACTIVE_LEAF_SKILL against live 2-daemon stack (Spec MAJOR-1 & Code MAJOR-3)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sb1, socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sb2:
            sb1.bind(("127.0.0.1", 0)); sb2.bind(("127.0.0.1", 0))
            cli_pub, cli_pull = int(sb1.getsockname()[1]), int(sb2.getsockname()[1])
        bind_flags = [
            "--vla-pub-bind", f"tcp://127.0.0.1:{cli_pub}", "--vla-pull-bind", f"tcp://127.0.0.1:{cli_pull}",
            "--vla-pub-override", f"tcp://127.0.0.1:{cli_pub}", "--vla-pull-override", f"tcp://127.0.0.1:{cli_pull}",
        ]
        cli_br = subprocess.run(
            [sys.executable, "-m", "training.dp3_grc_adapter", "eval-bridge",
             "--checkpoint", str(ckpt_p), "--dataset", str(lr_home), "--ctrl-rep", ctrl_act.ready["rep_endpoint"],
             "--perc-rep", perc.ready["rep_endpoint"], "--session-id", "sess_u7b_cli_sh",
             "--lane", "SHADOW_CANARY", "--cycles", "2", *bind_flags],
            cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
        )
        assert cli_br.returncode == 0, cli_br.stderr
        cli_br_res = json.loads(cli_br.stdout.strip().splitlines()[-1])
        assert cli_br_res["ok"] is True and cli_br_res["pushed_chunks_ctrl"] == 0 and cli_br_res["shadow_d9_submitted"] == 2 and cli_br_res["q_delta_max_rad"] == 0.0

        cli_act = subprocess.run(
            [sys.executable, "-m", "training.dp3_grc_adapter", "eval-bridge",
             "--checkpoint", str(ckpt_p), "--dataset", str(lr_home), "--ctrl-rep", ctrl_act.ready["rep_endpoint"],
             "--perc-rep", perc.ready["rep_endpoint"], "--session-id", "sess_u7b_cli_act",
             "--lane", "ACTIVE_LEAF_SKILL", "--operator-confirmed", "--cycles", "6", *bind_flags],
            cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
        )
        assert cli_act.returncode == 0, cli_act.stderr
        cli_act_res = json.loads(cli_act.stdout.strip().splitlines()[-1])
        assert cli_act_res["ok"] is True and cli_act_res["chunks_pushed"] == 6 and cli_act_res["accepted_chunks"] >= 1 and cli_act_res["reject_ticks"] == 0 and cli_act_res["runner_state"] == "IDLE"

        # Invalid --vla-pub-bind MUST fail closed via validate_zmq_endpoint
        cli_bad = subprocess.run(
            [sys.executable, "-m", "training.dp3_grc_adapter", "eval-bridge",
             "--checkpoint", str(ckpt_p), "--ctrl-rep", ctrl_act.ready["rep_endpoint"],
             "--session-id", "sess_u7b_cli_bad", "--vla-pub-bind", "tcp://127.0.0.1:0"],
            cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
        )
        assert cli_bad.returncode != 0 and "invalid_zmq_endpoint" in cli_bad.stderr

        # B4: Call-order & sync_controller_d1 & per-cycle q_delta_max regression (Code MAJOR-4, Spec MINOR-2, Code MINOR-3)
        import training.dp3_grc_adapter as mod_ad2
        call_log: list[tuple[str, Any]] = []
        q_seq = [
            [0.0, 0.4, 0.1, 0.0, 0.5, 0.0] + [0.0] * 5,
            [0.08, 0.4, 0.1, 0.0, 0.5, 0.0] + [0.0] * 5,  # mid-loop excursion (+0.08 rad)
            [0.0, 0.4, 0.1, 0.0, 0.5, 0.0] + [0.0] * 5,   # returns to q0 at end!
        ]
        obs_idx = {"i": 0}
        class _SpyBridge:
            def __init__(self, _ep: Any, *, lane: str) -> None:
                self.lane, self.chunks_sent, self.shadow_d9_submitted, self.blocked_local_pushes = lane, 0, 0, 0
            def __enter__(self) -> _SpyBridge: return self
            def __exit__(self, *_a: Any) -> None: pass
            def arm(self, **_kw: Any) -> dict[str, Any]: return {}
            def recv_latest_observation(self) -> dict[str, Any]:
                qi = q_seq[min(obs_idx["i"], len(q_seq) - 1)]; obs_idx["i"] += 1
                return {"active_joints": 6, "q11": qi, "obs_ts_ns": 1000, "session_epoch": 1}
            def push_action_chunk(self, *_a: Any, **_kw: Any) -> int:
                call_log.append(("push", self.lane)); self.chunks_sent += 1; return self.chunks_sent
            def submit_shadow_d9(self, _pl: Any, _cid: str, *, sync_controller_d1: bool = True, **_kw: Any) -> dict[str, Any]:
                call_log.append(("d9", sync_controller_d1)); self.shadow_d9_submitted += 1; return {}
            def disarm(self) -> dict[str, Any]: return {}
            def send_ctrl(self, *_a: Any, **_kw: Any) -> dict[str, Any]: return {"payload": {"runner_state": "IDLE", "phase": "STANDSTILL", "last_stop_reason": "ipc_vla_disarm"}}
        orig_br = mod_ad2.VlaLanBridge
        try:
            mod_ad2.VlaLanBridge = _SpyBridge  # type: ignore[assignment]
            ep_spy = BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555", perception_rep="tcp://127.0.0.1:5556")
            r_act_spy = run_dp3_live_bridge_eval(pol, ep_spy, session_id="spy_act", lane="ACTIVE_LEAF_SKILL", num_cycles=2, operator_confirmed=True, cycle_sleep_s=0.0, obs_pc_provider=lambda _o, _c: id_pc)
            assert call_log == [("push", "ACTIVE_LEAF_SKILL"), ("d9", False), ("push", "ACTIVE_LEAF_SKILL"), ("d9", False)], call_log
            assert r_act_spy["q_delta_max_rad"] == pytest.approx(0.08, abs=1e-6)
            call_log.clear(); obs_idx["i"] = 0
            r_sh_spy = run_dp3_live_bridge_eval(pol, ep_spy, session_id="spy_sh", lane="SHADOW_CANARY", num_cycles=2, cycle_sleep_s=0.0, obs_pc_provider=lambda _o, _c: id_pc)
            assert call_log == [("d9", True), ("d9", True)], call_log
            assert r_sh_spy["q_delta_max_rad"] == pytest.approx(0.08, abs=1e-6)
            # Post-loop NaN q11 MUST raise ValueError (never silently swallowed by max(q_delta_max, nan))
            q_seq[2] = [float("nan"), 0.4, 0.1, 0.0, 0.5, 0.0] + [0.0] * 5
            obs_idx["i"] = 0
            with pytest.raises(ValueError, match="invalid_live_daemon_q11"):
                run_dp3_live_bridge_eval(pol, ep_spy, session_id="spy_nan", lane="SHADOW_CANARY", num_cycles=2, cycle_sleep_s=0.0, obs_pc_provider=lambda _o, _c: id_pc)
        finally:
            mod_ad2.VlaLanBridge = orig_br
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((), None, (ctrl_act, ctrl_sh, perc), body_exc)


def test_v6_u7b_ntfs_junction_and_pinned_gpu_script_preflight(tmp_path: Path) -> None:
    """Closes V6-U7A-DEBT-01 #3 + NTFS junction fail-closed checks + bash -n & negative preflight on run_v6_u7b_gpu.sh."""
    # 1. Static audit of pinned DP3 commit SHA & commercial-clean requirements
    sh_p = REPO_ROOT / "training/run_v6_u7b_gpu.sh"
    req_p = REPO_ROOT / "training/requirements-gpu.txt"
    sh_raw, req_raw = sh_p.read_bytes(), req_p.read_bytes()
    assert b"\r\n" not in sh_raw, "run_v6_u7b_gpu.sh must use pure LF line endings"
    assert b"\r\n" not in req_raw, "requirements-gpu.txt must use pure LF line endings"
    sh_txt, req_txt = sh_raw.decode("utf-8"), req_raw.decode("utf-8").lower()
    assert f'DP3_COMMIT_SHA="{DP3_MIT_PINNED_COMMIT}"' in sh_txt
    assert "git clone --depth 1" not in sh_txt
    assert 'git -C "$WORK_DIR/dp3_mit" fetch --depth 1 origin "$DP3_COMMIT_SHA"' in sh_txt
    assert '[[ "$ACTUAL_SHA" == "$DP3_COMMIT_SHA" ]]' in sh_txt
    assert 'git -C "$WORK_DIR/dp3_mit" diff --quiet HEAD' in sh_txt
    assert 'agpl|non-commercial' in sh_txt
    assert '--dataset "$ORACLE_OUT/lerobot_v3"' in sh_txt
    assert "--seed 1042" in sh_txt
    assert "--vla-pub-bind" in sh_txt and "--vla-pull-bind" in sh_txt
    assert "GRC_VLA_PUB_BIND" in sh_txt and "GRC_VLA_PULL_BIND" in sh_txt
    assert "training.dp3_grc_adapter train" in sh_txt and "training.dp3_grc_adapter eval-sim" in sh_txt and "training.dp3_grc_adapter eval-bridge" in sh_txt
    for pkg in ("termcolor", "zarr", "torchvision"):
        assert pkg in req_txt
    req_pkg_lines = "\n".join(ln.split("#", 1)[0] for ln in req_txt.splitlines())
    assert "agpl" not in req_pkg_lines and "cc-by-nc" not in req_pkg_lines
    for bad in ("fastsam", "sam-6d", "download_asset", "groot-n1"):
        assert bad not in req_txt and bad not in sh_txt.lower()
    assert not any(REPO_ROOT.rglob("*.pt")) and not any(REPO_ROOT.rglob("*.safetensors"))

    # 2. bash -n + negative preflight checks on run_v6_u7b_gpu.sh
    bash = _find_git_bash()
    sh_posix = str(sh_p).replace("\\", "/")
    assert subprocess.run([bash, "-n", sh_posix], capture_output=True, text=True, check=False).returncode == 0
    neg_envs = [
        {"GRC_SIM_BACKEND": "bogus"},
        {"GRC_DP3_BACKEND": "bogus"},
        {"GRC_ORACLE_DEMOS": "0"},
        {"GRC_ORACLE_DEMOS": "18446744073709551617"},
        {"GRC_DP3_EPOCHS": "0"},
        {"GRC_DP3_EPOCHS": "99999999999999999999"},
        {"GRC_EVAL_EPISODES": "201"},
        {"GRC_ENABLE_ACTIVE_EVAL": "1", "GRC_OPERATOR_CONFIRMED": "0"},
        {"GRC_EVAL_BRIDGE_ONLY": "2"},
        {"GRC_EVAL_BRIDGE_ONLY": "1", "GRC_CTRL_REP": ""},
        {"GRC_RUN_TAG": "../escape"},
        {"GRC_SESSION_ID": "bad/session"},
    ]
    for extra in neg_envs:
        env = {**os.environ, **extra}
        r = subprocess.run([bash, sh_posix], env=env, capture_output=True, text=True, check=False)
        assert r.returncode == 1 and "ERROR:" in r.stderr, (extra, r.returncode, r.stderr)

    # BRIDGE_ONLY=1 with bad RUN_TAG MUST NOT create an empty $ORACLE_OUT directory (Code MINOR-5)
    bo_work = tmp_path / "bo_work"; bo_bin = tmp_path / "bo_bin"; bo_bin.mkdir()
    (bo_work / ".venv/bin").mkdir(parents=True)
    (bo_work / ".venv/bin/activate").write_text("# noop\n", encoding="utf-8")
    (bo_bin / "nvidia-smi").write_text("#!/usr/bin/env bash\necho 'RTX 4090, 24564 MiB'\n", encoding="utf-8")
    (bo_bin / "python3").write_text(f'#!/usr/bin/env bash\nexec "{sys.executable.replace(chr(92), "/")}" "$@"\n', encoding="utf-8")
    bo_env = {**os.environ, "PATH": str(bo_bin) + os.pathsep + os.environ.get("PATH", ""),
              "GRC_V6_U7B_WORK_DIR": str(bo_work), "GRC_EVAL_BRIDGE_ONLY": "1",
              "GRC_CTRL_REP": "tcp://127.0.0.1:5555", "GRC_RUN_TAG": "nonexistent_tag",
              "GRC_ROBOT_YAML": str(_fixture_yaml("robot_package_e2_valid.yaml"))}
    r_bo = subprocess.run([bash, sh_posix], env=bo_env, capture_output=True, text=True, check=False)
    assert r_bo.returncode != 0 and not (bo_work / "oracle_nonexistent_tag").exists()

    # 3. Real Windows mklink /J NTFS junction fail-closed checks on dp3_grc_adapter I/O
    real_dir = tmp_path / "real_target"; real_dir.mkdir()
    junc_dir = tmp_path / "junc_dir"
    created: list[Path] = []
    try:
        if sys.platform == "win32":
            r = subprocess.run(["cmd", "/c", "mklink", "/J", str(junc_dir), str(real_dir)], capture_output=True, text=True, check=False)
            assert r.returncode == 0, r.stderr + r.stdout
        else:
            os.symlink(real_dir, junc_dir)
        created.append(junc_dir)
        with pytest.raises(ValueError, match="invalid_or_symlink_dataset_dir"):
            load_lerobot_v3_dp3_dataset(junc_dir)
        with pytest.raises(ValueError, match="invalid_or_symlink_dp3_repo"):
            audit_dp3_mit_repo(junc_dir)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            train_dp3_policy(real_dir, junc_dir / "out.npz", backend="smoke-knn")
        with pytest.raises(ValueError, match="invalid_or_symlink_checkpoint"):
            load_dp3_policy(junc_dir / "x.npz")
    finally:
        for jp in reversed(created):
            try:
                if sys.platform == "win32": jp.rmdir()
                else: jp.unlink()
            except OSError:
                pass
