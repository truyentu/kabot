"""Wave 3 V6-U8 R3 verification: SmolVLA 450M (Apache-2.0) + Clean-Room Post-VLM Force Branch (FoAR phi + CRAFT VIB) + RTC 6 Fixes + Live 2-Daemon Hybrid Compliance & Packet Drop."""
from __future__ import annotations

import contextlib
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
from PIL import Image as _PilImg

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.lerobot_converter import export_lerobot_v3_dataset
from sim.maniskill3_grc_contact_tasks import (
    SUPPORTED_CONTACT_TASKS,
    TASK_PEG_IN_HOLE,
    TASK_SURFACE_WIPING,
    ContactManipulationGrcEnv,
    collect_contact_demos_to_sessions,
    run_contact_oracle_to_lerobot_pipeline,
)
from sim.vla_lan_bridge import (
    VLA_COORD_HYBRID_COMPLIANCE,
    BridgeEndpoints,
    VlaLanBridge,
    pack_vla_chunk_v1,
    unpack_and_verify_vla_chunk_v1,
)
from sim.vla_rtc_controller import (
    RTC_DEFAULT_BETA,
    RTC_TIER_NOMINAL,
    RTC_TIER_STOP2_HOLD,
    RTC_TIER_TAIL_COAST,
    NetworkFaultInjector,
    RtcConfig,
    RtcController,
    compute_rtc_soft_mask,
    integrate_rtc_flow_chunk,
    rtc_pgdm_guidance_weight,
)
from tests.test_v6_u6_wave2_e2e import (
    _LiveDaemon,
    _find_workspace_root,
    _home_and_balance_accepts_to_auto,
    _spawn_controller_daemon,
    _spawn_perception_daemon,
    _teardown_resources,
)
from training.dp3_grc_adapter import build_shadow_policy_d9_payload, compute_energy_score_joint
from training.smolvla_force_adapter import (
    SMOLVLA_DEPENDENCY_LICENSES,
    SMOLVLA_LICENSE_SPDX,
    SMOLVLA_MODEL_ID,
    VLA_FRAME_BASE,
    SmolVlaForcePolicy,
    apply_contact_force_gate,
    audit_smolvla_license_manifest,
    compute_contact_gate_phi,
    compute_vib_kl_loss,
    evaluate_smolvla_contact_digital_twin,
    extract_ft_history_features,
    load_lerobot_v3_smolvla_force_dataset,
    load_smolvla_force_policy,
    run_smolvla_live_bridge_eval,
    train_smolvla_force_policy,
    vib_curriculum_beta,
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


def _build_home_contact_dataset(tmp_path: Path, *, num_eps: int = 8) -> Path:
    """Build home-anchored contact LeRobotDataset v3.0 (100 Hz F/T history + RGB) matching live 6R daemon home pose."""
    q_home = [math.radians(v) for v in (0.0, 23.0, 6.0, 0.0, 29.0, 0.0)]
    dt_ns = int(round(1e9 / 30))
    sess_dirs: list[Path] = []
    for ep in range(num_eps):
        sid = f"grc_home_contact_{ep:03d}"
        sdir = tmp_path / "home_contact_sess" / sid
        cdir = sdir / "camera_d4"
        cdir.mkdir(parents=True)
        ts0 = 1_715_000_000_000_000_000 + ep * 10_000_000_000
        d1_l, d2_l, d4_l = [], [], []
        d2_seq = 0
        for si in range(20):
            ts = ts0 + si * dt_ns
            q_i = [q_home[0] + 0.004 * si + 0.0004 * ep, q_home[1], q_home[2], q_home[3], q_home[4], q_home[5] + 0.004 * si]
            q_n = [q_home[0] + 0.004 * (si + 1) + 0.0004 * ep, q_home[1], q_home[2], q_home[3], q_home[4], q_home[5] + 0.004 * (si + 1)]
            d1_l.append(json.dumps({"schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": si + 1, "active_joints": 6, "joint_kind_mask11": 0, "safety_verdict": 0, "violation_code": 0, "q": q_i, "qd": [0.12, 0.0, 0.0, 0.0, 0.0, 0.12], "cmd_q": q_n}))
            in_c = si >= 5
            fz = 12.0 if in_c else 0.0
            for ks in range(3):
                d2_seq += 1
                w6 = [0.0, 0.0, fz, 0.0, 0.0, 0.0]
                d2_l.append(json.dumps({"schema_version": "ft-wrench-d2/0.1", "ts_ns": ts + ks * (dt_ns // 3), "seq": d2_seq, "frame": "base", "status": "VALID", "status_flags": 1, "wrench_tcp_comp_n_nm": w6, "wrench_sensor_n_nm": w6}))
            w_rgb = np.full((32, 32, 3), (52, 58, 66), dtype=np.uint8)
            w_rgb[10:22, 10:22] = (60, 195, 95)
            f_rgb = np.full((32, 32, 3), (38, 44, 52), dtype=np.uint8)
            f_rgb[12:20, 12:20] = (60, 195, 95)
            _PilImg.fromarray(w_rgb).save(cdir / f"wrist_rgb_{si:04d}.png")
            _PilImg.fromarray(f_rgb).save(cdir / f"front_rgb_{si:04d}.png")
            d4_l.append(json.dumps({"schema_version": "camera-d4/0.1", "ts_ns": ts, "camera": "wrist", "modality": "rgb", "path": f"camera_d4/wrist_rgb_{si:04d}.png"}))
            d4_l.append(json.dumps({"schema_version": "camera-d4/0.1", "ts_ns": ts, "camera": "front", "modality": "rgb", "path": f"camera_d4/front_rgb_{si:04d}.png"}))
        ts1 = ts0 + 19 * dt_ns
        (sdir / "meta.json").write_text(json.dumps({"schema_version": "session/1.0", "session_id": sid, "started_ts_ns": ts0, "ended_ts_ns": ts1, "robot_name": "generic_6axis_e2"}) + "\n", encoding="utf-8")
        (sdir / "summary.json").write_text(json.dumps({"schema_version": "summary/1.0", "session_id": sid, "success": True}) + "\n", encoding="utf-8")
        (sdir / "joint_states.jsonl").write_text("\n".join(d1_l) + "\n", encoding="utf-8")
        (sdir / "force_d2.jsonl").write_text("\n".join(d2_l) + "\n", encoding="utf-8")
        (sdir / "camera_d4_manifest.jsonl").write_text("\n".join(d4_l) + "\n", encoding="utf-8")
        (sdir / "operator_events.jsonl").write_text(json.dumps({"schema_version": "operator-event/1.0", "ts_ns": ts1, "session_id": sid, "event": "operator_accept", "action": "accept_demo", "reason": "ok"}) + "\n", encoding="utf-8")
        (sdir / "safety_events.jsonl").write_text("", encoding="utf-8")
        sess_dirs.append(sdir)
    lr_dir = tmp_path / "lr_home_contact"
    export_lerobot_v3_dataset(sess_dirs, lr_dir, fps=30, task_description="home_contact_smoke", robot_type="grc_6r_contact", action_mode="absolute", max_sync_skew_ns=1_000_000, wrench_history_steps=20, wrench_history_hz=100)
    return lr_dir


# =============================================================================
# GROUP 1 (UNIT): Clean-Room Contact Tasks + Stubbed SAPIEN 3 + SmolVLA Mocked CUDA + NTFS Junction
# =============================================================================


def test_r3_group1_unit_contact_tasks_kinematic_and_stubbed_maniskill3(tmp_path: Path) -> None:
    """Group 1 (Unit): PegInHole & SurfaceWiping clean-room kinematic-cpu (6R + 7R), Oracle->LeRobot v3, & full stubbed SAPIEN 3 Vulkan/PhysX."""
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    yaml_7r = _fixture_yaml("ndof_cobot_7r.yaml")

    # 1. Fail-closed constructor / step / reset argument guards
    with pytest.raises(ValueError, match="unsupported_contact_task"):
        ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_bad", task="bogus")
    with pytest.raises(ValueError, match="unsupported_backend"):
        ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_bad", backend="isaac")
    with pytest.raises(ValueError, match="invalid_contact_env_args"):
        ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_bad", img_size=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_contact_env_args"):
        ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_bad", seed=False)  # type: ignore[arg-type]
    with pytest.raises(ImportError, match="maniskill3_backend_requires_linux_gpu_env"):
        ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_ms_fail", backend="maniskill3")

    env_w = ContactManipulationGrcEnv(yaml_6r, tmp_path / "u_w", task=TASK_SURFACE_WIPING, img_size=32, seed=7)
    assert env_w.sensor_source == "kinematic_cpu_contact" and "<mesh" not in env_w.urdf_path.read_text(encoding="utf-8").lower()
    obs0 = env_w.reset(seed=7)
    assert obs0["wrench_history"].shape == (20, 6) and obs0["wrist_rgb"].shape == (32, 32, 3) and obs0["front_rgb"].shape == (32, 32, 3)
    with pytest.raises(ValueError, match="invalid_contact_seed"):
        env_w.reset(seed=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="non_finite_joint_cmd"):
        env_w.step(np.array([float("nan")] + [0.0] * 5))
    with pytest.raises(ValueError, match="non_finite_joint_cmd"):
        env_w.step([True, 0.0, 0.0, 0.0, 0.0, 0.0])  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="non_finite_wrench_cmd"):
        env_w.step(env_w.q, wrench_d=[0.0, 0.0, float("inf"), 0.0, 0.0, 0.0], force_axis_mask=0x04)
    with pytest.raises(ValueError, match="invalid_contact_step_args"):
        env_w.step(env_w.q, dt_s=0.0)
    with pytest.raises(ValueError, match="invalid_contact_step_args"):
        env_w.step(env_w.q, force_axis_mask=64)

    # Overload latch test: deep penetration (>= 150 N) MUST latch overload_latched=True & clear on reset()
    deep_w, deep_pen, deep_c = env_w._eval_contact_wrench(env_w.target_xyz - np.array([0.0, 0.0, 0.008]), np.zeros(3))
    assert deep_c and deep_pen >= 0.0079 and deep_w[2] >= 150.0 and env_w.overload_latched is True
    env_w.reset(seed=8)
    assert env_w.overload_latched is False and env_w.max_observed_force_n == 0.0

    # 2. 7R cobot works on BOTH contact tasks
    for t_name in SUPPORTED_CONTACT_TASKS:
        e7 = ContactManipulationGrcEnv(yaml_7r, tmp_path / f"u7_{t_name}", task=t_name, img_size=32, seed=11)
        e7.reset(seed=11)
        plan7 = e7.plan_contact_oracle_trajectory(steps_per_phase=5)
        ok7 = False
        for q_c, wd_c, fm_c in plan7:
            _, ok7 = e7.step(q_c, wrench_d=wd_c, force_axis_mask=fm_c)
        assert ok7 and not e7.overload_latched and e7.max_observed_pen_m <= e7.max_pen_m

    # 3. Oracle -> LeRobotDataset v3.0 (100 Hz F/T history) -> BOTH Dataset Gate & Digital Twin Gate PASS for BOTH tasks
    for t_name in SUPPORTED_CONTACT_TASKS:
        out_p = tmp_path / f"ora_{t_name}"
        res = run_contact_oracle_to_lerobot_pipeline(yaml_6r, out_p, task=t_name, num_demos=6, img_size=32, seed=42)
        assert res["dataset_gate"]["dataset_gate_passed"] is True, res["dataset_gate"]
        assert res["digital_twin_gate"]["digital_twin_gate_passed"] is True, res["digital_twin_gate"]
        assert res["digital_twin_gate"]["success_rate"] == 1.0 and res["digital_twin_gate"]["total_safety_rejects"] == 0
        tbl = pq.read_table(out_p / "lerobot_v3/data/chunk-000/file-000.parquet", use_threads=False)
        wh_arr = np.asarray(tbl["observation.wrench_history"].to_pylist(), dtype=np.float32)
        assert wh_arr.ndim == 3 and wh_arr.shape[1:] == (20, 6) and float(np.max(np.abs(wh_arr))) > 3.0

    # CLI smoke for sim.maniskill3_grc_contact_tasks
    cli_r = subprocess.run(
        [sys.executable, "-m", "sim.maniskill3_grc_contact_tasks", "--task", TASK_SURFACE_WIPING,
         "--robot-yaml", str(yaml_6r), "--output", str(tmp_path / "cli_ora"), "--num-demos", "3", "--img-size", "32", "--seed", "9"],
        cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
    )
    assert cli_r.returncode == 0, cli_r.stderr + cli_r.stdout
    assert json.loads(cli_r.stdout.strip().splitlines()[-1])["ok"] is True

    # 4. Full stubbed SAPIEN 3 / ManiSkill3 Vulkan + PhysX get_contacts() + physical collision clearance + comp_offset substep IK
    qvel_calls: list[np.ndarray] = []
    qpos_calls: list[np.ndarray] = []
    hole_wall_poses: list[tuple[str, list[float]]] = []
    built_boxes: dict[str, tuple[list[float], list[float]]] = {}
    contact_mode = {"kind": "normal"}
    pos_mode = {"bad": False}

    class _Pose:
        def __init__(self, p: Any, q: Any = (1.0, 0.0, 0.0, 0.0)) -> None:
            self.p, self.q = list(p), list(q)

    class _Link:
        def __init__(self, name: str) -> None:
            self.name, self.entity = name, self

    class _Joint:
        def __init__(self) -> None:
            self.props: list[tuple[float, float]] = []
            self.targets: list[float] = []
        def set_drive_property(self, stiffness: float, damping: float, **_kw: Any) -> None:
            self.props.append((stiffness, damping))
        def set_drive_target(self, target: float) -> None:
            self.targets.append(target)
        def set_drive_velocity_target(self, _v: float) -> None:
            pass

    class _Actor:
        def __init__(self, name: str, kind: str) -> None:
            self.name, self.kind, self.entity = name, kind, self
        def set_pose(self, pose: _Pose) -> None:
            assert self.kind == "kinematic"
            hole_wall_poses.append((self.name, list(pose.p)))

    class _Robot:
        def __init__(self) -> None:
            self._q = np.zeros(6, dtype=np.float64)
            self._links = [_Link("base_link"), _Link("flange_link"), _Link("tcp_link")]
            self._joints = [_Joint() for _ in range(6)]
        def get_qpos(self) -> np.ndarray: return self._q.copy()
        def set_qpos(self, q: np.ndarray) -> None:
            self._q = np.asarray(q, dtype=np.float64).copy()
            qpos_calls.append(self._q.copy())
        def set_qvel(self, qv: np.ndarray) -> None: qvel_calls.append(np.asarray(qv, dtype=np.float64).copy())
        def get_links(self) -> list[_Link]: return list(self._links)
        def get_active_joints(self) -> list[_Joint]: return list(self._joints)

    class _Cam:
        def __init__(self, name: str, w: int, h: int) -> None:
            self.name, self.w, self.h = name, w, h
            self.entity = types.SimpleNamespace(set_pose=lambda _p: None)
        def take_picture(self) -> None: pass
        def get_picture(self, tex: str) -> np.ndarray:
            if tex == "Color":
                return np.full((self.h, self.w, 4), (0.2, 0.7, 0.3, 1.0), dtype=np.float32)
            if pos_mode["bad"]:
                return np.zeros((self.h, self.w, 3), dtype=np.float32)
            p = np.zeros((self.h, self.w, 4), dtype=np.float32)
            p[..., 2], p[..., 3] = -0.42, 0.5
            p[0, 0] = [float("nan"), 0.0, -0.42, 0.5]
            return p

    class _Pt:
        def __init__(self, imp: list[float], pos: list[float]) -> None:
            self.impulse, self.position = np.array(imp, dtype=np.float64), np.array(pos, dtype=np.float64)

    class _Contact:
        def __init__(self, b0: Any, b1: Any, pts: list[_Pt]) -> None:
            self.bodies, self.points = (b0, b1), pts

    class _Builder:
        def __init__(self) -> None:
            self.initial_pose: Any = None
            self._half: list[float] = []
        def add_box_collision(self, **kw: Any) -> None:
            self._half = list(kw["half_size"])
        def add_box_visual(self, **_kw: Any) -> None: pass
        def build_static(self, name: str) -> _Actor:
            built_boxes[name] = (list(self._half), list(self.initial_pose.p))
            return _Actor(name, "static")
        def build_kinematic(self, name: str) -> _Actor:
            built_boxes[name] = (list(self._half), list(self.initial_pose.p))
            return _Actor(name, "kinematic")

    class _Scene:
        def __init__(self) -> None:
            self.robot: _Robot | None = None
            self.step_count = 0
        def set_timestep(self, _dt: float) -> None: pass
        def add_ground(self, _z: float) -> None: pass
        def set_ambient_light(self, _c: list[float]) -> None: pass
        def add_directional_light(self, _d: list[float], _c: list[float]) -> None: pass
        def create_urdf_loader(self) -> Any:
            def _load(_p: str) -> _Robot:
                self.robot = _Robot(); return self.robot
            return types.SimpleNamespace(fix_root_link=False, load=_load)
        def create_actor_builder(self) -> _Builder: return _Builder()
        def add_camera(self, name: str, width: int, height: int, **_kw: Any) -> _Cam: return _Cam(name, width, height)
        def step(self) -> None: self.step_count += 1
        def update_render(self) -> None: pass
        def get_contacts(self) -> list[_Contact]:
            assert self.robot is not None
            ee = self.robot._links[2]
            bg0, bg1 = _Actor("worktable", "static"), _Actor("steel_wipe_plate", "static")
            if contact_mode["kind"] == "nan_imp":
                return [_Contact(ee, bg1, [_Pt([0.0, 0.0, float("nan")], [1.6, 0.0, 0.52])])]
            if contact_mode["kind"] == "overload":
                return [_Contact(ee, bg1, [_Pt([0.0, 0.0, 2.0], [1.6, 0.0, 0.52])])]  # 2.0 / 0.01 = 200 N >= 150 N!
            return [
                _Contact(bg0, bg1, [_Pt([0.0, 0.0, 99.0], [1.6, 0.0, 0.50])]),  # background contact MUST be ignored!
                _Contact(self.robot._links[1], ee, [_Pt([0.0, 0.0, 88.0], [1.6, 0.0, 0.52])]),  # self-contact MUST be ignored!
                _Contact(ee, bg1, [_Pt([0.0, 0.0, 0.15], [1.6, 0.0, 0.52])]),  # 0.15 / 0.01 = 15.0 N!
            ]

    fake_sapien = types.SimpleNamespace(Scene=_Scene, Pose=_Pose, render=types.SimpleNamespace(RenderMaterial=lambda **kw: kw))
    saved_mods = {k: sys.modules.get(k) for k in ("sapien", "mani_skill")}
    try:
        sys.modules["sapien"] = fake_sapien  # type: ignore[assignment]
        sys.modules["mani_skill"] = types.ModuleType("mani_skill")
        ms_peg = ContactManipulationGrcEnv(yaml_6r, tmp_path / "ms_peg", task=TASK_PEG_IN_HOLE, backend="maniskill3", img_size=32, seed=5)
        assert ms_peg.sensor_source == "maniskill3_vulkan_physx" and ms_peg.ee_coll_r == pytest.approx(0.026)
        assert all(len(j.props) == 1 for j in ms_peg._ms_joints)
        obs_p = ms_peg.reset(seed=5)
        assert len(hole_wall_poses) == 5  # hole_floor + 4 kinematic hole walls synchronized to randomized target_xyz!
        # Verify physical clearance against 26 mm URDF flange/TCP collision sphere (Code BLOCKER-2)
        tz_p = float(ms_peg.ws["table_z"])
        fl_half, fl_pos = built_boxes["hole_floor"]
        wx_half, wx_pos = built_boxes["hole_wall_xp"]
        assert fl_pos[2] + fl_half[2] == pytest.approx(tz_p + 0.026, abs=1e-6)
        inner_r = (wx_pos[0] - float(np.mean(ms_peg.ws["x_rng"]))) - wx_half[0]
        assert inner_r == pytest.approx(ms_peg.ee_coll_r + 0.012, abs=1e-6)  # 38 mm opening >= 26 mm sphere + 12 mm r_hole!
        assert ms_peg.target_xyz[2] - 0.0242 - ms_peg.ee_coll_r > tz_p + 0.02  # >20 mm clear above worktable!
        assert obs_p["wrist_depth_mm"][0, 0] == 0 and obs_p["wrist_depth_mm"][16, 16] == 420
        q_hold = ms_peg.q.copy()
        obs_s, _ = ms_peg.step(q_hold, wrench_d=[0, 0, 0, 0, 0, 0], force_axis_mask=0x04)
        assert obs_s["wrench"][2] == pytest.approx(15.0, abs=1e-6) and obs_s["in_contact"] is True
        assert ms_peg.comp_offset[2] > 1e-4  # compliance lifted off 15 N contact!
        qpos_calls.clear()
        ms_peg.step(q_hold, wrench_d=[0, 0, 0, 0, 0, 0], force_axis_mask=0x04)
        # Substep set_qpos in --backend maniskill3 MUST incorporate comp_offset IK (not overwrite with raw q_hold!)
        assert qpos_calls and float(np.max(np.abs(qpos_calls[0] - q_hold))) > 1e-4
        assert qvel_calls and all(np.allclose(v, 0.0) for v in qvel_calls)
        ms_wipe = ContactManipulationGrcEnv(yaml_6r, tmp_path / "ms_wipe", task=TASK_SURFACE_WIPING, backend="maniskill3", img_size=32, seed=5)
        ms_wipe.reset(seed=5)
        pl_half, pl_pos = built_boxes["steel_wipe_plate"]
        assert pl_pos[2] + pl_half[2] == pytest.approx(ms_wipe.target_xyz[2] - ms_wipe.ee_coll_r, abs=1e-6)
        assert ms_wipe.target_xyz[2] - 0.0008 - ms_wipe.ee_coll_r > float(ms_wipe.ws["table_z"]) + 0.02
        contact_mode["kind"] = "overload"
        ms_peg.step(ms_peg.q)
        assert ms_peg.overload_latched is True
        contact_mode["kind"] = "nan_imp"
        with pytest.raises(ValueError, match="non_finite_physx_impulse"):
            ms_peg.step(ms_peg.q)
        contact_mode["kind"] = "normal"
        pos_mode["bad"] = True
        with pytest.raises(ValueError, match="invalid_vulkan_position_shape"):
            ms_peg.reset(seed=6)
    finally:
        for k, v in saved_mods.items():
            if v is None: sys.modules.pop(k, None)
            else: sys.modules[k] = v


def test_r3_group1_unit_smolvla_license_force_branch_mocked_cuda_and_ntfs_junction(tmp_path: Path) -> None:
    """Group 1 (Unit): SmolVLA Apache-2.0 license gate, post-VLM enforcement, quarantine/tamper fail-closed, mocked CUDA + autograd VJP, & mklink /J NTFS junction."""
    # 1. Commercial-clean license audit (0 AGPL / CC BY-NC / noncommercial)
    lic = audit_smolvla_license_manifest(SMOLVLA_MODEL_ID, SMOLVLA_LICENSE_SPDX, SMOLVLA_DEPENDENCY_LICENSES)
    assert lic["commercial_clean"] is True and lic["license_spdx"] == "Apache-2.0"
    for bad_id in ("agpl/model", "nvidia/groot-n1", "cc-by-nc/foo", "fastsam/v1", "sam-6d/x", "safevla/x", "ab"):
        with pytest.raises(ValueError, match="forbidden_or_invalid_smolvla_model_id"):
            audit_smolvla_license_manifest(bad_id)
    for bad_lic, bad_deps in (("AGPL-3.0", None), ("CC-BY-NC-4.0", None), ("Apache-2.0", ["MIT", "AGPL-3.0"]), ("Apache-2.0", [])):
        with pytest.raises(ValueError, match="forbidden_or_unknown_smolvla_license"):
            audit_smolvla_license_manifest(SMOLVLA_MODEL_ID, bad_lic, bad_deps)

    # Force fusion stage MUST be post_vlm (ForceVLA Table 3: pre-VLM collapses to 0%)
    with pytest.raises(ValueError, match="force_fusion_must_be_post_vlm"):
        SmolVlaForcePolicy(backend="smoke-force-flow", policy_id="p1", policy_version="v1", policy_sha256="a" * 64, active_joints=6, horizon=16, execute_horizon_s=8, wrench_history_steps=20, force_fusion_stage="pre_vlm")

    # 2. Build clean contact LeRobot v3 dataset + verify REAL quarantine RGB exclusion, val split alignment & tamper detection
    from training.smolvla_force_adapter import _coerce_torch_chunk, _rgb_descriptor
    from training.dp3_grc_adapter import _file_sha256
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    ora_dir = tmp_path / "ora_u8"
    run_contact_oracle_to_lerobot_pipeline(yaml_6r, ora_dir, task=TASK_SURFACE_WIPING, num_demos=6, img_size=32, seed=42)
    lr_dir = ora_dir / "lerobot_v3"
    ds_tr = load_lerobot_v3_smolvla_force_dataset(lr_dir, splits=("train",), horizon=16, wrench_history_steps=20)
    ds_ho = load_lerobot_v3_smolvla_force_dataset(lr_dir, splits=("test",), horizon=16, wrench_history_steps=20)
    assert ds_tr["episodes_loaded"] >= 3 and ds_tr["quarantine_excluded"] == 0 and ds_tr["obs_wrench_hist"].shape[1:] == (20, 6)
    assert ds_tr["wrist_rgb"].shape[0] == ds_tr["obs_state"].shape[0] and ds_ho["wrist_rgb"].shape[0] == ds_ho["obs_state"].shape[0]
    # Exact RGB-to-vis_feat alignment on non-zero-offset holdout split (Code MAJOR-1 / Spec MAJOR-2 regression!)
    for idx_v in (0, ds_ho["obs_state"].shape[0] - 1):
        assert np.allclose(_rgb_descriptor(ds_ho["wrist_rgb"][idx_v], ds_ho["front_rgb"][idx_v]), ds_ho["vis_feat"][idx_v], atol=1e-5)

    # Real quarantine dataset: 5 clean + 1 quarantined episode (with bright magenta RGB) -> 0 quarantine RGB leakage!
    sess_q, _, _ = collect_contact_demos_to_sessions(yaml_6r, tmp_path / "ora_q", task=TASK_SURFACE_WIPING, num_demos=6, img_size=32, seed=42)
    bad_s = sess_q[-1]
    bad_d1 = [json.loads(ln) for ln in (bad_s / "joint_states.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    bad_d1[2]["safety_verdict"] = 2; bad_d1[2]["violation_code"] = 1
    (bad_s / "joint_states.jsonl").write_text("\n".join(json.dumps(r) for r in bad_d1) + "\n", encoding="utf-8")
    (bad_s / "safety_events.jsonl").write_text(json.dumps({"schema_version": "safety-event/1.0", "ts_ns": bad_d1[2]["ts_ns"], "session_id": bad_s.name, "severity": "ERROR", "verdict": "REJECT", "violation_code": "FT_OVERLOAD", "detail": "q_test"}) + "\n", encoding="utf-8")
    (bad_s / "operator_events.jsonl").write_text(json.dumps({"schema_version": "operator-event/1.0", "ts_ns": bad_d1[-1]["ts_ns"], "session_id": bad_s.name, "event": "operator_reject", "action": "reject_demo", "reason": "ft_overload"}) + "\n", encoding="utf-8")
    for p_png in (bad_s / "camera_d4").glob("*_rgb_*.png"):
        _PilImg.fromarray(np.full((32, 32, 3), (250, 10, 250), dtype=np.uint8)).save(p_png)
    lr_q = tmp_path / "lr_with_quarantine"
    export_lerobot_v3_dataset(sess_q, lr_q, fps=30, task_description="q_test", robot_type="grc_6r", action_mode="absolute", max_sync_skew_ns=1_000_000, wrench_history_steps=20, wrench_history_hz=100)
    ds_q = load_lerobot_v3_smolvla_force_dataset(lr_q, splits=("train", "val", "test"), horizon=16, wrench_history_steps=20)
    assert ds_q["quarantine_excluded"] == 1 and ds_q["episodes_loaded"] == 5
    assert ds_q["wrist_rgb"].shape[0] == ds_q["front_rgb"].shape[0] == ds_q["obs_state"].shape[0]
    assert not np.any((ds_q["wrist_rgb"][..., 0] > 235) & (ds_q["wrist_rgb"][..., 2] > 235))  # 0 magenta quarantine frames leaked!

    # Fail-closed quarantine_leak_in_clean_split & safety_reject_frame_in_clean_episode
    import pyarrow as pa
    for mut_kind, exp_err in (("tier", "quarantine_leak_in_clean_split"), ("verdict", "safety_reject_frame_in_clean_episode")):
        lr_mut = tmp_path / f"lr_mut_{mut_kind}"
        shutil.copytree(lr_dir, lr_mut)
        prov_p = lr_mut / "dataset_provenance.json"
        prov_d = json.loads(prov_p.read_text(encoding="utf-8"))
        if mut_kind == "tier":
            ep_p = lr_mut / "meta/episodes/chunk-000/file-000.parquet"
            rows = pq.read_table(ep_p, use_threads=False).to_pylist()
            rows[0]["episode_tier"] = "quarantine"
            pq.write_table(pa.Table.from_pylist(rows), ep_p)
            prov_d["artifacts"]["episodes"]["sha256"] = _file_sha256(ep_p)
        else:
            dt_p = lr_mut / "data/chunk-000/file-000.parquet"
            rows = pq.read_table(dt_p, use_threads=False).to_pylist()
            rows[0]["safety_verdict"] = 2
            pq.write_table(pa.Table.from_pylist(rows), dt_p)
            prov_d["artifacts"]["data"]["sha256"] = _file_sha256(dt_p)
        prov_p.write_text(json.dumps(prov_d, indent=2) + "\n", encoding="utf-8")
        with pytest.raises(ValueError, match=exp_err):
            load_lerobot_v3_smolvla_force_dataset(lr_mut)

    # Tampered dataset SHA-256 MUST fail closed
    lr_tamp = tmp_path / "lr_tamp"
    shutil.copytree(lr_dir, lr_tamp)
    (lr_tamp / "meta/info.json").write_text((lr_tamp / "meta/info.json").read_text(encoding="utf-8") + " ", encoding="utf-8")
    with pytest.raises(ValueError, match="dataset_artifact_sha256_mismatch:info"):
        load_lerobot_v3_smolvla_force_dataset(lr_tamp)

    # Train smoke-force-flow & verify .npz corruption fail-closed checks
    ckpt_npz = tmp_path / "smolvla_smoke.npz"
    pol, summ = train_smolvla_force_policy(lr_dir, ckpt_npz, backend="smoke-force-flow", task=TASK_SURFACE_WIPING, epochs=10, seed=42)
    assert summ["backend"] == "smoke-force-flow" and summ["final_vib_kl"] >= 0.0
    pol_loaded = load_smolvla_force_policy(ckpt_npz)
    assert pol_loaded.policy_sha256 == pol.policy_sha256 and pol_loaded.force_fusion_stage == "post_vlm"
    with pytest.raises(ValueError, match="checkpoint_suffix_backend_mismatch"):
        train_smolvla_force_policy(lr_dir, tmp_path / "bad.pt", backend="smoke-force-flow")
    with pytest.raises(ImportError, match="smolvla_lerobot_torch_requires_linux_gpu_env"):
        train_smolvla_force_policy(lr_dir, tmp_path / "no_torch.pt", backend="smolvla-lerobot-torch")

    # Corrupt .npz tensor shape, missing policy_id & bool ep_ids MUST fail closed
    bad_npz = tmp_path / "bad_shape.npz"
    with np.load(ckpt_npz, allow_pickle=False) as zf:
        d_raw = {k: zf[k] for k in zf.files}
    d_bad = dict(d_raw); d_bad["gate_w"] = np.zeros(5)
    np.savez_compressed(bad_npz, **d_bad)
    with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
        load_smolvla_force_policy(bad_npz)
    bad_meta_p = tmp_path / "bad_meta.npz"
    m_bad = json.loads(str(d_raw["meta_json"].item())); m_bad.pop("policy_id", None)
    d_bm = dict(d_raw); d_bm["meta_json"] = np.array(json.dumps(m_bad))
    np.savez_compressed(bad_meta_p, **d_bm)
    with pytest.raises(ValueError, match="invalid_smolvla_checkpoint_metadata"):
        load_smolvla_force_policy(bad_meta_p)
    bad_ep = tmp_path / "bad_ep.npz"
    d_bad2 = dict(d_raw); d_bad2["ep_ids"] = np.ones_like(d_raw["ep_ids"], dtype=np.bool_)
    np.savez_compressed(bad_ep, **d_bad2)
    with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
        load_smolvla_force_policy(bad_ep)

    # 3. Full mocked CUDA smolvla-lerobot-torch (lerobot>=0.4.0 contract, train-vs-infer residual parity, 7R DOF adapt, enable_grad VJP, OOD calib, NaN .pt fail-closed!)
    assert _coerce_torch_chunk(np.full((1, 16, 6), 0.25), 16, 7).shape == (16, 7)
    assert np.all(_coerce_torch_chunk(np.full((1, 16, 6), 0.25), 16, 7)[:, 6] == 0.0)
    for bad_c in (np.array(1.0), np.zeros((0, 6)), np.full((1, 16, 6), float("nan"))):
        with pytest.raises(ValueError, match="non_finite_or_bad_smolvla_prediction"):
            _coerce_torch_chunk(bad_c, 16, 6)

    saved_blobs: dict[str, Any] = {}
    load_kw_seen: list[dict[str, Any]] = []
    vjp_calls = {"count": 0}
    fv_calls = {"count": 0}
    chw_shapes_seen: list[tuple[int, ...]] = []
    obs_keys_seen: list[set[str]] = []
    dq_targets_seen: list[np.ndarray] = []
    loss_override = {"nan": False}
    grad_state = {"enabled": True}
    exact_dq_out: dict[str, np.ndarray | None] = {"val": None}

    class _FT:
        def __init__(self, arr: Any, dev: str = "cpu", req_grad: bool = False) -> None:
            self._a, self.device, self.requires_grad = np.asarray(arr, dtype=np.float32), dev, req_grad
        def to(self, d: str) -> _FT: return _FT(self._a, d, self.requires_grad)
        def detach(self) -> _FT: return self
        def cpu(self) -> _FT: return _FT(self._a, "cpu", False)
        def numpy(self) -> np.ndarray: return self._a
        def item(self) -> float: return float("nan") if loss_override["nan"] else float(self._a.reshape(-1)[0])
        def backward(self) -> None: pass
        def requires_grad_(self, flag: bool) -> _FT: self.requires_grad = bool(flag); return self
        def sum(self, dim: int = -1) -> _FT: return _FT(np.sum(self._a, axis=dim), self.device)
        def mean(self) -> _FT: return _FT(np.array([float(np.mean(self._a))], dtype=np.float32), self.device)
        def __getitem__(self, sl: Any) -> _FT: return _FT(self._a[sl], self.device)
        def __neg__(self) -> _FT: return _FT(-self._a, self.device)
        def __add__(self, o: Any) -> _FT: return _FT(self._a + (o._a if isinstance(o, _FT) else o), self.device)
        def __radd__(self, o: Any) -> _FT: return _FT((o._a if isinstance(o, _FT) else o) + self._a, self.device)
        def __sub__(self, o: Any) -> _FT: return _FT(self._a - (o._a if isinstance(o, _FT) else o), self.device)
        def __mul__(self, o: Any) -> _FT: return _FT(self._a * (o._a if isinstance(o, _FT) else o), self.device)
        def __rmul__(self, o: Any) -> _FT: return _FT((o._a if isinstance(o, _FT) else o) * self._a, self.device)

    class _GradCtx:
        def __init__(self, flag: bool) -> None: self._flag, self._prev = flag, True
        def __enter__(self) -> None: self._prev = grad_state["enabled"]; grad_state["enabled"] = self._flag
        def __exit__(self, *_a: Any) -> None: grad_state["enabled"] = self._prev

    class _Module:
        def __init__(self) -> None: self._dev = "cpu"; self.training = True
        def to(self, d: str) -> _Module: self._dev = d; return self
        def eval(self) -> None: self.training = False
        def parameters(self) -> list[_FT]: return [_FT(np.ones(2), self._dev, True)]
        def state_dict(self) -> dict[str, _FT]: return {"w": _FT(np.ones(4), self._dev)}
        def load_state_dict(self, sd: dict[str, Any]) -> None: assert "w" in sd
        def __call__(self, *a: Any, **kw: Any) -> Any: return self.forward(*a, **kw)  # type: ignore[attr-defined]

    class _Linear(_Module):
        def __init__(self, i_d: int, o_d: int) -> None: super().__init__(); self._i, self._o = i_d, o_d
        def forward(self, x: _FT) -> _FT:
            if exact_dq_out["val"] is not None and self._o == 1 + 6 + 16 * 6:
                out = np.zeros((x._a.shape[0], self._o), dtype=np.float32)
                out[:, 0] = 2.0; out[:, 1:7] = [0, 0, 15.0, 0, 0, 0]; out[:, 7:] = exact_dq_out["val"].reshape(1, -1)
                return _FT(out, x.device)
            return _FT(np.full((x._a.shape[0], self._o), 0.1, dtype=np.float32), x.device)

    class _ReLU(_Module):
        def forward(self, x: _FT) -> _FT: return _FT(np.maximum(x._a, 0.0), x.device)

    class _Seq(_Module):
        def __init__(self, *mods: Any) -> None: super().__init__(); self._mods = mods
        def forward(self, x: _FT) -> _FT:
            for m in self._mods: x = m(x)
            return x

    class _FakeSmolVLA:
        def __init__(self) -> None:
            self._dev = "cpu"
            self._params = [_FT(np.ones(2), "cpu", True)]
            self.config = types.SimpleNamespace(
                image_features={"observation.images.camera1": object(), "observation.images.camera2": object(), "observation.images.camera3": object()},
                robot_state_feature=types.SimpleNamespace(shape=(6,)),
                tokenizer_max_length=16,
            )
        @classmethod
        def from_pretrained(cls, mid: str) -> _FakeSmolVLA:
            assert mid == SMOLVLA_MODEL_ID
            return cls()
        def to(self, d: str) -> _FakeSmolVLA: self._dev = d; return self
        def eval(self) -> None: pass
        def parameters(self) -> list[_FT]: return self._params
        def predict_action_chunk(self, obs_t: dict[str, Any]) -> _FT:
            assert self._dev == "cuda"
            obs_keys_seen.append(set(obs_t.keys()))
            for ck in ("observation.images.camera1", "observation.images.camera2", "observation.images.camera3"):
                im = obs_t[ck].numpy()
                assert im.shape[1] == 3 and float(np.max(im)) <= 1.0 and float(np.min(im)) >= 0.0
            chw_shapes_seen.append(tuple(obs_t["observation.images.camera1"].numpy().shape))
            assert obs_t["task"] == [TASK_SURFACE_WIPING]
            assert "observation.language.tokens" in obs_t and "observation.language.attention_mask" in obs_t
            return _FT(np.full((1, 16, 6), 0.25, dtype=np.float32), self._dev)

    class _FakeSmolVLAWithFlow(_FakeSmolVLA):
        def flow_velocity(self, xt: _FT, _tau: float, _obs_t: dict[str, Any]) -> _FT:
            fv_calls["count"] += 1
            return _FT(0.3 - xt._a, xt.device)

    def _fake_autograd_grad(_out: _FT, xt: _FT, *, grad_outputs: _FT, allow_unused: bool = True) -> tuple[_FT]:
        assert grad_state["enabled"] is True, "torch.enable_grad() MUST be active inside _torch_vjp!"
        assert xt.requires_grad is True and allow_unused is True
        vjp_calls["count"] += 1
        return (_FT(grad_outputs._a * 0.95, xt.device),)

    def _fake_load(p: Any, **kw: Any) -> Any:
        load_kw_seen.append(dict(kw))
        assert kw.get("weights_only") is True
        return saved_blobs[str(p).removesuffix(".tmp")]

    def _fake_l1(p: _FT, y: _FT) -> _FT:
        if y._a.shape[-1] == 16 * 6:
            dq_targets_seen.append(y._a.copy())
        return _FT(np.array([0.1]), "cuda")

    fake_torch = types.SimpleNamespace(
        cuda=types.SimpleNamespace(is_available=lambda: True),
        manual_seed=lambda _s: None,
        from_numpy=lambda a: _FT(a, "cpu"),
        no_grad=lambda: _GradCtx(False),
        enable_grad=lambda: _GradCtx(True),
        autograd=types.SimpleNamespace(grad=_fake_autograd_grad),
        clamp=lambda x, lo, hi: _FT(np.clip(x._a, lo, hi), x.device),
        exp=lambda x: _FT(np.exp(x._a), x.device),
        randn_like=lambda x: _FT(np.zeros_like(x._a), x.device),
        cat=lambda xs, dim=-1: _FT(np.concatenate([t._a for t in xs], axis=dim), xs[0].device),
        sigmoid=lambda x: _FT(1.0 / (1.0 + np.exp(-x._a)), x.device),
        optim=types.SimpleNamespace(AdamW=lambda _p, **_kw: types.SimpleNamespace(zero_grad=lambda **_k: None, step=lambda: None)),
        nn=types.SimpleNamespace(
            Module=_Module, Linear=_Linear, ReLU=_ReLU, Sequential=_Seq,
            functional=types.SimpleNamespace(
                binary_cross_entropy=lambda _p, _y: _FT(np.array([0.2]), "cuda"),
                l1_loss=_fake_l1,
            ),
        ),
        save=lambda obj, p: (saved_blobs.__setitem__(str(p).removesuffix(".tmp"), obj), Path(p).write_bytes(b"MOCK_SMOLVLA_PT")),
        load=_fake_load,
    )
    injected = {
        "torch": fake_torch,
        "lerobot": types.ModuleType("lerobot"),
        "lerobot.policies": types.ModuleType("lerobot.policies"),
        "lerobot.policies.smolvla": types.ModuleType("lerobot.policies.smolvla"),
        "lerobot.policies.smolvla.modeling_smolvla": types.SimpleNamespace(SmolVLAPolicy=_FakeSmolVLA),
    }
    saved_m = {k: sys.modules.get(k) for k in injected}
    try:
        for k, v in injected.items():
            sys.modules[k] = v  # type: ignore[assignment]
        pt_p = tmp_path / "smolvla_mock.pt"
        pol_t, summ_t = train_smolvla_force_policy(lr_dir, pt_p, backend="smolvla-lerobot-torch", task=TASK_SURFACE_WIPING, epochs=2, seed=42)
        assert summ_t["backend"] == "smolvla-lerobot-torch"
        assert all(p.requires_grad is False for p in pol_t._tb["model"].parameters())  # VLM frozen!
        # Train-vs-infer residual parity (Code BLOCKER-1 / Spec MAJOR-1): dq_tgt == actions - base_q (0.25), NOT actions - q_cur!
        assert dq_targets_seen and np.allclose(dq_targets_seen[-1], (ds_tr["actions"] - 0.25).reshape(-1, 16 * 6), atol=1e-5)
        pol_t2 = load_smolvla_force_policy(pt_p)
        assert load_kw_seen and load_kw_seen[-1]["weights_only"] is True
        # When force head outputs exact residual (actions[0] - base_q), predict_hybrid_chunks recovers exact actions[0] even when base_q != q_cur!
        exact_dq_out["val"] = (ds_tr["actions"][0] - 0.25).astype(np.float32)
        pred_exact = pol_t2.predict_hybrid_chunks(ds_tr["wrist_rgb"][0], ds_tr["front_rgb"][0], ds_tr["obs_state"][0], ds_tr["obs_wrench_hist"][0], num_samples=2, seed=3)
        assert np.allclose(pred_exact["eval_chunk"], ds_tr["actions"][0], atol=1e-5)
        # Calibrated OOD spread: extreme OOD sample has larger Energy Score than ID sample!
        pred_id = pol_t2.predict_hybrid_chunks(ds_tr["wrist_rgb"][0], ds_tr["front_rgb"][0], ds_tr["obs_state"][0], ds_tr["obs_wrench_hist"][0], num_samples=6, seed=7)
        pred_ood = pol_t2.predict_hybrid_chunks(np.zeros_like(ds_tr["wrist_rgb"][0]), np.full_like(ds_tr["front_rgb"][0], 255), ds_tr["obs_state"][0] + 2.5, np.full_like(ds_tr["obs_wrench_hist"][0], 90.0), num_samples=6, seed=7)
        assert compute_energy_score_joint(pred_ood["samples"], pred_ood["eval_chunk"])["ood_energy_score"] > compute_energy_score_joint(pred_id["samples"], pred_id["eval_chunk"])["ood_energy_score"] * 5.0
        exact_dq_out["val"] = None
        # Wrap predict_hybrid_chunks inside outer torch.no_grad() -> _torch_vjp MUST re-enable grad & run synchronized flow_velocity!
        pol_t2._tb["model"] = _FakeSmolVLAWithFlow().to("cuda")
        prev_tail = np.full((8, 6), 0.2, dtype=np.float64)
        mask_t = compute_rtc_soft_mask(16, 8, 3)
        with fake_torch.no_grad():
            pred_t = pol_t2.predict_hybrid_chunks(ds_tr["wrist_rgb"][0], ds_tr["front_rgb"][0], ds_tr["obs_state"][0], ds_tr["obs_wrench_hist"][0], num_samples=2, prev_tail=prev_tail, rtc_mask=mask_t, seed=3)
        assert pred_t["eval_chunk"].shape == (16, 6) and pred_t["samples"].shape == (2, 16, 6)
        assert chw_shapes_seen and chw_shapes_seen[-1] == (1, 3, 32, 32)
        assert vjp_calls["count"] >= 10 and fv_calls["count"] >= 20  # BOTH velocity_fn & _torch_vjp executed flow_velocity under enable_grad!
        # Corrupt NaN tensor in .pt force_head_state_dict MUST fail closed!
        saved_blobs[str(pt_p)]["force_head_state_dict"]["w"] = _FT(np.array([1.0, float("nan"), 0.0, 0.0]))
        with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
            load_smolvla_force_policy(pt_p)
        loss_override["nan"] = True
        with pytest.raises(RuntimeError, match="non_finite_smolvla_training_loss"):
            train_smolvla_force_policy(lr_dir, tmp_path / "nan.pt", backend="smolvla-lerobot-torch", epochs=1)
    finally:
        for k, v in saved_m.items():
            if v is None: sys.modules.pop(k, None)
            else: sys.modules[k] = v

    # 4. Real Windows NTFS Junction (mklink /J) fail-closed I/O tests
    real_d = tmp_path / "real_junc_tgt"; real_d.mkdir()
    junc_d = tmp_path / "ntfs_junction"
    created_j = False
    try:
        if sys.platform == "win32":
            rc_j = subprocess.run(["cmd", "/c", "mklink", "/J", str(junc_d), str(real_d)], capture_output=True, text=True, check=False)
            assert rc_j.returncode == 0, rc_j.stderr + rc_j.stdout
        else:
            os.symlink(real_d, junc_d)
        created_j = True
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            collect_contact_demos_to_sessions(yaml_6r, junc_d / "out", num_demos=1)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            run_contact_oracle_to_lerobot_pipeline(yaml_6r, junc_d / "pipe", num_demos=1)
        with pytest.raises(ValueError, match="invalid_or_symlink_dataset_dir"):
            load_lerobot_v3_smolvla_force_dataset(junc_d)
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            train_smolvla_force_policy(lr_dir, junc_d / "x.npz", backend="smoke-force-flow")
        with pytest.raises(ValueError, match="invalid_or_symlink_checkpoint"):
            load_smolvla_force_policy(junc_d / "x.npz")
        with pytest.raises(ValueError, match="refuse_symlink_output"):
            evaluate_smolvla_contact_digital_twin(pol, yaml_6r, junc_d / "eval", num_episodes=1)
    finally:
        if created_j:
            try:
                if sys.platform == "win32": junc_d.rmdir()
                else: junc_d.unlink()
            except OSError:
                pass


# =============================================================================
# GROUP 2 (PROPERTY): RTC 6 Fixes, FoAR Contact Gate phi, CRAFT VIB, & Closed-Loop Invariants
# =============================================================================


def test_r3_group2_property_rtc_6_fixes_contact_gate_vib_and_closed_loop_invariants(tmp_path: Path) -> None:
    """Group 2 (Property): Exact mathematical invariants for RTC Eq. 2-5 + 6 Fixes, FoAR phi gate, CRAFT VIB, and closed-loop holdout PegInHole & SurfaceWiping."""
    # 1. RTC Fix #2: W_i in [0,1], monotonic non-increasing, W_i == 0 for i >= H - s EVEN WHEN d > H - s!
    for h in (2, 4, 8, 16, 32, 64):
        for s in (1, max(1, h // 4), max(1, h // 2), h):
            overlap = h - s
            for d in (0, 1, max(0, overlap - 1), overlap, overlap + 1, overlap + 7):
                w = compute_rtc_soft_mask(h, s, d)
                assert w.shape == (h,) and np.all(np.isfinite(w))
                assert float(np.min(w)) >= 0.0 and float(np.max(w)) <= 1.0
                assert np.all(np.diff(w) <= 1e-15), f"non-monotonic mask h={h},s={s},d={d}"
                assert np.all(w[overlap:] == 0.0), f"Fix #2 violated: nonzero padded region h={h},s={s},d={d}"
                d_eff = min(d, overlap)
                if d_eff > 0:
                    assert np.all(w[:d_eff] == 1.0)

    # 2. RTC Fix #3: PiGDM guidance weight finite in (0, beta] on [0, 1), tau==0 -> beta, tau>=1 -> ValueError!
    for beta in (0.5, 2.0, RTC_DEFAULT_BETA, 100.0):
        assert rtc_pgdm_guidance_weight(0.0, beta=beta) == beta
        for tau in (1e-305, 1e-15, 1e-6, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0 - 1e-15, 1.0 - 1e-16):
            gw = rtc_pgdm_guidance_weight(tau, beta=beta)
            assert math.isfinite(gw) and 0.0 < gw <= beta
        for bad_tau in (-1e-9, -1.0, 1.0, 1.0 + 1e-15, 2.0, float("nan"), float("inf"), True):
            with pytest.raises(ValueError):
                rtc_pgdm_guidance_weight(bad_tau, beta=beta)  # type: ignore[arg-type]

    # 3. RTC Flow Matching integration: constant-velocity ODE exact convergence & smooth prefix inpainting (no jump!)
    x0 = np.zeros((16, 6), dtype=np.float64)
    tgt = np.full((16, 6), 0.5, dtype=np.float64)
    y_prev = np.full((8, 6), 0.2, dtype=np.float64)
    w_zero = np.zeros(16, dtype=np.float64)
    out_uncond = integrate_rtc_flow_chunk(lambda _x, _t: tgt - x0, x0, None, w_zero, num_steps=10)
    assert np.allclose(out_uncond, tgt, atol=1e-12)
    mask_soft = compute_rtc_soft_mask(16, 8, 3)
    out_no_anchor = integrate_rtc_flow_chunk(lambda _x, _t: tgt - x0, x0, y_prev, mask_soft, num_steps=10, anchor_frozen_prefix=False)
    assert np.max(np.abs(out_no_anchor[:3] - y_prev[:3])) < 0.01  # natural convergence without snapping!
    assert np.allclose(out_no_anchor[8:], tgt[8:], atol=1e-12)  # unmasked region strictly untouched!
    # Monotonic interpolation across the soft decay region [2..8] (no discontinuity or overshoot!)
    col0 = out_no_anchor[2:9, 0]
    assert np.all(np.diff(col0) >= -1e-9) and float(col0[0]) >= 0.19 and float(col0[-1]) <= 0.501
    # Mask nonzero on padded tail MUST fail closed!
    with pytest.raises(ValueError, match="rtc_mask_nonzero_on_padded_tail"):
        integrate_rtc_flow_chunk(lambda _x, _t: tgt - x0, x0, y_prev, np.ones(16), num_steps=5)

    # 4. RTC Fix #4 & #5: 3-tier execution guard (NOMINAL -> TAIL_COAST -> PRE-BRAKE -> STOP2_HOLD) + bidirectional slew bound
    cfg = RtcConfig(horizon=16, execute_horizon_s=8, action_dt_ns=20_000_000, max_lease_ns=600_000_000, max_silence_ns=600_000_000, max_obs_age_ns=250_000_000, k_brake=3, max_step_rad=0.015, max_wrench_step_n=5.0, max_desired_force_n=40.0)
    rtc = RtcController(cfg)
    t0 = 1_000_000_000_000
    q0 = np.zeros(6)
    big_chunk = np.full((16, 6), 1.0)
    prep = rtc.inpaint_and_prepare_chunk(q0, big_chunk, obs_ts_ns=t0, now_ns=t0 + 80_000_000, delay_ns=80_000_000, raw_wrench_d=[99.0, 99.0, 80.0, 5.0, 5.0, 5.0], force_axis_mask=0x04, contact_phi=0.9, contact_phi_threshold=0.5)
    assert prep["ok"] is True and prep["est_delay_d"] == 4
    # Bidirectional slew-rate limit holds on EVERY adjacent pair in [0..H-1]
    assert float(np.max(np.abs(np.diff(prep["q_waypoints"], axis=0)))) <= cfg.max_step_rad + 1e-12
    # Unmasked axes strictly zero, masked Z slew-limited <= 5.0 N
    assert prep["force_axis_mask"] == 0x04 and np.all(prep["wrench_d"][[0, 1, 3, 4, 5]] == 0.0) and 0.0 < prep["wrench_d"][2] <= 5.0 + 1e-12
    tiers_seen: list[str] = []
    for k in range(18):
        out = rtc.step_consumer(t0 + k * 20_000_000, q0)
        tiers_seen.append(out["tier"])
        if k >= 13 and k < 16:  # pre-brake zone zeroes wrench and mask!
            assert out["force_axis_mask"] == 0 and np.all(out["wrench_d"] == 0.0)
    assert RTC_TIER_NOMINAL in tiers_seen and RTC_TIER_TAIL_COAST in tiers_seen and RTC_TIER_STOP2_HOLD in tiers_seen
    assert rtc.stop2_latched is True and rtc.stop_reason == "CHUNK_EXHAUSTED" and rtc.stop2_triggers == 1
    # DOF mismatch in step_consumer MUST fail closed and latch STOP2_HOLD (never raise unhandled broadcast ValueError)
    rtc.reset()
    assert rtc.inpaint_and_prepare_chunk(np.zeros(3), np.zeros((16, 3)), obs_ts_ns=t0, now_ns=t0, delay_ns=0)["ok"] is True
    dm_out = rtc.step_consumer(t0 + 14 * 20_000_000, np.zeros(6))
    assert dm_out["ok"] is False and dm_out["stop2"] is True and dm_out["stop_reason"] == "DOF_MISMATCH" and rtc.stop2_latched is True

    # Explicit RtcController fail-closed regressions (Code MAJOR-2 & MINOR-1/2):
    # (a) Switching force_axis_mask 0x04 -> 0x03 MUST immediately zero unmasked Z axis (0 leakage!)
    rtc_m = RtcController(RtcConfig(horizon=16, execute_horizon_s=8, action_dt_ns=20_000_000, max_lease_ns=600_000_000, max_silence_ns=600_000_000, max_obs_age_ns=250_000_000, max_wrench_step_n=6.0))
    for k in range(2):
        r_z = rtc_m.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=t0 + k * 20_000_000, now_ns=t0 + k * 20_000_000, delay_ns=20_000_000, raw_wrench_d=[0, 0, 12.0, 0, 0, 0], force_axis_mask=0x04, contact_phi=0.9)
        assert r_z["ok"] is True
    assert rtc_m.active_wrench_d[2] == pytest.approx(12.0)
    r_xy = rtc_m.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=t0 + 40_000_000, now_ns=t0 + 40_000_000, delay_ns=20_000_000, raw_wrench_d=[4.0, 3.0, 12.0, 0, 0, 0], force_axis_mask=0x03, contact_phi=0.9)
    assert r_xy["ok"] is True and r_xy["force_axis_mask"] == 0x03 and r_xy["wrench_d"][2] == 0.0
    # (b) Already-expired lease in inpaint_and_prepare_chunk MUST fail closed with LEASE_EXPIRED (never ok=True!)
    rtc_le = RtcController(RtcConfig(horizon=16, execute_horizon_s=8, action_dt_ns=20_000_000, max_lease_ns=150_000_000, max_silence_ns=600_000_000, max_obs_age_ns=250_000_000))
    le_res = rtc_le.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=t0, now_ns=t0 + 200_000_000, delay_ns=200_000_000)
    assert le_res["ok"] is False and le_res["stop_reason"] == "LEASE_EXPIRED" and rtc_le.stop2_latched is True
    # (c) CLOCK_BACKWARD, STALE_OBSERVATION, OBSERVATION_TOO_OLD explicit checks
    for case, (ts1, nw1, ts2, nw2), exp_rsn in (
        ("clock_back", (t0, t0 + 50_000_000, t0 + 10_000_000, t0 + 40_000_000), "CLOCK_BACKWARD"),
        ("stale_obs", (t0 + 40_000_000, t0 + 50_000_000, t0 + 20_000_000, t0 + 60_000_000), "STALE_OBSERVATION"),
        ("obs_old", (t0, t0, t0, t0 + 300_000_000), "OBSERVATION_TOO_OLD"),
    ):
        rc_c = RtcController(cfg)
        assert rc_c.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=ts1, now_ns=nw1, delay_ns=0)["ok"] is True, case
        bad_r = rc_c.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=ts2, now_ns=nw2, delay_ns=0)
        assert bad_r["ok"] is False and bad_r["stop_reason"] == exp_rsn and rc_c.stop2_latched is True, (case, bad_r)
    # (d) Complex array, non-sequence prev_tail, negative/bool consumed_steps & record_delay=False window preservation
    with pytest.raises(ValueError):
        integrate_rtc_flow_chunk(lambda _x, _t: np.zeros((16, 6)), np.full((16, 6), 1.0 + 2.0j), None, np.zeros(16))
    with pytest.raises(ValueError, match="invalid_rtc_prev_tail"):
        integrate_rtc_flow_chunk(lambda _x, _t: np.zeros((16, 6)), np.zeros((16, 6)), 123, np.zeros(16))  # type: ignore[arg-type]
    rtc_empty = RtcController(cfg)
    with pytest.raises(ValueError, match="invalid_consumed_steps"):
        rtc_empty.get_prev_tail(-1)
    with pytest.raises(ValueError, match="invalid_consumed_steps"):
        rtc_empty.get_prev_tail(True)  # type: ignore[arg-type]
    rtc_empty.record_delay_ns(80_000_000)
    assert len(rtc_empty._delays) == 1
    assert rtc_empty.inpaint_and_prepare_chunk(q0, np.zeros((16, 6)), obs_ts_ns=t0, now_ns=t0, delay_ns=80_000_000, record_delay=False, blend_prev_tail=False)["ok"] is True
    assert len(rtc_empty._delays) == 1  # no duplicate recording!

    # 5. FoAR Contact Gate phi & CRAFT VIB invariants
    wh_free = np.random.default_rng(1).uniform(-0.2, 0.2, size=(20, 6))
    wh_contact = np.tile(np.array([0.0, 0.0, 15.0, 0.0, 0.0, 0.0]), (20, 1))
    phi_free, phi_c = compute_contact_gate_phi(wh_free), compute_contact_gate_phi(wh_contact)
    assert 0.0 <= phi_free < 0.5 < phi_c <= 1.0
    w_free, m_free = apply_contact_force_gate([10.0, 10.0, 20.0, 1.0, 1.0, 1.0], phi_free, phi_threshold=0.5, active_axis_mask=0x04)
    assert m_free == 0 and np.all(w_free == 0.0)
    w_act, m_act = apply_contact_force_gate([10.0, 10.0, 90.0, 1.0, 1.0, 1.0], phi_c, phi_threshold=0.5, active_axis_mask=0x04, max_force_n=45.0)
    assert m_act == 0x04 and w_act[2] == pytest.approx(45.0) and np.all(w_act[[0, 1, 3, 4, 5]] == 0.0)

    assert compute_vib_kl_loss(np.zeros((4, 6)), np.zeros((4, 6))) == 0.0
    rng_v = np.random.default_rng(123)
    for _ in range(200):
        kl = compute_vib_kl_loss(rng_v.normal(0.0, 5.0, size=(3, 6)), rng_v.uniform(-100.0, 100.0, size=(3, 6)))
        assert math.isfinite(kl) and kl >= 0.0
    betas = [vib_curriculum_beta(e, 20, beta_start=1.0, beta_end=0.05) for e in range(20)]
    assert betas[0] == pytest.approx(1.0) and betas[-1] == pytest.approx(0.05) and all(betas[i] > betas[i + 1] for i in range(19))

    # 6. Closed-loop Digital Twin holdout seed=1042 under 40-150 ms RTC latency for BOTH PegInHole & SurfaceWiping
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    for task in SUPPORTED_CONTACT_TASKS:
        od = tmp_path / f"prop_ora_{task}"
        run_contact_oracle_to_lerobot_pipeline(yaml_6r, od, task=task, num_demos=10, img_size=32, seed=42)
        ck = tmp_path / f"prop_{task}.npz"
        pol_t, _ = train_smolvla_force_policy(od / "lerobot_v3", ck, backend="smoke-force-flow", task=task, epochs=12, seed=42)
        ev = evaluate_smolvla_contact_digital_twin(pol_t, yaml_6r, tmp_path / f"prop_eval_{task}", num_episodes=6, img_size=32, latency_ms_range=(40.0, 150.0), seed=1042)
        assert ev["digital_twin_gate"]["digital_twin_gate_passed"] is True, (task, ev["digital_twin_gate"])
        assert ev["digital_twin_gate"]["total_safety_rejects"] == 0
        assert ev["max_penetration_m"] <= 0.006 and ev["digital_twin_gate"]["max_contact_force_n"] <= 150.0


# =============================================================================
# GROUP 3 (FUZZ >= 10,000): Adversarial Stress Fuzzing Across RTC, Force Gate, VIB & Wire ABI
# =============================================================================


def test_r3_group3_fuzz_10000_adversarial_inputs() -> None:
    """Group 3 (Fuzz >= 10,000): 12,000 deterministic adversarial inputs -> 0 unhandled crashes, 0 NaN escapes, 100% fail-closed."""
    rng = np.random.default_rng(20261209)
    total_cases = 0
    bad_scalars: list[Any] = [float("nan"), float("inf"), float("-inf"), True, False, None, "nan", -1e308, 1e308]

    # 1. 3,000 trials on compute_rtc_soft_mask + rtc_pgdm_guidance_weight
    for i in range(3000):
        total_cases += 1
        if i % 3 == 0:
            h = bad_scalars[i % len(bad_scalars)] if i % 6 == 0 else int(rng.integers(-10, 90))
            s = bad_scalars[(i + 1) % len(bad_scalars)] if i % 9 == 0 else int(rng.integers(-5, 80))
            d = bad_scalars[(i + 2) % len(bad_scalars)] if i % 12 == 0 else int(rng.integers(-5, 1200))
            try:
                w = compute_rtc_soft_mask(h, s, d)  # type: ignore[arg-type]
                assert np.all(np.isfinite(w)) and np.all((w >= 0.0) & (w <= 1.0)) and np.all(w[h - s:] == 0.0)
            except ValueError:
                pass
        else:
            tau = bad_scalars[i % len(bad_scalars)] if i % 4 == 0 else float(rng.uniform(-0.5, 1.5))
            beta = bad_scalars[(i + 3) % len(bad_scalars)] if i % 5 == 0 else float(rng.uniform(-1.0, 20.0))
            try:
                gw = rtc_pgdm_guidance_weight(tau, beta=beta)  # type: ignore[arg-type]
                assert math.isfinite(gw) and 0.0 < gw <= float(beta)
            except ValueError:
                pass

    # 2. 3,000 trials on RtcController inpaint_and_prepare_chunk & step_consumer
    cfg = RtcConfig(horizon=8, execute_horizon_s=4, action_dt_ns=20_000_000, max_lease_ns=200_000_000, max_silence_ns=150_000_000, max_obs_age_ns=150_000_000)
    rtc = RtcController(cfg)
    t_base = 5_000_000_000_000
    for i in range(3000):
        total_cases += 1
        if i % 15 == 0:
            rtc.reset()
        dof = int(rng.choice([2, 3, 6, 7, 11, 12]))
        q_cur = rng.normal(0.0, 2.0, size=dof)
        chunk = rng.normal(0.0, 2.0, size=(8 if i % 7 != 0 else 5, dof))
        if i % 11 == 0:
            chunk[0, 0] = float("nan")
        elif i % 13 == 0:
            q_cur = np.array([True] * dof)  # type: ignore[assignment]
        w_raw: Any = None if i % 5 == 0 else (rng.normal(0.0, 100.0, size=6) if i % 17 != 0 else [float("inf")] * 6)
        phi = float(rng.uniform(-0.2, 1.2))
        obs_ts = t_base + int(rng.integers(-50, 50)) * 10_000_000
        now_ts = obs_ts + int(rng.integers(-20, 300)) * 1_000_000
        res = rtc.inpaint_and_prepare_chunk(q_cur, chunk, obs_ts_ns=obs_ts, now_ns=now_ts, delay_ns=int(rng.integers(-5, 300)) * 1_000_000, raw_wrench_d=w_raw, force_axis_mask=int(rng.integers(-2, 70)), contact_phi=phi)
        if res["ok"]:
            assert np.all(np.isfinite(res["q_waypoints"])) and np.all(np.isfinite(res["wrench_d"]))
        else:
            assert res["stop2"] is True and rtc.stop2_latched is True
        q_step = rng.normal(0.0, 1.0, size=6)
        if i % 19 == 0:
            q_step[0] = float("nan")
        try:
            st = rtc.step_consumer(now_ts + int(rng.integers(-50, 400)) * 1_000_000, q_step)
            assert np.all(np.isfinite(st["q_cmd"])) and np.all(np.isfinite(st["wrench_d"]))
        except ValueError:
            assert rtc.stop2_latched is True

    # 3. 3,000 trials on FoAR Contact Gate phi + apply_contact_force_gate + CRAFT VIB
    for i in range(3000):
        total_cases += 1
        if i % 3 == 0:
            rows = int(rng.integers(0, 25))
            wh = rng.normal(0.0, 30.0, size=(rows, 6)) if i % 9 != 0 else np.full((5, 6), float("nan"))
            try:
                p = compute_contact_gate_phi(wh)
                assert math.isfinite(p) and 0.0 <= p <= 1.0
            except ValueError:
                pass
        elif i % 3 == 1:
            w_in = rng.normal(0.0, 500.0, size=6) if i % 8 != 0 else [True, 0, 0, 0, 0, 0]
            try:
                wg, fm = apply_contact_force_gate(w_in, float(rng.uniform(-0.2, 1.2)), active_axis_mask=int(rng.integers(-3, 70)), max_force_n=45.0, max_torque_nm=10.0)  # type: ignore[arg-type]
                assert np.all(np.isfinite(wg)) and 0 <= fm <= 63
                assert float(np.linalg.norm(wg[:3])) <= 45.0 + 1e-9 and float(np.linalg.norm(wg[3:])) <= 10.0 + 1e-9
            except ValueError:
                pass
        else:
            mu = rng.normal(0.0, 50.0, size=(2, 6)) if i % 10 != 0 else np.full((2, 6), float("inf"))
            lv = rng.uniform(-150.0, 150.0, size=(2, 6))
            try:
                kl = compute_vib_kl_loss(mu, lv)
                assert math.isfinite(kl) and kl >= 0.0
            except ValueError:
                pass

    # 4. 3,000 trials on VlaChunkPacketV1 wire packing/CRC + NetworkFaultInjector
    inj = NetworkFaultInjector(latency_ms_range=(40.0, 150.0), drop_prob=0.1, spike_prob=0.1, spike_ms=250.0, seed=77)
    for i in range(3000):
        total_cases += 1
        deliv, d_ns = inj.sample(i)
        assert isinstance(deliv, bool) and (d_ns == 0 if not deliv else 40_000_000 <= d_ns <= 250_000_000)
        h = int(rng.integers(0, 12))
        est_d = int(rng.integers(-2, 14))
        pub_off = int(rng.integers(-10, 200_000_000))
        fmask = int(rng.integers(-1, 70))
        wframe = int(rng.integers(-1, 4))
        wps = rng.normal(0.0, 1.0, size=(max(0, h), 6)).tolist() if h >= 0 else []
        if i % 13 == 0 and wps:
            wps[0][0] = float("nan")
        try:
            pkt = pack_vla_chunk_v1(session_epoch=1, chunk_id=i + 1, obs_ts_ns=1_000_000, q_waypoints=wps, active_joints=6, est_delay_d=est_d, publish_offset_ns=pub_off, coord_mode=VLA_COORD_HYBRID_COMPLIANCE, wrench_n_nm=[0.0, 0.0, 12.0, 0.0, 0.0, 0.0], force_axis_mask=fmask, wrench_frame=wframe)
            dec = unpack_and_verify_vla_chunk_v1(pkt)
            assert dec["est_delay_d"] == est_d and dec["coord_mode"] == VLA_COORD_HYBRID_COMPLIANCE
            if i % 7 == 0:
                corrupt = bytearray(pkt); corrupt[130] ^= 0xFF
                with pytest.raises(ValueError, match="vla_crc32c_mismatch"):
                    unpack_and_verify_vla_chunk_v1(bytes(corrupt))
        except ValueError:
            pass

    assert total_cases >= 10_000


# =============================================================================
# GROUP 4 (TIMING / LATENCY 40-150 ms + PACKET DROP + LIVE 2-DAEMON HYBRID COMPLIANCE)
# =============================================================================


def test_r3_group4_latency_40_150ms_packet_drop_and_live_2daemon_hybrid_compliance(tmp_path: Path) -> None:
    """Group 4 (Timing/Latency & Live 2-Daemon): 40-150 ms LAN latency + packet drop -> STOP 2 + HOLD, SHADOW_CANARY 0-PUSH D9 0-ULP, ACTIVE_LEAF_SKILL VLA_COORD_HYBRID_COMPLIANCE (BRANCH_5A & 5B + HARD_STEEL ContactWall)."""
    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")

    # Part A: Digital Twin packet-drop test under 40-150 ms latency -> STOP 2 + HOLD (0 overload, 0 penetration)
    for task in SUPPORTED_CONTACT_TASKS:
        od = tmp_path / f"g4_ora_{task}"
        run_contact_oracle_to_lerobot_pipeline(yaml_6r, od, task=task, num_demos=6, img_size=32, seed=42)
        ck = tmp_path / f"g4_{task}.npz"
        pol_dt, _ = train_smolvla_force_policy(od / "lerobot_v3", ck, backend="smoke-force-flow", task=task, epochs=10, seed=42)
        ev_drop = evaluate_smolvla_contact_digital_twin(pol_dt, yaml_6r, tmp_path / f"g4_drop_{task}", num_episodes=3, img_size=32, latency_ms_range=(40.0, 150.0), drop_after_step=1, seed=1042, min_success_rate=0.0)
        assert ev_drop["stop2_triggers"] == 3 and ev_drop["tail_coast_ticks"] >= 3
        assert ev_drop["digital_twin_gate"]["total_safety_rejects"] == 0
        assert ev_drop["max_penetration_m"] <= 0.006 and ev_drop["digital_twin_gate"]["max_contact_force_n"] <= 150.0

    # Part B: Live 2-Daemon (robotcontroller_daemon.exe + robotperception_daemon.exe)
    lr_home = _build_home_contact_dataset(tmp_path, num_eps=8)
    ckpt_live = tmp_path / "smolvla_live.npz"
    pol_live, _ = train_smolvla_force_policy(lr_home, ckpt_live, backend="smoke-force-flow", task=TASK_SURFACE_WIPING, epochs=12, seed=42)
    ds_live = load_lerobot_v3_smolvla_force_dataset(lr_home, splits=("train",), horizon=16, wrench_history_steps=20)
    id_w, id_f = ds_live["wrist_rgb"][0], ds_live["front_rgb"][0]
    wh_contact = np.tile(np.array([0.0, 0.0, 14.0, 0.0, 0.0, 0.0], dtype=np.float32), (20, 1))
    ood_w = np.zeros_like(id_w)
    ood_f = np.full_like(id_f, 255)
    wh_ood = np.tile(np.array([0.0, 0.0, 95.0, 0.0, 0.0, 0.0], dtype=np.float32), (20, 1))

    perc: _LiveDaemon | None = None
    ctrl_sh: _LiveDaemon | None = None
    ctrl_act: _LiveDaemon | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc_u8")
        ctrl_sh, _ = _spawn_controller_daemon(tmp_path, "sess_u8_sh", perc.ready["rep_endpoint"], name="ctrl_u8_sh")

        # B1: SHADOW_CANARY (0 PUSH, 0 motion, D9 C++ PolicyCanaryScorer exact 0-ULP parity)
        sh_res = run_smolvla_live_bridge_eval(
            pol_live,
            BridgeEndpoints(controller_rep=ctrl_sh.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"], tunnel_host="127.0.0.1"),
            session_id="sess_u8_sh", lane="SHADOW_CANARY", branch="BRANCH_5A", enable_contact_wall=True,
            num_cycles=4, num_samples=6, ood_energy_threshold=5.0,
            obs_frame_provider=lambda _o, cy: (id_w, id_f, wh_contact) if cy < 2 else (ood_w, ood_f, wh_ood),
        )
        assert sh_res["pushed_chunks_ctrl"] == 0 and sh_res["chunks_pushed"] == 0 and sh_res["blocked_shadow_writes"] == 0
        assert sh_res["q_delta_max_rad"] == 0.0 and sh_res["shadow_d9_submitted"] == 4 and sh_res["runner_state"] == "IDLE"
        assert sh_res["ood_scores"][0] < 5.0 and sh_res["ood_scores"][2] > 5.0
        d9_rows = [json.loads(ln) for ln in (tmp_path / "perc_u8_data" / "ai_predictions.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
        by_pid = {r["proposal_id"]: r for r in d9_rows}
        for cy in range(4):
            row = by_pid[f"smolvla_shadow_canary_{cy:03d}"]
            assert row["policy_sha256"] == pol_live.policy_sha256
            assert abs(round(float(row["ood_energy_score"]), 6) - float(sh_res["ood_scores"][cy])) == 0.0
            assert row["ood_triggered"] is (cy >= 2)
        # Direct unrounded 0-ULP parity check against live C++ PolicyCanaryScorer.cpp
        rng_u = np.random.default_rng(808)
        s_u, e_u = np.round(rng_u.uniform(-2.0, 2.0, size=(5, 16, 6)), 6), np.round(rng_u.uniform(-2.0, 2.0, size=(16, 6)), 6)
        py_u = compute_energy_score_joint(s_u, e_u)["ood_energy_score"]
        with VlaLanBridge(BridgeEndpoints(controller_rep=perc.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"]), lane="SHADOW_CANARY") as ubr:
            ubr.submit_shadow_d9(build_shadow_policy_d9_payload(pol_live, session_id="sess_u8_sh", proposal_id="smolvla_ulp_exact_00", samples=s_u, eval_chunk=e_u, ood_energy_threshold=99.0), "u8-ulp-0", sync_controller_d1=False)
        ulp_row = [json.loads(ln) for ln in (tmp_path / "perc_u8_data" / "ai_predictions.jsonl").read_text(encoding="utf-8").splitlines() if "smolvla_ulp_exact_00" in ln][-1]
        assert float(ulp_row["ood_energy_score"]) == float(py_u)
        ctrl_sh.stop(expect_ok=True); ctrl_sh = None

        # B2: ACTIVE_LEAF_SKILL VLA_COORD_HYBRID_COMPLIANCE (BRANCH_5A + HARD_STEEL contact wall + 40-120 ms latency + OOD block)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s1, socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s2:
            s1.bind(("127.0.0.1", 0)); s2.bind(("127.0.0.1", 0))
            pub_p, pull_p = int(s1.getsockname()[1]), int(s2.getsockname()[1])
        ctrl_act, _ = _spawn_controller_daemon(tmp_path, "sess_u8_act", perc.ready["rep_endpoint"], name="ctrl_u8_act")
        ep_act = BridgeEndpoints(controller_rep=ctrl_act.ready["rep_endpoint"], perception_rep=perc.ready["rep_endpoint"], vla_pub_override=f"tcp://127.0.0.1:{pub_p}", vla_pull_override=f"tcp://127.0.0.1:{pull_p}")
        with pytest.raises(PermissionError, match="operator_confirmed"):
            run_smolvla_live_bridge_eval(pol_live, ep_act, session_id="sess_u8_act", lane="ACTIVE_LEAF_SKILL", operator_confirmed=False, obs_frame_provider=lambda _o, _c: (id_w, id_f, wh_contact))
        with pytest.raises(ValueError, match="active_leaf_skill_requires_obs_frame_provider"):
            run_smolvla_live_bridge_eval(pol_live, ep_act, session_id="sess_u8_act", lane="ACTIVE_LEAF_SKILL", operator_confirmed=True, obs_frame_provider=None)

        with VlaLanBridge(BridgeEndpoints(controller_rep=ctrl_act.ready["rep_endpoint"]), lane="SHADOW_CANARY") as prep:
            _home_and_balance_accepts_to_auto(prep._ctrl_req, n_accepts=0)

        act_res = run_smolvla_live_bridge_eval(
            pol_live, ep_act, session_id="sess_u8_act", lane="ACTIVE_LEAF_SKILL", branch="BRANCH_5A",
            enable_contact_wall=True, contact_wall_preset="HARD_STEEL", wall_offset_z_mm=-0.12,
            num_cycles=6, num_samples=4, ood_energy_threshold=5.0, operator_confirmed=True,
            weld_arc_locked_off=True, authority_pct=80, latency_ms_range=(40.0, 120.0),
            obs_frame_provider=lambda _o, cy: (ood_w, ood_f, wh_ood) if cy == 3 else (id_w, id_f, wh_contact),
            arm_extra_payload={"pub_bind_endpoint": f"tcp://127.0.0.1:{pub_p}", "pull_bind_endpoint": f"tcp://127.0.0.1:{pull_p}"},
        )
        assert act_res["hybrid_chunks_pushed"] == 5 and act_res["ood_blocked_chunks"] == 1 and act_res["accepted_chunks"] >= 2
        assert act_res["max_contact_phi"] > 0.5 and act_res["reject_ticks"] == 0 and act_res["contact_overload_latched"] is False
        assert act_res["runner_state"] == "IDLE" and act_res["phase"] == "STANDSTILL" and act_res["last_stop_reason"] == "ipc_vla_disarm"

        # B3: Live 2-Daemon sudden packet drop under 40-150 ms latency -> LEASE_EXPIRED -> STOP 2 + HOLD (BRANCH_5B + HARD_STEEL)
        drop_res = run_smolvla_live_bridge_eval(
            pol_live, ep_act, session_id="sess_u8_drop", lane="ACTIVE_LEAF_SKILL", branch="BRANCH_5B",
            enable_contact_wall=True, contact_wall_preset="HARD_STEEL", wall_offset_z_mm=-0.12,
            num_cycles=6, num_samples=4, ood_energy_threshold=5.0, operator_confirmed=True,
            weld_arc_locked_off=True, authority_pct=80, latency_ms_range=(40.0, 150.0), drop_after_cycle=2,
            obs_frame_provider=lambda _o, _c: (id_w, id_f, wh_contact),
            arm_extra_payload={"pub_bind_endpoint": f"tcp://127.0.0.1:{pub_p}", "pull_bind_endpoint": f"tcp://127.0.0.1:{pull_p}"},
        )
        assert drop_res["packet_drop_triggered"] is True and drop_res["accepted_chunks"] >= 1
        assert drop_res["last_reject_reason"] == "LEASE_EXPIRED" and drop_res["last_stop_reason"] == "LEASE_EXPIRED"
        assert drop_res["phase"] == "STANDSTILL" and drop_res["runner_state"] == "IDLE"
        assert drop_res["reject_ticks"] == 0 and drop_res["contact_overload_latched"] is False

        # B4: CLI eval-bridge with --vla-pub-bind/--vla-pull-bind/--dataset (SSH tunnel/Tailscale parity)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sb1, socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sb2:
            sb1.bind(("127.0.0.1", 0)); sb2.bind(("127.0.0.1", 0))
            cpub, cpull = int(sb1.getsockname()[1]), int(sb2.getsockname()[1])
        bflags = ["--vla-pub-bind", f"tcp://127.0.0.1:{cpub}", "--vla-pull-bind", f"tcp://127.0.0.1:{cpull}", "--vla-pub-override", f"tcp://127.0.0.1:{cpub}", "--vla-pull-override", f"tcp://127.0.0.1:{cpull}"]
        cli_a = subprocess.run(
            [sys.executable, "-m", "training.smolvla_force_adapter", "eval-bridge",
             "--checkpoint", str(ckpt_live), "--dataset", str(lr_home), "--ctrl-rep", ctrl_act.ready["rep_endpoint"],
             "--perc-rep", perc.ready["rep_endpoint"], "--session-id", "sess_u8_cli_act",
             "--lane", "ACTIVE_LEAF_SKILL", "--branch", "BRANCH_5A", "--operator-confirmed", "--cycles", "3", *bflags],
            cwd=str(REPO_ROOT), capture_output=True, text=True, check=False,
        )
        assert cli_a.returncode == 0, cli_a.stderr + cli_a.stdout
        cli_j = json.loads(cli_a.stdout.strip().splitlines()[-1])
        assert cli_j["ok"] is True and cli_j["reject_ticks"] == 0 and cli_j["contact_overload_latched"] is False and cli_j["runner_state"] == "IDLE"

        # B5: Push-before-D9 call-order & sync_controller_d1=False spy + real est_delay_d passed on wire
        import training.smolvla_force_adapter as mod_sm
        call_log: list[tuple[str, Any]] = []
        est_d_seen: list[int] = []
        class _SpyBr:
            def __init__(self, _ep: Any, *, lane: str) -> None:
                self.lane, self.chunks_sent, self.shadow_d9_submitted = lane, 0, 0
            def __enter__(self) -> _SpyBr: return self
            def __exit__(self, *_a: Any) -> None: pass
            def arm(self, **_kw: Any) -> dict[str, Any]: return {}
            def recv_latest_observation(self) -> dict[str, Any]:
                return {"active_joints": 6, "q11": [0.0, 0.4, 0.1, 0.0, 0.5, 0.0] + [0.0] * 5, "obs_ts_ns": 1_000_000_000, "session_epoch": 1, "ft_wrench_tcp_n_nm": [0, 0, 14, 0, 0, 0]}
            def push_action_chunk(self, *_a: Any, **kw: Any) -> int:
                call_log.append(("push", kw.get("wrench_frame"))); est_d_seen.append(int(kw["est_delay_d"])); self.chunks_sent += 1; return self.chunks_sent
            def submit_shadow_d9(self, _pl: Any, _cid: str, *, sync_controller_d1: bool = True, **_kw: Any) -> dict[str, Any]:
                call_log.append(("d9", sync_controller_d1)); self.shadow_d9_submitted += 1; return {}
            def disarm(self) -> dict[str, Any]: return {}
            def send_ctrl(self, *_a: Any, **_kw: Any) -> dict[str, Any]: return {"payload": {"runner_state": "IDLE", "phase": "STANDSTILL", "last_stop_reason": "ipc_vla_disarm"}}
        orig_br = mod_sm.VlaLanBridge
        try:
            mod_sm.VlaLanBridge = _SpyBr  # type: ignore[assignment]
            ep_s = BridgeEndpoints(controller_rep="tcp://127.0.0.1:5555", perception_rep="tcp://127.0.0.1:5556")
            run_smolvla_live_bridge_eval(pol_live, ep_s, session_id="spy_u8", lane="ACTIVE_LEAF_SKILL", num_cycles=2, operator_confirmed=True, latency_ms_range=(80.0, 80.0), obs_frame_provider=lambda _o, _c: (id_w, id_f, wh_contact))
            assert call_log == [("push", VLA_FRAME_BASE), ("d9", False), ("push", VLA_FRAME_BASE), ("d9", False)], call_log
            assert est_d_seen == [4, 4]  # ceil(80 ms / 20 ms) == 4!
            # Spec MINOR-1: delay > max_obs_age_ns (950 ms > 900 ms) MUST NOT be clamped at 150 ms -> OBSERVATION_TOO_OLD -> 0 pushes!
            call_log.clear()
            old_res = run_smolvla_live_bridge_eval(pol_live, ep_s, session_id="spy_u8_old", lane="ACTIVE_LEAF_SKILL", num_cycles=1, operator_confirmed=True, latency_ms_range=(950.0, 950.0), obs_frame_provider=lambda _o, _c: (id_w, id_f, wh_contact))
            assert old_res["hybrid_chunks_pushed"] == 0 and old_res["chunks_pushed"] == 0
            # Code MINOR-2 / Spec MINOR-3: bool wh_ovr MUST fail closed (ValueError)
            with pytest.raises(ValueError, match="invalid_wrench_history"):
                run_smolvla_live_bridge_eval(pol_live, ep_s, session_id="spy_u8_bool", lane="SHADOW_CANARY", num_cycles=1, obs_frame_provider=lambda _o, _c: (id_w, id_f, np.ones((20, 6), dtype=np.bool_)))
        finally:
            mod_sm.VlaLanBridge = orig_br
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((), None, (ctrl_act, ctrl_sh, perc), body_exc)


# =============================================================================
# BASH SYNTAX, LF HYGIENE, COMMERCIAL-CLEAN LICENSE AUDIT & PREFLIGHT NEG/POS
# =============================================================================


def test_r3_bash_syntax_lf_and_preflight_negative_positive_v6_u8(tmp_path: Path) -> None:
    """Verify training/run_v6_u8_gpu.sh & requirements-gpu.txt pure LF, 0 AGPL/CC BY-NC/weights, bash -n, negative preflight & positive mocked dry run."""
    sh_p = REPO_ROOT / "training/run_v6_u8_gpu.sh"
    req_p = REPO_ROOT / "training/requirements-gpu.txt"
    sh_raw, req_raw = sh_p.read_bytes(), req_p.read_bytes()
    assert b"\r" not in sh_raw and b"\r" not in req_raw
    sh_txt, req_txt = sh_raw.decode("utf-8"), req_raw.decode("utf-8").lower()
    req_pkgs = "\n".join(ln.split("#", 1)[0] for ln in req_txt.splitlines())
    sh_code = "\n".join(ln.split("#", 1)[0] for ln in sh_txt.splitlines()).lower()
    for pkg in ("lerobot", "transformers", "accelerate", "safetensors", "huggingface-hub"):
        assert pkg in req_pkgs
    for bad in ("agpl", "cc-by-nc", "fastsam", "sam-6d", "download_asset", "groot-n1", "num2words"):
        assert bad not in req_pkgs and bad not in sh_code
    assert not any(REPO_ROOT.rglob("*.pt")) and not any(REPO_ROOT.rglob("*.safetensors"))
    assert "--latency-min-ms 40 --latency-max-ms 150 --seed 1042" in sh_txt
    assert '--dataset "$ORACLE_OUT/lerobot_v3"' in sh_txt and "--vla-pub-bind" in sh_txt and "--vla-pull-bind" in sh_txt

    bash = _find_git_bash()
    sh_posix = str(sh_p).replace("\\", "/")
    assert subprocess.run([bash, "-n", sh_posix], capture_output=True, text=True, check=False).returncode == 0

    neg_envs = [
        {"GRC_CONTACT_TASK": "bogus"},
        {"GRC_SIM_BACKEND": "bogus"},
        {"GRC_SMOLVLA_BACKEND": "bogus"},
        {"GRC_VLA_BRANCH": "BRANCH_9Z"},
        {"GRC_ORACLE_DEMOS": "0"},
        {"GRC_ORACLE_DEMOS": "18446744073709551617"},
        {"GRC_SMOLVLA_EPOCHS": "0"},
        {"GRC_EVAL_EPISODES": "201"},
        {"GRC_ENABLE_ACTIVE_EVAL": "1", "GRC_OPERATOR_CONFIRMED": "0"},
        {"GRC_EVAL_BRIDGE_ONLY": "2"},
        {"GRC_EVAL_BRIDGE_ONLY": "1", "GRC_CTRL_REP": ""},
        {"GRC_RUN_TAG": "../escape"},
        {"GRC_SESSION_ID": "bad/id"},
    ]
    for extra in neg_envs:
        r = subprocess.run([bash, sh_posix], env={**os.environ, **extra}, capture_output=True, text=True, check=False)
        assert r.returncode == 1 and "ERROR:" in r.stderr, (extra, r.returncode, r.stderr)

    # Positive mocked dry run (BRIDGE_ONLY=0 and BRIDGE_ONLY=1 with SHADOW_CANARY + ACTIVE_LEAF_SKILL + bind flags)
    stub_bin = tmp_path / "stub_bin"; stub_bin.mkdir()
    work_d = tmp_path / "u8_work"
    call_log = tmp_path / "stub_calls.log"
    (stub_bin / "nvidia-smi").write_text("#!/usr/bin/env bash\necho 'RTX 4090, 24564 MiB'\n", encoding="utf-8")
    (stub_bin / "python3").write_text(
        f'#!/usr/bin/env bash\n'
        f'if [[ "${{1:-}}" == "-m" && "${{2:-}}" == "venv" ]]; then\n'
        f'  mkdir -p "$3/bin"; printf "#!/usr/bin/env bash\\n# mock venv\\n" > "$3/bin/activate"; exit 0\n'
        f'fi\n'
        f'exec "{sys.executable.replace(chr(92), "/")}" "$@"\n',
        encoding="utf-8",
    )
    (stub_bin / "pip").write_text(f'#!/usr/bin/env bash\necho "pip $*" >> "{str(call_log).replace(chr(92), "/")}"\n', encoding="utf-8")
    (stub_bin / "python").write_text(
        f'#!/usr/bin/env bash\n'
        f'echo "python $*" >> "{str(call_log).replace(chr(92), "/")}"\n'
        f'for ((i=1; i<=$#; i++)); do\n'
        f'  if [[ "${{!i}}" == "--output" ]]; then j=$((i+1)); mkdir -p "${{!j}}/lerobot_v3"; fi\n'
        f'  if [[ "${{!i}}" == "--checkpoint" ]]; then j=$((i+1)); mkdir -p "$(dirname "${{!j}}")"; touch "${{!j}}"; fi\n'
        f'done\n',
        encoding="utf-8",
    )
    base_env = {
        **os.environ, "PATH": str(stub_bin) + os.pathsep + os.environ.get("PATH", ""),
        "GRC_V6_U8_WORK_DIR": str(work_d), "GRC_ROBOT_YAML": str(_fixture_yaml("robot_package_e2_valid.yaml")),
        "GRC_RUN_TAG": "dryrun01", "GRC_ORACLE_DEMOS": "10", "GRC_SMOLVLA_EPOCHS": "5", "GRC_EVAL_EPISODES": "4",
        "GRC_CTRL_REP": "tcp://127.0.0.1:15555", "GRC_PERC_REP": "tcp://127.0.0.1:15556",
        "GRC_VLA_PUB_BIND": "tcp://127.0.0.1:5560", "GRC_VLA_PULL_BIND": "tcp://127.0.0.1:5561",
        "GRC_ENABLE_ACTIVE_EVAL": "1", "GRC_OPERATOR_CONFIRMED": "1",
    }
    r0 = subprocess.run([bash, sh_posix], env=base_env, capture_output=True, text=True, check=False)
    assert r0.returncode == 0, r0.stderr + r0.stdout
    log0 = call_log.read_text(encoding="utf-8")
    assert "training.smolvla_force_adapter audit-env" in log0 and "--allow-lgpl-rd" not in log0
    assert log0.index("training.smolvla_force_adapter audit-env") < log0.index("sim.maniskill3_grc_contact_tasks")
    assert "sim.maniskill3_grc_contact_tasks" in log0 and "training.smolvla_force_adapter train" in log0
    assert "training.smolvla_force_adapter eval-sim" in log0
    assert log0.index("--lane SHADOW_CANARY") < log0.index("--lane ACTIVE_LEAF_SKILL --operator-confirmed")
    assert "--vla-pub-bind tcp://127.0.0.1:5560" in log0 and "--vla-pull-bind tcp://127.0.0.1:5561" in log0

    # WORK_DIR inside REPO_DIR (both absolute AND relative from subdir training/ -> ../scratch_inside, Code MAJOR-3!) MUST fail closed
    r_lgpl_bad = subprocess.run([bash, sh_posix], env={**base_env, "GRC_ALLOW_LGPL_RD": "2"}, capture_output=True, text=True, check=False)
    assert r_lgpl_bad.returncode == 1 and "Invalid GRC_ALLOW_LGPL_RD" in r_lgpl_bad.stderr
    r_in = subprocess.run([bash, sh_posix], env={**base_env, "GRC_V6_U8_WORK_DIR": str(REPO_ROOT / "bad_inside")}, capture_output=True, text=True, check=False)
    assert r_in.returncode == 1 and "must be outside repo" in r_in.stderr
    r_rel = subprocess.run([bash, sh_posix], cwd=str(REPO_ROOT / "training"), env={**base_env, "GRC_V6_U8_WORK_DIR": "../scratch_inside"}, capture_output=True, text=True, check=False)
    assert r_rel.returncode == 1 and "must be outside repo" in r_rel.stderr and not (REPO_ROOT / "scratch_inside").exists()

    # audit-env exit 2 MUST halt run_v6_u8_gpu.sh BEFORE Step 1 (fail-closed)
    stub_fail = tmp_path / "stub_bin_fail"; stub_fail.mkdir()
    for fn in ("nvidia-smi", "python3", "pip"):
        shutil.copy2(stub_bin / fn, stub_fail / fn)
    (stub_fail / "python").write_text(
        f'#!/usr/bin/env bash\necho "python $*" >> "{str(call_log).replace(chr(92), "/")}"\nif [[ "$*" == *"audit-env"* ]]; then exit 2; fi\n',
        encoding="utf-8",
    )
    call_log.write_text("", encoding="utf-8")
    r_aud_fail = subprocess.run([bash, sh_posix], env={**base_env, "PATH": str(stub_fail) + os.pathsep + os.environ.get("PATH", "")}, capture_output=True, text=True, check=False)
    assert r_aud_fail.returncode == 2
    assert "sim.maniskill3_grc_contact_tasks" not in call_log.read_text(encoding="utf-8")

    # BRIDGE_ONLY=1 dry run reuses existing venv + checkpoint + dataset without re-training
    call_log.write_text("", encoding="utf-8")
    r1 = subprocess.run([bash, sh_posix], env={**base_env, "GRC_EVAL_BRIDGE_ONLY": "1", "GRC_ALLOW_LGPL_RD": "1"}, capture_output=True, text=True, check=False)
    assert r1.returncode == 0, r1.stderr + r1.stdout
    log1 = call_log.read_text(encoding="utf-8")
    assert "training.smolvla_force_adapter audit-env --allow-lgpl-rd" in log1
    assert "train " not in log1 and "--lane SHADOW_CANARY" in log1 and "--lane ACTIVE_LEAF_SKILL" in log1


# =============================================================================
# V6-U8-DEBT-01 HARDENING: bfloat16 .float(), ood_calib FAIL-CLOSED, PROCESSORS & ENV AUDIT
# =============================================================================


def test_v6_u8_debt01_bfloat16_ood_calib_processors_and_env_audit(tmp_path: Path) -> None:
    """Red-Green TDD for V6-U8-DEBT-01: bfloat16 .float() across 6 sites, ood_calib fail-closed, AutoTokenizer/num2words handling, and SPDX env audit."""
    from training.smolvla_force_adapter import _build_autotokenizer_preproc, _load_smolvla_processors, _tensor_to_np, audit_smolvla_runtime_env
    import training.smolvla_force_adapter as mod_sm

    yaml_6r = _fixture_yaml("robot_package_e2_valid.yaml")
    ora_dir = tmp_path / "ora_debt01"
    run_contact_oracle_to_lerobot_pipeline(yaml_6r, ora_dir, task=TASK_SURFACE_WIPING, num_demos=4, img_size=32, seed=42)
    lr_dir = ora_dir / "lerobot_v3"
    ds_tr = load_lerobot_v3_smolvla_force_dataset(lr_dir, splits=("train",), horizon=16, wrench_history_steps=20)

    # 1. bfloat16 mock tensor that raises real PyTorch TypeError if .numpy() is called without .float()!
    float_calls = {"count": 0}
    saved_blobs: dict[str, Any] = {}
    preproc_tokens_seen: list[list[int]] = []

    class _BF16T:
        def __init__(self, arr: Any, dev: str = "cpu", dtype: str = "torch.bfloat16", req_grad: bool = False) -> None:
            dt_map = {"torch.float64": np.float64, "torch.int64": np.int64, "torch.bool": np.bool_, "torch.complex128": np.complex128, "torch.float16": np.float16}
            self._a = np.asarray(arr, dtype=dt_map.get(dtype, np.float32))
            self.device, self.dtype, self.requires_grad = dev, dtype, req_grad
        def to(self, d: str) -> _BF16T: return _BF16T(self._a, d, self.dtype, self.requires_grad)
        def detach(self) -> _BF16T: return _BF16T(self._a, self.device, self.dtype, False)
        def float(self) -> _BF16T:
            float_calls["count"] += 1
            return _BF16T(np.real(self._a).astype(np.float32), self.device, "torch.float32", self.requires_grad)
        def bool(self) -> _BF16T: return _BF16T(self._a.astype(np.bool_), self.device, "torch.bool", False)
        def cpu(self) -> _BF16T: return _BF16T(self._a, "cpu", self.dtype, False)
        def numpy(self) -> np.ndarray:
            if self.dtype == "torch.bfloat16":
                raise TypeError("Got unsupported ScalarType BFloat16")
            return self._a
        def item(self) -> float: return float(self._a.reshape(-1)[0])
        def backward(self) -> None: pass
        def requires_grad_(self, flag: bool) -> _BF16T: self.requires_grad = bool(flag); return self
        def sum(self, dim: int = -1) -> _BF16T: return _BF16T(np.sum(self._a, axis=dim), self.device, self.dtype)
        def mean(self) -> _BF16T: return _BF16T(np.array([float(np.mean(self._a))], dtype=np.float32), self.device, self.dtype)
        def __getitem__(self, sl: Any) -> _BF16T: return _BF16T(self._a[sl], self.device, self.dtype)
        def __neg__(self) -> _BF16T: return _BF16T(-self._a, self.device, self.dtype)
        def __add__(self, o: Any) -> _BF16T: return _BF16T(self._a + (o._a if isinstance(o, _BF16T) else o), self.device, self.dtype)
        def __radd__(self, o: Any) -> _BF16T: return _BF16T((o._a if isinstance(o, _BF16T) else o) + self._a, self.device, self.dtype)
        def __sub__(self, o: Any) -> _BF16T: return _BF16T(self._a - (o._a if isinstance(o, _BF16T) else o), self.device, self.dtype)
        def __mul__(self, o: Any) -> _BF16T: return _BF16T(self._a * (o._a if isinstance(o, _BF16T) else o), self.device, self.dtype)
        def __rmul__(self, o: Any) -> _BF16T: return _BF16T((o._a if isinstance(o, _BF16T) else o) * self._a, self.device, self.dtype)

    # _tensor_to_np MUST preserve float64, int64 (>2^24), bool, complex128 (without dropping imag), and cast bf16/fp16 -> float32
    f64_out = _tensor_to_np(_BF16T(np.array([1.1234567890123456]), "cpu", "torch.float64"))
    assert f64_out.dtype == np.float64 and abs(float(f64_out[0]) - 1.1234567890123456) < 1e-15
    i64_out = _tensor_to_np(_BF16T(np.array([16_777_217]), "cpu", "torch.int64"))
    assert i64_out.dtype == np.int64 and int(i64_out[0]) == 16_777_217
    b_out = _tensor_to_np(_BF16T(np.array([True, False]), "cpu", "torch.bool"))
    assert b_out.dtype == np.bool_ and b_out.tolist() == [True, False]
    c_out = _tensor_to_np(_BF16T(np.array([complex(1.0, float("inf"))]), "cpu", "torch.complex128"))
    assert np.issubdtype(c_out.dtype, np.complexfloating) and not np.all(np.isfinite(c_out))
    assert _tensor_to_np(_BF16T(np.array([0.5]), "cpu", "torch.float16")).dtype == np.float32
    assert np.allclose(_tensor_to_np([1.0, 2.0]), [1.0, 2.0])

    class _BF16Module:
        def __init__(self) -> None: self._dev = "cpu"; self.training = True
        def to(self, d: str) -> _BF16Module: self._dev = d; return self
        def eval(self) -> None: self.training = False
        def parameters(self) -> list[_BF16T]: return [_BF16T(np.ones(2), self._dev, "torch.bfloat16", True)]
        def state_dict(self) -> dict[str, _BF16T]: return {"w": _BF16T(np.ones(4), self._dev, "torch.bfloat16")}
        def load_state_dict(self, sd: dict[str, Any]) -> None: assert "w" in sd
        def __call__(self, *a: Any, **kw: Any) -> Any: return self.forward(*a, **kw)  # type: ignore[attr-defined]

    class _BF16Linear(_BF16Module):
        def __init__(self, i_d: int, o_d: int) -> None: super().__init__(); self._o = o_d
        def forward(self, x: _BF16T) -> _BF16T: return _BF16T(np.full((x._a.shape[0], self._o), 0.1, dtype=np.float32), x.device, "torch.bfloat16")

    class _BF16ReLU(_BF16Module):
        def forward(self, x: _BF16T) -> _BF16T: return _BF16T(np.maximum(x._a, 0.0), x.device, "torch.bfloat16")

    class _BF16Seq(_BF16Module):
        def __init__(self, *mods: Any) -> None: super().__init__(); self._mods = mods
        def forward(self, x: _BF16T) -> _BF16T:
            for m in self._mods: x = m(x)
            return x

    class _BF16SmolVLA:
        fail_num2words_on_load = False
        def __init__(self) -> None:
            self._dev = "cpu"
            self._params = [_BF16T(np.ones(2), "cpu", "torch.bfloat16", True)]
            self.config = types.SimpleNamespace(
                image_features={"observation.image": object(), "observation.image2": object()},
                robot_state_feature=types.SimpleNamespace(shape=(6,)),
                tokenizer_max_length=12,
                vlm_model_name="HuggingFaceTB/SmolVLM2-500M-Video-Instruct",
            )
        @classmethod
        def from_pretrained(cls, mid: str) -> _BF16SmolVLA:
            assert mid == SMOLVLA_MODEL_ID
            if cls.fail_num2words_on_load:
                raise ImportError("Package num2words is required to run SmolVLM processor.")
            return cls()
        def to(self, d: str) -> _BF16SmolVLA: self._dev = d; return self
        def eval(self) -> None: pass
        def parameters(self) -> list[_BF16T]: return self._params
        def predict_action_chunk(self, obs_t: dict[str, Any]) -> _BF16T:
            am_t = obs_t["observation.language.attention_mask"]
            assert am_t.dtype == "torch.bool" and am_t.device == "cuda" and am_t.detach().cpu().numpy().shape == (1, 12)
            tok_arr = obs_t["observation.language.tokens"].detach().cpu().numpy().reshape(-1).tolist()
            preproc_tokens_seen.append([int(x) for x in tok_arr[:3]])
            return _BF16T(np.full((1, 16, 6), 0.25, dtype=np.float32), self._dev, "torch.bfloat16")
        def flow_velocity(self, xt: _BF16T, _tau: float, _obs_t: dict[str, Any]) -> _BF16T:
            return _BF16T(0.3 - xt._a, xt.device, "torch.bfloat16")

    class _FakeAutoTok:
        def __init__(self) -> None:
            self.pad_token = None; self.eos_token = "<eos>"
        @classmethod
        def from_pretrained(cls, name: str) -> _FakeAutoTok:
            if name == "raise_sentencepiece":
                raise ImportError("sentencepiece required", name="sentencepiece")
            assert name == "HuggingFaceTB/SmolVLM2-500M-Video-Instruct"
            return cls()
        def __call__(self, texts: list[str], *, padding: str = "max_length", truncation: bool = True, max_length: int = 12, return_tensors: str = "pt") -> dict[str, _BF16T]:
            assert texts and return_tensors == "pt" and truncation is True and self.pad_token == "<eos>"
            ids = np.zeros((len(texts), max_length), dtype=np.int64)
            am = np.zeros((len(texts), max_length), dtype=np.int64)
            ids[:, :3] = [701, 702, 703]; am[:, :3] = 1
            return {"input_ids": _BF16T(ids, "cpu", "torch.int64"), "attention_mask": _BF16T(am, "cpu", "torch.int64")}

    factory_mode = {"mode": "num2words_error"}
    def _fake_make_pre_post(cfg: Any, **kw: Any) -> tuple[Any, Any]:
        if factory_mode["mode"] == "ok":
            return (lambda obs: {**obs, "observation.language.tokens": _BF16T(np.array([[901, 902, 903, 0]]), "cuda", "torch.int64"), "observation.language.attention_mask": _BF16T(np.array([[1, 1, 1, 0]]), "cuda", "torch.bool")}, lambda raw: raw)
        if factory_mode["mode"] == "num2words_error":
            raise ImportError("Package num2words is required to run SmolVLM processor.")
        if factory_mode["mode"] == "lazy_runtime_num2words":
            try: raise ModuleNotFoundError("No module named 'num2words'", name="num2words")
            except ModuleNotFoundError as cause: raise RuntimeError("Failed to import SmolVLMProcessor") from cause
        raise RuntimeError("corrupt_hub_processor_config")

    fake_torch = types.SimpleNamespace(
        cuda=types.SimpleNamespace(is_available=lambda: True),
        manual_seed=lambda _s: None,
        from_numpy=lambda a: _BF16T(a, "cpu", "torch.float32"),
        no_grad=lambda: contextlib.nullcontext(),
        enable_grad=lambda: contextlib.nullcontext(),
        autograd=types.SimpleNamespace(grad=lambda _out, xt, *, grad_outputs, allow_unused=True: (_BF16T(grad_outputs._a * 0.9, xt.device, "torch.bfloat16"),)),
        clamp=lambda x, lo, hi: _BF16T(np.clip(x._a, lo, hi), x.device, "torch.bfloat16"),
        exp=lambda x: _BF16T(np.exp(x._a), x.device, "torch.bfloat16"),
        randn_like=lambda x: _BF16T(np.zeros_like(x._a), x.device, "torch.bfloat16"),
        cat=lambda xs, dim=-1: _BF16T(np.concatenate([t._a for t in xs], axis=dim), xs[0].device, "torch.bfloat16"),
        sigmoid=lambda x: _BF16T(1.0 / (1.0 + np.exp(-x._a)), x.device, "torch.bfloat16"),
        optim=types.SimpleNamespace(AdamW=lambda _p, **_kw: types.SimpleNamespace(zero_grad=lambda **_k: None, step=lambda: None)),
        nn=types.SimpleNamespace(
            Module=_BF16Module, Linear=_BF16Linear, ReLU=_BF16ReLU, Sequential=_BF16Seq,
            functional=types.SimpleNamespace(
                binary_cross_entropy=lambda _p, _y: _BF16T(np.array([0.2]), "cuda", "torch.bfloat16"),
                l1_loss=lambda _p, _y: _BF16T(np.array([0.1]), "cuda", "torch.bfloat16"),
            ),
        ),
        save=lambda obj, p: (saved_blobs.__setitem__(str(p).removesuffix(".tmp"), obj), Path(p).write_bytes(b"MOCK_BF16_PT")),
        load=lambda p, **kw: saved_blobs[str(p).removesuffix(".tmp")],
    )
    injected = {
        "torch": fake_torch,
        "lerobot": types.ModuleType("lerobot"),
        "lerobot.policies": types.ModuleType("lerobot.policies"),
        "lerobot.policies.factory": types.SimpleNamespace(make_pre_post_processors=_fake_make_pre_post),
        "lerobot.policies.smolvla": types.ModuleType("lerobot.policies.smolvla"),
        "lerobot.policies.smolvla.modeling_smolvla": types.SimpleNamespace(SmolVLAPolicy=_BF16SmolVLA),
        "transformers": types.SimpleNamespace(AutoTokenizer=_FakeAutoTok),
    }
    saved_m = {k: sys.modules.get(k) for k in injected}
    try:
        for k, v in injected.items():
            sys.modules[k] = v  # type: ignore[assignment]
        # 1 + 3b: Full bfloat16 train + load + predict (all 6 .float() sites!) AND AutoTokenizer fallback when factory hits num2words ImportError!
        pt_bf16 = tmp_path / "smolvla_bf16.pt"
        pol_bf, _ = train_smolvla_force_policy(lr_dir, pt_bf16, backend="smolvla-lerobot-torch", task=TASK_SURFACE_WIPING, epochs=2, seed=42)
        pol_bf2 = load_smolvla_force_policy(pt_bf16)
        pred_bf = pol_bf2.predict_hybrid_chunks(ds_tr["wrist_rgb"][0], ds_tr["front_rgb"][0], ds_tr["obs_state"][0], ds_tr["obs_wrench_hist"][0], num_samples=2, prev_tail=np.full((8, 6), 0.2), rtc_mask=compute_rtc_soft_mask(16, 8, 2), seed=5)
        assert pred_bf["eval_chunk"].shape == (16, 6) and np.all(np.isfinite(pred_bf["eval_chunk"]))
        assert float_calls["count"] >= 10
        assert preproc_tokens_seen and preproc_tokens_seen[-1] == [701, 702, 703]  # Apache-2.0 AutoTokenizer used, NOT ASCII bytes!

        # 2. ood_calib non-dict / None / missing / corrupt dict AND corrupt force_head_state_dict MUST fail closed!
        orig_calib = saved_blobs[str(pt_bf16)]["meta"]["ood_calib"]
        for bad_cal in (
            "corrupt_str", None, 123, [1, 2, 3], True,
            {"mu": orig_calib["mu"], "sd": [0.0] * len(orig_calib["sd"]), "p95": 1.0},
            {"mu": orig_calib["mu"], "sd": orig_calib["sd"], "p95": -1.0},
            {"mu": orig_calib["mu"], "sd": orig_calib["sd"], "p95": True},
            {"mu": [float("nan")] * len(orig_calib["mu"]), "sd": orig_calib["sd"], "p95": 1.0},
            {"mu": [0.0, 0.0], "sd": [1.0, 1.0], "p95": 1.0},
        ):
            saved_blobs[str(pt_bf16)]["meta"]["ood_calib"] = bad_cal
            with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
                load_smolvla_force_policy(pt_bf16)
        saved_blobs[str(pt_bf16)]["meta"].pop("ood_calib", None)
        with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
            load_smolvla_force_policy(pt_bf16)
        saved_blobs[str(pt_bf16)]["meta"]["ood_calib"] = orig_calib
        orig_w = saved_blobs[str(pt_bf16)]["force_head_state_dict"]["w"]
        for bad_sd_val in ("bad_str", None, _BF16T(np.array([True, False]), "cpu", "torch.bool"), _BF16T(np.array([complex(1.0, float("inf"))]), "cpu", "torch.complex128")):
            saved_blobs[str(pt_bf16)]["force_head_state_dict"]["w"] = bad_sd_val
            with pytest.raises(ValueError, match="corrupt_smolvla_checkpoint_tensors"):
                load_smolvla_force_policy(pt_bf16)
        saved_blobs[str(pt_bf16)]["force_head_state_dict"]["w"] = orig_w
        assert load_smolvla_force_policy(pt_bf16)._tb["ood_calib"] is not None

        # 3a/3c/3d/3e: _load_smolvla_processors never swallows transitive/runtime errors; handles LazyModule RuntimeError(cause=num2words) & AutoTokenizer edge cases!
        m_inst = _BF16SmolVLA()
        factory_mode["mode"] = "ok"
        pre_ok, post_ok = _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        assert pre_ok is not None and post_ok is not None
        factory_mode["mode"] = "lazy_runtime_num2words"
        pre_lazy, post_lazy = _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        assert pre_lazy is not None and post_lazy is None
        out_empty = pre_lazy({"task": []})
        assert out_empty["observation.language.attention_mask"].dtype == "torch.bool"
        factory_mode["mode"] = "runtime_error"
        with pytest.raises(RuntimeError, match="corrupt_hub_processor_config"):
            _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        # Forbidden vlm_model_name, tokenizer_max_length=None, and non-num2words ImportError in from_pretrained
        with pytest.raises(ValueError, match="forbidden_or_invalid_smolvla_model_id"):
            _build_autotokenizer_preproc(types.SimpleNamespace(vlm_model_name="nvidia/groot-n1"), "cuda")
        assert _build_autotokenizer_preproc(types.SimpleNamespace(vlm_model_name="HuggingFaceTB/SmolVLM2-500M-Video-Instruct", tokenizer_max_length=None), "cuda") is not None
        with pytest.raises(ImportError, match="sentencepiece"):
            _build_autotokenizer_preproc(types.SimpleNamespace(vlm_model_name="raise_sentencepiece"), "cuda")
        # Transitive ImportError inside lerobot.policies.factory MUST NOT be silently swallowed!
        class _BrokenFactory:
            def __getattr__(self, _n: str) -> Any:
                raise ImportError("No module named 'draccus'", name="draccus")
        sys.modules["lerobot.policies.factory"] = _BrokenFactory()  # type: ignore[assignment]
        with pytest.raises(ImportError, match="draccus"):
            _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        sys.modules["lerobot.policies.factory"] = injected["lerobot.policies.factory"]  # type: ignore[assignment]
        factory_mode["mode"] = "num2words_error"
        sys.modules["transformers"] = types.ModuleType("transformers")  # AutoTokenizer missing -> cannot fall back!
        with pytest.raises(ImportError, match="smolvla_num2words_lgpl21_required"):
            _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        factory_mode["mode"] = "lazy_runtime_num2words"
        with pytest.raises(ImportError, match="smolvla_num2words_lgpl21_required"):
            _load_smolvla_processors(SMOLVLA_MODEL_ID, m_inst, "cuda")
        _BF16SmolVLA.fail_num2words_on_load = True
        with pytest.raises(ImportError, match="smolvla_num2words_lgpl21_required"):
            load_smolvla_force_policy(pt_bf16)
    finally:
        _BF16SmolVLA.fail_num2words_on_load = False
        for k, v in saved_m.items():
            if v is None: sys.modules.pop(k, None)
            else: sys.modules[k] = v

    # 4. SPDX / LGPL-2.1 / num2words Cloud GPU environment auditor + CLI audit-env
    clean_pkgs = [
        ("lerobot", "Apache-2.0"), ("transformers", "Apache-2.0"), ("torch", "BSD-3-Clause"),
        ("scipy", "Copyright Enthought Inc. | License :: OSI Approved :: BSD License"),
        ("sapien", "Apache-2.0"), ("perm-dual-use", "MIT License for commercial and non-commercial use"),
    ]
    r_clean = audit_smolvla_runtime_env(clean_pkgs)
    assert r_clean["ok"] is True and r_clean["commercial_clean"] is True and r_clean["num2words_installed"] is False and r_clean["forbidden_packages"] == [] and r_clean["lgpl_packages"] == []

    for bad_pkg in (
        ("fastsam-pkg", "AGPL-3.0-only"),
        ("agpl-short", "AGPLv3"),
        ("agpl-dot", "AGPLv.3"),
        ("pymupdf-x", "Dual Licensed - GNU AFFERO GPL 3.0 or Commercial"),
        ("nc-pack", "CC-BY-NC-4.0"),
        ("nc-space", "CC BY-NC-SA 4.0"),
        ("gpl-tool", "GPL-3.0-only"),
        ("gpl-dot", "GPLv.3"),
        ("mixed-gpl", "MPL-1.1 OR GPL-2.0-only OR LGPL-2.1-or-later"),
    ):
        r_forb = audit_smolvla_runtime_env([*clean_pkgs, bad_pkg], allow_lgpl_rd=True)
        assert r_forb["ok"] is False and r_forb["commercial_clean"] is False and any(p["name"] == bad_pkg[0] for p in r_forb["forbidden_packages"]), bad_pkg

    for lgpl_pkg, exp_n2w in (
        (("num2words", "LGPL-2.1-only"), True),
        (("Num2Words", ""), True),
        (("lgpl-dot", "LGPLv.2.1"), False),
        (("lesser-gpl-short", "GNU Lesser GPL v2.1"), False),
        (("lib-gpl-v2", "GNU Library General Public License v2"), False),
        (("helper-lgpl", "License :: OSI Approved :: GNU Lesser General Public License v2 (LGPLv2)"), False),
        (("bidi-lgpl", "License :: OSI Approved :: GNU Library or Lesser General Public License (LGPL)"), False),
    ):
        r_blk = audit_smolvla_runtime_env([*clean_pkgs, lgpl_pkg], allow_lgpl_rd=False)
        assert r_blk["ok"] is False and r_blk["commercial_clean"] is False and r_blk["forbidden_packages"] == [] and r_blk["num2words_installed"] is exp_n2w and len(r_blk["lgpl_packages"]) == 1, lgpl_pkg
        r_rd = audit_smolvla_runtime_env([*clean_pkgs, lgpl_pkg], allow_lgpl_rd=True)
        assert r_rd["ok"] is True and r_rd["commercial_clean"] is False and r_rd["forbidden_packages"] == [] and len(r_rd["lgpl_packages"]) == 1, lgpl_pkg

    with pytest.raises(ValueError, match="invalid_allow_lgpl_rd"):
        audit_smolvla_runtime_env(clean_pkgs, allow_lgpl_rd="yes")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="invalid_installed_packages"):
        audit_smolvla_runtime_env([("", "MIT")])

    # Live empty metadata scan MUST fail closed; deterministic main(["audit-env"]) exit codes 0 and 2!
    orig_collect = mod_sm._collect_installed_licenses
    try:
        mod_sm._collect_installed_licenses = lambda: []
        r_empty = audit_smolvla_runtime_env()
        assert r_empty["ok"] is False and r_empty["commercial_clean"] is False and mod_sm.main(["audit-env"]) == 2
        mod_sm._collect_installed_licenses = lambda: list(clean_pkgs)
        assert mod_sm.main(["audit-env"]) == 0
        mod_sm._collect_installed_licenses = lambda: [*clean_pkgs, ("num2words", "LGPL-2.1-only")]
        assert mod_sm.main(["audit-env"]) == 2 and mod_sm.main(["audit-env", "--allow-lgpl-rd"]) == 0
    finally:
        mod_sm._collect_installed_licenses = orig_collect

    cli_aud = subprocess.run([sys.executable, "-m", "training.smolvla_force_adapter", "audit-env"], cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
    aud_j = json.loads(cli_aud.stdout.strip().splitlines()[-1])
    assert cli_aud.returncode == (0 if aud_j["ok"] else 2)
    assert {"ok", "commercial_clean", "num2words_installed", "forbidden_packages", "lgpl_packages", "allow_lgpl_rd"}.issubset(aud_j.keys())
