"""PickPlaceWorkpiece-GRC-v0 Digital Twin & Scripted Oracle Collector (kinematic-cpu + maniskill3 Vulkan/PhysX, V6-U7B)."""
from __future__ import annotations
import argparse, json, math, numpy as np
from pathlib import Path
from typing import Any, Callable
from PIL import Image
from flywheel.lerobot_converter import export_lerobot_v3_dataset
from flywheel.model_evaluator import evaluate_digital_twin_policy_gate, evaluate_lerobot_dataset_gate
from sim.grc_urdf_generator import _eval_spec_fk, _load_package_spec, _no_symlink, _num_arr, compute_fk_pose_error, compute_urdf_fk, generate_urdf_from_package_yaml, parse_urdf_file

_WORKSPACES = {6: {"seed_deg": [0.0, 62.0, 115.0, 0.0, 93.0, 0.0], "table_z": 0.50, "x_rng": (1.58, 1.68), "y_rng": (-0.18, 0.18), "hover_dz": 0.16},
               7: {"seed_deg": [0.0, 17.5, 0.0, 74.7, 0.0, 87.8, 0.0], "table_z": 0.28, "x_rng": (0.46, 0.58), "y_rng": (-0.16, 0.16), "hover_dz": 0.14}}
_GRASP_DZ = 0.058  # 0.030 workpiece half-size + 0.026 flange/tcp sphere radius + 0.002 clearance (0 penetration)
def sample_cropped_xyz_fg_bg(pts: np.ndarray, num_points: int, *, world_frame: bool = True) -> np.ndarray:
    """Deterministic 75% FG / 25% BG sampler shared by Vulkan point cloud & depth-frame unprojection."""
    if isinstance(num_points, bool) or not isinstance(num_points, int) or num_points < 2: raise ValueError("invalid_num_points")
    if (raw := np.asarray(pts)).dtype == np.bool_ or not np.issubdtype(raw.dtype, np.number) or raw.ndim != 2 or raw.shape[1] != 3 or not np.all(np.isfinite(p := np.asarray(raw, dtype=np.float32))): raise ValueError("invalid_point_cloud_shape")
    if p.shape[0] == 0: return np.zeros((num_points, 3), dtype=np.float32)
    z = p[:, 2].astype(np.float64); z_bg = float(np.quantile(z, 0.10 if world_frame else 0.90))
    fg_i, bg_i = (np.flatnonzero(z > z_bg + 0.005), np.flatnonzero(z <= z_bg + 0.005)) if world_frame else (np.flatnonzero(z < z_bg - 0.015), np.flatnonzero(z >= z_bg - 0.015))
    if fg_i.size >= 2 and bg_i.size >= 2:
        n_fg = max(1, min(num_points - 1, int(round(0.75 * num_points))))
        return np.asarray(p[np.concatenate([fg_i[np.linspace(0, fg_i.size - 1, n_fg, dtype=np.int64)], bg_i[np.linspace(0, bg_i.size - 1, num_points - n_fg, dtype=np.int64)]])], dtype=np.float32)
    if p.shape[0] <= num_points: return np.asarray(p[np.arange(num_points) % p.shape[0]], dtype=np.float32)
    return np.asarray(p[np.argsort(z, kind="mergesort")[np.linspace(0, z.size - 1, num_points, dtype=np.int64)]], dtype=np.float32)

def _rot_to_quat_wxyz(r: np.ndarray) -> list[float]:
    tr = float(r[0, 0] + r[1, 1] + r[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0); q = (0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s)
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + float(r[0, 0] - r[1, 1] - r[2, 2]))); q = ((r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s)
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + float(r[1, 1] - r[0, 0] - r[2, 2]))); q = ((r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s)
    else:
        s = 2.0 * math.sqrt(max(1e-12, 1.0 + float(r[2, 2] - r[0, 0] - r[1, 1]))); q = ((r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s)
    arr = np.asarray(q, dtype=np.float64); return (arr / float(np.linalg.norm(arr))).tolist()
def _look_at_basis(cam_pos: np.ndarray, target_pos: np.ndarray, up_hint: tuple[float, float, float] = (0.0, 0.0, 1.0)) -> np.ndarray:
    fwd = np.asarray(target_pos, dtype=np.float64) - np.asarray(cam_pos, dtype=np.float64)
    fn = float(np.linalg.norm(fwd)); fwd = np.array([1.0, 0.0, 0.0]) if fn <= 1e-9 else (fwd / fn)
    up_r = np.asarray(up_hint, dtype=np.float64)
    if abs(float(np.dot(fwd, up_r))) > 0.98: up_r = np.array([1.0, 0.0, 0.0]) if abs(float(fwd[0])) < 0.9 else np.array([0.0, 1.0, 0.0])
    left = np.cross(up_r, fwd); left /= float(np.linalg.norm(left)); up = np.cross(fwd, left)
    return np.column_stack([fwd, left, up])
def _sapien_look_at(sapien_mod: Any, cam_pos: np.ndarray, target_pos: np.ndarray, up_hint: tuple[float, float, float] = (0.0, 0.0, 1.0)) -> Any:
    return sapien_mod.Pose(p=np.asarray(cam_pos, dtype=np.float64).tolist(), q=_rot_to_quat_wxyz(_look_at_basis(cam_pos, target_pos, up_hint)))
def compute_wrist_camera_extrinsics(tcp_tf: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (cam_pos_w, R_sapien[+X fwd,+Y left,+Z up], c2w_opengl[+X right,+Y up,-Z fwd]) offset clear of robot wrist links."""
    tf = np.asarray(tcp_tf, dtype=np.float64)
    tcp, look_dir, outward = tf[:3, 3], tf[:3, 2], -tf[:3, 0]
    cam_pos = tcp - 0.24 * look_dir + 0.14 * outward
    r_sap = _look_at_basis(cam_pos, tcp + 0.05 * look_dir)
    c2w = np.eye(4, dtype=np.float64); c2w[:3, :3] = np.column_stack([-r_sap[:, 1], r_sap[:, 2], -r_sap[:, 0]]); c2w[:3, 3] = cam_pos
    return cam_pos, r_sap, c2w

def _set_cam_pose(cam: Any, pose: Any) -> None:
    if hasattr(cam, "entity") and hasattr(cam.entity, "set_pose"): cam.entity.set_pose(pose)
    elif hasattr(cam, "set_local_pose"): cam.set_local_pose(pose)
    else: cam.set_pose(pose)

def _to_rgb_u8(raw: Any, sz: int) -> np.ndarray:
    arr = np.asarray(raw)
    if arr.ndim != 3 or arr.shape[:2] != (sz, sz) or arr.shape[2] not in (3, 4): raise ValueError("invalid_vulkan_color_shape")
    rgb = arr[..., :3]
    if np.issubdtype(rgb.dtype, np.floating):
        if not np.all(np.isfinite(rgb)): raise ValueError("non_finite_vulkan_color")
        return np.rint(np.clip(rgb, 0.0, 1.0) * 255.0).astype(np.uint8)
    if rgb.dtype != np.uint8: raise ValueError("invalid_vulkan_color_dtype")
    return rgb.copy()
def _zero_actor_vel(actor: Any, sapien_mod: Any = None) -> None:
    z, seen = np.zeros(3, dtype=np.float32), set()
    objs: list[Any] = [actor, *(getattr(actor, "components", ()) or ()), *((actor.get_components() or ()) if hasattr(actor, "get_components") else ())]
    if (rd := getattr(getattr(sapien_mod, "physx", None), "PhysxRigidDynamicComponent", None)) is not None and hasattr(actor, "find_component_by_type"): objs.append(actor.find_component_by_type(rd))
    for obj in objs:
        if obj is None or id(obj) in seen or getattr(obj, "kinematic", False): continue
        seen.add(id(obj))
        if hasattr(obj, "set_linear_velocity"): obj.set_linear_velocity(z)
        if hasattr(obj, "set_angular_velocity"): obj.set_angular_velocity(z)

def _solve_ik_zdown(urdf: dict[str, Any], target_xyz: np.ndarray, q_seed: np.ndarray) -> tuple[np.ndarray, float]:
    act = urdf["actuated_joints"]; dof = len(act); q = np.array(q_seed[:dof], dtype=np.float64)
    qmin, qmax = np.array([j["lower"] for j in act]) + 0.02, np.array([j["upper"] for j in act]) - 0.02
    q[0] = float(np.clip(math.atan2(float(target_xyz[1]), float(target_xyz[0])), qmin[0], qmax[0])); z_des = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    for _ in range(55):
        tf, pos, _ = compute_urdf_fk(urdf, q); ep, ez = target_xyz - pos, z_des - tf[:3, 2]
        if float(np.linalg.norm(ep)) < 1e-5 and float(np.linalg.norm(ez)) < 1e-4: break
        J = np.zeros((6, dof), dtype=np.float64); eps = 1e-6
        for k in range(dof):
            qp = q.copy(); qp[k] += eps; tfp, posp, _ = compute_urdf_fk(urdf, qp)
            J[:3, k], J[3:, k] = (posp - pos) / eps, 0.35 * (tfp[:3, 2] - tf[:3, 2]) / eps
        q = np.clip(q + np.clip(J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), np.concatenate([ep, 0.35 * ez])), -0.25, 0.25), qmin, qmax)
    return q, float(np.linalg.norm(target_xyz - compute_urdf_fk(urdf, q)[1]))

class PickPlaceWorkpieceGrcEnv:
    """Clean-room PickPlaceWorkpiece-GRC-v0 env (0 CC BY-NC assets; kinematic-cpu or maniskill3 Vulkan/PhysX)."""
    def __init__(self, robot_yaml: Path, urdf_dir: Path, *, backend: str = "kinematic-cpu", img_size: int = 64, seed: int = 42) -> None:
        if backend not in ("kinematic-cpu", "maniskill3"): raise ValueError(f"unsupported_backend:{backend}")
        if isinstance(img_size, bool) or not isinstance(img_size, int) or img_size < 16 or (img_size % 2) != 0 or img_size > 640: raise ValueError("invalid_img_size")
        self.backend, self.img_size, self.sensor_source = backend, int(img_size), "kinematic_cpu"
        self._rng, self._pc_rng = np.random.default_rng(seed), np.random.default_rng(seed + 10007)
        self.urdf_path = Path(urdf_dir) / f"{Path(robot_yaml).stem}_cleanroom.urdf"
        self.urdf_meta = generate_urdf_from_package_yaml(Path(robot_yaml), self.urdf_path, include_gripper=(backend == "maniskill3"))
        self.urdf = parse_urdf_file(self.urdf_path, require_cleanroom=True); self.dof = int(self.urdf_meta["active_joints"])
        if self.dof not in _WORKSPACES: raise ValueError(f"unsupported_pickplace_dof:{self.dof}")
        self.ws = _WORKSPACES[self.dof]; self.q_seed = np.array([math.radians(v) for v in self.ws["seed_deg"]], dtype=np.float64)
        self.q, self.qd = self.q_seed.copy(), np.zeros(self.dof, dtype=np.float64)
        self.obj_xyz, self.goal_xyz = np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
        self.grasped = self.gripper_closed = self.last_limit_violated = False
        self._ms_scene = self._ms_robot = self._ms_obj = self._ms_goal = self._ms_sapien = None
        self._ms_wrist_cam = self._ms_front_cam = self._ms_last_pc_world = None; self._ms_joints: list[Any] = []
        self._ms_dt, self._ms_ee_ids, self._ms_ee_names, self._ms_obj_ids, self._ms_obj_names = 0.01, set(), set(), set(), set()
        if self.backend == "maniskill3": self._init_maniskill3_cleanroom()
    def _init_maniskill3_cleanroom(self) -> None:
        try: import mani_skill, sapien  # noqa: F401
        except ImportError as exc: raise ImportError("maniskill3_backend_requires_linux_gpu_env: install training/requirements-gpu.txt on Linux GPU") from exc
        scene = sapien.Scene(); scene.set_timestep(self._ms_dt); scene.add_ground(0.0)
        if hasattr(scene, "set_ambient_light"): scene.set_ambient_light([0.5, 0.5, 0.5])
        if hasattr(scene, "add_directional_light"): scene.add_directional_light([0.0, 1.0, -1.0], [0.6, 0.6, 0.6])
        loader = scene.create_urdf_loader(); loader.fix_root_link = True
        robot, built = loader.load(str(self.urdf_path)), {}  # Clean-room GRC URDF only (0 CC BY-NC assets)
        self._ms_joints = list(robot.get_active_joints()) if hasattr(robot, "get_active_joints") else []
        for j in self._ms_joints:
            if hasattr(j, "set_drive_property"): j.set_drive_property(stiffness=1e4, damping=1e3)
        mx, tz = float(np.mean(self.ws["x_rng"])), float(self.ws["table_z"])
        for name, kind, half, pos, rgba in (("worktable", "static", [0.45, 0.45, tz * 0.5], [mx, 0.0, tz * 0.5], [0.35, 0.37, 0.40, 1.0]), ("steel_workpiece", "dynamic", [0.03, 0.03, 0.03], [self.ws["x_rng"][0], -0.08, tz + 0.03], [0.68, 0.71, 0.75, 1.0]), ("target_tray", "kinematic", [0.06, 0.06, 0.005], [self.ws["x_rng"][1], 0.08, tz + 0.005], [0.20, 0.65, 0.32, 1.0])):
            b = scene.create_actor_builder(); b.add_box_collision(half_size=half); b.add_box_visual(half_size=half, material=sapien.render.RenderMaterial(base_color=rgba)); b.initial_pose = sapien.Pose(p=pos)
            built[name] = b.build_static(name=name) if kind == "static" else (b.build_kinematic(name=name) if kind == "kinematic" else b.build(name=name))
        if hasattr(scene, "add_camera"):
            self._ms_wrist_cam = scene.add_camera(name="wrist", width=self.img_size, height=self.img_size, fovy=math.radians(60.0), near=0.05, far=4.0)
            self._ms_front_cam = scene.add_camera(name="front", width=self.img_size, height=self.img_size, fovy=math.radians(55.0), near=0.05, far=5.0)
            _set_cam_pose(self._ms_front_cam, _sapien_look_at(sapien, np.array([mx + 0.55, 0.0, tz + 0.42]), np.array([mx, 0.0, tz + 0.04])))
        ee_names = {"flange_link", "tcp_link", "gripper_left_finger", "gripper_right_finger"}
        links = list(robot.get_links()) if hasattr(robot, "get_links") else []
        ee_links = [lk for lk in links if (getattr(lk, "name", None) or getattr(getattr(lk, "entity", None), "name", None)) in ee_names] or (links[-1:] if links else [])
        def _reg(objs: list[Any], id_s: set[int], nm_s: set[str]) -> None:
            for t in objs:
                id_s.add(id(t))
                if hasattr(t, "entity"): id_s.add(id(t.entity))
                nm = getattr(t, "name", None) or getattr(getattr(t, "entity", None), "name", None)
                if isinstance(nm, str) and nm: nm_s.add(nm)
        _reg(ee_links, self._ms_ee_ids, self._ms_ee_names); _reg([built["steel_workpiece"]], self._ms_obj_ids, self._ms_obj_names)
        self._ms_scene, self._ms_robot, self._ms_obj, self._ms_goal, self._ms_sapien = scene, robot, built["steel_workpiece"], built["target_tray"], sapien
        self.sensor_source = "maniskill3_vulkan_physx" if (self._ms_wrist_cam is not None and hasattr(scene, "get_contacts")) else "maniskill3_physics_only"
    def _sync_maniskill_qpos(self) -> None:
        if self._ms_robot is None: return
        qpos = np.asarray(self._ms_robot.get_qpos(), dtype=np.float64); qpos[:self.dof] = self.q
        if qpos.size >= self.dof + 2: qpos[self.dof:self.dof + 2] = 0.003 if self.grasped else (0.035 if self.gripper_closed else 0.0)
        self._ms_robot.set_qpos(qpos)
        if hasattr(self._ms_robot, "set_qvel"): self._ms_robot.set_qvel(np.zeros_like(qpos))
        for i, j in enumerate(self._ms_joints[:qpos.size]):
            if hasattr(j, "set_drive_target"): j.set_drive_target(float(qpos[i]))
            if hasattr(j, "set_drive_velocity_target"): j.set_drive_velocity_target(0.0)
    def _sync_maniskill_state(self) -> None:
        self._sync_maniskill_qpos()
        if self._ms_obj is not None and self._ms_sapien is not None: self._ms_obj.set_pose(self._ms_sapien.Pose(p=self.obj_xyz.tolist())); _zero_actor_vel(self._ms_obj, self._ms_sapien)
    def _body_is_tracked(self, body: Any) -> bool:
        if body is None: return False
        ids = self._ms_ee_ids | self._ms_obj_ids if self.grasped else self._ms_ee_ids
        nms = self._ms_ee_names | self._ms_obj_names if self.grasped else self._ms_ee_names
        if id(body) in ids or (hasattr(body, "entity") and id(body.entity) in ids): return True
        nm = getattr(body, "name", None) or getattr(getattr(body, "entity", None), "name", None)
        return isinstance(nm, str) and nm in nms
    def _accum_physx_contacts(self, tcp: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        f_imp, tau_imp = np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
        for c in (self._ms_scene.get_contacts() if self._ms_scene is not None else ()):
            bodies = getattr(c, "bodies", None) or getattr(c, "components", None)
            if bodies is None and hasattr(c, "actor0") and hasattr(c, "actor1"): bodies = (c.actor0, c.actor1)
            if bodies is None or len(bodies) < 2: continue
            b0, b1 = self._body_is_tracked(bodies[0]), self._body_is_tracked(bodies[1])
            if b0 == b1: continue  # Ignore non-EE background contacts AND internal EE/grasped self-contacts
            sgn = 1.0 if b0 else -1.0
            for pt in getattr(c, "points", ()):
                imp = np.asarray(pt.impulse, dtype=np.float64).reshape(3)
                if not np.all(np.isfinite(imp)): raise ValueError("non_finite_physx_impulse")
                f_imp += sgn * imp
                if getattr(pt, "position", None) is not None:
                    p = np.asarray(pt.position, dtype=np.float64).reshape(3)
                    if not np.all(np.isfinite(p)): raise ValueError("non_finite_physx_contact_position")
                    tau_imp += np.cross(p - tcp, sgn * imp)
        return f_imp, tau_imp
    def reset(self, seed: int | None = None) -> dict[str, Any]:
        if seed is not None: self._rng, self._pc_rng = np.random.default_rng(seed), np.random.default_rng(seed + 10007)
        (x0, x1), (y0, y1), tz = self.ws["x_rng"], self.ws["y_rng"], self.ws["table_z"]
        self.obj_xyz = np.array([self._rng.uniform(x0, x1), self._rng.uniform(y0, -0.05), tz + 0.03], dtype=np.float64)
        self.goal_xyz = np.array([self._rng.uniform(x0, x1), self._rng.uniform(0.05, y1), tz + 0.04], dtype=np.float64)
        self.q, self.qd = self.q_seed.copy(), np.zeros(self.dof, dtype=np.float64); self.grasped = self.gripper_closed = self.last_limit_violated = False
        self._ms_last_pc_world = None
        if self._ms_scene is not None and self._ms_sapien is not None:
            self._sync_maniskill_state(); self._ms_goal.set_pose(self._ms_sapien.Pose(p=[float(self.goal_xyz[0]), float(self.goal_xyz[1]), tz + 0.005]))
            if hasattr(self._ms_scene, "get_contacts"): return self._observe(wrench=np.zeros(6, dtype=np.float64))
        return self._observe(wrench=np.array([0.0, 0.0, 0.4, 0.0, 0.0, 0.0], dtype=np.float64))
    def step(self, q_cmd: np.ndarray, gripper_close: bool, dt_s: float = 1.0 / 30.0) -> tuple[dict[str, Any], bool]:
        if isinstance(dt_s, bool) or not isinstance(dt_s, (int, float)) or not math.isfinite(float(dt_s)) or not (0.0 < float(dt_s) <= 1.0): raise ValueError("invalid_dt_s")
        act = self.urdf["actuated_joints"]
        try: q_raw = _num_arr(q_cmd).reshape(self.dof)
        except ValueError as exc: raise ValueError("non_finite_joint_cmd") from exc
        q_lo, q_hi = np.array([j["lower"] for j in act], dtype=np.float64), np.array([j["upper"] for j in act], dtype=np.float64)
        self.last_limit_violated = bool(np.any(q_raw < q_lo - 1e-9) or np.any(q_raw > q_hi + 1e-9)); q_next = np.clip(q_raw, q_lo, q_hi)
        self.qd, self.q, self.gripper_closed = (q_next - self.q) / float(dt_s), q_next, bool(gripper_close)
        _, tcp, _ = compute_urdf_fk(self.urdf, self.q)
        on_tray = abs(float(tcp[0] - self.goal_xyz[0])) <= 0.09 and abs(float(tcp[1] - self.goal_xyz[1])) <= 0.09
        z_floor = self.ws["table_z"] + (0.04 if on_tray else 0.03)
        if self.gripper_closed and (self.grasped or float(np.linalg.norm(tcp - (self.obj_xyz + np.array([0.0, 0.0, _GRASP_DZ])))) <= 0.045):
            self.grasped = True; self.obj_xyz = np.array([tcp[0], tcp[1], max(z_floor, float(tcp[2]) - _GRASP_DZ)], dtype=np.float64)
        elif not self.gripper_closed and self.grasped:
            self.grasped = False; self.obj_xyz = np.array([tcp[0], tcp[1], z_floor], dtype=np.float64)
        wrench: np.ndarray | None = None
        if self._ms_scene is not None and self._ms_robot is not None:
            self._sync_maniskill_state()
            n_sub = max(1, int(round(float(dt_s) / self._ms_dt))); use_px = hasattr(self._ms_scene, "get_contacts")
            fi_sum, ti_sum = np.zeros(3, dtype=np.float64), np.zeros(3, dtype=np.float64)
            for _ in range(n_sub):
                self._ms_scene.step()
                if use_px: fi, ti = self._accum_physx_contacts(tcp); fi_sum += fi; ti_sum += ti
            if use_px: wrench = np.concatenate([fi_sum, ti_sum]) / (n_sub * self._ms_dt)
            self._sync_maniskill_state()
        if wrench is None:
            fz = min(22.0, (9.5 if self.grasped else 0.4) + 350.0 * max(0.0, (z_floor + _GRASP_DZ + 0.015) - float(tcp[2])))
            wrench = np.array([0.0, 0.0, float(fz), 0.0, 0.0, 0.0], dtype=np.float64)
        success = (not self.grasped) and float(np.linalg.norm(self.obj_xyz[:2] - self.goal_xyz[:2])) <= 0.035 and abs(float(self.obj_xyz[2] - self.goal_xyz[2])) <= 0.02
        return self._observe(wrench=wrench), success
    def _render_maniskill_cameras(self, tcp_tf: np.ndarray, tcp: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        cam_pos, r_sap, _ = compute_wrist_camera_extrinsics(tcp_tf)
        _set_cam_pose(self._ms_wrist_cam, self._ms_sapien.Pose(p=cam_pos.tolist(), q=_rot_to_quat_wxyz(r_sap)))
        self._ms_scene.update_render(); self._ms_wrist_cam.take_picture(); self._ms_front_cam.take_picture()
        w_rgb, f_rgb = _to_rgb_u8(self._ms_wrist_cam.get_picture("Color"), self.img_size), _to_rgb_u8(self._ms_front_cam.get_picture("Color"), self.img_size)
        pos = np.asarray(self._ms_wrist_cam.get_picture("Position"), dtype=np.float32)
        if pos.shape != (self.img_size, self.img_size, 4): raise ValueError("invalid_vulkan_position_shape")
        valid = np.all(np.isfinite(pos), axis=-1) & (pos[..., 3] < 1.0) & (-pos[..., 2] > 0.0)
        d_m = np.where(valid, -pos[..., 2], 0.0); in_rng = valid & (d_m >= 0.15) & (d_m <= 2.50)
        w_depth = np.where(in_rng, np.rint(d_m * 1000.0), 0.0).astype(np.uint16)
        c2w = np.asarray(self._ms_wrist_cam.get_model_matrix(), dtype=np.float64)
        if c2w.shape != (4, 4) or not np.all(np.isfinite(c2w)): raise ValueError("invalid_vulkan_model_matrix")
        pts_c = pos[..., :3][in_rng].astype(np.float64)
        if pts_c.size:
            pts_w = pts_c @ c2w[:3, :3].T + c2w[:3, 3]
            (x0, x1), (y0, y1), tz = self.ws["x_rng"], self.ws["y_rng"], self.ws["table_z"]
            box = np.all(np.isfinite(pts_w), axis=-1) & (pts_w[:, 0] >= x0 - 0.15) & (pts_w[:, 0] <= x1 + 0.15) & (pts_w[:, 1] >= y0 - 0.15) & (pts_w[:, 1] <= y1 + 0.15) & (pts_w[:, 2] >= tz - 0.02) & (pts_w[:, 2] <= tz + 0.40)
            self._ms_last_pc_world = pts_w[box].astype(np.float32)
        else: self._ms_last_pc_world = np.zeros((0, 3), dtype=np.float32)
        return w_rgb, f_rgb, w_depth
    def _render_frames(self, tcp_tf: np.ndarray, tcp: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        sz = self.img_size; f = 0.5 * float(sz) / math.tan(0.5 * math.radians(60.0)); yy, xx = np.mgrid[0:sz, 0:sz]
        cam_pos, _, c2w = compute_wrist_camera_extrinsics(tcp_tf); r_gl = c2w[:3, :3]; tz = float(self.ws["table_z"])
        w_rgb, f_rgb = np.full((sz, sz, 3), (48, 52, 58), dtype=np.uint8), np.full((sz, sz, 3), (36, 40, 46), dtype=np.uint8)
        ray_w = np.stack([(xx - 0.5 * (sz - 1)) / f, -(yy - 0.5 * (sz - 1)) / f, np.full((sz, sz), -1.0)], axis=-1) @ r_gl.T
        rz = ray_w[..., 2]; rz_s = np.where(rz < -1e-6, rz, -1.0)
        t_tab = np.where(rz < -1e-6, (tz - cam_pos[2]) / rz_s, 0.0)
        d_m = np.where((t_tab >= 0.15) & (t_tab <= 2.50), t_tab, 0.0).astype(np.float64)
        for z_top, cx, cy, hxy, col in ((tz + 0.01, float(self.goal_xyz[0]), float(self.goal_xyz[1]), 0.06, (46, 158, 78)),
                                        (float(self.obj_xyz[2]) + 0.03, float(self.obj_xyz[0]), float(self.obj_xyz[1]), 0.03, (176, 184, 194))):
            tb = np.where(rz < -1e-6, (z_top - cam_pos[2]) / rz_s, 0.0)
            m = (tb >= 0.15) & (tb <= 2.50) & (np.abs(cam_pos[0] + tb * ray_w[..., 0] - cx) <= hxy) & (np.abs(cam_pos[1] + tb * ray_w[..., 1] - cy) <= hxy)
            w_rgb[m] = col; d_m[m] = tb[m]
        fu, fv = int(np.clip((0.5 + float(self.obj_xyz[1]) / 0.5) * (sz - 1), 0, sz - 1)), int(np.clip((1.0 - (float(self.obj_xyz[2]) - tz) / 0.35) * (sz - 1), 0, sz - 1))
        f_rgb[(np.abs(xx - fu) <= sz // 10) & (np.abs(yy - fv) <= sz // 10)] = (182, 190, 200)
        return w_rgb, f_rgb, np.where((d_m >= 0.15) & (d_m <= 2.50), np.rint(d_m * 1000.0), 0.0).astype(np.uint16)
    def get_cropped_point_cloud(self, num_points: int = 256) -> np.ndarray:
        """Return cropped workspace XYZ point cloud (0 color, float32[N,3]) for DP3 MIT."""
        if isinstance(num_points, bool) or not isinstance(num_points, int) or num_points < 2: raise ValueError("invalid_num_points")
        if self._ms_wrist_cam is not None and self._ms_last_pc_world is not None: return sample_cropped_xyz_fg_bg(self._ms_last_pc_world, num_points, world_frame=True)
        n_obj = num_points // 2
        return np.vstack([self.obj_xyz[None, :] + self._pc_rng.uniform(-0.03, 0.03, size=(n_obj, 3)), self.goal_xyz[None, :] + self._pc_rng.uniform([-0.05, -0.05, -0.005], [0.05, 0.05, 0.005], size=(num_points - n_obj, 3))]).astype(np.float32)
    def _observe(self, wrench: np.ndarray) -> dict[str, Any]:
        tf, tcp, rpy = compute_urdf_fk(self.urdf, self.q)
        w_rgb, f_rgb, w_depth = self._render_maniskill_cameras(tf, tcp) if self._ms_wrist_cam is not None else self._render_frames(tf, tcp)
        return {"q": self.q.copy(), "qd": self.qd.copy(), "tcp_xyz": tcp, "tcp_rpy": rpy, "obj_xyz": self.obj_xyz.copy(), "goal_xyz": self.goal_xyz.copy(), "wrench": np.asarray(wrench, dtype=np.float64).reshape(6).copy(), "wrist_rgb": w_rgb, "front_rgb": f_rgb, "wrist_depth_mm": w_depth, "point_cloud_xyz": self.get_cropped_point_cloud()}
    def plan_oracle_trajectory(self, steps_per_phase: int = 8) -> list[tuple[np.ndarray, bool]]:
        hz = self.ws["hover_dz"]
        wps = [(self.obj_xyz + [0.0, 0.0, hz], False), (self.obj_xyz + [0.0, 0.0, _GRASP_DZ], False), (self.obj_xyz + [0.0, 0.0, _GRASP_DZ], True), (self.obj_xyz + [0.0, 0.0, hz], True), (self.goal_xyz + [0.0, 0.0, hz], True), (self.goal_xyz + [0.0, 0.0, _GRASP_DZ], True), (self.goal_xyz + [0.0, 0.0, _GRASP_DZ], False), (self.goal_xyz + [0.0, 0.0, hz], False)]
        traj: list[tuple[np.ndarray, bool]] = []; q_cur = self.q.copy()
        for pt, grip in wps:
            q_tgt, err = _solve_ik_zdown(self.urdf, pt, q_cur)
            if err > 5e-3: raise RuntimeError(f"oracle_ik_unreachable:{err:.5f}m")
            for k in range(1, steps_per_phase + 1): s = k / float(steps_per_phase); traj.append((q_cur + (3.0 * s * s - 2.0 * s * s * s) * (q_tgt - q_cur), grip))
            q_cur = q_tgt
        return traj
def collect_oracle_demos_to_sessions(robot_yaml: Path, output_root: Path, *, num_demos: int = 20, fps: int = 30, backend: str = "kinematic-cpu", img_size: int = 64, seed: int = 42, steps_per_phase: int = 6, policy_fn: Callable[[dict[str, Any]], tuple[np.ndarray, bool]] | None = None) -> tuple[list[Path], list[dict[str, Any]], dict[str, Any]]:
    """Run PickPlaceWorkpiece-GRC-v0 Oracle (or policy_fn) and write validated GRC D1+D2+D4+D7+D10 sessions."""
    if isinstance(num_demos, bool) or not isinstance(num_demos, int) or not (1 <= num_demos <= 200) or fps not in (15, 30, 50) or isinstance(steps_per_phase, bool) or steps_per_phase < 1: raise ValueError("invalid_collector_args")
    root = Path(output_root)
    if not _no_symlink(root): raise ValueError("refuse_symlink_output")
    root.mkdir(parents=True, exist_ok=True); pkg_spec = _load_package_spec(Path(robot_yaml))
    env = PickPlaceWorkpieceGrcEnv(robot_yaml, root / "urdf", backend=backend, img_size=img_size, seed=seed)
    dt_ns, base_ts, sess_dirs, rollout_eps = int(round(1e9 / fps)), 1_700_000_000_000_000_000, [], []
    for ep in range(num_demos):
        sid = f"grc_pickplace_{env.urdf_meta['robot_name']}_{ep:03d}"; sdir = root / "sessions" / sid; cam_dir = sdir / "camera_d4"
        if not _no_symlink(cam_dir) or any(not _no_symlink(sdir / f) for f in ("meta.json", "summary.json", "joint_states.jsonl", "force_d2.jsonl", "camera_d4_manifest.jsonl", "operator_events.jsonl", "safety_events.jsonl")): raise ValueError("refuse_symlink_output")
        cam_dir.mkdir(parents=True, exist_ok=True)
        obs = env.reset(seed=seed + ep); plan = env.plan_oracle_trajectory(steps_per_phase=steps_per_phase) if policy_fn is None else None
        n_steps = len(plan) if plan is not None else 8 * steps_per_phase; d1_l, d2_l, d4_l, d10_l = [], [], [], []
        ep_ts0, last_ok, max_f, rej_cnt = base_ts + ep * 10_000_000_000, False, float(np.linalg.norm(obs["wrench"][:3])), 0
        r0_xyz, r0_rpy = _eval_spec_fk(pkg_spec, obs["q"]); max_fk_err = compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], r0_xyz, r0_rpy)[0]
        for si in range(n_steps):
            ts, obs_in = ep_ts0 + si * dt_ns, obs
            q_cmd, grip = plan[si] if plan is not None else policy_fn(obs_in)  # type: ignore[misc]
            obs, last_ok = env.step(q_cmd, grip, dt_s=1.0 / fps); w_in = obs_in["wrench"]; max_f = max(max_f, float(np.linalg.norm(w_in[:3])), float(np.linalg.norm(obs["wrench"][:3])))
            ref_xyz, ref_rpy = _eval_spec_fk(pkg_spec, obs["q"]); max_fk_err = max(max_fk_err, compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], ref_xyz, ref_rpy)[0])
            verdict, vcode = (2, 1) if env.last_limit_violated else (0, 0)
            if env.last_limit_violated:
                rej_cnt += 1
                d10_l.append(json.dumps({"schema_version": "safety-event/1.0", "ts_ns": ts, "session_id": sid, "severity": "ERROR", "verdict": "REJECT", "violation_code": "POSITION_LIMIT", "detail": "joint_limit_exceeded"}))
            d1_l.append(json.dumps({"schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": si + 1, "active_joints": env.dof, "joint_kind_mask11": 0, "safety_verdict": verdict, "violation_code": vcode, "q": obs_in["q"].tolist(), "qd": obs_in["qd"].tolist(), "cmd_q": obs["q"].tolist()}, allow_nan=False))
            d2_l.append(json.dumps({"schema_version": "ft-wrench-d2/0.1", "ts_ns": ts, "seq": si + 1, "frame": "base", "status": "VALID", "status_flags": 1, "wrench_tcp_comp_n_nm": w_in.tolist(), "wrench_sensor_n_nm": w_in.tolist()}, allow_nan=False))
            for cam, mod, arr, fn in (("wrist", "rgb", obs_in["wrist_rgb"], f"camera_d4/wrist_rgb_{si:04d}.png"), ("front", "rgb", obs_in["front_rgb"], f"camera_d4/front_rgb_{si:04d}.png"), ("wrist", "depth", obs_in["wrist_depth_mm"], f"camera_d4/wrist_depth_{si:04d}.png")):
                if not _no_symlink(fp := sdir / fn): raise ValueError("refuse_symlink_output")
                Image.fromarray(arr).save(fp)
                d4_l.append(json.dumps({"schema_version": "camera-d4/0.1", "ts_ns": ts, "camera": cam, "modality": mod, "path": fn, **({"depth_scale_m": 0.001} if mod == "depth" else {})}, allow_nan=False))
        ep_ts1, ev_ok = ep_ts0 + (n_steps - 1) * dt_ns, bool(last_ok and rej_cnt == 0)
        (sdir / "meta.json").write_text(json.dumps({"schema_version": "session/1.0", "session_id": sid, "started_ts_ns": ep_ts0, "ended_ts_ns": ep_ts1, "robot_name": env.urdf_meta["robot_name"]}, indent=2) + "\n", encoding="utf-8")
        (sdir / "summary.json").write_text(json.dumps({"schema_version": "summary/1.0", "session_id": sid, "success": ev_ok}, indent=2) + "\n", encoding="utf-8")
        (sdir / "joint_states.jsonl").write_text("\n".join(d1_l) + "\n", encoding="utf-8"); (sdir / "force_d2.jsonl").write_text("\n".join(d2_l) + "\n", encoding="utf-8"); (sdir / "camera_d4_manifest.jsonl").write_text("\n".join(d4_l) + "\n", encoding="utf-8")
        (sdir / "operator_events.jsonl").write_text(json.dumps({"schema_version": "operator-event/1.0", "ts_ns": ep_ts1, "session_id": sid, "event": "operator_accept" if ev_ok else "operator_reject", "action": "accept_demo" if ev_ok else "reject_demo", "reason": "oracle_verified" if ev_ok else "episode_failed"}) + "\n", encoding="utf-8")
        (sdir / "safety_events.jsonl").write_text(("\n".join(d10_l) + "\n") if d10_l else "", encoding="utf-8")
        sess_dirs.append(sdir); rollout_eps.append({"episode_id": sid, "success": ev_ok, "safety_reject_count": rej_cnt, "fk_parity_max_err_m": max_fk_err, "ood_max_energy_score": 0.0, "max_contact_force_n": round(max_f, 4), "steps": n_steps, "shadow_push_attempts": 0, "uses_noncommercial_assets": False})
    return sess_dirs, rollout_eps, env.urdf_meta
def run_oracle_to_lerobot_pipeline(robot_yaml: Path, output_root: Path, *, num_demos: int = 20, fps: int = 30, backend: str = "kinematic-cpu", img_size: int = 64, seed: int = 42) -> dict[str, Any]:
    """End-to-end Oracle -> GRC sessions -> LeRobotDataset v3.0 -> Dataset Gate + Digital Twin Gate."""
    root = Path(output_root); lr_dir, dsg_p = root / "lerobot_v3", root / "lerobot_dataset_gate.json"
    if not _no_symlink(lr_dir) or not _no_symlink(dsg_p): raise ValueError("refuse_symlink_output")
    sess_dirs, rollout_eps, urdf_meta = collect_oracle_demos_to_sessions(robot_yaml, root, num_demos=num_demos, fps=fps, backend=backend, img_size=img_size, seed=seed)
    prov = export_lerobot_v3_dataset(sess_dirs, lr_dir, fps=fps, task_description="pick_place_steel_workpiece_grc_v0", robot_type="grc_cleanroom_pickplace", action_mode="absolute", max_sync_skew_ns=1_000_000)
    ds_gate = evaluate_lerobot_dataset_gate(lr_dir, dsg_p)
    dt_gate = evaluate_digital_twin_policy_gate({"policy_id": "grc_scripted_oracle_v0", "policy_version": "v0_1_0", "policy_sha256": urdf_meta["urdf_sha256"], "license_spdx": "GRC-Clean-Room"}, rollout_eps, root / "digital_twin_policy_gate.json", min_episodes=min(num_demos, 10))
    return {"sessions": len(sess_dirs), "urdf_meta": urdf_meta, "provenance": prov, "dataset_gate": ds_gate, "digital_twin_gate": dt_gate}
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="PickPlaceWorkpiece-GRC-v0 Scripted Oracle -> LeRobotDataset v3.0")
    ap.add_argument("--robot-yaml", required=True); ap.add_argument("--output", required=True); ap.add_argument("--num-demos", type=int, default=20); ap.add_argument("--fps", type=int, default=30, choices=[15, 30, 50]); ap.add_argument("--backend", default="kinematic-cpu", choices=["kinematic-cpu", "maniskill3"]); ap.add_argument("--img-size", type=int, default=64); ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args(argv); res = run_oracle_to_lerobot_pipeline(Path(args.robot_yaml), Path(args.output), num_demos=args.num_demos, fps=args.fps, backend=args.backend, img_size=args.img_size, seed=args.seed)
    ok = res["dataset_gate"]["dataset_gate_passed"] and res["digital_twin_gate"]["digital_twin_gate_passed"]
    print(json.dumps({"ok": ok, "sessions": res["sessions"], "dataset_gate_passed": res["dataset_gate"]["dataset_gate_passed"], "digital_twin_gate_passed": res["digital_twin_gate"]["digital_twin_gate_passed"]})); return 0 if ok else 2
if __name__ == "__main__": raise SystemExit(main())
