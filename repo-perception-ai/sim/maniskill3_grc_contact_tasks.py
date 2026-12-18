"""Clean-Room PegInHole-GRC-v0 & SurfaceWiping-GRC-v0 Contact Tasks (0 CC BY-NC, 100 Hz F/T, V6-U8 R3)."""
from __future__ import annotations
import argparse, json, math, numpy as np
from collections import deque
from pathlib import Path
from typing import Any, Callable
from PIL import Image
from flywheel.lerobot_converter import export_lerobot_v3_dataset
from flywheel.model_evaluator import evaluate_digital_twin_policy_gate, evaluate_lerobot_dataset_gate
from sim.grc_urdf_generator import _eval_spec_fk, _load_package_spec, _no_symlink, _num_arr, compute_fk_pose_error, compute_urdf_fk, generate_urdf_from_package_yaml, parse_urdf_file
from sim.maniskill3_grc_pickplace import _WORKSPACES, _rot_to_quat_wxyz, _sapien_look_at, _set_cam_pose, _solve_ik_zdown, _to_rgb_u8, compute_wrist_camera_extrinsics
from sim.vla_lan_bridge import _is_int, _is_num
TASK_PEG_IN_HOLE, TASK_SURFACE_WIPING, _DEFAULT_HISTORY_STEPS, _SUBSTEP_DT = "peg_in_hole", "surface_wiping", 20, 0.01
SUPPORTED_CONTACT_TASKS = (TASK_PEG_IN_HOLE, TASK_SURFACE_WIPING)
_SESS_FILES = ("meta.json", "summary.json", "joint_states.jsonl", "force_d2.jsonl", "camera_d4_manifest.jsonl", "operator_events.jsonl", "safety_events.jsonl")
def _bname(o: Any) -> str: return nm if isinstance(nm := (getattr(o, "name", None) or getattr(getattr(o, "entity", None), "name", None)), str) else ""
class ContactManipulationGrcEnv:
    """Clean-room PegInHole-GRC-v0 & SurfaceWiping-GRC-v0 env (0 CC BY-NC; kinematic-cpu or maniskill3 Vulkan/PhysX)."""
    def __init__(self, robot_yaml: Path, urdf_dir: Path, *, task: str = TASK_SURFACE_WIPING, backend: str = "kinematic-cpu", img_size: int = 64, wall_stiffness_n_per_m: float = 5.0e4, wall_damping_ns_per_m: float = 120.0, f_overload_n: float = 150.0, max_penetration_m: float = 0.006, history_steps: int = _DEFAULT_HISTORY_STEPS, seed: int = 42) -> None:
        if task not in SUPPORTED_CONTACT_TASKS: raise ValueError(f"unsupported_contact_task:{task}")
        if backend not in ("kinematic-cpu", "maniskill3"): raise ValueError(f"unsupported_backend:{backend}")
        if not (_is_int(img_size) and 16 <= img_size <= 640 and (img_size % 2) == 0 and _is_int(history_steps) and 2 <= history_steps <= 200 and _is_int(seed) and all(_is_num(x) and float(x) > 0.0 for x in (wall_stiffness_n_per_m, f_overload_n, max_penetration_m)) and _is_num(wall_damping_ns_per_m) and float(wall_damping_ns_per_m) >= 0.0): raise ValueError("invalid_contact_env_args")
        self.task, self.backend, self.img_size, self.sensor_source = task, backend, int(img_size), "kinematic_cpu_contact"
        self.k_env, self.b_env, self.f_overload_n, self.max_pen_m, self.history_steps, self._rng = float(wall_stiffness_n_per_m), float(wall_damping_ns_per_m), float(f_overload_n), float(max_penetration_m), int(history_steps), np.random.default_rng(seed)
        self.urdf_path, pkg = Path(urdf_dir) / f"{Path(robot_yaml).stem}_contact_cleanroom.urdf", _load_package_spec(Path(robot_yaml)); self.ee_coll_r = max(float(pkg["flange_radius_m"]), float(pkg["torch_radius_m"]))
        self.urdf_meta = generate_urdf_from_package_yaml(Path(robot_yaml), self.urdf_path, include_gripper=False); self.urdf = parse_urdf_file(self.urdf_path, require_cleanroom=True); self.dof = int(self.urdf_meta["active_joints"])
        if self.dof not in _WORKSPACES: raise ValueError(f"unsupported_contact_dof:{self.dof}")
        self.ws = _WORKSPACES[self.dof]; self.q_seed = np.array([math.radians(v) for v in self.ws["seed_deg"]], dtype=np.float64); self.q, self.qd = self.q_seed.copy(), np.zeros(self.dof)
        self.target_xyz, self.wipe_start_xy, self.wipe_end_xy, self.comp_offset, self.prev_tcp = np.zeros(3), np.zeros(2), np.zeros(2), np.zeros(3), np.zeros(3)
        self._ft_hist: deque[np.ndarray] = deque(maxlen=self.history_steps); self.last_substep_wrenches: list[np.ndarray] = []
        self.last_limit_violated = self.overload_latched = self.in_contact = False; self.max_observed_force_n = self.max_observed_pen_m = self.wiped_length_m = 0.0
        self._ms_scene = self._ms_robot = self._ms_sapien = self._ms_wrist_cam = self._ms_front_cam = None; self._ms_joints: list[Any] = []; self._ms_ee_ids: set[int] = set(); self._ms_ee_names: set[str] = set(); self._ms_hole_walls: list[tuple[Any, float, float, float]] = []
        if self.backend == "maniskill3": self._init_maniskill3_contact()
    def _init_maniskill3_contact(self) -> None:
        try: import mani_skill, sapien  # noqa: F401
        except ImportError as exc: raise ImportError("maniskill3_backend_requires_linux_gpu_env: install training/requirements-gpu.txt on Linux GPU") from exc
        scene = sapien.Scene(); scene.set_timestep(_SUBSTEP_DT); scene.add_ground(0.0)
        if hasattr(scene, "set_ambient_light"): scene.set_ambient_light([0.5, 0.5, 0.5])
        if hasattr(scene, "add_directional_light"): scene.add_directional_light([0.0, 1.0, -1.0], [0.6, 0.6, 0.6])
        loader = scene.create_urdf_loader(); loader.fix_root_link = True; robot = loader.load(str(self.urdf_path))
        self._ms_joints = list(robot.get_active_joints()) if hasattr(robot, "get_active_joints") else []
        for j in self._ms_joints: hasattr(j, "set_drive_property") and j.set_drive_property(stiffness=1e4, damping=1e3)
        mx, tz, wo = float(np.mean(self.ws["x_rng"])), float(self.ws["table_z"]), self.ee_coll_r + 0.032
        blocks = [("worktable", "static", [0.45, 0.45, tz * 0.5], [mx, 0.0, tz * 0.5], [0.35, 0.37, 0.40, 1.0], 0.0, 0.0, tz * 0.5)] + ([("steel_wipe_plate", "static", [0.12, 0.14, 0.0145], [mx, 0.0, tz + 0.0145], [0.64, 0.68, 0.72, 1.0], 0.0, 0.0, tz + 0.0145)] if self.task == TASK_SURFACE_WIPING else [("hole_floor", "kinematic", [wo + 0.02, wo + 0.02, 0.013], [mx, 0.0, tz + 0.013], [0.50, 0.54, 0.60, 1.0], 0.0, 0.0, tz + 0.013)] + [(nm, "kinematic", [0.02, 0.02, 0.012], [mx + ox, oy, tz + 0.038], [0.58, 0.62, 0.68, 1.0], ox, oy, tz + 0.038) for nm, ox, oy in (("hole_wall_xp", wo, 0.0), ("hole_wall_xm", -wo, 0.0), ("hole_wall_yp", 0.0, wo), ("hole_wall_ym", 0.0, -wo))])
        for name, kind, half, pos, rgba, ox, oy, zc in blocks:
            b = scene.create_actor_builder(); b.add_box_collision(half_size=half); b.add_box_visual(half_size=half, material=sapien.render.RenderMaterial(base_color=rgba)); b.initial_pose = sapien.Pose(p=pos)
            act = b.build_kinematic(name=name) if (kind == "kinematic" and hasattr(b, "build_kinematic")) else b.build_static(name=name)
            if kind == "kinematic": self._ms_hole_walls.append((act, ox, oy, zc))
        if hasattr(scene, "add_camera"):
            self._ms_wrist_cam, self._ms_front_cam = scene.add_camera(name="wrist", width=self.img_size, height=self.img_size, fovy=math.radians(60.0), near=0.05, far=4.0), scene.add_camera(name="front", width=self.img_size, height=self.img_size, fovy=math.radians(55.0), near=0.05, far=5.0)
            _set_cam_pose(self._ms_front_cam, _sapien_look_at(sapien, np.array([mx + 0.55, 0.0, tz + 0.42]), np.array([mx, 0.0, tz + 0.04])))
        links = list(robot.get_links()) if hasattr(robot, "get_links") else []
        for lk in ([l for l in links if _bname(l) in {"flange_link", "tcp_link"}] or links[-1:]):
            self._ms_ee_ids.add(id(lk))
            if hasattr(lk, "entity"): self._ms_ee_ids.add(id(lk.entity))
            if nm := _bname(lk): self._ms_ee_names.add(nm)
        self._ms_scene, self._ms_robot, self._ms_sapien = scene, robot, sapien; self.sensor_source = "maniskill3_vulkan_physx" if (self._ms_wrist_cam is not None and hasattr(scene, "get_contacts")) else "maniskill3_physics_only"
    def _sync_ms_qpos(self) -> None:
        if self._ms_robot is None: return
        qpos = np.asarray(self._ms_robot.get_qpos(), dtype=np.float64); qpos[:self.dof] = self.q; self._ms_robot.set_qpos(qpos)
        if hasattr(self._ms_robot, "set_qvel"): self._ms_robot.set_qvel(np.zeros_like(qpos))
        for i, j in enumerate(self._ms_joints[:qpos.size]):
            if hasattr(j, "set_drive_target"): j.set_drive_target(float(qpos[i]))
            if hasattr(j, "set_drive_velocity_target"): j.set_drive_velocity_target(0.0)
    def _is_ee(self, body: Any) -> bool: return body is not None and (id(body) in self._ms_ee_ids or (hasattr(body, "entity") and id(body.entity) in self._ms_ee_ids) or (_bname(body) in self._ms_ee_names))
    def _physx_wrench(self, tcp: np.ndarray) -> np.ndarray:
        fi, ti = np.zeros(3), np.zeros(3)
        for c in (self._ms_scene.get_contacts() if self._ms_scene is not None else ()):
            bodies = getattr(c, "bodies", None) or getattr(c, "components", None) or ((c.actor0, c.actor1) if hasattr(c, "actor0") and hasattr(c, "actor1") else None)
            if bodies is None or len(bodies) < 2 or (b0 := self._is_ee(bodies[0])) == self._is_ee(bodies[1]): continue
            sgn = 1.0 if b0 else -1.0
            for pt in getattr(c, "points", ()):
                if not np.all(np.isfinite(imp := np.asarray(pt.impulse, dtype=np.float64).reshape(3))): raise ValueError("non_finite_physx_impulse")
                fi += sgn * imp
                if getattr(pt, "position", None) is not None:
                    if not np.all(np.isfinite(p := np.asarray(pt.position, dtype=np.float64).reshape(3))): raise ValueError("non_finite_physx_contact_position")
                    ti += np.cross(p - tcp, sgn * imp)
        return np.concatenate([fi, ti]) / _SUBSTEP_DT
    def _eval_contact_wrench(self, tcp: np.ndarray, v_tcp: np.ndarray, *, latch_overload: bool = True) -> tuple[np.ndarray, float, bool]:
        f, pen, kv = np.zeros(3), 0.0, lambda p: max(0.0, self.k_env * p + self.b_env * (-float(v_tcp[2])))
        if self.task == TASK_SURFACE_WIPING:
            if tcp[2] < (z_s := float(self.target_xyz[2])): pen = z_s - float(tcp[2]); fz = kv(pen); vxy = v_tcp[:2]; f[:2], f[2] = -0.18 * fz * (vxy / (float(np.linalg.norm(vxy)) + 0.005)), fz
        else:
            hx, hy, z_top = float(self.target_xyz[0]), float(self.target_xyz[1]), float(self.target_xyz[2]); z_bot, r_hole, r_cham = z_top - 0.024, 0.012, 0.026; dxy = tcp[:2] - np.array([hx, hy]); r = float(np.linalg.norm(dxy))
            if r >= r_cham and tcp[2] < z_top: pen = z_top - float(tcp[2]); f[2] = kv(pen)
            elif r_hole < r < r_cham and tcp[2] >= z_top - 0.006 and tcp[2] < (z_c := z_top - 0.006 * (r_cham - r) / (r_cham - r_hole)): pen = z_c - float(tcp[2]); fn = kv(pen); f[2], f[:2] = fn, -0.45 * fn * (dxy / max(r, 1e-6))
            elif r <= r_hole or tcp[2] < z_top - 0.006:
                if r > r_hole - 0.004 and tcp[2] < z_top: f[:2] = -0.25 * self.k_env * min(r - (r_hole - 0.004), 0.006) * (dxy / max(r, 1e-6))
                if tcp[2] < z_top: f[2] += max(0.0, 12.0 * (-float(v_tcp[2]))) + 3.5
                if tcp[2] < z_bot: pen = z_bot - float(tcp[2]); f[2] += kv(pen)
        w6, fn_mag = np.concatenate([f, np.cross(np.array([0.0, 0.0, -0.05]), f)]), float(np.linalg.norm(f))
        if latch_overload and fn_mag >= self.f_overload_n: self.overload_latched = True
        return w6, pen, (fn_mag > 1.0)
    def reset(self, seed: int | None = None) -> dict[str, Any]:
        if seed is not None:
            if not _is_int(seed): raise ValueError("invalid_contact_seed")
            self._rng = np.random.default_rng(seed)
        (x0, x1), tz = self.ws["x_rng"], float(self.ws["table_z"]); cx = float(self._rng.uniform(x0 + 0.02, x1 - 0.02))
        if self.task == TASK_SURFACE_WIPING: y0 = float(self._rng.uniform(-0.10, -0.06)); y1 = y0 + 0.16; self.wipe_start_xy, self.wipe_end_xy, self.target_xyz = np.array([cx, y0]), np.array([cx, y1]), np.array([cx, 0.5 * (y0 + y1), tz + 0.029 + self.ee_coll_r])
        else: self.target_xyz = np.array([cx, float(self._rng.uniform(-0.06, 0.06)), tz + 0.050 + self.ee_coll_r])
        self.q, self.qd, self.comp_offset = self.q_seed.copy(), np.zeros(self.dof), np.zeros(3)
        self.last_limit_violated = self.overload_latched = self.in_contact = False; self.max_observed_force_n = self.max_observed_pen_m = self.wiped_length_m = 0.0
        _, self.prev_tcp, _ = compute_urdf_fk(self.urdf, self.q); self._ft_hist.clear(); z6 = np.zeros(6)
        self._ft_hist.extend(z6.copy() for _ in range(self.history_steps)); self.last_substep_wrenches = [z6.copy()]
        if self._ms_scene is not None and self._ms_sapien is not None:
            self._sync_ms_qpos()
            for wa, ox, oy, zc in self._ms_hole_walls: hasattr(wa, "set_pose") and wa.set_pose(self._ms_sapien.Pose(p=[float(self.target_xyz[0]) + ox, float(self.target_xyz[1]) + oy, zc]))
        return self._observe(z6)
    def step(self, q_cmd: np.ndarray, *, wrench_d: np.ndarray | list[float] | None = None, force_axis_mask: int = 0, dt_s: float = 1.0 / 30.0) -> tuple[dict[str, Any], bool]:
        if not (_is_num(dt_s) and 0.0 < float(dt_s) <= 1.0 and _is_int(force_axis_mask) and 0 <= force_axis_mask <= 63): raise ValueError("invalid_contact_step_args")
        act = self.urdf["actuated_joints"]
        try: q_raw = _num_arr(q_cmd).reshape(self.dof)
        except ValueError as exc: raise ValueError("non_finite_joint_cmd") from exc
        try: w_des = np.zeros(6) if wrench_d is None else _num_arr(wrench_d).reshape(6)
        except ValueError as exc: raise ValueError("non_finite_wrench_cmd") from exc
        q_lo, q_hi = np.array([j["lower"] for j in act]), np.array([j["upper"] for j in act]); self.last_limit_violated = bool(np.any(q_raw < q_lo - 1e-9) or np.any(q_raw > q_hi + 1e-9))
        q_cl, q_prev = np.clip(q_raw, q_lo, q_hi), self.q.copy(); n_sub = max(1, int(round(float(dt_s) / _SUBSTEP_DT))); dt_sub = float(dt_s) / float(n_sub); d_virt, sub_w, last_w = max(1800.0, 2.5 * self.k_env * dt_sub), [], np.zeros(6)
        for s in range(1, n_sub + 1):
            q_nom = q_prev + (float(s) / float(n_sub)) * (q_cl - q_prev); _, tcp_nom, _ = compute_urdf_fk(self.urdf, q_nom); tcp_eff = tcp_nom + self.comp_offset; q_eff = q_nom
            if self._ms_scene is not None and self._ms_robot is not None:
                if float(np.linalg.norm(self.comp_offset)) > 1e-6:
                    q_ik_s, err_s = _solve_ik_zdown(self.urdf, tcp_eff, q_nom)
                    if err_s < 5e-3: q_eff, tcp_eff = q_ik_s, compute_urdf_fk(self.urdf, q_ik_s)[1]
                v_tcp = (tcp_eff - self.prev_tcp) / dt_sub; self.q = q_eff; self._sync_ms_qpos(); self._ms_scene.step()
                if hasattr(self._ms_scene, "get_contacts"):
                    w6 = self._physx_wrench(tcp_eff); _, pen, _ = self._eval_contact_wrench(tcp_eff, v_tcp, latch_overload=False); fn_px = float(np.linalg.norm(w6[:3])); in_c = fn_px > 1.0
                    if fn_px >= self.f_overload_n: self.overload_latched = True
                else: w6, pen, in_c = self._eval_contact_wrench(tcp_eff, v_tcp)
                self._sync_ms_qpos()
            else: w6, pen, in_c = self._eval_contact_wrench(tcp_eff, (tcp_eff - self.prev_tcp) / dt_sub)
            if force_axis_mask != 0 and not self.overload_latched:
                for ax in range(3):
                    if force_axis_mask & (1 << ax): self.comp_offset[ax] = float(np.clip(self.comp_offset[ax] + dt_sub * float(np.clip((float(w6[ax] - w_des[ax]) - 6000.0 * self.comp_offset[ax]) / d_virt, -0.05, 0.05)), -0.018, 0.018))
                if (force_axis_mask & 0x07) and self._ms_scene is None: tcp_eff = tcp_nom + self.comp_offset; w6, pen, in_c = self._eval_contact_wrench(tcp_eff, (tcp_eff - self.prev_tcp) / dt_sub)
            else: self.comp_offset *= 0.75
            if self.task == TASK_SURFACE_WIPING and in_c and 4.0 <= float(w6[2]) <= 60.0 and pen <= self.max_pen_m: self.wiped_length_m += float(np.linalg.norm((tcp_eff - self.prev_tcp)[:2]))
            self.prev_tcp, self.in_contact, self.max_observed_force_n, self.max_observed_pen_m = tcp_eff.copy(), in_c, max(self.max_observed_force_n, float(np.linalg.norm(w6[:3]))), max(self.max_observed_pen_m, pen)
            self._ft_hist.append(w6.copy()); sub_w.append(w6.copy()); last_w = w6
        q_next = q_cl
        if float(np.linalg.norm(self.comp_offset)) > 1e-6:
            q_ik, err_ik = _solve_ik_zdown(self.urdf, compute_urdf_fk(self.urdf, q_cl)[1] + self.comp_offset, q_cl)
            if err_ik < 5e-3: q_next = q_ik
        self.qd, self.q, self.last_substep_wrenches = (q_next - q_prev) / float(dt_s), q_next, sub_w
        if self._ms_scene is not None: self._sync_ms_qpos()
        base_ok = (not self.overload_latched) and (self.max_observed_pen_m <= self.max_pen_m) and (not self.last_limit_violated)
        ok = base_ok and ((self.wiped_length_m >= 0.08) if self.task == TASK_SURFACE_WIPING else (float(np.linalg.norm(self.prev_tcp[:2] - self.target_xyz[:2])) <= 0.012 and float(self.prev_tcp[2]) <= float(self.target_xyz[2]) - 0.019))
        return self._observe(last_w), ok
    def _render(self, tcp_tf: np.ndarray, tcp: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if self._ms_wrist_cam is not None and self._ms_front_cam is not None and self._ms_scene is not None and self._ms_sapien is not None:
            cam_pos, r_sap, _ = compute_wrist_camera_extrinsics(tcp_tf); _set_cam_pose(self._ms_wrist_cam, self._ms_sapien.Pose(p=cam_pos.tolist(), q=_rot_to_quat_wxyz(r_sap)))
            self._ms_scene.update_render(); self._ms_wrist_cam.take_picture(); self._ms_front_cam.take_picture()
            w_rgb, f_rgb, pos = _to_rgb_u8(self._ms_wrist_cam.get_picture("Color"), self.img_size), _to_rgb_u8(self._ms_front_cam.get_picture("Color"), self.img_size), np.asarray(self._ms_wrist_cam.get_picture("Position"), dtype=np.float32)
            if pos.shape != (self.img_size, self.img_size, 4): raise ValueError("invalid_vulkan_position_shape")
            valid = np.all(np.isfinite(pos), axis=-1) & (pos[..., 3] < 1.0) & (-pos[..., 2] > 0.0); d_m = np.where(valid, -pos[..., 2], 0.0)
            return w_rgb, f_rgb, np.where(valid & (d_m >= 0.15) & (d_m <= 2.50), np.rint(d_m * 1000.0), 0.0).astype(np.uint16)
        sz = self.img_size; yy, xx = np.mgrid[0:sz, 0:sz]; mx, tz = float(np.mean(self.ws["x_rng"])), float(self.ws["table_z"]); t_col = np.array((60.0, 195.0, 95.0) if self.task == TASK_SURFACE_WIPING else (225.0, 155.0, 40.0))
        _blob = lambda u, v, d: np.exp(-((xx - float(np.clip(u * (sz - 1), 0.0, sz - 1))) ** 2 + (yy - float(np.clip(v * (sz - 1), 0.0, sz - 1))) ** 2) / max(1.0, (sz / d) ** 2))[..., None]
        g_w = _blob(0.5 + float(self.target_xyz[1] - tcp[1]) / 0.35, 0.5 + float(self.target_xyz[0] - tcp[0]) / 0.35, 7.0)
        w_rgb = np.clip(np.full((sz, sz, 3), (52, 58, 66), dtype=np.float64) * (1.0 - g_w) + t_col * g_w, 0.0, 255.0).astype(np.uint8)
        if self.in_contact: w_rgb[:max(2, sz // 10), :max(2, sz // 10)] = (230, 70, 75)
        g_t, g_f = _blob(0.5 + float(self.target_xyz[1]) / 0.24, 0.72 + float(self.target_xyz[0] - mx) / 0.20, 8.0), _blob(0.5 + float(tcp[1]) / 0.40, 0.42 - (float(tcp[2]) - tz) / 0.65, 9.0)
        f_rgb = np.clip((np.full((sz, sz, 3), (38, 44, 52), dtype=np.float64) * (1.0 - g_f) + np.array((120.0, 155.0, 235.0)) * g_f) * (1.0 - g_t) + t_col * g_t, 0.0, 255.0).astype(np.uint8)
        return w_rgb, f_rgb, np.full((sz, sz), int(np.clip(round(max(0.18, float(tcp[2] - tz) + 0.22) * 1000.0), 150, 2500)), dtype=np.uint16)
    def _observe(self, wrench: np.ndarray) -> dict[str, Any]:
        tf, tcp, rpy = compute_urdf_fk(self.urdf, self.q); w_rgb, f_rgb, w_depth = self._render(tf, tcp)
        return {"q": self.q.copy(), "qd": self.qd.copy(), "tcp_xyz": tcp, "tcp_rpy": rpy, "target_xyz": self.target_xyz.copy(), "wrench": np.asarray(wrench, dtype=np.float64).reshape(6).copy(), "wrench_history": np.stack(list(self._ft_hist), axis=0).astype(np.float32), "in_contact": bool(self.in_contact), "overload_latched": bool(self.overload_latched), "wrist_rgb": w_rgb, "front_rgb": f_rgb, "wrist_depth_mm": w_depth}
    def plan_contact_oracle_trajectory(self, steps_per_phase: int = 8) -> list[tuple[np.ndarray, np.ndarray, int]]:
        if not (_is_int(steps_per_phase) and steps_per_phase >= 2): raise ValueError("invalid_steps_per_phase")
        z0 = np.zeros(6)
        if self.task == TASK_SURFACE_WIPING:
            z_s, f_d, s_xy, e_xy = float(self.target_xyz[2]), np.array([0.0, 0.0, 15.0, 0.0, 0.0, 0.0]), self.wipe_start_xy, self.wipe_end_xy; m_xy = 0.5 * (s_xy + e_xy)
            wps = [([s_xy[0], s_xy[1], z_s + 0.08], z0, 0), ([s_xy[0], s_xy[1], z_s - 0.0008], f_d, 0x04), ([m_xy[0], m_xy[1], z_s - 0.0008], f_d, 0x04), ([e_xy[0], e_xy[1], z_s - 0.0008], f_d, 0x04), ([e_xy[0], e_xy[1], z_s + 0.06], z0, 0)]
        else:
            hx, hy, z_top, f_d = float(self.target_xyz[0]), float(self.target_xyz[1]), float(self.target_xyz[2]), np.array([0.0, 0.0, 12.0, 0.0, 0.0, 0.0])
            wps = [([hx + 0.009, hy - 0.005, z_top + 0.07], z0, 0), ([hx + 0.009, hy - 0.005, z_top - 0.001], z0, 0x03), ([hx, hy, z_top - 0.012], z0, 0x03), ([hx, hy, z_top - 0.0242], f_d, 0x07), ([hx, hy, z_top - 0.0242], f_d, 0x07)]
        traj: list[tuple[np.ndarray, np.ndarray, int]] = []; q_cur = self.q.copy()
        for pt, wd, fmask in wps:
            q_tgt, err = _solve_ik_zdown(self.urdf, np.array(pt, dtype=np.float64), q_cur)
            if err > 5e-3: raise RuntimeError(f"contact_oracle_ik_unreachable:{err:.5f}m")
            for k in range(1, steps_per_phase + 1): s = k / float(steps_per_phase); traj.append((q_cur + (3.0 * s * s - 2.0 * s * s * s) * (q_tgt - q_cur), wd.copy(), fmask))
            q_cur = q_tgt
        return traj
def collect_contact_demos_to_sessions(robot_yaml: Path, output_root: Path, *, task: str = TASK_SURFACE_WIPING, num_demos: int = 12, fps: int = 30, backend: str = "kinematic-cpu", img_size: int = 64, seed: int = 42, steps_per_phase: int = 8, policy_fn: Callable[[dict[str, Any]], tuple[np.ndarray, np.ndarray, int]] | None = None) -> tuple[list[Path], list[dict[str, Any]], dict[str, Any]]:
    if not (_is_int(num_demos) and 1 <= num_demos <= 200 and fps in (15, 30, 50) and _is_int(steps_per_phase) and steps_per_phase >= 2): raise ValueError("invalid_contact_collector_args")
    if not _no_symlink(root := Path(output_root)): raise ValueError("refuse_symlink_output")
    root.mkdir(parents=True, exist_ok=True); pkg_spec = _load_package_spec(Path(robot_yaml)); env = ContactManipulationGrcEnv(robot_yaml, root / "urdf", task=task, backend=backend, img_size=img_size, seed=seed)
    dt_ns, base_ts, sess_dirs, rollout_eps = int(round(1e9 / fps)), 1_710_000_000_000_000_000, [], []
    for ep in range(num_demos):
        sid = f"grc_{task}_{env.urdf_meta['robot_name']}_{ep:03d}"; sdir, cam_dir = root / "sessions" / sid, root / "sessions" / sid / "camera_d4"
        if not _no_symlink(cam_dir) or any(not _no_symlink(sdir / fn) for fn in _SESS_FILES): raise ValueError("refuse_symlink_output")
        cam_dir.mkdir(parents=True, exist_ok=True); obs = env.reset(seed=seed + ep); plan = env.plan_contact_oracle_trajectory(steps_per_phase=steps_per_phase) if policy_fn is None else None
        n_steps, d1_l, d2_l, d4_l, d10_l = (len(plan) if plan is not None else 5 * steps_per_phase), [], [], [], []
        ep_ts0, last_ok, rej_cnt, d2_seq = base_ts + ep * 10_000_000_000, False, 0, 0; max_fk = compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0]
        for si in range(n_steps):
            ts, obs_in = ep_ts0 + si * dt_ns, obs; q_cmd, w_d, fmask = plan[si] if plan is not None else policy_fn(obs_in)  # type: ignore[misc]
            obs, last_ok = env.step(q_cmd, wrench_d=w_d, force_axis_mask=fmask, dt_s=1.0 / fps); max_fk = max(max_fk, compute_fk_pose_error(obs["tcp_xyz"], obs["tcp_rpy"], *_eval_spec_fk(pkg_spec, obs["q"]))[0])
            verdict, vcode = (2, 1) if (env.last_limit_violated or env.overload_latched) else (0, 0)
            if verdict >= 2: rej_cnt += 1; d10_l.append(json.dumps({"schema_version": "safety-event/1.0", "ts_ns": ts, "session_id": sid, "severity": "ERROR", "verdict": "REJECT", "violation_code": "FT_OVERLOAD" if env.overload_latched else "POSITION_LIMIT", "detail": "contact_safety_violation"}))
            d1_l.append(json.dumps({"schema_version": "joint-state-d1/0.2", "ts_ns": ts, "seq": si + 1, "active_joints": env.dof, "joint_kind_mask11": 0, "safety_verdict": verdict, "violation_code": vcode, "q": obs_in["q"].tolist(), "qd": obs_in["qd"].tolist(), "cmd_q": obs["q"].tolist()}, allow_nan=False))
            sub_ws = env.last_substep_wrenches; sub_dt = dt_ns // max(1, len(sub_ws))
            for k_sub, sw in enumerate(sub_ws): d2_seq += 1; st_str, st_flg = ("VALID|OVERLOAD", 5) if env.overload_latched else ("VALID", 1); d2_l.append(json.dumps({"schema_version": "ft-wrench-d2/0.1", "ts_ns": ts + k_sub * sub_dt, "seq": d2_seq, "frame": "base", "status": st_str, "status_flags": st_flg, "wrench_tcp_comp_n_nm": sw.tolist(), "wrench_sensor_n_nm": sw.tolist()}, allow_nan=False))
            for cam, mod, arr, fn in (("wrist", "rgb", obs_in["wrist_rgb"], f"camera_d4/wrist_rgb_{si:04d}.png"), ("front", "rgb", obs_in["front_rgb"], f"camera_d4/front_rgb_{si:04d}.png"), ("wrist", "depth", obs_in["wrist_depth_mm"], f"camera_d4/wrist_depth_{si:04d}.png")):
                if not _no_symlink(fp := sdir / fn): raise ValueError("refuse_symlink_output")
                Image.fromarray(arr).save(fp); d4_l.append(json.dumps({"schema_version": "camera-d4/0.1", "ts_ns": ts, "camera": cam, "modality": mod, "path": fn, **({"depth_scale_m": 0.001} if mod == "depth" else {})}, allow_nan=False))
        ep_ts1, ev_ok = ep_ts0 + (n_steps - 1) * dt_ns, bool(last_ok and rej_cnt == 0 and not env.overload_latched)
        for fn, txt in (("meta.json", json.dumps({"schema_version": "session/1.0", "session_id": sid, "started_ts_ns": ep_ts0, "ended_ts_ns": ep_ts1, "robot_name": env.urdf_meta["robot_name"], "contact_task": task}, indent=2) + "\n"), ("summary.json", json.dumps({"schema_version": "summary/1.0", "session_id": sid, "success": ev_ok}, indent=2) + "\n"), ("joint_states.jsonl", "\n".join(d1_l) + "\n"), ("force_d2.jsonl", "\n".join(d2_l) + "\n"), ("camera_d4_manifest.jsonl", "\n".join(d4_l) + "\n"), ("operator_events.jsonl", json.dumps({"schema_version": "operator-event/1.0", "ts_ns": ep_ts1, "session_id": sid, "event": "operator_accept" if ev_ok else "operator_reject", "action": "accept_demo" if ev_ok else "reject_demo", "reason": "contact_oracle_verified" if ev_ok else "contact_episode_failed"}) + "\n"), ("safety_events.jsonl", ("\n".join(d10_l) + "\n") if d10_l else "")): (sdir / fn).write_text(txt, encoding="utf-8")
        sess_dirs.append(sdir); rollout_eps.append({"episode_id": sid, "success": ev_ok, "safety_reject_count": rej_cnt, "fk_parity_max_err_m": max_fk, "ood_max_energy_score": 0.0, "max_contact_force_n": round(env.max_observed_force_n, 4), "steps": n_steps, "shadow_push_attempts": 0, "uses_noncommercial_assets": False})
    return sess_dirs, rollout_eps, env.urdf_meta
def run_contact_oracle_to_lerobot_pipeline(robot_yaml: Path, output_root: Path, *, task: str = TASK_SURFACE_WIPING, num_demos: int = 12, fps: int = 30, backend: str = "kinematic-cpu", img_size: int = 64, seed: int = 42, wrench_history_steps: int = _DEFAULT_HISTORY_STEPS) -> dict[str, Any]:
    if not (_is_int(wrench_history_steps) and 2 <= wrench_history_steps <= 200): raise ValueError("invalid_wrench_history_steps")
    root = Path(output_root); lr_dir, dsg_p, dtg_p = root / "lerobot_v3", root / "lerobot_dataset_gate.json", root / "digital_twin_policy_gate.json"
    if not (_no_symlink(lr_dir) and _no_symlink(dsg_p) and _no_symlink(dtg_p)): raise ValueError("refuse_symlink_output")
    sess_dirs, rollout_eps, urdf_meta = collect_contact_demos_to_sessions(robot_yaml, root, task=task, num_demos=num_demos, fps=fps, backend=backend, img_size=img_size, seed=seed)
    prov = export_lerobot_v3_dataset(sess_dirs, lr_dir, fps=fps, task_description=f"{task}_grc_v0", robot_type="grc_cleanroom_contact", action_mode="absolute", max_sync_skew_ns=1_000_000, wrench_history_steps=wrench_history_steps, wrench_history_hz=100)
    ds_gate, dt_gate = evaluate_lerobot_dataset_gate(lr_dir, dsg_p), evaluate_digital_twin_policy_gate({"policy_id": f"grc_{task}_oracle_v0", "policy_version": "v0_1_0", "policy_sha256": urdf_meta["urdf_sha256"], "license_spdx": "GRC-Clean-Room"}, rollout_eps, dtg_p, min_episodes=min(num_demos, 10))
    return {"task": task, "sessions": len(sess_dirs), "urdf_meta": urdf_meta, "provenance": prov, "dataset_gate": ds_gate, "digital_twin_gate": dt_gate}
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Clean-room PegInHole / SurfaceWiping Oracle -> LeRobotDataset v3.0 (100 Hz F/T)")
    ap.add_argument("--task", default=TASK_SURFACE_WIPING, choices=list(SUPPORTED_CONTACT_TASKS)); ap.add_argument("--robot-yaml", required=True); ap.add_argument("--output", required=True); ap.add_argument("--num-demos", type=int, default=12); ap.add_argument("--fps", type=int, default=30, choices=[15, 30, 50]); ap.add_argument("--backend", default="kinematic-cpu", choices=["kinematic-cpu", "maniskill3"]); ap.add_argument("--img-size", type=int, default=64); ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args(argv); res = run_contact_oracle_to_lerobot_pipeline(Path(args.robot_yaml), Path(args.output), task=args.task, num_demos=args.num_demos, fps=args.fps, backend=args.backend, img_size=args.img_size, seed=args.seed)
    ok = res["dataset_gate"]["dataset_gate_passed"] and res["digital_twin_gate"]["digital_twin_gate_passed"]
    print(json.dumps({"ok": ok, "task": res["task"], "sessions": res["sessions"], "dataset_gate_passed": res["dataset_gate"]["dataset_gate_passed"], "digital_twin_gate_passed": res["digital_twin_gate"]["digital_twin_gate_passed"]})); return 0 if ok else 2
if __name__ == "__main__": raise SystemExit(main())
