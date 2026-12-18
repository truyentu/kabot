"""Wave 2 Live 2-Daemon E2E verification (V6-U6A robotcontroller_daemon + V6-U6B robotperception_daemon -> LeRobotDataset v3.0)."""
from __future__ import annotations

import ctypes
import json
import os
import shutil
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

import pyarrow.parquet as pq
import pytest
import zmq

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from flywheel.dataset_builder import assign_deterministic_split, build_flywheel_dataset
from flywheel.lerobot_converter import export_lerobot_v3_dataset
from flywheel.model_evaluator import evaluate_lerobot_dataset_gate

VLA_MAGIC_V1 = 0x31414C56
VLA_ABI_VERSION_V1 = 1
VLA_MAX_HORIZON = 64
VLA_PACKET_SIZE = 20608
_HDR_FMT = "<IIIIQQQQQIHHHBBBBBBII48s"
_WP_FMT = "<11d11d11d6fIBB26s"
assert struct.calcsize(_HDR_FMT) == 128
assert struct.calcsize(_WP_FMT) == 320
assert struct.calcsize(_HDR_FMT) + VLA_MAX_HORIZON * struct.calcsize(_WP_FMT) == VLA_PACKET_SIZE

_CRC32C_TABLE = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (0x82F63B78 ^ (_c >> 1)) if (_c & 1) else (_c >> 1)
    _CRC32C_TABLE.append(_c)

VALID_SHA256 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef"


def _crc32c(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for b in data:
        crc = _CRC32C_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc ^ 0xFFFFFFFF


def _pack_vla_chunk(
    session_epoch: int,
    chunk_id: int,
    obs_ts_ns: int,
    q_start: list[float],
    delta_j0_per_step: float,
    *,
    active_joints: int = 6,
    authority_pct: int = 80,
    horizon: int = 20,
    execute_horizon_s: int = 15,
    action_dt_ns: int = 20_000_000,
    lease_ns: int = 250_000_000,
    with_wrench: bool = False,
    fz_des_n: float = 0.0,
    force_axis_mask: int = 0,
    wrench_frame: int = 0,
) -> bytes:
    """Pack a binary VlaChunkPacketV1 (20,608 B) with genuine Castagnoli CRC-32C matching VlaRingBuffer.cpp."""
    assert 1 <= horizon <= VLA_MAX_HORIZON
    coord_mode = 2 if with_wrench else 0  # VLA_COORD_HYBRID_COMPLIANCE vs VLA_COORD_JOINT_POS
    hdr_no_crc = struct.pack(
        _HDR_FMT,
        VLA_MAGIC_V1, VLA_ABI_VERSION_V1, VLA_PACKET_SIZE, 0,
        session_epoch, chunk_id, obs_ts_ns, obs_ts_ns, obs_ts_ns + lease_ns,
        action_dt_ns, horizon, execute_horizon_s, 1,
        active_joints, coord_mode, authority_pct, 0, 0, 0, 0, 0, b"\x00" * 48,
    )
    wps = bytearray()
    zeros11 = [0.0] * 11
    wrench6 = [0.0, 0.0, float(fz_des_n), 0.0, 0.0, 0.0] if with_wrench else [0.0] * 6
    wp_flags = (4 | 8) if with_wrench else 0  # VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN
    wp_fmask = int(force_axis_mask) if with_wrench else 0
    wp_wframe = int(wrench_frame) if with_wrench else 0
    pad26 = b"\x00" * 26
    for k in range(horizon):
        q11 = [0.0] * 11
        for j in range(active_joints):
            q11[j] = float(q_start[j])
        q11[0] += delta_j0_per_step * float(k + 1)
        wps.extend(struct.pack(_WP_FMT, *q11, *zeros11, *zeros11, *wrench6, wp_flags, wp_fmask, wp_wframe, pad26))
    wps.extend(b"\x00" * ((VLA_MAX_HORIZON - horizon) * 320))
    raw = bytearray(hdr_no_crc) + wps
    assert len(raw) == VLA_PACKET_SIZE
    crc = _crc32c(bytes(raw[:76]) + bytes(raw[80:]))
    struct.pack_into("<I", raw, 76, crc)
    return bytes(raw)


def _find_workspace_root() -> Path:
    for parent in Path(__file__).resolve().parents:
        if (parent / "repo-controller-app").is_dir() and (parent / "repo-perception-ai").is_dir():
            return parent
    raise AssertionError(f"Could not locate workspace root above {__file__}")


def _resolve_controller_daemon_exe() -> Path:
    if env_p := os.environ.get("GRC_V6_U6A_CONTROLLER_DAEMON_EXE"):
        cand = Path(env_p)
        if cand.is_file():
            return cand
        raise AssertionError(
            f"Explicit GRC_V6_U6A_CONTROLLER_DAEMON_EXE NOT FOUND (silent skip/fallback forbidden): {cand}"
        )
    ws = _find_workspace_root()
    candidates = [
        ws / "repo-controller-app/build/Release/robotcontroller_daemon.exe",
        ws / "debug_output/HYBRID-AI-V6-RND/v6-u6a-nvme-build/Release/robotcontroller_daemon.exe",
        Path("F:/grc_tmp/v6-u6a-build/Release/robotcontroller_daemon.exe"),
    ]
    for cand in candidates:
        if cand.is_file():
            return cand
    raise AssertionError(
        "Live robotcontroller_daemon.exe (V6-U6A) NOT FOUND (silent skip forbidden). Checked: "
        + ", ".join(str(p) for p in candidates)
    )


def _resolve_perception_daemon_exe() -> Path:
    if env_p := os.environ.get("GRC_V6_U6B_PERCEPTION_DAEMON_EXE"):
        cand = Path(env_p)
        if cand.is_file():
            return cand
        raise AssertionError(
            f"Explicit GRC_V6_U6B_PERCEPTION_DAEMON_EXE NOT FOUND (silent skip/fallback forbidden): {cand}"
        )
    ws = _find_workspace_root()
    candidates = [
        ws / "repo-perception-ai/build/Release/robotperception_daemon.exe",
        Path("F:/grc_tmp/v6-u6b-build/Release/robotperception_daemon.exe"),
        ws / "debug_output/HYBRID-AI-V6-RND/v6-u6b-build/Release/robotperception_daemon.exe",
    ]
    for cand in candidates:
        if cand.is_file():
            return cand
    raise AssertionError(
        "Live robotperception_daemon.exe (V6-U6B) NOT FOUND (silent skip forbidden). Checked: "
        + ", ".join(str(p) for p in candidates)
    )


def _resolve_robot_fixture_yaml() -> Path:
    p = _find_workspace_root() / "repo-controller-app/tests/fixtures/robot_package_e2_valid.yaml"
    if not p.is_file():
        raise AssertionError(f"Missing robot package fixture: {p}")
    return p


def _pick_train_session_id(prefix: str, idx: int) -> str:
    for k in range(500):
        cand = f"{prefix}_{idx}_{k}"
        if assign_deterministic_split(cand) == "train":
            return cand
    raise AssertionError("Failed to find deterministic train session_id")


class _LiveDaemon:
    def __init__(self, cmd: list[str], ready_file: Path, stop_file: Path, log_dir: Path, name: str, env: dict[str, str] | None = None):
        self._cmd = cmd
        self._ready_file = ready_file
        self._stop_file = stop_file
        self._stdout_path = log_dir / f"{name}.stdout.log"
        self._stderr_path = log_dir / f"{name}.stderr.log"
        self._env = env
        self.proc: subprocess.Popen[bytes] | None = None
        self.ready: dict[str, Any] = {}
        self._out_fh = None
        self._err_fh = None

    def start(self, timeout_s: float = 10.0) -> dict[str, Any]:
        self._stdout_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            self._out_fh = self._stdout_path.open("wb")
            self._err_fh = self._stderr_path.open("wb")
            self.proc = subprocess.Popen(
                self._cmd, stdout=self._out_fh, stderr=self._err_fh, env=self._env,
            )
            deadline = time.monotonic() + timeout_s
            last_read_err: OSError | None = None
            while time.monotonic() < deadline:
                if self._ready_file.is_file():
                    try:
                        raw_ready = self._ready_file.read_text(encoding="utf-8")
                    except PermissionError as exc:
                        # Transient Windows NTFS rename / Defender share lock right after WriteReadyStaged.
                        last_read_err = exc
                        time.sleep(0.01)
                        continue
                    parsed = json.loads(raw_ready)
                    if not isinstance(parsed, dict):
                        raise AssertionError(
                            f"Daemon ready file must contain a JSON object, got {type(parsed).__name__}"
                        )
                    self.ready = parsed
                    return self.ready
                if self.proc.poll() is not None:
                    rc = self.proc.returncode
                    self._close_logs()
                    err_txt = self._stderr_path.read_text(encoding="utf-8", errors="replace")
                    raise AssertionError(f"Daemon exited prematurely rc={rc}: {err_txt}")
                time.sleep(0.01)
            if last_read_err is not None:
                raise last_read_err
            raise AssertionError(f"Daemon timed out waiting for ready file {self._ready_file}")
        except BaseException:
            if self.proc is not None:
                try:
                    self.stop(expect_ok=False, timeout_s=max(0.1, min(timeout_s, 2.0)))
                except BaseException:
                    pass
            else:
                self._close_logs()
            raise

    @staticmethod
    def _force_kill_and_reap(proc: subprocess.Popen[bytes]) -> None:
        try:
            proc.kill()
        except OSError:
            pass
        try:
            proc.wait(timeout=3.0)
        except (subprocess.TimeoutExpired, OSError):
            pass

    def _close_logs(self) -> None:
        for fh in (self._out_fh, self._err_fh):
            if fh is not None:
                try:
                    fh.close()
                except OSError:
                    pass
        self._out_fh = None
        self._err_fh = None

    def stop(self, expect_ok: bool = True, timeout_s: float = 10.0) -> int | None:
        if self.proc is None:
            self._close_logs()
            return None
        try:
            if self.proc.poll() is None:
                stop_signaled = False
                try:
                    self._stop_file.parent.mkdir(parents=True, exist_ok=True)
                    self._stop_file.write_text("stop\n", encoding="utf-8")
                    stop_signaled = True
                except OSError:
                    self._force_kill_and_reap(self.proc)
                    if expect_ok:
                        raise
                if stop_signaled:
                    try:
                        self.proc.wait(timeout=timeout_s)
                    except subprocess.TimeoutExpired:
                        self._force_kill_and_reap(self.proc)
                        if expect_ok:
                            raise AssertionError(f"Daemon did not exit gracefully within {timeout_s}s")
            rc = self.proc.returncode
            self._close_logs()
            if expect_ok:
                err_txt = (
                    self._stderr_path.read_text(encoding="utf-8", errors="replace")
                    if self._stderr_path.is_file()
                    else ""
                )
                assert rc == 0, f"Daemon exited with rc={rc}: {err_txt}"
            return rc
        finally:
            try:
                if self.proc is not None and self.proc.poll() is None:
                    self._force_kill_and_reap(self.proc)
            finally:
                self._close_logs()
                self.proc = None


def _teardown_resources(
    sockets: tuple[zmq.Socket | None, ...],
    zctx: zmq.Context | None,
    daemons: tuple[_LiveDaemon | None, ...],
    body_exc: bool,
    *,
    stop_timeout_s: float = 10.0,
) -> None:
    """Close all sockets/context (non-blocking destroy) and stop every spawned daemon even on errors; never mask body exceptions."""
    first_err: BaseException | None = None
    for sock in sockets:
        if sock is not None:
            try:
                sock.close(linger=0)
            except BaseException as exc:
                if first_err is None:
                    first_err = exc
    if zctx is not None:
        try:
            # destroy(linger=0) force-closes any straggler socket on zctx so teardown can never deadlock before stopping daemons.
            zctx.destroy(linger=0)
        except BaseException as exc:
            if first_err is None:
                first_err = exc
    for daemon in daemons:
        if daemon is not None:
            try:
                daemon.stop(expect_ok=not body_exc, timeout_s=stop_timeout_s)
            except BaseException as exc:
                if first_err is None:
                    first_err = exc
    if first_err is not None and not body_exc:
        raise first_err


def _send_ipc(sock: zmq.Socket, schema: str, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    env = {
        "schema_version": schema,
        "type": msg_type,
        "correlation_id": cid,
        "ts_ms": int(time.monotonic() * 1000.0),
        "payload": payload if payload is not None else {},
    }
    sock.send_string(json.dumps(env))
    raw = sock.recv_string()
    return json.loads(raw)


def _send_ctrl(sock: zmq.Socket, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    return _send_ipc(sock, "ipc/1.0", msg_type, cid, payload)


def _send_perc(sock: zmq.Socket, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    return _send_ipc(sock, "perception-ipc/0.1", msg_type, cid, payload)


def _recv_latest_obs(sub: zmq.Socket, timeout_s: float = 2.0, expected_epoch: int | None = None) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    latest: dict[str, Any] | None = None
    while time.monotonic() < deadline:
        try:
            raw = sub.recv_string(flags=zmq.NOBLOCK)
            msg = json.loads(raw)
            if msg.get("type") == "VLA_OBSERVATION":
                if expected_epoch is None or msg.get("session_epoch") == expected_epoch:
                    latest = msg
        except zmq.Again:
            if latest is not None:
                return latest
            time.sleep(0.005)
    if latest is None:
        raise AssertionError("Timed out waiting for VLA_OBSERVATION on ZMQ PUB")
    return latest


def _make_policy_payload(
    proposal_id: str,
    session_id: str | None,
    *,
    ood: bool,
    space: str = "joint",
) -> dict[str, Any]:
    pl: dict[str, Any] = {
        "policy_id": "dp3_wave2_canary",
        "policy_version": "v1_0_0",
        "policy_sha256": VALID_SHA256,
        "proposal_id": proposal_id,
        "action_space": space,
        "ood_energy_threshold": 5.0,
    }
    if session_id is not None:
        pl["session_id"] = session_id
    if space == "joint":
        pl["active_joints"] = 6
        pl["samples"] = [
            [[0.00, 0.40, 0.10, 0.0, 0.50, 0.0, 0, 0, 0, 0, 0] for _ in range(4)],
            [[0.02, 0.40, 0.10, 0.0, 0.50, 0.0, 0, 0, 0, 0, 0] for _ in range(4)],
            [[0.04, 0.40, 0.10, 0.0, 0.50, 0.0, 0, 0, 0, 0, 0] for _ in range(4)],
            [[0.06, 0.40, 0.10, 0.0, 0.50, 0.0, 0, 0, 0, 0, 0] for _ in range(4)],
        ]
        # ID eval stays inside sample cluster (ES ~ 0.015 << 5.0); OOD eval shifted by +5.0 rad across 6 joints (ES ~ 12.2 >> 5.0)
        shift = 5.0 if ood else 0.03
        pl["eval_chunk"] = [[shift, 0.40 + (shift if ood else 0.0), 0.10 + (shift if ood else 0.0),
                             (shift if ood else 0.0), 0.50 + (shift if ood else 0.0), (shift if ood else 0.0)]
                            for _ in range(4)]
    else:
        pl["position_unit"] = "mm"
        pl["rotation_weight"] = 1.0
        pl["samples"] = [
            [[1, 0, 0, 500.0 + 2.0 * i, 0, 1, 0, 10.0, 0, 0, 1, 220.0, 0, 0, 0, 1] for _ in range(4)]
            for i in range(4)
        ]
        x_eval = 9500.0 if ood else 503.0  # 9.0 m shift -> ES ~ 9.0 >> 5.0 vs ~0.002 m << 5.0
        pl["eval_chunk"] = [[1, 0, 0, x_eval, 0, 1, 0, 10.0, 0, 0, 1, 220.0, 0, 0, 0, 1] for _ in range(4)]
    return pl


def _submit_policy_synced(ctrl_req: zmq.Socket, perc_req: zmq.Socket, payload: dict[str, Any], cid: str) -> None:
    """Submit policy chunk to perception daemon while keeping controller D1 <= 1 ms dense (no Windows 15.6 ms timer stall)."""
    started = threading.Event()
    done = threading.Event()
    cancel = threading.Event()
    worker_err: list[BaseException] = []

    def _perc_worker() -> None:
        try:
            before = _send_perc(perc_req, "GET_CANARY_SHADOW_STATE", f"{cid}-st0")["payload"]["completed_count"]
            if not started.wait(timeout=3.0):
                raise AssertionError(f"Controller sync pinger did not start for {cid}")
            if cancel.is_set():
                return
            ack = _send_perc(perc_req, "SUBMIT_SHADOW_POLICY_CHUNK", cid, payload)
            assert ack["type"] == "SHADOW_POLICY_CHUNK_ACCEPTED", ack
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline and not cancel.is_set():
                cur = _send_perc(perc_req, "GET_CANARY_SHADOW_STATE", f"{cid}-st")["payload"]["completed_count"]
                if cur >= before + 1:
                    return
                time.sleep(0.001)
            if not cancel.is_set():
                raise AssertionError(f"Shadow policy job {cid} did not complete within 3s")
        except BaseException as exc:
            worker_err.append(exc)
        finally:
            done.set()

    timer_boosted = False
    if sys.platform == "win32":
        try:
            timer_boosted = (ctypes.windll.winmm.timeBeginPeriod(1) == 0)
        except Exception:
            timer_boosted = False

    worker = threading.Thread(target=_perc_worker, daemon=True)
    worker_started = False
    try:
        worker.start()
        worker_started = True
        assert _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{cid}-b0")["type"] == "VLA_STREAM_STATE"
        started.set()
        ping_idx = 0
        # Tight-loop ctrl RPCs while perc works so ControllerDaemonHost::RunCoordinatorLoop never hits
        # PollOnce(1) timeout (which on Windows sleeps ~15.6 ms and skips the 0.5 ms D1 backfill).
        while not done.is_set():
            assert _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{cid}-p{ping_idx}")["type"] == "VLA_STREAM_STATE"
            ping_idx += 1
        tail_dl = time.perf_counter() + 0.0025
        tail_idx = 0
        while time.perf_counter() < tail_dl:
            assert _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{cid}-t{tail_idx}")["type"] == "VLA_STREAM_STATE"
            tail_idx += 1
        assert _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{cid}-b1")["type"] == "VLA_STREAM_STATE"
    finally:
        cancel.set()
        started.set()
        if worker_started:
            worker.join(timeout=6.5)
        if timer_boosted:
            try:
                ctypes.windll.winmm.timeEndPeriod(1)
            except Exception:
                pass
    if worker_err:
        raise worker_err[0]


def _spawn_perception_daemon(base: Path, name: str = "perc") -> _LiveDaemon:
    exe = _resolve_perception_daemon_exe()
    d = _LiveDaemon(
        [
            str(exe),
            "--rep", "tcp://127.0.0.1:0",
            "--data-dir", str(base / f"{name}_data"),
            "--ready-file", str(base / f"{name}_ready.json"),
            "--stop-file", str(base / f"{name}_stop"),
            "--max-runtime-ms", "60000",
        ],
        base / f"{name}_ready.json",
        base / f"{name}_stop",
        base / "logs",
        name,
    )
    d.start()
    return d


def _spawn_controller_daemon(
    base: Path,
    session_id: str,
    perc_rep_ep: str,
    *,
    name: str = "ctrl",
    sim_pin_dir: Path | None = None,
) -> tuple[_LiveDaemon, Path]:
    exe = _resolve_controller_daemon_exe()
    pkgs = base / f"{name}_pkgs"
    jobs = base / f"{name}_jobs"
    tools = base / f"{name}_tools"
    data_root = base / f"{name}_data"
    for p in (pkgs, jobs, tools, data_root):
        p.mkdir(parents=True, exist_ok=True)
    shutil.copy2(_resolve_robot_fixture_yaml(), pkgs / "r6.yaml")
    pin_dir = sim_pin_dir if sim_pin_dir is not None else (base / f"{name}_pins")
    pin_dir.mkdir(parents=True, exist_ok=True)
    # Deterministic simulation disk probe (50% healthy usage) so host C: disk fullness never triggers D1 shedding.
    (pin_dir / "sim_disk_probe").write_text("1000000000000 500000000000\n", encoding="utf-8")
    cmd = [
        str(exe),
        "--rep", "tcp://127.0.0.1:0",
        "--pub", "tcp://127.0.0.1:0",
        "--packages-dir", str(pkgs),
        "--jobs-dir", str(jobs),
        "--tools-dir", str(tools),
        "--data-root", str(data_root),
        "--session-id", session_id,
        "--operator-id", "op_w2",
        "--initial-model", "r6",
        "--ready-file", str(base / f"{name}_ready.json"),
        "--stop-file", str(base / f"{name}_stop"),
        "--sim-pin-dir", str(pin_dir),
        "--d1-decimation-stride", "1",
        "--cycle-sleep-us", "1000",
        "--max-runtime-ms", "60000",
    ]
    env = os.environ.copy()
    env["ROBOTCONTROLLER_PERCEPTION_REP"] = perc_rep_ep
    d = _LiveDaemon(cmd, base / f"{name}_ready.json", base / f"{name}_stop", base / "logs", name, env=env)
    d.start()
    return d, data_root / "sessions" / session_id


def _home_and_balance_accepts_to_auto(ctrl_req: zmq.Socket, n_accepts: int = 9) -> None:
    """Home robot, calibrate wp_w2 around live TCP, run real 2-daemon SCAN_START + accept so intervention_rate <= 0.20, switch to AUTO."""
    assert _send_ctrl(ctrl_req, "START_HOMING", "hm0")["type"] == "HOMING_STATE"
    dl = time.monotonic() + 5.0
    while time.monotonic() < dl:
        st = _send_ctrl(ctrl_req, "GET_STATUS", "hm-st")["payload"]
        if st.get("is_homed") is True and st.get("runner_state") == "IDLE":
            break
        time.sleep(0.01)
    else:
        raise AssertionError("Timed out waiting for homing completion")

    if n_accepts > 0:
        assert _send_ctrl(ctrl_req, "START_BASE_CALIBRATION", "bc0", {"frame_id": "wp_w2"})["type"] == "BASE_CALIBRATION_STARTED"
        p0_rep = _send_ctrl(ctrl_req, "RECORD_BASE_POINT", "bc1")
        assert p0_rep["type"] == "BASE_POINT_RECORDED", p0_rep
        pt0 = p0_rep["payload"]["point_base_mm"]
        assert _send_ctrl(ctrl_req, "RECORD_BASE_POINT", "bc2", {"point_base_mm": [pt0[0] + 50.0, pt0[1], pt0[2]]})["type"] == "BASE_POINT_RECORDED"
        assert _send_ctrl(ctrl_req, "RECORD_BASE_POINT", "bc3", {"point_base_mm": [pt0[0], pt0[1] + 50.0, pt0[2]]})["type"] == "BASE_POINT_RECORDED"
        assert _send_ctrl(ctrl_req, "FINISH_BASE_CALIBRATION", "bc4")["type"] == "BASE_CALIBRATION_FINISHED"
        assert _send_ctrl(ctrl_req, "SET_WELD_RECIPE", "rc0", {
            "recipe_id": "w2_ref", "wire_feed_mm_min": 6000.0, "voltage_v": 21.0,
            "current_a": 180.0, "travel_speed_mm_s": 80.0, "preflow_ms": 2.0, "postflow_ms": 2.0,
        })["type"] == "WELD_RECIPE_ACK"
        for k in range(n_accepts):
            sc = _send_ctrl(ctrl_req, "SCAN_START", f"sc-{k}", {"workpiece_frame_id": "wp_w2", "seam_length_mm": 24.0})
            assert sc["type"] == "SCAN_PROPOSAL_READY", sc
            pid = sc["payload"]["proposal_id"]
            rv = _send_ctrl(ctrl_req, "REVIEW_SEAM_PROPOSAL", f"rv-{k}", {"proposal_id": pid, "decision": "accept"})
            assert rv["type"] == "SEAM_PROPOSAL_REVIEWED", rv

    assert _send_ctrl(ctrl_req, "SET_OPERATION_MODE", "mode-auto", {"mode": "AUTO"})["type"] == "OPERATION_MODE_CHANGED"


def _run_active_vla_session(
    base: Path,
    session_id: str,
    perc_rep_ep: str,
    perc_req: zmq.Socket,
    zctx: zmq.Context,
    *,
    name: str,
    branch: str = "BRANCH_5B",
    ood_policy: bool = False,
    lan_drop: bool = False,
    estop_fault: bool = False,
    n_accepts: int = 9,
    enable_contact_wall: bool = False,
    contact_wall_preset: str = "HARD_STEEL",
    wall_offset_z_mm: float = -0.10,
    fz_des_n: float = 0.0,
) -> tuple[Path, dict[str, Any]]:
    pin_dir = base / f"{name}_pins"
    ctrl: _LiveDaemon | None = None
    sess_dir: Path | None = None
    ctrl_req: zmq.Socket | None = None
    sub: zmq.Socket | None = None
    push: zmq.Socket | None = None
    final_state: dict[str, Any] = {}
    body_exc = False
    try:
        ctrl, sess_dir = _spawn_controller_daemon(base, session_id, perc_rep_ep, name=name, sim_pin_dir=pin_dir)
        ctrl_req = zctx.socket(zmq.REQ)
        ctrl_req.setsockopt(zmq.LINGER, 0)
        ctrl_req.setsockopt(zmq.RCVTIMEO, 5000)
        ctrl_req.setsockopt(zmq.SNDTIMEO, 5000)
        ctrl_req.connect(ctrl.ready["rep_endpoint"])
        sub = zctx.socket(zmq.SUB)
        push = zctx.socket(zmq.PUSH)
        for s in (sub, push):
            s.setsockopt(zmq.LINGER, 0)
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        push.setsockopt(zmq.SNDTIMEO, 3000)

        _home_and_balance_accepts_to_auto(ctrl_req, n_accepts=n_accepts)
        arm_pl: dict[str, Any] = {
            "lane": "ACTIVE_LEAF_SKILL",
            "branch": branch,
            "operator_confirmed": True,
            "weld_arc_locked_off": True,
            "trusted_authority_cap_pct": 80,
            "max_lease_ms": 350,
            "max_silence_ms": 250,
            "max_obs_age_ms": 400,
            "enable_contact_wall": enable_contact_wall,
        }
        if enable_contact_wall:
            arm_pl["contact_wall_preset"] = contact_wall_preset
            arm_pl["wall_offset_z_mm"] = wall_offset_z_mm
        arm = _send_ctrl(ctrl_req, "ARM_VLA_STREAM", f"{name}-arm", arm_pl)
        assert arm["type"] == "VLA_STREAM_ARMED", arm
        ep = int(arm["payload"]["session_epoch"])
        sub.connect(arm["payload"]["vla_pub_endpoint"])
        push.connect(arm["payload"]["vla_pull_endpoint"])

        if enable_contact_wall and wall_offset_z_mm > 1.0:
            # Immediate contact-wall overload (> 300 N) -> fail-closed STOP 2 -> IDLE with FT_STATUS_OVERLOAD in force_d2.jsonl
            dl = time.monotonic() + 4.0
            while time.monotonic() < dl:
                final_state = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{name}-ovl")["payload"]
                if final_state.get("runner_state") == "IDLE":
                    break
                time.sleep(0.01)
            assert final_state.get("runner_state") == "IDLE", final_state
            assert final_state.get("last_reject_reason") == "FT_FAULT_OR_OVERLOAD", final_state
            assert final_state.get("reject_ticks") == 0, final_state
        else:
            obs0 = _recv_latest_obs(sub, expected_epoch=ep)
            q_start = list(obs0["q11"])

            # Send policy chunk early so downstream frames carry its OOD score (and skew < 1 ms)
            if not estop_fault:
                pol_pl = _make_policy_payload(f"pol_{name}_1", session_id, ood=ood_policy, space="joint")
                _submit_policy_synced(ctrl_req, perc_req, pol_pl, f"{name}-pol1")

            # Stream valid 20,608 B VlaChunkPacketV1 chunks creating genuine non-No-Op joint motion
            min_chunks = 26 if ood_policy else (20 if not estop_fault else 4)
            max_chunks = 4 if estop_fault else 60
            pol2_cid = min_chunks // 2
            obs_last = obs0
            last_cid = 0
            use_w = enable_contact_wall and fz_des_n > 0.0
            for cid in range(1, max_chunks + 1):
                obs = _recv_latest_obs(sub, expected_epoch=ep)
                obs_last = obs
                q_cur = list(obs["q11"])
                q_ref = ([q_cur[0]] + list(q_start[1:])) if use_w else q_cur
                pkt = _pack_vla_chunk(
                    ep, cid, int(obs["obs_ts_ns"]), q_ref, 0.006, authority_pct=80, lease_ns=350_000_000,
                    with_wrench=use_w, fz_des_n=fz_des_n, force_axis_mask=0x04, wrench_frame=1,
                )
                push.send(pkt)
                last_cid = cid
                if estop_fault and cid == 3:
                    (pin_dir / "estop_assert").write_text("1\n", encoding="utf-8")
                    break
                # Second synced SE(3) policy submission while actively streaming so lease never expires before DISARM
                if not estop_fault and not lan_drop and cid == pol2_cid:
                    pol_pl2 = _make_policy_payload(f"pol_{name}_2", session_id, ood=ood_policy, space="se3")
                    _submit_policy_synced(ctrl_req, perc_req, pol_pl2, f"{name}-pol2")
                    continue
                time.sleep(0.020)
                if not estop_fault and cid >= min_chunks and abs(obs_last["q11"][0] - q_start[0]) > 0.015:
                    break

            if estop_fault:
                dl = time.monotonic() + 3.0
                while time.monotonic() < dl:
                    final_state = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{name}-ef")["payload"]
                    if final_state.get("runner_state") == "FAULT_LATCHED":
                        break
                    time.sleep(0.01)
                assert final_state.get("runner_state") == "FAULT_LATCHED", final_state
            elif lan_drop:
                assert abs(obs_last["q11"][0] - q_start[0]) > 0.01, (q_start[0], obs_last["q11"][0])
                # Stop sending chunks -> fail-closed LEASE_EXPIRED -> STOP 2 -> STANDSTILL -> IDLE (0 Shield reject)
                dl = time.monotonic() + 4.0
                while time.monotonic() < dl:
                    final_state = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{name}-drop")["payload"]
                    if final_state.get("runner_state") == "IDLE":
                        break
                    time.sleep(0.015)
                assert final_state.get("runner_state") == "IDLE", final_state
                assert final_state.get("phase") == "STANDSTILL", final_state
                assert final_state.get("last_reject_reason") == "LEASE_EXPIRED", final_state
                assert final_state.get("accepted_chunks", 0) >= 3, final_state
                assert final_state.get("reject_ticks") == 0, final_state
            else:
                st_mid = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{name}-mid")["payload"]
                assert st_mid.get("accepted_chunks", 0) >= 3, st_mid
                assert st_mid.get("reject_ticks", -1) == 0, st_mid
                assert st_mid.get("last_reject_reason") == "NONE", st_mid
                obs_end = _recv_latest_obs(sub, expected_epoch=ep)
                assert abs(obs_end["q11"][0] - q_start[0]) > 0.01, (q_start[0], obs_end["q11"][0])

                # Refresh chunk lease immediately before DISARM_VLA_STREAM so clean stop is guaranteed from DISARM
                q_end_ref = ([float(obs_end["q11"][0])] + list(q_start[1:])) if use_w else list(obs_end["q11"])
                pkt_final = _pack_vla_chunk(
                    ep, last_cid + 1, int(obs_end["obs_ts_ns"]), q_end_ref,
                    0.006, authority_pct=80, lease_ns=350_000_000,
                    with_wrench=use_w, fz_des_n=fz_des_n, force_axis_mask=0x04, wrench_frame=1,
                )
                push.send(pkt_final)

                dis = _send_ctrl(ctrl_req, "DISARM_VLA_STREAM", f"{name}-dis")
                assert dis["type"] == "VLA_STREAM_DISARMED", dis
                dl = time.monotonic() + 4.0
                while time.monotonic() < dl:
                    final_state = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", f"{name}-idle")["payload"]
                    if final_state.get("runner_state") == "IDLE":
                        break
                    time.sleep(0.01)
                assert final_state.get("runner_state") == "IDLE", final_state
                assert final_state.get("phase") == "STANDSTILL", final_state
                assert final_state.get("last_reject_reason") == "NONE", final_state
                assert final_state.get("last_stop_reason") == "ipc_vla_disarm", final_state
                assert final_state.get("reject_ticks") == 0, final_state
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((push, sub, ctrl_req), None, (ctrl,), body_exc)
    assert sess_dir is not None
    assert ctrl is not None and ctrl.proc is None and ctrl._out_fh is None and ctrl._err_fh is None
    return sess_dir, final_state


def test_live_shadow_canary_isolation_and_d9_energy_score(tmp_path: Path) -> None:
    """E2E #1: Live SHADOW_CANARY 0-write SHM / 0-motion isolation + D9 Energy Score (ID & OOD, Joint & SE(3))."""
    sid = "sess_w2_shadow_iso"
    perc: _LiveDaemon | None = None
    ctrl: _LiveDaemon | None = None
    zctx: zmq.Context | None = None
    ctrl_req: zmq.Socket | None = None
    perc_req: zmq.Socket | None = None
    sub: zmq.Socket | None = None
    push: zmq.Socket | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc1")
        ctrl, _ = _spawn_controller_daemon(tmp_path, sid, perc.ready["rep_endpoint"], name="ctrl1")
        zctx = zmq.Context()
        ctrl_req = zctx.socket(zmq.REQ)
        perc_req = zctx.socket(zmq.REQ)
        sub = zctx.socket(zmq.SUB)
        push = zctx.socket(zmq.PUSH)
        for s in (ctrl_req, perc_req, sub, push):
            s.setsockopt(zmq.LINGER, 0)
        for s in (ctrl_req, perc_req):
            s.setsockopt(zmq.RCVTIMEO, 5000)
            s.setsockopt(zmq.SNDTIMEO, 5000)
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        push.setsockopt(zmq.SNDTIMEO, 3000)
        ctrl_req.connect(ctrl.ready["rep_endpoint"])
        perc_req.connect(perc.ready["rep_endpoint"])

        arm = _send_ctrl(ctrl_req, "ARM_VLA_STREAM", "sh-arm", {
            "lane": "SHADOW_CANARY", "weld_arc_locked_off": True, "trusted_authority_cap_pct": 80,
        })
        assert arm["type"] == "VLA_STREAM_ARMED", arm
        ep = int(arm["payload"]["session_epoch"])
        sub.connect(arm["payload"]["vla_pub_endpoint"])
        push.connect(arm["payload"]["vla_pull_endpoint"])

        obs0 = _recv_latest_obs(sub, expected_epoch=ep)
        q_before = list(obs0["q11"])

        # Push malformed wrong-size + multipart frames AND valid 20,608 B VlaChunkPacketV1 in SHADOW_CANARY
        for _ in range(3):
            push.send(b"X" * 128)
        for _ in range(2):
            push.send_multipart([b"partA", b"partB"])
        for cid in range(1, 7):
            pkt = _pack_vla_chunk(ep, cid, int(obs0["obs_ts_ns"]), q_before, 0.005, authority_pct=80)
            push.send(pkt)

        # In parallel send both ID (low ES) and OOD (high ES) policy chunks to robotperception_daemon
        _submit_policy_synced(ctrl_req, perc_req, _make_policy_payload("sh_id_j", sid, ood=False, space="joint"), "sh-p1")
        _submit_policy_synced(ctrl_req, perc_req, _make_policy_payload("sh_ood_j", sid, ood=True, space="joint"), "sh-p2")
        _submit_policy_synced(ctrl_req, perc_req, _make_policy_payload("sh_ood_se3", sid, ood=True, space="se3"), "sh-p3")

        dl = time.monotonic() + 3.0
        st: dict[str, Any] = {}
        while time.monotonic() < dl:
            st = _send_ctrl(ctrl_req, "GET_VLA_STREAM_STATE", "sh-st")["payload"]
            if st.get("malformed_lan_frames", 0) >= 5 and st.get("blocked_shadow_writes", 0) >= 6:
                break
            time.sleep(0.01)
        assert st["malformed_lan_frames"] == 5
        assert st["blocked_shadow_writes"] == 6
        assert st["pushed_chunks"] == 0
        assert st["runner_state"] == "IDLE"
        obs1 = _recv_latest_obs(sub, expected_epoch=ep)
        assert obs1["q11"] == q_before  # 0-motion verified!
        assert _send_ctrl(ctrl_req, "DISARM_VLA_STREAM", "sh-dis")["type"] == "VLA_STREAM_DISARMED"
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((push, sub, perc_req, ctrl_req), zctx, (ctrl, perc), body_exc)
    assert ctrl is not None and ctrl.proc is None and ctrl._out_fh is None and ctrl._err_fh is None
    assert perc is not None and perc.proc is None and perc._out_fh is None and perc._err_fh is None

    d9_path = tmp_path / "perc1_data" / "ai_predictions.jsonl"
    assert d9_path.is_file()
    rows = [json.loads(ln) for ln in d9_path.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(rows) == 3
    prev_ts = 0
    by_pid: dict[str, dict[str, Any]] = {}
    for r in rows:
        assert r["schema_version"] == "ai-d9/0.1"
        assert r["role"] == "shadow_canary"
        assert r["session_id"] == sid
        assert r["policy_id"] == "dp3_wave2_canary"
        assert r["policy_version"] == "v1_0_0"
        assert r["policy_sha256"] == VALID_SHA256
        assert r["canary_status"] == "OK"
        assert r["ts_ns"] > prev_ts
        prev_ts = r["ts_ns"]
        by_pid[r["proposal_id"]] = r
    assert by_pid["sh_id_j"]["ood_energy_score"] <= 5.0 and by_pid["sh_id_j"]["ood_triggered"] is False
    assert by_pid["sh_ood_j"]["ood_energy_score"] > 5.0 and by_pid["sh_ood_j"]["ood_triggered"] is True
    assert by_pid["sh_ood_se3"]["ood_energy_score"] > 5.0 and by_pid["sh_ood_se3"]["ood_triggered"] is True


def test_live_active_vla_clean_session_to_lerobot_v3_gate_pass(tmp_path: Path) -> None:
    """E2E #2: Clean live ACTIVE_LEAF_SKILL VLA stream + ID D9 Energy Score -> dataset_builder + LeRobot v3.0 Gate 100% PASS."""
    sid = _pick_train_session_id("sess_w2_clean", 0)
    assert assign_deterministic_split(sid) == "train"
    perc: _LiveDaemon | None = None
    zctx: zmq.Context | None = None
    perc_req: zmq.Socket | None = None
    sess_dir: Path | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc2")
        zctx = zmq.Context()
        perc_req = zctx.socket(zmq.REQ)
        perc_req.setsockopt(zmq.LINGER, 0)
        perc_req.setsockopt(zmq.RCVTIMEO, 5000)
        perc_req.setsockopt(zmq.SNDTIMEO, 5000)
        perc_req.connect(perc.ready["rep_endpoint"])
        sess_dir, _ = _run_active_vla_session(
            tmp_path, sid, perc.ready["rep_endpoint"], perc_req, zctx, name="clean0", ood_policy=False,
        )
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((perc_req,), zctx, (perc,), body_exc)
    assert sess_dir is not None
    assert perc is not None and perc.proc is None and perc._out_fh is None and perc._err_fh is None

    # Zero D10 safety events in clean session
    d10_lines = [ln for ln in (sess_dir / "safety_events.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(d10_lines) == 0
    perc_d9 = tmp_path / "perc2_data" / "ai_predictions.jsonl"
    assert perc_d9.is_file()

    # 1. Flywheel dataset_builder.py strict < 1 ms sync verification
    fw_out = tmp_path / "flywheel_clean"
    manifest = build_flywheel_dataset([sess_dir], fw_out, d9_paths=[perc_d9], max_sync_skew_ns=1_000_000)
    assert manifest["schema_version"] == "dataset-manifest/0.1"
    assert manifest["max_observed_sync_skew_ns"] < 1_000_000
    assert manifest["row_counts"]["ai_predictions"] >= 2
    fw_d9 = pq.read_table(fw_out / "ai_predictions.parquet", use_threads=False).to_pylist()
    pol_rows = [r for r in fw_d9 if r["role"] == "shadow_canary" and r["model"] == "dp3_wave2_canary"]
    assert len(pol_rows) == 2
    assert all(0.0 < r["ood_energy_score"] <= 5.0 and r["session_id"] == sid for r in pol_rows)

    # 2. LeRobotDataset v3.0 converter + evaluate_lerobot_dataset_gate (DEFAULT thresholds -> 100% PASS!)
    lr_out = tmp_path / "lerobot_clean"
    prov = export_lerobot_v3_dataset(
        [sess_dir], lr_out, action_mode="absolute", d9_paths=[perc_d9], max_sync_skew_ns=1_000_000,
    )
    assert prov["schema_version"] == "lerobot-v3-provenance/0.1"
    gate = evaluate_lerobot_dataset_gate(lr_out, tmp_path / "gate_clean.json")
    assert gate["dataset_gate_passed"] is True, gate
    assert gate["train_episodes"] >= 1
    assert gate["quarantine_ratio"] == 0.0
    assert gate["ood_trigger_rate"] == 0.0
    assert 0.0 < gate["ood_max_energy_score"] <= 5.0
    data_tbl = pq.read_table(lr_out / "data/chunk-000/file-000.parquet", use_threads=False)
    assert not any(data_tbl["is_ood_trigger"].to_pylist())


def test_live_lan_drop_stop2_ood_detection_and_fault_quarantine_isolation(tmp_path: Path) -> None:
    """E2E #3: Fail-closed LAN Drop STOP 2, OOD Energy Score gate detection, and 4-clean + 1-D10-fault quarantine isolation."""
    perc: _LiveDaemon | None = None
    zctx: zmq.Context | None = None
    perc_req: zmq.Socket | None = None
    ood_sess_dir: Path | None = None
    fault_sess_dir: Path | None = None
    clean_dirs: list[Path] = []
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc3")
        zctx = zmq.Context()
        perc_req = zctx.socket(zmq.REQ)
        perc_req.setsockopt(zmq.LINGER, 0)
        perc_req.setsockopt(zmq.RCVTIMEO, 5000)
        perc_req.setsockopt(zmq.SNDTIMEO, 5000)
        perc_req.connect(perc.ready["rep_endpoint"])

        # (a) + (b) Live LAN Drop STOP 2 + OOD SUBMIT_SHADOW_POLICY_CHUNK (> 5.0)
        sid_ood = _pick_train_session_id("sess_w2_drop_ood", 0)
        ood_sess_dir, _ = _run_active_vla_session(
            tmp_path, sid_ood, perc.ready["rep_endpoint"], perc_req, zctx,
            name="drop_ood", branch="BRANCH_5A", ood_policy=True, lan_drop=True, n_accepts=9,
        )

        # (c) 4 clean "train" live sessions (covering both BRANCH_5A and BRANCH_5B) + 1 live E-stop D10 fault session
        for i in range(4):
            sid_c = _pick_train_session_id("sess_w2_mix_clean", i)
            sdir_c, _ = _run_active_vla_session(
                tmp_path, sid_c, perc.ready["rep_endpoint"], perc_req, zctx,
                name=f"mix_c{i}", branch=("BRANCH_5A" if i % 2 == 0 else "BRANCH_5B"), ood_policy=False, n_accepts=9,
            )
            clean_dirs.append(sdir_c)
        sid_fault = _pick_train_session_id("sess_w2_fault_d10", 0)
        fault_sess_dir, _ = _run_active_vla_session(
            tmp_path, sid_fault, perc.ready["rep_endpoint"], perc_req, zctx,
            name="mix_fault", estop_fault=True, n_accepts=9,
        )
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((perc_req,), zctx, (perc,), body_exc)
    assert ood_sess_dir is not None and fault_sess_dir is not None
    assert perc is not None and perc.proc is None and perc._out_fh is None and perc._err_fh is None

    perc_d9 = tmp_path / "perc3_data" / "ai_predictions.jsonl"
    assert perc_d9.is_file()

    # Verify (b) OOD session triggers is_ood_trigger == True & fails OOD gate cleanly
    lr_ood = tmp_path / "lerobot_ood"
    export_lerobot_v3_dataset([ood_sess_dir], lr_ood, action_mode="absolute", d9_paths=[perc_d9], max_sync_skew_ns=1_000_000)
    ood_tbl = pq.read_table(lr_ood / "data/chunk-000/file-000.parquet", use_threads=False)
    assert any(ood_tbl["is_ood_trigger"].to_pylist())
    ood_gate = evaluate_lerobot_dataset_gate(lr_ood, tmp_path / "gate_ood.json")
    assert ood_gate["ood_max_energy_score"] > 5.0
    assert ood_gate["ood_trigger_rate"] > 0.30
    assert "ood_trigger_rate_exceeded" in ood_gate["failure_reasons"]
    assert ood_gate["dataset_gate_passed"] is False

    # Verify fault session genuinely emitted D10 safety_events.jsonl
    d10_fault = [ln for ln in (fault_sess_dir / "safety_events.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(d10_fault) >= 1

    # Verify (c) 4 clean "train" + 1 real D10 fault -> quarantine_safety isolated from splits.train & meta/stats.json, ratio 0.20 <= 0.25 PASS!
    lr_mix = tmp_path / "lerobot_mix"
    export_lerobot_v3_dataset(
        clean_dirs + [fault_sess_dir], lr_mix, action_mode="absolute", d9_paths=[perc_d9], max_sync_skew_ns=1_000_000,
    )
    info = json.loads((lr_mix / "meta/info.json").read_text(encoding="utf-8"))
    stats = json.loads((lr_mix / "meta/stats.json").read_text(encoding="utf-8"))
    ep_tbl = pq.read_table(lr_mix / "meta/episodes/chunk-000/file-000.parquet", use_threads=False)
    ep_rows = ep_tbl.to_pylist()
    assert len(ep_rows) == 5
    clean_frame_sum = sum(r["length"] for r in ep_rows if r["episode_tier"] == "clean")
    quar_rows = [r for r in ep_rows if r["episode_tier"] == "quarantine_safety"]
    assert len(quar_rows) == 1
    assert quar_rows[0]["session_id"] == sid_fault
    assert quar_rows[0]["split"] == "quarantine"
    assert info["splits"]["train"] == "0:4"
    assert info["splits"]["quarantine"] == "4:5"
    assert stats["observation.state"]["count"] == [clean_frame_sum]

    mix_gate = evaluate_lerobot_dataset_gate(lr_mix, tmp_path / "gate_mix.json")
    assert mix_gate["dataset_gate_passed"] is True, mix_gate
    assert mix_gate["total_episodes"] == 5
    assert mix_gate["train_episodes"] == 4
    assert mix_gate["quarantined_episodes"] == 1
    assert mix_gate["quarantine_ratio"] == 0.2
    assert mix_gate["quarantine_isolation_valid"] is True


def test_live_daemon_cleanup_zero_leaks_on_startup_and_teardown_errors(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Unit proof (MAJOR-1): 0 leaked processes and 0 leaked file handles across all startup/teardown failure paths."""
    spawned: list[subprocess.Popen[Any]] = []
    daemons_created: list[_LiveDaemon] = []
    ctxs_created: list[zmq.Context] = []
    orig_popen = subprocess.Popen

    def _track_popen(*args: Any, **kwargs: Any) -> subprocess.Popen[Any]:
        p = orig_popen(*args, **kwargs)
        spawned.append(p)
        return p

    monkeypatch.setattr(subprocess, "Popen", _track_popen)
    logs = tmp_path / "logs"

    def _assert_unlocked(path: Path) -> None:
        # On Windows NTFS, rename() fails with PermissionError if any parent or child handle remains open.
        renamed = path.with_suffix(path.suffix + ".closed")
        path.rename(renamed)
        assert renamed.is_file()

    def _make_daemon(*args: Any, **kwargs: Any) -> _LiveDaemon:
        d = _LiveDaemon(*args, **kwargs)
        daemons_created.append(d)
        return d

    # Atomic staged write helper used by Python stub processes (matches C++ WriteReadyStaged).
    atomic_write_snippet = (
        "def _aw(p, txt): "
        "t = p.with_name(p.name + '.tmp'); t.write_text(txt, encoding='utf-8'); os.replace(t, p)\n"
    )

    try:
        # 1. Second log open fails (stderr path is an existing directory) -> first stdout handle closed cleanly
        logs.mkdir(parents=True, exist_ok=True)
        (logs / "errdir.stderr.log").mkdir()
        d_err = _make_daemon([sys.executable, "-c", "pass"], tmp_path / "r0.json", tmp_path / "s0", logs, "errdir")
        with pytest.raises(OSError):
            d_err.start(timeout_s=1.0)
        assert d_err.proc is None and d_err._out_fh is None and d_err._err_fh is None
        _assert_unlocked(d_err._stdout_path)

        # 2. Popen fails (missing executable) -> both log handles closed cleanly
        d_noexe = _make_daemon([str(tmp_path / "missing_daemon_xyz.exe")], tmp_path / "r1.json", tmp_path / "s1", logs, "noexe")
        with pytest.raises(OSError):
            d_noexe.start(timeout_s=1.0)
        assert d_noexe.proc is None and d_noexe._out_fh is None and d_noexe._err_fh is None
        _assert_unlocked(d_noexe._stdout_path)
        _assert_unlocked(d_noexe._stderr_path)

        # 3a. Child writes corrupt ready JSON while staying alive -> start() kills/reaps child & closes logs
        corrupt_ready = tmp_path / "corrupt_ready.json"
        corrupt_code = (
            "import os, pathlib, sys, time\n"
            + atomic_write_snippet
            + "_aw(pathlib.Path(sys.argv[1]), '{bad json'); time.sleep(30.0)"
        )
        d_badjson = _make_daemon([sys.executable, "-c", corrupt_code, str(corrupt_ready)], corrupt_ready, tmp_path / "s2", logs, "badjson")
        with pytest.raises(json.JSONDecodeError):
            d_badjson.start(timeout_s=1.0)
        assert d_badjson.proc is None and d_badjson._out_fh is None and d_badjson._err_fh is None
        assert spawned[-1].poll() is not None
        _assert_unlocked(d_badjson._stdout_path)
        _assert_unlocked(d_badjson._stderr_path)

        # 3b. Child writes valid non-object ready JSON ('[]') -> start() fails closed, kills/reaps child & closes logs
        nondict_ready = tmp_path / "nondict_ready.json"
        nondict_code = (
            "import os, pathlib, sys, time\n"
            + atomic_write_snippet
            + "_aw(pathlib.Path(sys.argv[1]), '[]'); time.sleep(30.0)"
        )
        d_nondict = _make_daemon([sys.executable, "-c", nondict_code, str(nondict_ready)], nondict_ready, tmp_path / "s2b", logs, "nondict")
        with pytest.raises(AssertionError, match="JSON object"):
            d_nondict.start(timeout_s=1.0)
        assert d_nondict.proc is None and d_nondict._out_fh is None and d_nondict._err_fh is None
        assert spawned[-1].poll() is not None
        _assert_unlocked(d_nondict._stdout_path)
        _assert_unlocked(d_nondict._stderr_path)

        # 4. Child hangs without writing ready_file -> start() times out, kills/reaps child & closes logs
        d_hang = _make_daemon([sys.executable, "-c", "import time; time.sleep(30.0)"], tmp_path / "never_ready.json", tmp_path / "s3", logs, "hang")
        with pytest.raises(AssertionError, match="timed out waiting for ready file"):
            d_hang.start(timeout_s=0.15)
        assert d_hang.proc is None and d_hang._out_fh is None and d_hang._err_fh is None
        assert spawned[-1].poll() is not None
        _assert_unlocked(d_hang._stdout_path)
        _assert_unlocked(d_hang._stderr_path)

        # 4b. Transient Windows NTFS PermissionError on ready_file retries and succeeds; persistent PermissionError fails closed with 0 leaks
        perm_ready = tmp_path / "perm_ready.json"
        perm_code = (
            "import json, os, pathlib, sys, time\n"
            + atomic_write_snippet
            + "_aw(pathlib.Path(sys.argv[1]), json.dumps({'ok': True})); time.sleep(30.0)"
        )
        orig_read_text = Path.read_text
        perm_calls = {"n": 0}

        def _transient_perm_read(self_p: Path, *args: Any, **kwargs: Any) -> str:
            if self_p == perm_ready and perm_calls["n"] == 0:
                perm_calls["n"] += 1
                raise PermissionError("simulated transient Windows NTFS share lock")
            return orig_read_text(self_p, *args, **kwargs)

        with monkeypatch.context() as mp:
            mp.setattr(Path, "read_text", _transient_perm_read)
            d_perm_ok = _make_daemon([sys.executable, "-c", perm_code, str(perm_ready)], perm_ready, tmp_path / "s4b1", logs, "perm_ok")
            assert d_perm_ok.start(timeout_s=5.0) == {"ok": True}
            assert perm_calls["n"] == 1
            d_perm_ok.stop(expect_ok=False, timeout_s=0.1)
            assert d_perm_ok.proc is None and spawned[-1].poll() is not None
            _assert_unlocked(d_perm_ok._stdout_path)

        perm_fail_ready = tmp_path / "perm_fail_ready.json"

        def _persistent_perm_read(self_p: Path, *args: Any, **kwargs: Any) -> str:
            if self_p == perm_fail_ready:
                raise PermissionError("simulated persistent NTFS permission denied")
            return orig_read_text(self_p, *args, **kwargs)

        with monkeypatch.context() as mp:
            mp.setattr(Path, "read_text", _persistent_perm_read)
            d_perm_fail = _make_daemon([sys.executable, "-c", perm_code, str(perm_fail_ready)], perm_fail_ready, tmp_path / "s4b2", logs, "perm_fail")
            with pytest.raises(PermissionError, match="persistent NTFS"):
                d_perm_fail.start(timeout_s=1.5)
            assert d_perm_fail.proc is None and d_perm_fail._out_fh is None and d_perm_fail._err_fh is None
            assert spawned[-1].poll() is not None
            _assert_unlocked(d_perm_fail._stdout_path)
            _assert_unlocked(d_perm_fail._stderr_path)

        # 5a. _teardown_resources(body_exc=False): first daemon fails stop(rc=7) -> second daemon STILL stopped before re-raise
        stub_code = (
            "import json, os, pathlib, sys, time\n"
            + atomic_write_snippet
            + "r, s, rc = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]), int(sys.argv[3])\n"
            + "_aw(r, json.dumps({'ok': True}))\n"
            + "dl = time.monotonic() + 30.0\n"
            + "while time.monotonic() < dl and not s.is_file(): time.sleep(0.01)\n"
            + "sys.exit(rc)"
        )
        d_fail = _make_daemon([sys.executable, "-c", stub_code, str(tmp_path / "r5a.json"), str(tmp_path / "s5a"), "7"],
                              tmp_path / "r5a.json", tmp_path / "s5a", logs, "stub_fail")
        d_ok = _make_daemon([sys.executable, "-c", stub_code, str(tmp_path / "r5b.json"), str(tmp_path / "s5b"), "0"],
                            tmp_path / "r5b.json", tmp_path / "s5b", logs, "stub_ok")
        d_fail.start(timeout_s=5.0)
        d_ok.start(timeout_s=5.0)
        p_fail, p_ok = spawned[-2], spawned[-1]
        zctx_a = zmq.Context()
        ctxs_created.append(zctx_a)
        sock_a = zctx_a.socket(zmq.REQ)
        with pytest.raises(AssertionError, match="rc=7"):
            _teardown_resources((sock_a,), zctx_a, (d_fail, d_ok), body_exc=False, stop_timeout_s=5.0)
        assert sock_a.closed and zctx_a.closed
        assert d_fail.proc is None and d_ok.proc is None
        assert p_fail.poll() == 7 and p_ok.poll() == 0
        _assert_unlocked(d_fail._stdout_path)
        _assert_unlocked(d_ok._stdout_path)

        # 5b. _teardown_resources(body_exc=True): hung daemon + clean daemon -> both reaped, original exception not masked
        ign_code = (
            "import json, os, pathlib, sys, time\n"
            + atomic_write_snippet
            + "_aw(pathlib.Path(sys.argv[1]), json.dumps({'ok': True})); time.sleep(30.0)"
        )
        d_ign = _make_daemon([sys.executable, "-c", ign_code, str(tmp_path / "r5c.json")],
                             tmp_path / "r5c.json", tmp_path / "s5c", logs, "stub_ign")
        d_ok2 = _make_daemon([sys.executable, "-c", stub_code, str(tmp_path / "r5d.json"), str(tmp_path / "s5d"), "0"],
                             tmp_path / "r5d.json", tmp_path / "s5d", logs, "stub_ok2")
        d_ign.start(timeout_s=5.0)
        d_ok2.start(timeout_s=5.0)
        p_ign, p_ok2 = spawned[-2], spawned[-1]
        zctx_b = zmq.Context()
        ctxs_created.append(zctx_b)
        sock_b = zctx_b.socket(zmq.SUB)
        _teardown_resources((sock_b, None), zctx_b, (d_ign, d_ok2), body_exc=True, stop_timeout_s=0.25)
        assert sock_b.closed and zctx_b.closed
        assert d_ign.proc is None and d_ok2.proc is None
        assert p_ign.poll() is not None and p_ok2.poll() == 0
        _assert_unlocked(d_ign._stdout_path)
        _assert_unlocked(d_ok2._stdout_path)

        # 5c. Regression: failing socket.close() + lingering unclosed PUSH socket on zctx MUST NOT deadlock teardown or leak daemon
        class _BadCloseSock:
            def close(self, linger: int | None = None) -> None:
                raise RuntimeError("simulated_close_failure")

        d_ling = _make_daemon([sys.executable, "-c", ign_code, str(tmp_path / "r5e.json")],
                              tmp_path / "r5e.json", tmp_path / "s5e", logs, "stub_ling")
        d_ling.start(timeout_s=5.0)
        p_ling = spawned[-1]
        zctx_c = zmq.Context()
        ctxs_created.append(zctx_c)
        unclosed_push = zctx_c.socket(zmq.PUSH)
        unclosed_push.connect("tcp://127.0.0.1:59999")
        unclosed_push.send(b"queued_frame")
        _teardown_resources((_BadCloseSock(),), zctx_c, (d_ling,), body_exc=True, stop_timeout_s=0.2)
        assert zctx_c.closed and unclosed_push.closed
        assert d_ling.proc is None and p_ling.poll() is not None
        _assert_unlocked(d_ling._stdout_path)
        _assert_unlocked(d_ling._stderr_path)

        # 5d. Regression: proc.kill() raising PermissionError (Windows terminate race) still reaps child & unlocks logs
        for exp_ok in (False, True):
            tag = "killrace_ok" if exp_ok else "killrace_no"
            d_kr = _make_daemon([sys.executable, "-c", ign_code, str(tmp_path / f"{tag}.json")],
                                tmp_path / f"{tag}.json", tmp_path / f"s_{tag}", logs, tag)
            d_kr.start(timeout_s=5.0)
            p_kr = spawned[-1]
            orig_kill = p_kr.kill

            def _flaky_kill(_orig=orig_kill) -> None:
                _orig()
                raise PermissionError("simulated WinError 5 on terminating process")

            p_kr.kill = _flaky_kill  # type: ignore[method-assign]
            if exp_ok:
                with pytest.raises(AssertionError, match="did not exit gracefully"):
                    d_kr.stop(expect_ok=True, timeout_s=0.1)
            else:
                d_kr.stop(expect_ok=False, timeout_s=0.1)
            assert d_kr.proc is None and d_kr._out_fh is None and d_kr._err_fh is None
            assert p_kr.poll() is not None
            _assert_unlocked(d_kr._stdout_path)
            _assert_unlocked(d_kr._stderr_path)

        # 5e. Regression: stop_file write OSError (path is directory) -> still kills/reaps child & unlocks logs
        bad_stop_dir = tmp_path / "stop_is_dir"
        bad_stop_dir.mkdir()
        d_sdir = _make_daemon([sys.executable, "-c", ign_code, str(tmp_path / "r5f.json")],
                              tmp_path / "r5f.json", bad_stop_dir, logs, "stop_dir_err")
        d_sdir.start(timeout_s=5.0)
        p_sdir = spawned[-1]
        d_sdir.stop(expect_ok=False, timeout_s=0.1)
        assert d_sdir.proc is None and d_sdir._out_fh is None and d_sdir._err_fh is None
        assert p_sdir.poll() is not None
        _assert_unlocked(d_sdir._stdout_path)
        _assert_unlocked(d_sdir._stderr_path)

        assert all(p.poll() is not None for p in spawned)
    finally:
        for ctx in ctxs_created:
            if not ctx.closed:
                try:
                    ctx.destroy(linger=0)
                except BaseException:
                    pass
        for d in daemons_created:
            try:
                d.stop(expect_ok=False, timeout_s=0.2)
            except BaseException:
                pass
        for p in spawned:
            if p.poll() is None:
                _LiveDaemon._force_kill_and_reap(p)


def test_live_active_vla_d1_d2_d9_contact_wall_to_lerobot_v3_gate_pass(tmp_path: Path) -> None:
    """E2E #5 (V6-U6C): Live 2-Daemon D1 + ContactWallBench D2 (FT_STATUS_VALID & FT_STATUS_OVERLOAD) + D9 -> LeRobotDataset v3.0."""
    sid_clean = _pick_train_session_id("sess_u6c_d2_clean", 0)
    sid_ovl = _pick_train_session_id("sess_u6c_d2_ovl", 0)
    perc: _LiveDaemon | None = None
    zctx: zmq.Context | None = None
    perc_req: zmq.Socket | None = None
    clean_dir: Path | None = None
    ovl_dir: Path | None = None
    body_exc = False
    try:
        perc = _spawn_perception_daemon(tmp_path, "perc_d2")
        zctx = zmq.Context()
        perc_req = zctx.socket(zmq.REQ)
        perc_req.setsockopt(zmq.LINGER, 0)
        perc_req.setsockopt(zmq.RCVTIMEO, 5000)
        perc_req.setsockopt(zmq.SNDTIMEO, 5000)
        perc_req.connect(perc.ready["rep_endpoint"])

        clean_dir, _ = _run_active_vla_session(
            tmp_path, sid_clean, perc.ready["rep_endpoint"], perc_req, zctx,
            name="d2_clean", branch="BRANCH_5A", ood_policy=False, n_accepts=9,
            enable_contact_wall=True, contact_wall_preset="HARD_STEEL", wall_offset_z_mm=-0.10, fz_des_n=12.0,
        )
        ovl_dir, _ = _run_active_vla_session(
            tmp_path, sid_ovl, perc.ready["rep_endpoint"], perc_req, zctx,
            name="d2_ovl", branch="BRANCH_5A", ood_policy=False, n_accepts=9,
            enable_contact_wall=True, contact_wall_preset="HARD_STEEL", wall_offset_z_mm=5.0, fz_des_n=0.0,
        )
    except BaseException:
        body_exc = True
        raise
    finally:
        _teardown_resources((perc_req,), zctx, (perc,), body_exc)
    assert clean_dir is not None and ovl_dir is not None
    assert perc is not None and perc.proc is None and perc._out_fh is None and perc._err_fh is None

    # 1. Clean D2 force_d2.jsonl verified natively from robotcontroller_daemon.exe (including 0 ns D1<->D2 skew & cmd_q motion)
    d1_clean_rows = [json.loads(ln) for ln in (clean_dir / "joint_states.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    d1_ts_set = {int(r["ts_ns"]) for r in d1_clean_rows}
    assert max(abs(r["cmd_q"][0] - d1_clean_rows[0]["cmd_q"][0]) for r in d1_clean_rows) > 0.01
    d2_clean_p = clean_dir / "force_d2.jsonl"
    assert d2_clean_p.is_file()
    d2_clean_rows = [json.loads(ln) for ln in d2_clean_p.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(d2_clean_rows) >= 20
    assert all(r["schema_version"] == "ft-wrench-d2/0.1" and r["frame"] == "base" and r["status"] == "VALID" and r["status_flags"] == 1 for r in d2_clean_rows)
    assert all(int(r["ts_ns"]) in d1_ts_set for r in d2_clean_rows)
    assert max(r["wrench_tcp_comp_n_nm"][2] for r in d2_clean_rows) > 3.0

    perc_d9 = tmp_path / "perc_d2_data" / "ai_predictions.jsonl"
    assert perc_d9.is_file()

    # 2. Flywheel dataset_builder sees force_d2 present & < 1 ms skew
    fw_out = tmp_path / "fw_d2"
    manifest = build_flywheel_dataset([clean_dir], fw_out, d9_paths=[perc_d9], max_sync_skew_ns=1_000_000)
    assert manifest["max_observed_sync_skew_ns"] < 1_000_000
    assert "force_d2" not in manifest["missing_streams"]

    # 3. LeRobotDataset v3.0 export with wrench + wrench_history accepts FT_STATUS_VALID(1) as CLEAN & PASSES gate!
    lr_clean = tmp_path / "lerobot_d1_d2_d9"
    prov = export_lerobot_v3_dataset(
        [clean_dir], lr_clean, action_mode="absolute", d9_paths=[perc_d9],
        max_sync_skew_ns=1_000_000, wrench_history_steps=5, wrench_history_hz=100,
    )
    assert prov["schema_version"] == "lerobot-v3-provenance/0.1"
    assert "force_d2" not in prov["missing_streams"]
    ep_clean = pq.read_table(lr_clean / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()
    assert len(ep_clean) == 1
    assert ep_clean[0]["episode_tier"] == "clean" and ep_clean[0]["has_d2"] is True
    data_tbl = pq.read_table(lr_clean / "data/chunk-000/file-000.parquet", use_threads=False)
    assert "observation.wrench" in data_tbl.column_names and "observation.wrench_history" in data_tbl.column_names
    assert max(w[2] for w in data_tbl["observation.wrench"].to_pylist()) > 3.0
    stats = json.loads((lr_clean / "meta/stats.json").read_text(encoding="utf-8"))
    assert "observation.wrench" in stats and stats["observation.wrench"]["max"][2] > 3.0
    gate = evaluate_lerobot_dataset_gate(lr_clean, tmp_path / "gate_d1_d2_d9.json")
    assert gate["dataset_gate_passed"] is True, gate
    assert gate["train_episodes"] == 1 and gate["quarantine_ratio"] == 0.0 and gate["ood_trigger_rate"] == 0.0

    # 4. Overload D2 session logged FT_STATUS_OVERLOAD(4) -> quarantined cleanly & isolated from clean meta/stats.json!
    d2_ovl_p = ovl_dir / "force_d2.jsonl"
    assert d2_ovl_p.is_file()
    d2_ovl_rows = [json.loads(ln) for ln in d2_ovl_p.read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert all(r["frame"] == "base" for r in d2_ovl_rows)
    assert any((r["status_flags"] & 4) != 0 and "OVERLOAD" in r["status"] for r in d2_ovl_rows)
    lr_mix = tmp_path / "lerobot_d2_mix"
    prov_mix = export_lerobot_v3_dataset([clean_dir, ovl_dir], lr_mix, action_mode="absolute", d9_paths=[perc_d9], max_sync_skew_ns=1_000_000)
    assert prov_mix["stats_source"] == "non_quarantine"
    ep_mix = {r["session_id"]: r for r in pq.read_table(lr_mix / "meta/episodes/chunk-000/file-000.parquet", use_threads=False).to_pylist()}
    assert ep_mix[sid_clean]["episode_tier"] == "clean" and ep_mix[sid_clean]["split"] == "train"
    assert ep_mix[sid_ovl]["episode_tier"] == "quarantine_force_anomaly"
    assert ep_mix[sid_ovl]["force_anomaly_reason"] == "ft_status_fault"
    assert ep_mix[sid_ovl]["split"] == "quarantine"
    mix_stats = json.loads((lr_mix / "meta/stats.json").read_text(encoding="utf-8"))
    assert 3.0 < mix_stats["observation.wrench"]["max"][2] < 100.0  # Unpolluted by overload >= 150 N!


def test_daemon_exe_resolver_root_fallback_and_strict_env_override(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Unit proof (V6-U6C / V6-U6B-DEBT-01 #6): root daemon fallback resolves first; explicit env overrides or fails closed."""
    fake_ws = tmp_path / "ws"
    ctrl_root = fake_ws / "repo-controller-app/build/Release/robotcontroller_daemon.exe"
    perc_root = fake_ws / "repo-perception-ai/build/Release/robotperception_daemon.exe"
    ctrl_root.parent.mkdir(parents=True, exist_ok=True)
    perc_root.parent.mkdir(parents=True, exist_ok=True)
    ctrl_root.write_bytes(b"stub_ctrl")
    perc_root.write_bytes(b"stub_perc")
    ctrl_env = tmp_path / "env_ctrl.exe"
    perc_env = tmp_path / "env_perc.exe"
    ctrl_env.write_bytes(b"env_ctrl")
    perc_env.write_bytes(b"env_perc")

    monkeypatch.delenv("GRC_V6_U6A_CONTROLLER_DAEMON_EXE", raising=False)
    monkeypatch.delenv("GRC_V6_U6B_PERCEPTION_DAEMON_EXE", raising=False)
    monkeypatch.setattr(sys.modules[__name__], "_find_workspace_root", lambda: fake_ws)
    assert _resolve_controller_daemon_exe() == ctrl_root
    assert _resolve_perception_daemon_exe() == perc_root

    monkeypatch.setenv("GRC_V6_U6A_CONTROLLER_DAEMON_EXE", str(ctrl_env))
    monkeypatch.setenv("GRC_V6_U6B_PERCEPTION_DAEMON_EXE", str(perc_env))
    assert _resolve_controller_daemon_exe() == ctrl_env
    assert _resolve_perception_daemon_exe() == perc_env

    monkeypatch.setenv("GRC_V6_U6A_CONTROLLER_DAEMON_EXE", str(tmp_path / "missing_ctrl.exe"))
    with pytest.raises(AssertionError, match="silent skip/fallback forbidden"):
        _resolve_controller_daemon_exe()
    monkeypatch.setenv("GRC_V6_U6B_PERCEPTION_DAEMON_EXE", str(tmp_path / "missing_perc.exe"))
    with pytest.raises(AssertionError, match="silent skip/fallback forbidden"):
        _resolve_perception_daemon_exe()
