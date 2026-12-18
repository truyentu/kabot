"""2-Machine LAN/Tailscale/SSH-Tunnel Bridge for SERVO_STREAM_VLA (abi_vla_v1.h, V6-U7A)."""
from __future__ import annotations
import ctypes, ipaddress, json, math, numbers, struct, sys, threading, time, zmq
from dataclasses import dataclass
from typing import Any
from urllib.parse import urlsplit
VLA_MAGIC_V1, VLA_ABI_VERSION_V1, VLA_MAX_HORIZON, VLA_PACKET_SIZE = 0x31414C56, 1, 64, 20608
VLA_COORD_JOINT_POS, VLA_COORD_JOINT_POS_VEL, VLA_COORD_HYBRID_COMPLIANCE = 0, 1, 2
VLA_MIN_ACTION_DT_NS, VLA_MAX_ACTION_DT_NS, _U64_MAX, _F32_MAX = 100_000, 200_000_000, 0xFFFFFFFFFFFFFFFF, 3.4028234663852886e38
_HDR_FMT, _WP_FMT = "<IIIIQQQQQIHHHBBBBBBII48s", "<11d11d11d6fIBB26s"
assert struct.calcsize(_HDR_FMT) == 128 and struct.calcsize(_WP_FMT) == 320 and 128 + VLA_MAX_HORIZON * 320 == VLA_PACKET_SIZE
_CRC32C_TABLE: tuple[int, ...] = tuple((lambda c: [c := (0x82F63B78 ^ (c >> 1)) if (c & 1) else (c >> 1) for _ in range(8)][-1])(i) for i in range(256))
def crc32c(data: bytes | bytearray | memoryview) -> int:
    """Castagnoli CRC-32C matching repo-hardware VlaRingBuffer.cpp bit-for-bit."""
    crc = 0xFFFFFFFF
    for b in data: crc = _CRC32C_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc ^ 0xFFFFFFFF
def _is_int(v: Any) -> bool: return isinstance(v, int) and not isinstance(v, bool)
def _is_num(v: Any) -> bool:
    if isinstance(v, bool) or not isinstance(v, numbers.Real): return False
    try: return math.isfinite(float(v))
    except OverflowError: return False
def _is_seq(v: Any) -> bool: return not isinstance(v, (str, bytes, bytearray, dict)) and hasattr(v, "__len__") and hasattr(v, "__getitem__")
def _pos_sec(v: Any) -> float:
    if not _is_num(v) or float(v) <= 0.0: raise ValueError("invalid_timeout_s")
    return float(v)
def _validate_host(host: str) -> str:
    if not isinstance(host, str) or not (1 <= len(host) <= 96) or not host.isascii(): raise ValueError("invalid_tunnel_host")
    try:
        if host.startswith("[") and host.endswith("]"): ipaddress.IPv6Address(host[1:-1]); return host
        ipaddress.IPv4Address(host); return host
    except ValueError as exc:
        lbls = host.split(".")
        if host.startswith("[") or lbls[-1].isdigit() or not all(lbl and all(c.isalnum() or c == "-" for c in lbl) and not lbl.startswith("-") and not lbl.endswith("-") for lbl in lbls): raise ValueError("invalid_tunnel_host") from exc
        return host
def validate_zmq_endpoint(ep: str) -> str:
    if not isinstance(ep, str) or not (10 <= len(ep) <= 128) or any(ord(c) < 0x21 or ord(c) > 0x7E for c in ep): raise ValueError(f"invalid_zmq_endpoint:{ep}")
    if ep.startswith("inproc://"): return ep
    if not ep.startswith("tcp://"): raise ValueError(f"invalid_zmq_endpoint:{ep}")
    try: p = urlsplit(ep); port = p.port
    except ValueError as exc: raise ValueError(f"invalid_zmq_endpoint:{ep}") from exc
    if p.scheme != "tcp" or p.username is not None or p.password is not None or p.path or p.query or p.fragment or port is None or not (1 <= port <= 65535): raise ValueError(f"invalid_zmq_endpoint:{ep}")
    try: _validate_host(p.netloc.rsplit(":", 1)[0])
    except ValueError as exc: raise ValueError(f"invalid_zmq_endpoint:{ep}") from exc
    return ep
def resolve_tunneled_endpoint(reported_ep: str, *, override_ep: str = "", tunnel_host: str = "") -> str:
    """Resolve ZMQ endpoint across LAN, Tailscale IP, or SSH local port forwarding."""
    if tunnel_host: _validate_host(tunnel_host)
    if override_ep: return validate_zmq_endpoint(override_ep)
    ep = validate_zmq_endpoint(reported_ep)
    return validate_zmq_endpoint(f"tcp://{tunnel_host}:{urlsplit(ep).port}") if (tunnel_host and ep.startswith("tcp://")) else ep
def pack_vla_chunk_v1(*, session_epoch: int, chunk_id: int, obs_ts_ns: int, q_waypoints: list[list[float]], active_joints: int,
    authority_pct: int = 80, execute_horizon_s: int | None = None, action_dt_ns: int = 20_000_000, lease_ns: int = 300_000_000,
    publish_offset_ns: int = 0, est_delay_d: int = 1, coord_mode: int = VLA_COORD_JOINT_POS, qd_waypoints: list[list[float]] | None = None,
    qdd_waypoints: list[list[float]] | None = None, wrench_n_nm: list[float] | None = None, force_axis_mask: int = 0, wrench_frame: int = 0, base_rt_tick: int = 0) -> bytes:
    """Pack binary VlaChunkPacketV1 (20,608 B) with CRC-32C strictly anchored to controller obs_ts_ns."""
    horiz = len(q_waypoints) if _is_seq(q_waypoints) else 0
    exec_s = horiz if execute_horizon_s is None else execute_horizon_s
    if not (_is_int(session_epoch) and 1 <= session_epoch <= _U64_MAX and _is_int(chunk_id) and 1 <= chunk_id <= _U64_MAX and _is_int(obs_ts_ns) and 1 <= obs_ts_ns <= _U64_MAX
            and _is_int(publish_offset_ns) and 0 <= publish_offset_ns <= 1_000_000_000 and _is_int(lease_ns) and 1_000_000 <= lease_ns <= 1_000_000_000
            and _is_int(action_dt_ns) and VLA_MIN_ACTION_DT_NS <= action_dt_ns <= VLA_MAX_ACTION_DT_NS and _is_int(active_joints) and 3 <= active_joints <= 11
            and _is_int(authority_pct) and 1 <= authority_pct <= 100 and _is_int(horiz) and 1 <= horiz <= VLA_MAX_HORIZON and _is_int(exec_s) and 1 <= exec_s <= horiz
            and _is_int(est_delay_d) and 0 <= est_delay_d <= horiz and _is_int(coord_mode) and coord_mode in (0, 1, 2)
            and _is_int(force_axis_mask) and 0 <= force_axis_mask <= 63 and _is_int(wrench_frame) and wrench_frame in (0, 1, 2) and _is_int(base_rt_tick) and 0 <= base_rt_tick <= 0xFFFFFFFF):
        raise ValueError("invalid_vla_chunk_header_args")
    t_pub = obs_ts_ns + publish_offset_ns; lease_exp = t_pub + lease_ns
    if t_pub > _U64_MAX or lease_exp > _U64_MAX: raise ValueError("vla_timestamp_uint64_overflow")
    if (qd_waypoints is not None and (not _is_seq(qd_waypoints) or len(qd_waypoints) != horiz)) or (qdd_waypoints is not None and (not _is_seq(qdd_waypoints) or len(qdd_waypoints) != horiz)): raise ValueError("waypoint_array_length_mismatch")
    w6, wp_flags = [0.0] * 6, (1 if qd_waypoints is not None else 0) | (2 if qdd_waypoints is not None else 0)
    if wrench_n_nm is not None:
        if not _is_seq(wrench_n_nm) or len(wrench_n_nm) != 6 or not all(_is_num(v) and abs(float(v)) <= _F32_MAX for v in wrench_n_nm): raise ValueError("invalid_wrench_values")
        w6, wp_flags = [float(v) for v in wrench_n_nm], wp_flags | 4 | 8
    elif coord_mode == VLA_COORD_HYBRID_COMPLIANCE: raise ValueError("hybrid_compliance_requires_wrench")
    hdr = struct.pack(_HDR_FMT, VLA_MAGIC_V1, VLA_ABI_VERSION_V1, VLA_PACKET_SIZE, 0, session_epoch, chunk_id, obs_ts_ns, t_pub, lease_exp, action_dt_ns, horiz, exec_s, est_delay_d, active_joints, coord_mode, authority_pct, 0, 0, 0, base_rt_tick, 0, b"\x00" * 48)
    wps, pad26 = bytearray(), b"\x00" * 26
    def _pad11(row: Any) -> list[float]:
        if row is None: return [0.0] * 11
        if not _is_seq(row) or not (active_joints <= len(row) <= 11) or not all(_is_num(v) for v in row): raise ValueError("invalid_waypoint_dof")
        vals = [float(v) for v in row]
        if any(v != 0.0 for v in vals[active_joints:]): raise ValueError("non_finite_or_nonzero_inactive_tail")
        return vals[:active_joints] + [0.0] * (11 - active_joints)
    for k in range(horiz):
        wps.extend(struct.pack(_WP_FMT, *_pad11(q_waypoints[k]), *_pad11(qd_waypoints[k] if qd_waypoints is not None else None), *_pad11(qdd_waypoints[k] if qdd_waypoints is not None else None), *w6, wp_flags, force_axis_mask if wrench_n_nm is not None else 0, wrench_frame if wrench_n_nm is not None else 0, pad26))
    wps.extend(b"\x00" * ((VLA_MAX_HORIZON - horiz) * 320)); raw = bytearray(hdr) + wps
    struct.pack_into("<I", raw, 76, crc32c(bytes(raw[:76]) + bytes(raw[80:])))
    return bytes(raw)
def unpack_and_verify_vla_chunk_v1(raw: bytes) -> dict[str, Any]:
    """Fail-closed verifier & decoder matching repo-hardware VlaRingBuffer.cpp ValidateVlaChunkPacket."""
    if not isinstance(raw, (bytes, bytearray)) or len(raw) != VLA_PACKET_SIZE: raise ValueError("invalid_vla_packet_size")
    (magic, ver, sz, res0, ep, cid, t_obs, t_pub, lease_exp, dt_ns, horiz, exec_s, est_d, act_j, cmode, auth, rf0, rf1, rf2, tick, pkt_crc, res48) = struct.unpack_from(_HDR_FMT, raw, 0)
    if magic != VLA_MAGIC_V1 or ver != VLA_ABI_VERSION_V1 or sz != VLA_PACKET_SIZE or res0 != 0 or (rf0 | rf1 | rf2) != 0 or res48 != b"\x00" * 48: raise ValueError("corrupt_vla_header")
    if crc32c(bytes(raw[:76]) + bytes(raw[80:])) != pkt_crc: raise ValueError("vla_crc32c_mismatch")
    if not (ep >= 1 and cid >= 1 and t_obs >= 1 and t_obs <= t_pub <= lease_exp and VLA_MIN_ACTION_DT_NS <= dt_ns <= VLA_MAX_ACTION_DT_NS and 1 <= horiz <= VLA_MAX_HORIZON and 1 <= exec_s <= horiz and 0 <= est_d <= horiz and 3 <= act_j <= 11 and cmode in (0, 1, 2) and 1 <= auth <= 100) or any(b != 0 for b in raw[128 + horiz * 320:]):
        raise ValueError("invalid_vla_bounds_or_unused_tail")
    for k in range(horiz):
        wp = struct.unpack_from(_WP_FMT, raw, 128 + k * 320); flags, fmask, wframe, pad26 = wp[39], wp[40], wp[41], wp[42]
        if ((flags & ~15) != 0 or (fmask & ~63) != 0 or wframe not in (0, 1, 2) or pad26 != b"\x00" * 26 or not all(math.isfinite(v) for v in wp[:39]) or any(v != 0.0 for blk in (wp[0:11], wp[11:22], wp[22:33]) for v in blk[act_j:]) or (not (flags & 1) and any(v != 0.0 for v in wp[11:11 + act_j])) or (not (flags & 2) and any(v != 0.0 for v in wp[22:22 + act_j])) or (not (flags & 4) and any(v != 0.0 for v in wp[33:39]))):
            raise ValueError("corrupt_vla_waypoint")
    return {"session_epoch": ep, "chunk_id": cid, "t_obs_ns": t_obs, "t_publish_ns": t_pub, "lease_expiry_ns": lease_exp, "action_dt_ns": dt_ns, "horizon": horiz, "execute_horizon_s": exec_s, "est_delay_d": est_d, "active_joints": act_j, "coord_mode": cmode, "authority_pct": auth, "base_rt_tick": tick, "crc32": pkt_crc}
@dataclass(frozen=True)
class BridgeEndpoints:
    controller_rep: str; perception_rep: str = ""; vla_pub_override: str = ""; vla_pull_override: str = ""; tunnel_host: str = ""
class VlaLanBridge:
    """Hard-isolated 2-machine bridge: SHADOW_CANARY (0 PUSH, D9 only) vs ACTIVE_LEAF_SKILL."""
    def __init__(self, endpoints: BridgeEndpoints, *, lane: str = "SHADOW_CANARY", timeout_ms: int = 5000) -> None:
        if lane not in ("SHADOW_CANARY", "ACTIVE_LEAF_SKILL"): raise ValueError(f"invalid_vla_lane:{lane}")
        if not (_is_int(timeout_ms) and 10 <= timeout_ms <= 60_000): raise ValueError("invalid_timeout_ms")
        self.endpoints = BridgeEndpoints(controller_rep=validate_zmq_endpoint(endpoints.controller_rep), perception_rep=validate_zmq_endpoint(endpoints.perception_rep) if endpoints.perception_rep else "", vla_pub_override=validate_zmq_endpoint(endpoints.vla_pub_override) if endpoints.vla_pub_override else "", vla_pull_override=validate_zmq_endpoint(endpoints.vla_pull_override) if endpoints.vla_pull_override else "", tunnel_host=_validate_host(endpoints.tunnel_host) if endpoints.tunnel_host else "")
        self._lane, self._timeout_ms, self._ctx = lane, timeout_ms, zmq.Context()
        self._ctrl_req = self._perc_req = self._sub = self._push = None
        self.session_epoch = self.last_chunk_id = self.chunks_sent = self.shadow_d9_submitted = self.blocked_local_pushes = self.obs_received = self._armed_cap_pct = 0
        try:
            self._ctrl_req = self._make_req(self.endpoints.controller_rep)
            self._perc_req = self._make_req(self.endpoints.perception_rep) if self.endpoints.perception_rep else None
        except BaseException: self.close(); raise
    @property
    def lane(self) -> str: return self._lane
    def _make_req(self, ep: str, timeout_ms: int | None = None) -> zmq.Socket:
        ms = self._timeout_ms if timeout_ms is None else timeout_ms; s = self._ctx.socket(zmq.REQ); s.setsockopt(zmq.LINGER, 0); s.setsockopt(zmq.RCVTIMEO, ms); s.setsockopt(zmq.SNDTIMEO, ms); s.connect(ep); return s
    def __enter__(self) -> VlaLanBridge: return self
    def __exit__(self, *_exc: Any) -> None: self.close()
    def _ipc(self, sock: zmq.Socket | None, schema: str, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        if sock is None: raise RuntimeError("bridge_socket_not_connected")
        sock.send_string(json.dumps({"schema_version": schema, "type": msg_type, "correlation_id": cid, "ts_ms": int(time.monotonic() * 1000.0), "payload": payload or {}}, allow_nan=False))
        return json.loads(sock.recv_string())
    def _req_rpc(self, attr: str, ep: str, schema: str, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        try: return self._ipc(getattr(self, attr), schema, msg_type, cid, payload)
        except zmq.ZMQError:
            self._close_attrs(attr)
            if self._ctx is not None and ep: setattr(self, attr, self._make_req(ep))
            raise
    def send_ctrl(self, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]: return self._req_rpc("_ctrl_req", self.endpoints.controller_rep, "ipc/1.0", msg_type, cid, payload)
    def send_perc(self, msg_type: str, cid: str, payload: dict[str, Any] | None = None) -> dict[str, Any]: return self._req_rpc("_perc_req", self.endpoints.perception_rep, "perception-ipc/0.1", msg_type, cid, payload)
    def _close_sock(self, s: Any) -> None:
        if s is not None:
            try: s.close(linger=0)
            except Exception: pass
    def _close_attrs(self, *attrs: str) -> None:
        for attr in attrs: self._close_sock(getattr(self, attr, None)); setattr(self, attr, None)
    def _close_stream_socks(self) -> None: self._close_attrs("_push", "_sub"); self.session_epoch = self.last_chunk_id = self._armed_cap_pct = 0
    def arm(self, *, branch: str = "BRANCH_5B", operator_confirmed: bool = False, weld_arc_locked_off: bool = True, trusted_authority_cap_pct: int = 80, max_lease_ms: int = 350, max_silence_ms: int = 250, max_obs_age_ms: int = 400, extra_payload: dict[str, Any] | None = None) -> dict[str, Any]:
        if not (isinstance(operator_confirmed, bool) and isinstance(weld_arc_locked_off, bool) and _is_int(trusted_authority_cap_pct) and 1 <= trusted_authority_cap_pct <= 100 and all(_is_int(x) and 10 <= x <= 1000 for x in (max_lease_ms, max_silence_ms, max_obs_age_ms))): raise ValueError("invalid_vla_arm_args")
        if self._lane == "ACTIVE_LEAF_SKILL" and not operator_confirmed: raise PermissionError("active_leaf_skill_requires_operator_confirmed")
        if trusted_authority_cap_pct > 20 and not weld_arc_locked_off: raise PermissionError("authority_over_20pct_requires_weld_arc_locked_off")
        if extra_payload is not None:
            if not isinstance(extra_payload, dict): raise ValueError("extra_payload_must_be_dict")
            if "lane" in extra_payload or "require_crc32" in extra_payload: raise PermissionError("cannot_override_bridge_lane" if "lane" in extra_payload else "cannot_override_require_crc32")
        pl = {**(extra_payload or {}), "lane": self._lane, "branch": branch, "operator_confirmed": operator_confirmed, "weld_arc_locked_off": weld_arc_locked_off, "require_crc32": True, "trusted_authority_cap_pct": trusted_authority_cap_pct, "max_lease_ms": max_lease_ms, "max_silence_ms": max_silence_ms, "max_obs_age_ms": max_obs_age_ms}
        rep = self.send_ctrl("ARM_VLA_STREAM", f"lan-arm-{self._lane.lower()}", pl)
        if not isinstance(rep, dict) or rep.get("type") != "VLA_STREAM_ARMED": raise RuntimeError(f"vla_arm_rejected:{rep}")
        try:
            p = rep.get("payload")
            if not isinstance(p, dict): raise ValueError("invalid_vla_armed_payload")
            srv_ep, srv_cap, srv_lane = p.get("session_epoch"), p.get("trusted_authority_cap_pct", trusted_authority_cap_pct), p.get("lane", self._lane)
            if not (_is_int(srv_ep) and 1 <= srv_ep <= _U64_MAX and _is_int(srv_cap) and 1 <= srv_cap <= trusted_authority_cap_pct and srv_lane == self._lane): raise ValueError("invalid_vla_armed_payload")
            self._close_stream_socks(); self._sub = self._ctx.socket(zmq.SUB); self._sub.setsockopt(zmq.LINGER, 0); self._sub.setsockopt_string(zmq.SUBSCRIBE, "")
            self._sub.connect(resolve_tunneled_endpoint(p["vla_pub_endpoint"], override_ep=self.endpoints.vla_pub_override, tunnel_host=self.endpoints.tunnel_host))
            if self._lane == "ACTIVE_LEAF_SKILL":  # Hard SHADOW_CANARY isolation: 0 PUSH socket!
                self._push = self._ctx.socket(zmq.PUSH); self._push.setsockopt(zmq.LINGER, 0); self._push.setsockopt(zmq.SNDTIMEO, self._timeout_ms)
                self._push.connect(resolve_tunneled_endpoint(p["vla_pull_endpoint"], override_ep=self.endpoints.vla_pull_override, tunnel_host=self.endpoints.tunnel_host))
            self.session_epoch, self._armed_cap_pct = srv_ep, srv_cap
        except BaseException:
            self._close_stream_socks()
            try: self.send_ctrl("DISARM_VLA_STREAM", f"lan-arm-rollback-{self._lane.lower()}")
            except Exception: pass
            raise
        return p
    def recv_latest_observation(self, timeout_s: float = 2.0) -> dict[str, Any]:
        if self._sub is None or self.session_epoch <= 0: raise RuntimeError("bridge_not_armed")
        dl, latest = time.monotonic() + _pos_sec(timeout_s), None
        while time.monotonic() < dl:
            try:
                for _ in range(256):
                    try: msg = json.loads(self._sub.recv_string(flags=zmq.NOBLOCK))
                    except json.JSONDecodeError: continue
                    if isinstance(msg, dict) and msg.get("type") == "VLA_OBSERVATION" and _is_int(msg.get("session_epoch")) and msg["session_epoch"] == self.session_epoch: latest = msg
            except zmq.Again: pass
            if latest is not None: self.obs_received += 1; return latest
            time.sleep(0.004)
        raise TimeoutError("timed_out_waiting_vla_observation")
    def push_action_chunk(self, obs: dict[str, Any], q_waypoints: list[list[float]], *, authority_pct: int | None = None, action_dt_ns: int = 20_000_000, lease_ns: int = 350_000_000, execute_horizon_s: int | None = None, est_delay_d: int = 1, publish_offset_ns: int = 0, wrench_n_nm: list[float] | None = None, force_axis_mask: int = 0, wrench_frame: int = 0) -> int:
        if self._lane != "ACTIVE_LEAF_SKILL": self.blocked_local_pushes += 1; raise PermissionError("shadow_canary_forbids_push")
        if self._push is None or self.session_epoch <= 0: raise RuntimeError("bridge_not_armed")
        if not isinstance(obs, dict) or not (_is_int(obs.get("session_epoch")) and _is_int(obs.get("obs_ts_ns")) and _is_int(obs.get("active_joints"))): raise ValueError("invalid_obs_payload")
        if obs["session_epoch"] != self.session_epoch: raise ValueError("obs_epoch_mismatch")
        auth = self._armed_cap_pct if authority_pct is None else authority_pct
        if not _is_int(auth) or auth > self._armed_cap_pct: raise ValueError("authority_exceeds_armed_cap")
        next_cid = self.last_chunk_id + 1
        pkt = pack_vla_chunk_v1(session_epoch=self.session_epoch, chunk_id=next_cid, obs_ts_ns=obs["obs_ts_ns"], q_waypoints=q_waypoints, active_joints=obs["active_joints"], authority_pct=auth, execute_horizon_s=execute_horizon_s, action_dt_ns=action_dt_ns, lease_ns=lease_ns, publish_offset_ns=publish_offset_ns, est_delay_d=est_delay_d, coord_mode=VLA_COORD_HYBRID_COMPLIANCE if wrench_n_nm is not None else VLA_COORD_JOINT_POS, wrench_n_nm=wrench_n_nm, force_axis_mask=force_axis_mask, wrench_frame=wrench_frame)
        self._push.send(pkt); self.last_chunk_id = next_cid; self.chunks_sent += 1; return next_cid
    def submit_shadow_d9(self, payload: dict[str, Any], cid: str, *, sync_controller_d1: bool = True, timeout_s: float = 3.0) -> dict[str, Any]:
        if self._perc_req is None or self._ctx is None: raise RuntimeError("perception_rep_not_configured")
        tmo = _pos_sec(timeout_s); wsock_ms = min(self._timeout_ms, max(100, int(tmo * 1000)))
        done, started, cancel, err, res = threading.Event(), threading.Event(), threading.Event(), [], []
        def _worker() -> None:
            ws: zmq.Socket | None = None
            def _wcall(mt: str, mcid: str, pl: dict[str, Any] | None = None) -> dict[str, Any]:
                rem = min(wsock_ms, int((dl - time.monotonic()) * 1000))
                if rem <= 0 or ws is None: raise TimeoutError(f"shadow_policy_timeout:{cid}")
                ws.setsockopt(zmq.RCVTIMEO, rem); ws.setsockopt(zmq.SNDTIMEO, rem)
                return self._ipc(ws, "perception-ipc/0.1", mt, mcid, pl)
            try:
                dl = time.monotonic() + tmo; ws = self._make_req(self.endpoints.perception_rep, wsock_ms)
                before = int(_wcall("GET_CANARY_SHADOW_STATE", f"{cid}-s0")["payload"]["completed_count"])
                if sync_controller_d1 and not started.wait(timeout=max(0.001, dl - time.monotonic())): raise TimeoutError("ctrl_sync_start_timeout")
                if cancel.is_set(): raise TimeoutError(f"shadow_policy_cancelled:{cid}")
                ack = _wcall("SUBMIT_SHADOW_POLICY_CHUNK", cid, payload)
                if ack.get("type") != "SHADOW_POLICY_CHUNK_ACCEPTED": raise RuntimeError(f"shadow_policy_rejected:{ack}")
                while time.monotonic() < dl and not cancel.is_set():
                    st = _wcall("GET_CANARY_SHADOW_STATE", f"{cid}-st")["payload"]
                    if int(st["completed_count"]) >= before + 1: res.append(st); return
                    time.sleep(0.001)
                raise TimeoutError(f"shadow_policy_cancelled:{cid}" if cancel.is_set() else f"shadow_policy_timeout:{cid}")
            except zmq.Again: err.append(TimeoutError(f"shadow_policy_timeout:{cid}"))
            except BaseException as exc: err.append(exc)
            finally: self._close_sock(ws); done.set()
        boost = (ctypes.windll.winmm.timeBeginPeriod(1) == 0) if (sync_controller_d1 and sys.platform == "win32") else False
        th, started_th = threading.Thread(target=_worker, daemon=True), False
        try:
            th.start(); started_th = True
            if sync_controller_d1:
                self.send_ctrl("GET_VLA_STREAM_STATE", f"{cid}-b0"); started.set(); idx = 0; cdl = time.monotonic() + tmo + 2.0
                while not done.is_set() and time.monotonic() < cdl: self.send_ctrl("GET_VLA_STREAM_STATE", f"{cid}-p{idx}"); idx += 1
                tdl = time.perf_counter() + 0.0025; tidx = 0
                while time.perf_counter() < tdl: self.send_ctrl("GET_VLA_STREAM_STATE", f"{cid}-t{tidx}"); tidx += 1
                self.send_ctrl("GET_VLA_STREAM_STATE", f"{cid}-b1")
            else: done.wait(timeout=tmo + 1.0)
        finally:
            cancel.set(); started.set()
            if started_th: th.join(timeout=max(tmo + 1.0, wsock_ms / 1000.0 + 1.0))
            if boost:
                try: ctypes.windll.winmm.timeEndPeriod(1)
                except Exception: pass
        if th.is_alive(): raise TimeoutError(f"shadow_policy_worker_hung:{cid}")
        if err: raise err[0]
        if not res: raise TimeoutError(f"shadow_policy_no_result:{cid}")
        self.shadow_d9_submitted += 1; return res[0]
    def disarm(self) -> dict[str, Any]:
        try: return self.send_ctrl("DISARM_VLA_STREAM", f"lan-disarm-{self._lane.lower()}").get("payload", {})
        finally: self._close_stream_socks()
    def close(self) -> None:
        self._close_stream_socks(); self._close_attrs("_ctrl_req", "_perc_req")
        if self._ctx is not None:
            try: self._ctx.destroy(linger=0)
            except Exception: pass
            self._ctx = None
