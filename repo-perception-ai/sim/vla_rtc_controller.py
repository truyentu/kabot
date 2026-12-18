"""Real-Time Chunking (RTC, Black et al. 2025) with 6 Industrial Hard-RT Safety Fixes (V6-U8 R3)."""
from __future__ import annotations
from collections import deque
from dataclasses import dataclass
import math
from typing import Any, Callable
import numpy as np
from sim.vla_lan_bridge import VLA_MAX_ACTION_DT_NS, VLA_MAX_HORIZON, VLA_MIN_ACTION_DT_NS, _is_int, _is_num
RTC_TIER_NOMINAL, RTC_TIER_TAIL_COAST, RTC_TIER_STOP2_HOLD, RTC_DEFAULT_BETA = "TIER1_NOMINAL", "TIER2_TAIL_COAST", "TIER3_STOP2_HOLD", 5.0
def _has_bool(x: Any) -> bool: return isinstance(x, (bool, np.bool_)) or (isinstance(x, np.ndarray) and x.dtype == np.bool_) or (isinstance(x, (list, tuple)) and any(_has_bool(e) for e in x))
def _arr_f64(x: Any, err: str) -> np.ndarray:
    if _has_bool(x) or (r := np.asarray(x)).dtype == np.bool_ or not (np.issubdtype(r.dtype, np.floating) or np.issubdtype(r.dtype, np.integer)) or not np.all(np.isfinite(out := np.asarray(r, dtype=np.float64))): raise ValueError(err)
    return out
def compute_rtc_soft_mask(horizon: int, execute_horizon_s: int, est_delay_d: int) -> np.ndarray:
    """RTC Eq. 5 soft decay mask with Fix #2: evaluate i >= H - s -> 0 BEFORE i < d & clamp d_eff <= H - s."""
    if not (_is_int(horizon) and 1 <= horizon <= VLA_MAX_HORIZON and _is_int(execute_horizon_s) and 1 <= execute_horizon_s <= horizon and _is_int(est_delay_d) and 0 <= est_delay_d <= 1024): raise ValueError("invalid_rtc_mask_args")
    overlap = horizon - execute_horizon_s; d_eff = min(est_delay_d, overlap); denom, scale, w = float(overlap - d_eff + 1), math.e - 1.0, np.zeros(horizon, dtype=np.float64)
    for i in range(horizon):
        if i >= overlap: w[i] = 0.0  # Fix #2: NEVER weight right-padded region even when d > H - s!
        elif i < d_eff: w[i] = 1.0
        else: c = float(overlap - i) / denom; w[i] = c * (math.exp(c) - 1.0) / scale
    return w
def rtc_pgdm_guidance_weight(tau: float, beta: float = RTC_DEFAULT_BETA) -> float:
    """RTC Eq. 2-4 PiGDM guidance weight with Fix #3: tau in [0, 1), explicit tau==0 -> beta (0/0 NaN impossible)."""
    if not (_is_num(tau) and _is_num(beta) and 0.0 < float(beta) <= 1e6): raise ValueError("invalid_rtc_guidance_args")
    t, b = float(tau), float(beta)
    if not (0.0 <= t < 1.0): raise ValueError("rtc_tau_out_of_half_open_unit_interval")
    if t == 0.0 or (denom := t * (om := 1.0 - t)) <= 1e-300: return b
    raw = (t * t + om * om) / denom
    return b if (not math.isfinite(raw) or raw > b) else float(raw)
def integrate_rtc_flow_chunk(velocity_fn: Callable[[np.ndarray, float], np.ndarray], x_init: np.ndarray, prev_tail: np.ndarray | None, mask_w: np.ndarray, *, num_steps: int = 10, beta: float = RTC_DEFAULT_BETA, vjp_fn: Callable[[np.ndarray, float, np.ndarray], np.ndarray] | None = None, anchor_frozen_prefix: bool = True) -> np.ndarray:
    """Guided Flow Matching Euler integration (k=0..n-1, tau=k/n < 1) with PiGDM VJP & Fix #2/#3 invariants."""
    x, w = _arr_f64(x_init, "invalid_rtc_x_init").copy(), _arr_f64(mask_w, "invalid_rtc_mask")
    if x.ndim != 2 or not (1 <= x.shape[0] <= VLA_MAX_HORIZON) or x.shape[1] < 1: raise ValueError("invalid_rtc_x_init")
    if w.shape != (x.shape[0],) or np.any(w < 0.0) or np.any(w > 1.0): raise ValueError("invalid_rtc_mask")
    if not (_is_int(num_steps) and 1 <= num_steps <= 100 and _is_num(beta) and 0.0 < float(beta) <= 1e6): raise ValueError("invalid_rtc_flow_args")
    h, d_dim = x.shape; y_pad = np.zeros((h, d_dim), dtype=np.float64); has_prev = False
    if prev_tail is not None:
        pt = _arr_f64(prev_tail, "invalid_rtc_prev_tail")
        if pt.ndim != 2 or pt.shape[1] != d_dim or pt.shape[0] > h: raise ValueError("invalid_rtc_prev_tail")
        if pt.shape[0] > 0:
            if pt.shape[0] < h and np.any(w[pt.shape[0]:] > 0.0): raise ValueError("rtc_mask_nonzero_on_padded_tail")
            y_pad[:pt.shape[0]], has_prev = pt, True
    dt = 1.0 / float(num_steps)
    for k in range(num_steps):  # Fix #3: strictly k = 0..n-1 so tau = k/n < 1.0 (never tau == 1.0!)
        tau = float(k) * dt; v = _arr_f64(velocity_fn(x, tau), "non_finite_flow_velocity")
        if v.shape != (h, d_dim): raise ValueError("flow_velocity_shape_mismatch")
        if has_prev and np.any(w > 0.0):
            err = (y_pad - (x + (1.0 - tau) * v)) * w[:, None]
            grad = _arr_f64(vjp_fn(x, tau, err), "non_finite_rtc_vjp") if vjp_fn is not None else err
            if grad.shape != (h, d_dim): raise ValueError("rtc_vjp_shape_mismatch")
            v = v + np.clip(rtc_pgdm_guidance_weight(tau, beta=beta) * grad, -50.0, 50.0)
        x = x + dt * v
        if not np.all(np.isfinite(x)): raise ValueError("non_finite_rtc_integrated_chunk")
    if has_prev and anchor_frozen_prefix and np.any(frozen := (w >= 1.0 - 1e-12)): x[frozen] = y_pad[frozen]
    return x
@dataclass(frozen=True)
class RtcConfig:
    horizon: int = 16; execute_horizon_s: int = 8; action_dt_ns: int = 20_000_000; max_lease_ns: int = 350_000_000; max_silence_ns: int = 250_000_000; max_obs_age_ns: int = 250_000_000
    k_brake: int = 3; delay_window: int = 8; beta: float = RTC_DEFAULT_BETA; max_step_rad: float = 0.018; max_wrench_step_n: float = 6.0; max_desired_force_n: float = 45.0; max_desired_torque_nm: float = 10.0
    def __post_init__(self) -> None:
        if not (_is_int(self.horizon) and 2 <= self.horizon <= VLA_MAX_HORIZON and _is_int(self.execute_horizon_s) and 1 <= self.execute_horizon_s <= self.horizon and _is_int(self.action_dt_ns) and VLA_MIN_ACTION_DT_NS <= self.action_dt_ns <= VLA_MAX_ACTION_DT_NS and all(_is_int(x) and 10_000_000 <= x <= 2_000_000_000 for x in (self.max_lease_ns, self.max_silence_ns, self.max_obs_age_ns)) and _is_int(self.k_brake) and 1 <= self.k_brake <= self.horizon and _is_int(self.delay_window) and 1 <= self.delay_window <= 64 and all(_is_num(x) and float(x) > 0.0 for x in (self.beta, self.max_step_rad, self.max_wrench_step_n, self.max_desired_force_n, self.max_desired_torque_nm))): raise ValueError("invalid_rtc_config")
class RtcController:
    """Non-RT async Real-Time Chunking controller with 3-tier latency/drop fail-closed state machine (Fix #1..#6)."""
    def __init__(self, config: RtcConfig | None = None) -> None:
        self.cfg = config or RtcConfig(); self._delays: deque[int] = deque(maxlen=self.cfg.delay_window); self.reset()
    def reset(self) -> None:
        self._delays.clear(); self.active_q: np.ndarray | None = None; self.active_wrench_d, self.last_wrench_d, self.active_force_mask = np.zeros(6, dtype=np.float64), np.zeros(6, dtype=np.float64), 0
        self.active_obs_ts_ns = self.active_pub_ts_ns = self.effective_expiry_ns = self.last_consumer_ns = self.chunks_prepared = self.tail_coast_ticks = self.stop2_triggers = 0
        self.est_delay_d, self.tier, self.stop_reason, self.stop2_latched = 1, RTC_TIER_NOMINAL, "none", False
    def _latch_stop2(self, reason: str) -> dict[str, Any]:
        if not self.stop2_latched: self.stop2_triggers += 1
        self.stop2_latched, self.tier, self.stop_reason, self.active_force_mask, self.active_wrench_d = True, RTC_TIER_STOP2_HOLD, reason, 0, np.zeros(6, dtype=np.float64)
        return {"ok": False, "tier": self.tier, "stop2": True, "stop_reason": reason, "est_delay_d": self.est_delay_d}
    def record_delay_ns(self, delay_ns: int) -> int:
        if not (_is_int(delay_ns) and 0 <= delay_ns <= 10_000_000_000): raise ValueError("invalid_delay_ns")
        self._delays.append(min(int(math.ceil(float(delay_ns) / float(self.cfg.action_dt_ns))), self.cfg.horizon)); self.est_delay_d = max(self._delays); return self.est_delay_d
    def get_prev_tail(self, consumed_steps: int) -> np.ndarray | None:
        if not _is_int(consumed_steps) or consumed_steps < 0: raise ValueError("invalid_consumed_steps")
        if self.active_q is None: return None
        s = min(consumed_steps, self.active_q.shape[0]); return None if s >= self.active_q.shape[0] else self.active_q[s:].copy()
    def _gate_and_slew_wrench(self, raw_w: Any, fmask: int, phi: float, phi_thr: float) -> tuple[np.ndarray, int]:
        if not (_is_int(fmask) and 0 <= fmask <= 63 and _is_num(phi) and 0.0 <= float(phi) <= 1.0 and _is_num(phi_thr) and 0.0 <= float(phi_thr) <= 1.0): raise ValueError("invalid_rtc_wrench_gate_args")
        if raw_w is None or float(phi) <= float(phi_thr) or fmask == 0: tgt, mask_out = np.zeros(6, dtype=np.float64), 0
        else:
            w6 = _arr_f64(raw_w, "invalid_rtc_wrench").reshape(6).copy()
            w6 *= np.array([(fmask >> i) & 1 for i in range(6)], dtype=np.float64)
            if (fn := float(np.linalg.norm(w6[:3]))) > self.cfg.max_desired_force_n: w6[:3] *= self.cfg.max_desired_force_n / fn
            if (tn := float(np.linalg.norm(w6[3:]))) > self.cfg.max_desired_torque_nm: w6[3:] *= self.cfg.max_desired_torque_nm / tn
            tgt, mask_out = w6, int(fmask)
        step_lim = np.array([self.cfg.max_wrench_step_n] * 3 + [0.25 * self.cfg.max_wrench_step_n] * 3, dtype=np.float64)
        slewed = np.zeros(6, dtype=np.float64) if mask_out == 0 else (self.last_wrench_d + np.clip(tgt - self.last_wrench_d, -step_lim, step_lim))
        slewed *= np.array([(mask_out >> i) & 1 for i in range(6)], dtype=np.float64)
        self.last_wrench_d = slewed.copy(); return slewed, mask_out
    def inpaint_and_prepare_chunk(self, q_cur: np.ndarray, raw_q_chunk: np.ndarray, *, obs_ts_ns: int, now_ns: int, delay_ns: int, velocity_fn: Callable[[np.ndarray, float], np.ndarray] | None = None, raw_wrench_d: Any = None, force_axis_mask: int = 0, contact_phi: float = 0.0, contact_phi_threshold: float = 0.5, consumed_steps: int | None = None, num_flow_steps: int = 10, vjp_fn: Callable[[np.ndarray, float, np.ndarray], np.ndarray] | None = None, record_delay: bool = True, blend_prev_tail: bool = True) -> dict[str, Any]:
        if self.stop2_latched: return self._latch_stop2(self.stop_reason)
        try:
            qc, rq = _arr_f64(q_cur, "invalid_q_cur").reshape(-1), _arr_f64(raw_q_chunk, "invalid_raw_q_chunk")
            if rq.ndim != 2 or rq.shape != (self.cfg.horizon, qc.shape[0]) or not (3 <= qc.shape[0] <= 11) or (self.active_q is not None and self.active_q.shape[1] != qc.shape[0]): raise ValueError("rtc_chunk_shape_mismatch")
            if not (_is_int(obs_ts_ns) and obs_ts_ns >= 1 and _is_int(now_ns) and now_ns >= obs_ts_ns): return self._latch_stop2("INVALID_TIMESTAMP")
            if self.active_pub_ts_ns > 0 and now_ns < self.active_pub_ts_ns: return self._latch_stop2("CLOCK_BACKWARD")
            if self.active_obs_ts_ns > 0 and obs_ts_ns < self.active_obs_ts_ns: return self._latch_stop2("STALE_OBSERVATION")
            if (now_ns - obs_ts_ns) > self.cfg.max_obs_age_ns: return self._latch_stop2("OBSERVATION_TOO_OLD")
            eff_exp = min(obs_ts_ns + self.cfg.max_lease_ns, now_ns + self.cfg.max_silence_ns)
            if now_ns > eff_exp: return self._latch_stop2("LEASE_EXPIRED")
            d_est = self.record_delay_ns(delay_ns) if record_delay else self.est_delay_d
            prev_tail = self.get_prev_tail(self.cfg.execute_horizon_s if consumed_steps is None else consumed_steps)
            mask = compute_rtc_soft_mask(self.cfg.horizon, max(1, min(self.cfg.horizon, self.cfg.horizon - (0 if prev_tail is None else int(prev_tail.shape[0])))), d_est)
            if velocity_fn is not None: blended = integrate_rtc_flow_chunk(velocity_fn, rq, prev_tail, mask, num_steps=num_flow_steps, beta=self.cfg.beta, vjp_fn=vjp_fn)
            elif blend_prev_tail and prev_tail is not None: y_pad = np.zeros_like(rq); y_pad[:prev_tail.shape[0]] = prev_tail; blended = mask[:, None] * y_pad + (1.0 - mask[:, None]) * rq
            else: blended = rq.copy()
            start_k, limited, prev_q = min(self.cfg.horizon - 1, max(0, int((now_ns - obs_ts_ns) // self.cfg.action_dt_ns))), blended.copy(), qc.copy()
            for k in range(start_k, self.cfg.horizon): prev_q = prev_q + np.clip(blended[k] - prev_q, -self.cfg.max_step_rad, self.cfg.max_step_rad); limited[k] = prev_q
            for k in range(start_k - 1, -1, -1): limited[k] = limited[k + 1] + np.clip(blended[k] - limited[k + 1], -self.cfg.max_step_rad, self.cfg.max_step_rad)
            w_out, m_out = self._gate_and_slew_wrench(raw_wrench_d, force_axis_mask, contact_phi, contact_phi_threshold)
        except ValueError as exc: return self._latch_stop2(f"FAIL_CLOSED:{exc}")
        self.active_q, self.active_wrench_d, self.active_force_mask, self.active_obs_ts_ns, self.active_pub_ts_ns = limited, w_out, m_out, obs_ts_ns, now_ns
        self.effective_expiry_ns = eff_exp; self.tier = RTC_TIER_NOMINAL; self.chunks_prepared += 1
        return {"ok": True, "tier": self.tier, "stop2": False, "est_delay_d": d_est, "mask": mask, "q_waypoints": limited, "wrench_d": w_out, "force_axis_mask": m_out, "effective_expiry_ns": self.effective_expiry_ns}
    def step_consumer(self, now_ns: int, q_cur: np.ndarray) -> dict[str, Any]:
        """Consumer-side 3-tier execution guard (Fix #4): NOMINAL -> TAIL_COAST/PRE-BRAKE -> STOP2_HOLD."""
        try: qc = _arr_f64(q_cur, "invalid_q_cur").reshape(-1)
        except ValueError: self._latch_stop2("INVALID_Q_CUR"); raise
        _stop = lambda rsn: {**self._latch_stop2(rsn), "q_cmd": qc.copy(), "wrench_d": np.zeros(6), "force_axis_mask": 0}
        if not (_is_int(now_ns) and now_ns >= 1): return _stop("INVALID_TIMESTAMP")
        if self.last_consumer_ns > 0 and now_ns < self.last_consumer_ns: return _stop("CLOCK_BACKWARD")
        self.last_consumer_ns = now_ns
        if self.stop2_latched or self.active_q is None: return _stop(self.stop_reason if self.stop2_latched else "NO_ACTIVE_CHUNK")
        if qc.shape[0] != self.active_q.shape[1]: return _stop("DOF_MISMATCH")
        if now_ns < self.active_obs_ts_ns: return _stop("INVALID_TIMESTAMP")
        if now_ns > self.effective_expiry_ns: return _stop("LEASE_EXPIRED")
        if (idx := int((now_ns - self.active_obs_ts_ns) // self.cfg.action_dt_ns)) >= self.cfg.horizon: return _stop("CHUNK_EXHAUSTED")
        tgt = self.active_q[idx]
        if idx < self.cfg.execute_horizon_s: self.tier = RTC_TIER_NOMINAL; return {"ok": True, "tier": self.tier, "stop2": False, "idx": idx, "q_cmd": tgt.copy(), "wrench_d": self.active_wrench_d.copy(), "force_axis_mask": self.active_force_mask}
        self.tier = RTC_TIER_TAIL_COAST; self.tail_coast_ticks += 1; brake_start = max(self.cfg.execute_horizon_s, self.cfg.horizon - self.cfg.k_brake)
        if idx < brake_start: return {"ok": True, "tier": self.tier, "stop2": False, "idx": idx, "q_cmd": tgt.copy(), "wrench_d": 0.7 * self.active_wrench_d, "force_axis_mask": self.active_force_mask}
        alpha = max(0.0, float(self.cfg.horizon - 1 - idx) / float(max(1, self.cfg.horizon - brake_start)))
        return {"ok": True, "tier": self.tier, "stop2": False, "idx": idx, "q_cmd": qc + alpha * (tgt - qc), "wrench_d": np.zeros(6), "force_axis_mask": 0}
class NetworkFaultInjector:
    """Deterministic LAN latency (40-150 ms), spike & packet-drop fault injector for R3 evaluation."""
    def __init__(self, *, latency_ms_range: tuple[float, float] = (40.0, 150.0), drop_prob: float = 0.0, drop_after_step: int | None = None, spike_prob: float = 0.0, spike_ms: float | None = None, seed: int = 42) -> None:
        if not isinstance(latency_ms_range, (tuple, list)) or len(latency_ms_range) != 2: raise ValueError("invalid_network_fault_injector_args")
        lo, hi = latency_ms_range; sm = (max(260.0, float(hi)) if _is_num(hi) else -1.0) if spike_ms is None else spike_ms
        if not (_is_num(lo) and _is_num(hi) and 0.0 <= float(lo) <= float(hi) <= 2000.0 and _is_num(drop_prob) and 0.0 <= float(drop_prob) <= 1.0 and _is_num(spike_prob) and 0.0 <= float(spike_prob) <= 1.0 and _is_num(sm) and float(sm) >= float(hi) and _is_int(seed) and (drop_after_step is None or (_is_int(drop_after_step) and drop_after_step >= 0))): raise ValueError("invalid_network_fault_injector_args")
        self.lo_ms, self.hi_ms, self.drop_prob, self.drop_after_step, self.spike_prob, self.spike_ms, self._rng = float(lo), float(hi), float(drop_prob), drop_after_step, float(spike_prob), float(sm), np.random.default_rng(seed)
    def sample(self, step_idx: int) -> tuple[bool, int]:
        if not (_is_int(step_idx) and step_idx >= 0): raise ValueError("invalid_step_idx")
        if (self.drop_after_step is not None and step_idx >= self.drop_after_step) or (self.drop_prob > 0.0 and float(self._rng.random()) < self.drop_prob): return False, 0
        lat_ms = self.spike_ms if (self.spike_prob > 0.0 and float(self._rng.random()) < self.spike_prob) else (self.lo_ms if self.lo_ms == self.hi_ms else float(self._rng.uniform(self.lo_ms, self.hi_ms)))
        return True, int(round(lat_ms * 1_000_000.0))
