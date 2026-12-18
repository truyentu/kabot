# Checkpoint Unit V6-U6A (`V6-U6A-APP-SERVO-STREAM-VLA-WATCHDOG-AND-LAN-PROXY`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; `0` merge `main`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất:** 2026-12-08
- **Risk Tier:** `R3` (Safety-critical `SERVO_STREAM_VLA` 1 kHz bridge, SPSC write-gate, Lease Watchdog, `RtCycle v2` / `SafetyShield v2` rollback, ZMQ LAN Proxy — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U6A.md](V6-U6A.md), [V6-U5B-checkpoint.md](V6-U5B-checkpoint.md), [V6-U2A-checkpoint.md](V6-U2A-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-010](../../repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U6A` (`repo-controller-app`, `PROD_DIFF = 792 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u6a-controller-vla-wt`
- **Nhánh:** `v6/u6a-controller-vla-stream`
- **Local Commit SHA:** `65047ff007d7d6ffe1071de08f8880c902f64b7b` (`65047ff`)
- **Parent SHA:** `94ff6577f0dc3676fa8a8a351da15b898182ed9f` (`v6/u2a-controller-dp`; `repo-controller-app main @ 1ca1671e` giữ `dirty = 0`)
- **Relocated SDK Prefixes liên kết:** `robotcontracts 0.1.1` (`4ba2e491`), `robot_hardware_sim 0.1.1` (`4e89d29d`), `robotcore_kernel 0.13.0` (`d341e73a`, kiểm chứng cả `reloc_kdl_on` & `reloc_kdl_off`).
- **Build staging:** `debug_output/HYBRID-AI-V6-RND/v6-u6a-nvme-build` (NVMe, 48 targets gồm `robotcontroller_daemon.exe`), `F:\grc_tmp\v6-u6a-build` (`kdl_on`), `F:\grc_tmp\v6-u6a-build-kdl-off` (`kdl_off`).
- **Tổng diff (`11 files changed, 3183 insertions(+), 26 deletions(-)`):**
  1. **Mã sản phẩm (`PROD_DIFF = 792 <= 800` trên `include/ + src/`, `798 <= 800` gồm `CMakeLists.txt`; `4/4` public headers `< 100 L`, `4/4` `.cpp <= 500 L`, `ControllerDaemonHost.cpp +1 <= 5 L`):**
     - `CMakeLists.txt` (`+3/-3`): nâng `find_package` sang `robotcontracts 0.1.1`, `robotcore_kernel 0.13`, `robot_hardware_sim 0.1.1`.
     - `include/robotcontroller/exec/VlaServoStreamEngine.hpp` (`90 < 100 L`) & `src/exec/VlaServoStreamEngine.cpp` (`312 <= 500 L`): `VlaRingWriterGate` (`seq_cst` Dekker `in_write_` + `WaitIdleWriters()`, chặn cứng `SHADOW_CANARY`/`DISARMED` ghi SHM), vòng 1 kHz `0`-heap/`noexcept` (`VlaLeaseWatchdog` `require_crc32 = true` + `first_chunk_timeout_ns` `[50 ms, 10000 ms]` → `VlaRuckigAdapter` → `ContactWallBench`/`FdccAdmittance` đủ **Nhánh 5A** `task_weight = 1e4`, `dv = 2.5 * d_v_min` & **Nhánh 5B**, xoay khung $R_{\text{world}\to\text{wp}}^T$ cho 9-DOF/positioner, làm mới `prev_tcp_m_` & `fdcc_.Rollback` ở `AttachToRtCycle`, áp `payload_velocity_scale` / `payload_accel_jerk_scale` → `SolveNdofCbfQp11` → `RtCycle v2`/`SafetyShield v2` `0`-bypass `ADR-004`), anti-windup tách cặp OTG danh định (`dec_otg`) khi FDCC đang chạy chống đồng thời OTG windup 1-DOF `AxisZonePod` lẫn chu kỳ giới hạn 5 Hz trên `HardSteel`, và `StepStop2` kiểm tra `SyncFromFeedback` fail-closed.
     - `include/robotcontroller/ipc/VlaStreamIpcModule.hpp` (`42 < 100 L`) & `src/ipc/VlaStreamIpcModule.cpp` (`282 <= 500 L`): `ARM_VLA_STREAM` / `DISARM_VLA_STREAM` / `GET_VLA_STREAM_STATE`, `D2=A` (`AUTO` + `operator_confirmed` + `IsHomed()`), `D3=B` (`cap <= 20%` mặc định, `<= 100%` chỉ khi `weld_arc_locked_off` + khóa `WELD_ARC_START`, chặn `CONTROL_SUBMIT_STATE(stop)` và lệnh xung đột, ghi `LogOperatorEvent` trước `StartVlaStream`, áp `Wave7()` payload derating, đủ pre-arm gates `!ZoneCorrupt`/`!CalibCorrupt`/`!PayloadCorrupt`/`!HasAnyPendingGate`/`!IsBeadRejectLatched`/`weld_` & `orch_` `IDLE`/arc off/`logger_->IsOpen()`), `D4=A` ZMQ `PULL`/`PUB` bind động (`sndhwm = 64`, `maxmsgsize = 65536`, `seq_cst` `PauseLanRx`/`ResumeLanRx` + RAII `RxPauseGuard` chống stale-ack trên `keep_proxy`, đếm `malformed_lan_frames`, phát `VLA_OBSERVATION` mang `obs_ts_ns`).
     - `include/robotcontroller/jobs/MotionSimRunner.hpp` (`99 < 100 L`, `+3/-2`) & `src/jobs/MotionSimRunner.cpp` (`500 <= 500 L`, `+24/-12`): `SimulatedFeedbackPort` parity `RT_VERDICT_CLAMP`, `StartVlaStream` (`multi_mode_ = 4`), `RequestHoldStop -> StepStop2` giữ `STOPPING_HOLD` tới `STOP2_STANDSTILL`, nhánh phòng thủ `vla_clamp` ghi `D10 WARNING CLAMP` + fail-closed `LOG_ERROR`, khôi phục `RtCycle v1` trên mọi điểm thoát và `~MotionSimRunner` detach 2 chiều.
     - `include/robotcontroller/ipc/CellSharedContext.hpp` (`60 < 100 L`, `+4/-4`) & `src/ipc/CellSharedContext.cpp` (`146 <= 500 L`, `+11/-5`): gọi `vla_mod_->TryInterceptPre` **trước dòng 67** (trước `autonomy_mod_`/`burst_prog_`/`nabot_weld_`/`weld_`), nối `IsVlaStreamActive()` vào `fw_->SetCellBusyCallback`, `AugmentStatusPayload`, `PublishVlaTelemetryIfArmed`, `CutCellMotion`/`SafeStopOnShutdown` (đúng 1 lần `RequestHoldStop`, 0 `"daemon_shutdown"` giả).
     - `src/ipc/ControllerDaemonHost.cpp` (`530 L`, `+1/-0 <= 5 L`): gọi `cell_ctx_->PublishVlaTelemetryIfArmed()` trong `RunCoordinatorLoop`.
  2. **Bộ kiểm thử `R3` mới:** `tests/test_v6_u6a_servo_stream_vla_r3.cpp` (`2411 L`, **`18` test cases** đủ 4 nhóm Unit / Property + 0-heap 4-overload trap / Fuzz `10,500` / Timing + live ZMQ E2E + 2 tổ hợp adversarial `HardSteel+WorkspaceZone`/`1-DOF AxisZone` và `40x` `keep_proxy` back-to-back).
  3. **Files cấm sửa (`0` diff):** `ControllerDaemonHost.hpp`, `apps/robotcontroller_daemon_main.cpp`, `IpcDispatcher.cpp`, `FlywheelIpcCoordinator.*`, `WeldWorkflowCoordinator.*`, `AutonomyTemplateIpcModule.*`, `HybridBurstOrchestrator.*`, `9/9` file niêm phong, `ADR-001..011`, và `9/9` root code repos (`dirty = 0`).

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`65047ff0`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Kích thước file** | **PASS (`792 <= 800`)** | `include/+src/ = 792` (`798` gồm `CMakeLists.txt`); `4/4` headers `< 100 L` (`90/42/99/60`); `4/4` `.cpp <= 500 L` (`312/282/500/146`); `ControllerDaemonHost.cpp +1 <= 5 L`. |
| **MSVC Release `/W4 /WX` (`kdl_on` & `kdl_off`)** | **`0W / 0E`** | NVMe `v6-u6a-nvme-build` (`48/48` targets), `F:\grc_tmp\v6-u6a-build`, và `F:\grc_tmp\v6-u6a-build-kdl-off`. |
| **`test_v6_u6a_servo_stream_vla_r3` (`kdl_on` NVMe)** | **`18/18` PASS (`5.71 s`)** | `[V6_U6A_1KHZ_TIMING_US] samples=2000 p50=97.4 p99=246.5`; `--gtest_repeat=3` trên Timing/LiveZmq/Stress/Adversarial đạt **`15/15` (`0` flake)** (`phantom_lurch`: `0.00117 rad` 5A / `0.00085 rad` 5B; `0` spurious blocked writes trên `120` lượt `keep_proxy`). |
| **`test_v6_u6a_servo_stream_vla_r3` (`kdl_off` `F:`)** | **`18/18` PASS** | `[V6_U6A_1KHZ_TIMING_US] samples=2000 p50=56.3 p99=160.2`; `F:` `kdl_on` cũng **`18/18` PASS**. |
| **Full CTest regression suite (NVMe, `-j 1`)** | **`46/48` PASS (`219.10 s`)** | `0` regression từ `V6-U6A`; 2 lỗi tồn sẵn ngoài scope đã ghi nợ từ trước: `V6-U1-DEBT-01` #3 (`test_positioner_calib_and_rtcp_plan:46`) & `B21-DEBT-02` (`test_spline_cell_ipc_and_debt01:209`). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2`, `repo-core-kernel: 35/35 [15.95 s]`, `repo-hardware: 4/4 [0.15 s]` PASS. |
| **Round-2 Dual Independent Read-Only Review (`R3`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`bbe23d7c`): **`READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`); `brand-code-reviewer` (`62efd10e`): **`READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR`). *(Round-1 `2 BLOCKER / 6 MAJOR / 3 MINOR` + 3 phát hiện vật lý/concurrency đã vá dứt điểm và tái kiểm chứng 100%.)* |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` exit `0`; worktree sạch tại `65047ff007d7d6ffe1071de08f8880c902f64b7b` (parent `94ff6577f0dc3676fa8a8a351da15b898182ed9f`); `9/9` root code repos `dirty = 0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Cổng Còn Hiệu Lực, Nợ Ghi Nhận & Bước Tiếp Theo (`V6-U6B`)

- **Cổng bắt buộc còn hiệu lực:**
  1. **Human Safety Review (`R3 Simulation`)** trước khi merge `v6/u6a-controller-vla-stream` (cùng chuỗi `V6-U4A..V6-U5B`) vào nhánh chính hoặc chạy phần cứng thật.
  2. Giữ nguyên **`PENDING_LINUX_HW`** (`V6-U9` — Linux `PREEMPT_RT` >= 60 s idle/loaded, `TSan`/`ASan`, và GCC/`gcovr` coverage thật).
- **Nợ phi-chặn:** Cập nhật `V6-U6A-DEBT-01` trong `DEBT.md` (giữ `D6=A` + ghi chú 3 `MINOR` phi-chặn Round-2: quy ước khung F/T ngoài trên 9-DOF, phủ gián tiếp nhánh phòng thủ `vla_clamp` do `ADR-004` `HARD_REJECT`, lọc `session_epoch` trong `recv_obs` & ngưỡng bão hòa IPC payload test).
- **Bước tiếp theo ngay lập tức:** Triển khai **`Unit V6-U6B` (`R3`, `repo-perception-ai` + Wave 2 Live 2-Daemon E2E)** trên worktree mới `debug_output/HYBRID-AI-V6-RND/v6-u6b-perception-canary-wt` (nhánh `v6/u6b-perception-policy-canary` xếp chồng từ `v6/u2b-lerobot-v3 @ c1415ed1`), dùng trực tiếp `robotcontroller_daemon.exe` vừa kiểm chứng của `V6-U6A` để khép kín Wave 2 Stop/Go Gate.
