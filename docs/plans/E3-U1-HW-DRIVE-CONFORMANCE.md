# Plan: E3-U1-HW-DRIVE-CONFORMANCE — SimulatedDrive Initial-Pose, Trusted E-Stop/Fault & Safe Recovery Conformance

Trạng thái: APPROVED_IN_EXECUTION — Batch B6 (`E3-M2-B6-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U1-HW-DRIVE-CONFORMANCE` (Unit 1/5 của Batch B6 `E3-M2-B6-V4`)
- **Risk:** `R3` (mô hình drive/watchdog/E-stop/fault ở ranh giới C01 `repo-hardware`; bắt buộc đủ 4 nhóm test safety Unit/Property/Fuzz/Timing, `./scripts/gate_local.sh --strict` PASS, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3` trước merge/hardware).
- **Repo / Parent / Branch:** `repo-hardware`, parent `c2957cecd2168d9f16f528cdcf676d977219c37a` (`m1/simulator`) → nhánh `e3/hw-drive-conformance` tại `debug_output/E3-M2-B6-V4/u1-hw-drive-wt/repo-hardware` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (3 files trên `repo-hardware`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng, `0` sửa `CMakeLists.txt`):**
  1. `include/simulator/SimulatedDrive.hpp` *(< 100 dòng)*
  2. `src/SimulatedDrive.cpp` *(< 500 dòng)*
  3. `tests/test_simulator.cpp` *(< 500 dòng)*
- **Scope OUT:** Không sửa `CMakeLists.txt`, `Mailbox.hpp` (dành cho `E3-U2`), `abi_rt_v1.h`, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & Safety Invariants (`F025`, `F047`, `F048`, `F053`)
1. **Validated Non-Zero Initial Pose (`Limits::initial_q`):**
   - Thêm `std::array<double, RT_MAX_JOINTS> initial_q{}` vào `simulator::Limits` (mặc định `{0..0}` giữ tương thích ngược 100% với mọi caller cũ).
   - Kiểm tra `cycle_ns ∈ [1, 10^9]`, `timeout_ns > 0`, `joints ∈ [1, 11]`; với trục active `i < joints`, bắt buộc `minimum[i] <= initial_q[i] <= maximum[i]` và hữu hạn (hỗ trợ cả tư thế home phi kỳ dị `j5 != 0` lẫn trục không chứa gốc `0`); với slot không hoạt động `i >= joints`, bắt buộc `initial_q[i] == 0.0` và từ chối `RtCommandV1` có `q[i] != 0 || qd[i] != 0` (`RT_V_INVALID_INPUT`). Cấu hình sai khóa `config_fault_ = true` không thể xóa.
2. **Trusted Hardware E-Stop, Drive Fault & Supervised Reset:**
   - `SetHardwareEstop(bool)` và `SetHardwareFault(bool)` là tín hiệu phần cứng tin cậy; `RtCommandV1` tuyệt đối không thể xóa cờ E-stop/fault.
   - Khi `estop_` bật: giữ nguyên `q`, ép `qd = 0`, trả `RT_STATUS_SAFETY_HOLD | RT_STATUS_ESTOP`, `RT_VERDICT_REJECT`, `RT_V_ESTOP` và tắt biến đếm command-watchdog đang chạy; khi nhả `SetHardwareEstop(false)`, giữ nguyên vị trí dừng chờ lệnh hợp lệ mới (vẫn bảo toàn `last_cmd_seq` chống replay).
   - Khi `hw_fault_` bật (hoặc quá hạn command 3 chu kỳ liên tiếp): chốt `fault_ = true` (`RT_STATUS_FAULT`, `RT_V_SERVO_FAULT`); kể cả khi `SetHardwareFault(false)`, `fault_` vẫn giữ nguyên cho tới khi gọi `ResetFaultWhenSafe()` lúc `!config_fault_ && !estop_ && !hw_fault_`.

## Verification Plan
1. TDD Red → Green trên `tests/test_simulator.cpp` (bảo toàn 5 test cũ + thêm Unit, Property 10k, Fuzz 10k, Timing `p50 < 10 µs`, `p99 < 50 µs`).
2. Clean build `--clean-first` MSVC Release `/W4 /WX`, CTest `100%` PASS, `./scripts/gate_local.sh --strict` PASS trên `gate-workspace`, và dual read-only review PASS trước local commit.
