# E3-U1-HW-DRIVE-CONFORMANCE checkpoint — SimulatedDrive Initial-Pose, Trusted E-Stop/Fault & Safe Recovery Conformance

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B6 (`E3-M2-B6-V4`), Unit 1/5, `local_commit: true`.
- **Risk:** `R3` (mô hình C01 `SimulatedDrive` khởi tạo tư thế khớp `initial_q`, E-stop/fault tin cậy và reset an toàn; bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-hardware` tại `debug_output/E3-M2-B6-V4/u1-hw-drive-wt/repo-hardware`, nhánh `e3/hw-drive-conformance`.
- **Parent commit:** `c2957cecd2168d9f16f528cdcf676d977219c37a` (`m1/simulator`).
- **Local commit:** `cba9f371472878a459d293af87c3424c3541ee26` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (3 files, +292/-13 = 305 lines <= 800, 0 sửa CMakeLists.txt, 0 xóa file)
1. `include/simulator/SimulatedDrive.hpp` *(32 dòng < 100)*: thêm `Limits::initial_q` (mặc định `{0..0}`), khai báo `SetHardwareEstop`, `SetHardwareFault`, `ResetFaultWhenSafe`, `IsFaultLatched`, `IsEstopActive`, `LastFeedback` (100% `noexcept`).
2. `src/SimulatedDrive.cpp` *(139 dòng < 500)*: kiểm tra `cycle_ns <= 10^9`, `minimum[i] <= initial_q[i] <= maximum[i]`, `initial_q[inactive] == 0.0`, từ chối `RtCommandV1` có slot không hoạt động khác `0` với bảo toàn thứ tự ưu tiên `RT_V_INVALID_ABI` / `RT_V_STALE_COMMAND`, xử lý tín hiệu phần cứng tin cậy `estop_`/`hw_fault_`/`config_fault_` và `ResetFaultWhenSafe` không làm mất bảo vệ chống replay `last_cmd_seq`.
3. `tests/test_simulator.cpp` *(252 dòng < 500)*: giữ nguyên 5 test cũ + bổ sung đủ 4 nhóm test safety R3 (`E3UnitInitialPosePositiveRangeAndInactiveSlots`, `E3UnitTrustedEstopFaultLatchAndReplaySafeReset`, `E3Property10kBoundsNoMotionUnderEstopOrFault`, `E3AdversarialBitFuzz10kAndStepTimingUnder50us` dùng `std::memcpy` sạch strict-aliasing).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild & CTest (`u1_clean_build.log`, `u1_ctest.log`):** `--clean-first` 0 warning / 0 error; **4/4 CTest PASS** (`9/9` `Simulator` GTest PASS, `[SIM_DRIVE_STEP_NS] p50=100 ns, p99=200 ns, max=7700 ns` < `10 µs` / `50 µs`).
- **Strict Local Gate (`u1_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 17/17 + 4/4` CTest PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/0`); `brand-code-reviewer` FAIL (`0 BLOCKER / 1 MAJOR / 2 MINOR`).
  - Sau khi khắc phục triệt để toàn bộ findings và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
