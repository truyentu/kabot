# E3-U2-HW-PKG-EXPORT checkpoint — Relocatable `robot_hardware_sim 0.1.0` CMake Package & Public `Mailbox` Surface

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B6 (`E3-M2-B6-V4`), Unit 2/5, `local_commit: true`, ngoại lệ hẹp 6 files + `CMakeLists.txt` đã duyệt.
- **Risk:** `R2` (đóng gói CMake relocatable `robot_hardware_sim 0.1.0` + đưa SPSC lock-free `Mailbox<T>` chuẩn ADR-006 lên bề mặt public `include/simulator/`).
- **Repo / Worktree / Branch:** `repo-hardware` tại `debug_output/E3-M2-B6-V4/u2-hw-pkg-wt/repo-hardware`, nhánh `e3/hw-pkg-export`.
- **Parent commit:** `cba9f371472878a459d293af87c3424c3541ee26` (`e3/hw-drive-conformance`).
- **Local commit:** `0c37156cea941336abd08ed8002676cde931bb24` (`local_commit: true`, không push/merge/hardware).

## Files & Diff Summary (6 files, +267/-29 = 296 lines <= 800, 0 xóa file)
1. `include/simulator/Mailbox.hpp` *(24 dòng < 100)*: canonical SPSC lock-free `Mailbox<T>` (`alignas(64)`, `memory_order_acquire`/`memory_order_release`, `noexcept`, `static_assert` trivially copyable & lock-free).
2. `simulation/Mailbox.hpp` *(2 dòng)*: forwarding shim sang `../include/simulator/Mailbox.hpp` (`0` xóa file, tương thích 100% với `PosixChannel.hpp` và `test_mailbox.cpp`).
3. `CMakeLists.txt` *(91 dòng)*: đặt `VERSION 0.1.0`, tùy chọn `ROBOTHARDWARE_USE_INSTALLED_CONTRACTS` (mặc định `OFF` cho `gate_local.sh`, `ON` cho split-prefix install), `GNUInstallDirs` + `CMakePackageConfigHelpers`, `SameMinorVersion` x64 architecture-dependent.
4. `cmake/robot_hardware_sim-config.cmake.in` *(20 dòng)*: `find_dependency(robotcontracts 0.1 CONFIG)`, kiểm tra component fail-closed, xuất `robot_hardware::robot_hardware_sim` & `robot_hardware::sim`.
5. `tests/consumer/CMakeLists.txt` *(37 dòng)*: standalone consumer project không GTest/source `repo-hardware`, tham số hóa `ROBOTHARDWARE_FIND_VERSION` & `ROBOTHARDWARE_FIND_COMPONENTS`.
6. `tests/consumer/main.cpp` *(125 dòng < 500)*: kiểm chứng `initial_q`, 200 chu kỳ SPSC 2-thread `Mailbox<RtCommandV1>`/`Mailbox<RtFeedbackV1>`, `SetHardwareEstop`/`IsEstopActive`/`RT_V_ESTOP`, và liên động `SetHardwareFault` + `ResetFaultWhenSafe`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **In-Tree Clean Rebuild & CTest (`u2_clean_build.log`, `u2_ctest.log`):** `--clean-first` 0 warning / 0 error; **4/4 CTest PASS**.
- **Relocated Split-Prefix Consumer & Negatives (`u2_consumer_ctest.log`, `u2_checks.json`):** **2/2 CTest PASS** (`hw_consumer_canonical`, `hw_consumer_compat`); **5/5 negative checks** (`0.2`, `1.0`, `0.1.1`, `0.0`, `COMPONENTS NonExistent`) fail-closed (`exit 1`); đúng **7 installed files** (`2` `.hpp`, `1` `.lib`, `4` `.cmake`), **`0` `.pdb`**, **`0` path leaks trên 54 files**.
- **Strict Local Gate (`u2_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `2/2 + 17/17 + 4/4` CTest PASS).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` FAIL (`0/1/1`); `brand-code-reviewer` PASS (`0/0/1`).
  - Sau khi bổ sung kiểm chứng `SetHardwareEstop` & `ROBOTHARDWARE_FIND_COMPONENTS` và re-verify:
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits
- Giữ nguyên `PENDING_LINUX_HW`, `0` chạy phần cứng thật.
