# E3-U3-RT-LIVE-OVERRIDE checkpoint — Clean-Room `RtTrajectoryTracker` Live Speed Override & SDK `0.2.1`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; SUBAGENT_REVIEW_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B6 (`E3-M2-B6-V4`), Unit 3/5, `local_commit: true`, đóng phần **`M-RT` của `CHAR-DEBT-03`**.
- **Risk:** `R3` (mã nguồn Hard-RT trong `repo-core-kernel/src/rt/` và public header `include/robotcore/rt/`; đủ 4 nhóm test safety Unit/Property/Fuzz/Timing, `0` RT token cấm, relocated split-prefix consumer `KDL=ON` & `KDL=OFF`, bắt buộc human safety review trước merge/hardware).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E3-M2-B6-V4/u3-rt-override-wt/repo-core-kernel`, nhánh `e3/rt-live-override`.
- **Parent commit:** `77a145a54b238fb17fd59f9ffd11dac9402d9b0c` (`e1/sdk-020-acceptance`).
- **Local commit:** `f1fd53cff9a54c6515cf8beb43924d13d2fd4072` (`local_commit: true`, không push/merge/hardware).
- **Relocated SDK Prefixes:**
  - `debug_output/E3-M2-B6-V4/sdk-core-021-r3-relocated` (`KDL=ON`, `17` files, `0` `.pdb`, `0` path leaks)
  - `debug_output/E3-M2-B6-V4/sdk-core-021-nokdl-true-relocated` (`KDL=OFF`, `17` files, `0` `.pdb`, `0` path leaks)

## Files & Diff Summary (5 files, +718/-20 = 738 lines <= 800, 1-line CMake VERSION exception, 0 xóa file)
1. `include/robotcore/rt/RtTrajectoryTracker.hpp` *(94 dòng < 100)*: khai báo POD `TrackerStatus`, `TrackerStepOutput`, `RtTrajectoryTracker` (`Init`, `Step`, `Reset`, getters), `BuildTrackedCommand`, `ToString` cùng hệ `static_assert` POD/standard-layout/`noexcept`.
2. `src/rt/RtTrajectoryTracker.cpp` *(266 dòng < 500, `0` RT token cấm)*: thực thi theo dõi thời gian ảo $\tau(t)$ 1 kHz với bất đẳng thức kẹp 3 tầng `Init (0.995 v, 0.990 a) < Step guard (0.999 v, 0.995 a) < SafetyShield HARD_REJECT (1.000 v, 1.000 a)`, giới hạn chain-rule $\Delta\alpha$, chia đôi 12 bước hữu hạn xác định, lockstep nominal khi `override == 1.0`, feed-hold `0.0` dừng êm và đóng gói `RtCommandV1` đi qua `RtCycle::Prepare` + `SafetyShield::Verify`.
3. `tests/test_rt_trajectory_tracker.cpp` *(337 dòng < 500)*: đủ 4 nhóm test safety R3:
   - **Unit:** `Init` guards & từ chối `1.00 * qdd_max` thiếu biên, zero-distance, `1.0` nominal identity, `CRUISE_TRAP_ACCEL` tốc độ cao (`> 2.8 rad/s`) chứng minh chain-rule `d_alpha < 0.003 < 0.004` + feed-hold `0.0` + tăng/giảm `0.5 -> 1.0 -> 0.2 -> 1.0` về đích `< 1e-12 rad`, `NaN`/`Reset()`/`ToString()`.
   - **Property (10k):** 10.000 chu kỳ đổi động `target_override ∈ [0, 1]` (gồm `>= 15` cửa sổ `0.0`) dưới `SafetyShield(HARD_REJECT, đủ 5 cờ safety)` đạt `100%` `RT_VERDICT_ACCEPT`.
   - **Fuzz (10k):** 10.000 ca tiêm bit-corrupt/`NaN`/`±Inf` không crash/throw, fail-closed chuẩn xác.
   - **Timing (100k):** `[RT_TRACKER_STEP_NS] p50=800 p99=1000 max=145200` ns (`p50 = 0.8 µs < 10 µs`, `p99 = 1.0 µs < 50 µs`).
4. `CMakeLists.txt` *(+1/-1 dòng)*: nâng `project(robotcore_kernel VERSION 0.2.1)` giữ tương thích `SameMinorVersion` với `0.2`.
5. `README.md` *(+20/-19 dòng, tổng 99 dòng)*: cập nhật allowlist `12` `.hpp`, `10` `.obj`, version `0.2.1`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **In-tree CTest (`u3_ctest.log`, `u3_tracker_verbose.log`):** **18/18 CTest PASS** (`4/4` `RtTrajectoryTrackerTest` PASS).
- **Strict Local Gate (`u3_gate_strict.log`):** `./scripts/gate_local.sh --strict` **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `2/2 + 18/18 + 4/4` PASS).
- **Relocated Split-Prefix Consumer & Zero-Leak (`u3_checks.json`):** cả `KDL=ON` và `KDL=OFF` đều xuất đúng **17 files** (`12` `.hpp`, `1` `.lib`, `4` `.cmake`), `10` `.obj`, `0` `.pdb`, `3/3` consumer CTest PASS (cả `0.2` compat và `0.2.1` kèm `RtTrajectoryTracker`), `6/6` negative checks (`0.2.2`, `0.0`, `1.0`, `0.3`, `0.1`, `NonExistent`) exit `1`, **`0` path leaks** trên **278 files**.
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-code-reviewer` PASS (`0/0/0`); `brand-spec-reviewer` FAIL (`0/2/2`).
  - Vòng 2 (sau khi đóng toàn bộ findings & re-verify): `brand-spec-reviewer` **PASS** (`0/0/0`), `brand-code-reviewer` **PASS** (`0/0/1` log-hygiene minor đã cập nhật `u3_ctest.log`).

## Limits & Milestone Disposition
- Đóng phần **`M-RT` của `CHAR-DEBT-03`** và mở khóa SDK `0.2.1` cho `E3-U4` / `E3-U5`.
- Bắt buộc **human safety review (`R3`)** trước merge/hardware; giữ nguyên `PENDING_LINUX_HW`.
