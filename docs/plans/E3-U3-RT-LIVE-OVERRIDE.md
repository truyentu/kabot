# Plan: E3-U3-RT-LIVE-OVERRIDE — Clean-Room `RtTrajectoryTracker` Live Speed Override & SDK `0.2.1`

Trạng thái: APPROVED_IN_EXECUTION — Batch B6 (`E3-M2-B6-V4`), Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
Last updated: 2026-11-23

## Scope & Governance
- **Task ID:** `E3-U3-RT-LIVE-OVERRIDE` (Unit 3/5 của Batch B6 `E3-M2-B6-V4`, đóng phần **`M-RT` của `CHAR-DEBT-03`**)
- **Risk:** `R3` (mã nguồn Hard-RT trong `repo-core-kernel/src/rt/` và public header `include/robotcore/rt/`; bắt buộc `0` RT token cấm, đủ 4 nhóm test safety Unit/Property/Fuzz/Timing `p50 < 10 µs`, `p99 < 50 µs`, `./scripts/gate_local.sh --strict` PASS, relocated SDK `0.2.1` consumer + zero-leak audit PASS, soát chéo read-only `brand-spec-reviewer` & `brand-code-reviewer` PASS `0 BLOCKER / 0 MAJOR`, và gắn `PENDING_HUMAN_SAFETY_REVIEW_R3` trước merge/hardware).
- **Repo / Parent / Branch:** `repo-core-kernel`, parent `77a145a54b238fb17fd59f9ffd11dac9402d9b0c` (`e1/sdk-020-acceptance`) → nhánh `e3/rt-live-override` tại `debug_output/E3-M2-B6-V4/u3-rt-override-wt/repo-core-kernel` (`local_commit: true`, `0` xóa file, không push/merge/hardware).
- **Files Allowed (5 files kèm ngoại lệ hẹp 1 dòng `VERSION 0.2.1` trong `CMakeLists.txt`, tổng diff <= 800 dòng, header < 100 dòng, `.cpp` < 500 dòng):**
  1. `include/robotcore/rt/RtTrajectoryTracker.hpp` *(mới, < 100 dòng)*
  2. `src/rt/RtTrajectoryTracker.cpp` *(mới, < 500 dòng, `0` RT token cấm — tự động vào GLOB & quét bởi `gate_local.sh --strict`)*
  3. `tests/test_rt_trajectory_tracker.cpp` *(mới, < 500 dòng, tự động vào GLOB)*
  4. `CMakeLists.txt` *(đúng 1 dòng ngoại lệ đã duyệt: `VERSION 0.2.0` → `VERSION 0.2.1`)*
  5. `README.md` *(cập nhật allowlist **12** `.hpp`, archive **10** `.obj`, version `0.2.1`)*
- **Scope OUT:** Không sửa `SafetyShield.{hpp,cpp}`, `RtCycle.{hpp,cpp}`, `JointPtp6.{hpp,cpp}`, `tests/sdk_consumer/*`, `abi_rt_v1.h`, 9 file niêm phong hay 6 repo gốc; giữ nguyên `PENDING_LINUX_HW`.

## Design & RT Safety Invariants (`F018`, `F019`, `CHAR-DEBT-03 M-RT`)
1. **POD Fixed-Storage & Hard-RT Discipline:**
   - `RtTrajectoryTracker`, `TrackerStepOutput`, `TrackerStatus` là trivially copyable, standard-layout POD (`static_assert`), 100% `noexcept`, `0` heap/vector/string/throw/mutex/I/O/system-clock.
   - `Init(safety_cfg, plan, start_q, initial_override = 1.0)` kiểm chứng `safety_cfg` (`num_joints == 6`, `cycle_ns == plan.cycle_ns`), kiểm chứng `plan` qua `SampleJointPtp6(0)` & `SampleJointPtp6(T)`, kiểm khớp `start_q` với `s0.q` (`<= 1e-6 rad`), kiểm đỉnh vận tốc/gia tốc của `plan` thỏa biên an toàn rời rạc (`peak_v * r <= 0.995 * qd_max`, `peak_a * r^2 <= 0.990 * qdd_max`) và `initial_override ∈ [0.0, 1.0]`; lỗi giữ nguyên trạng thái fail-closed.
2. **Chain-Rule Bounded Virtual-Time Tracking $\tau(t)$:**
   - Mỗi chu kỳ 1 kHz, `Step(fb_q, fb_qd, target_override, out)` kiểm tra `target_override ∈ [0.0, 1.0]` hữu hạn, `fb_q`/`fb_qd` hữu hạn và sai lệch theo dõi `|fb_q[i] - expected_q_[i]| <= 1e-4 rad` (vượt ngưỡng hoặc `NaN` chốt `FAULTED` fail-closed).
   - Giới hạn tốc độ biến thiên tỷ lệ thời gian $\Delta\alpha$ theo gia tốc còn dư từng trục $\ddot{q}_i = q''_i(\tau)\alpha^2 + q'_i(\tau)\dot{\alpha}$ kết hợp hậu kiểm sai phân hữu hạn rời rạc (kèm chia đôi 12 bước hữu hạn xác định nếu cần) theo bất đẳng thức kẹp `Init (0.995 v, 0.990 a) < Step guard (0.999 v, 0.995 a) < SafetyShield HARD_REJECT (1.000 v, 1.000 a)` để bảo đảm mọi `plan` được `Init` nhận đều khả thi suốt hành trình và luôn thỏa `|wanted_qd| <= 0.999 * qd_max`, `|wanted_qd - fb_qd| <= 0.995 * qdd_max * dt`.
   - Hỗ trợ `target_override == 0.0` (feed-hold giảm tốc êm về `qd == 0` giữ nguyên $\tau$), tăng tốc mượt khi nâng lại `target_override > 0`, khôi phục chính xác quỹ đạo gốc khi `initial_override = target_override = 1.0`, và hội tụ đúng đích `q1` (`qd == 0`, `finished = true`).
   - `BuildTrackedCommand(step_out, seq, ts_ns, out_cmd)` đóng gói `RtCommandV1` (`RT_OP_SETPOINT`, `override_pct = 1.0f`) đi thẳng vào `RtCycle::Prepare` + `SafetyShield::Verify` (không bao giờ bypass Shield).

## Verification Plan
1. TDD Red → Green trên `tests/test_rt_trajectory_tracker.cpp` với đủ **4 nhóm test safety R3**:
   - **Unit:** `Init` valid/invalid, `1.0` identity vs `SampleJointPtp6Step`, live `1.0 -> 0.0` feed-hold dừng êm giữa chặng -> `0.35 -> 1.0` hoàn tất đúng đích `q1` (`< 1e-12 rad`), `NaN`/out-of-range override/diverged feedback fail-closed, zero-distance plan.
   - **Property (10k):** 10.000 bước ngẫu nhiên đổi `target_override ∈ [0, 1]` qua trọn vòng `RtTrajectoryTracker -> RtCycle::Prepare -> SafetyShield(HARD_REJECT, đủ 5 cờ safety bật)` đạt `100%` `RT_VERDICT_ACCEPT`, `0` vi phạm giới hạn khớp/workspace/singularity/process speed.
   - **Fuzz (10k):** 10.000 ca tiêm `NaN`/`±Inf`/random override/corrupted feedback -> `0` crash, `0` throw, fail-closed chuẩn xác.
   - **Timing:** 100.000 chu kỳ `Step` đo `p50 < 10 µs`, `p99 < 50 µs`.
2. Clean build `--clean-first` MSVC Release `/W4 /WX`, `18/18` core CTest PASS, relocated split-prefix `robotcore_kernel 0.2.1` consumer (`KDL=ON` & `KDL=OFF`, cả `0.2` compat lẫn `0.2.1`, `6/6` negative versions `0.1`, `0.2.2`, `0.3`, `1.0`, `0.0`, `NonExistent`, `12` `.hpp`, `10` `.obj`, `0` `.pdb`, `0` leaks), `./scripts/gate_local.sh --strict` PASS và dual read-only review PASS trước local commit.
