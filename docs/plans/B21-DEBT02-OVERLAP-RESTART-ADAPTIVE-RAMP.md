# Plan: `B21-DEBT02-OVERLAP-RESTART-ADAPTIVE-RAMP` (`R3` — Motion Restart Hardening)

- **Trạng thái:** `COMMITTED_LOCAL_READY_PENDING_R3_HUMAN_SAFETY` *(nhánh `debt/b21-overlap-restart-adaptive` @ `1a44c8f61c21cfa14c7429dd488a9c47f2b85a12`, parent `b63cb525`, worktree `debug_output/B21-DEBT02-RESTART/app-restart-wt`, `WT_DIRTY = 0`; `CPP_LINES = 488 <= 490 L`, `PROD_DIFF = 104 <= 150 L`, MSVC Release `/W4 /WX` `0W/0E`, `test_spline_multipass_restart --gtest_repeat=3` `24/24 PASS`, `test_spline_cell_ipc_and_debt01 --gtest_repeat=5` `20/20 PASS` [`168.89 s`, `LEAKED_PROCS = 0`], `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS` [`9/9`, `4/4 + 42/42 + 8/8`], Round-2 Dual Read-Only Review `2/2 VERDICT: READY` [`9c451722` `0/0/0` & `be536fb9` `0/0/0`]; `9/9` root code repos `dirty = 0`; dừng chờ Human Safety Review `R3 Simulation` trước merge `main`; xem `docs/plans/B21-DEBT02-OVERLAP-RESTART-ADAPTIVE-RAMP-checkpoint.md`)*
- **Last updated:** 2026-12-09
- **Risk Tier:** `R3` (Non-RT motion overlap-restart trajectory planner dưới `SafetyShield`; giữ nguyên 100% `VerifyFullRtShieldN` & `SafetyShield`, bắt buộc Human Safety Review `R3 Simulation` trước merge `main`)
- **Mục nợ đóng:** `B21-DEBT-02` (`BuildSeamOverlapRestartPlan` bị `SAFETY_REJECTED` tại `halted_step >= 3990` / cầu nâng interpass + flake `sleep(160 ms)` tại `tests/test_spline_cell_ipc_and_debt01.cpp:201`)
- **Base Commit:** `repo-controller-app main @ b63cb52594f242d14e78f12550b11739c430c8f6`

## 1. Thiết kế kỹ thuật (Zero Loosening of `SafetyShield`)

1. **Nội suy cubic Hermite $C^1$ đơn điệu trong `BuildSeamOverlapRestartPlan` (`SplineMultiPassAndRestartPlanner.cpp`):**
   - Thay nội suy tuyến tính từng đoạn ở `sample_src(tau, blend)` bằng cubic Hermite $C^1$ với tiếp tuyến giới hạn đơn điệu Fritsch-Carlson (`m = 0` khi đổi dấu hoặc điểm dừng `k == n_src - 1`, ngược lại `0.5 * (d_in + d_out)` kẹp trong `2.0 * min(|d_in|, |d_out|)`).
   - Loại bỏ gai gia tốc tại các bước cắt $\tau$ nguyên, bảo đảm `nq[u]` không bao giờ vọt vượt `[min(qa, qb), max(qa, qb)]`, và chốt bit-exact `tau = static_cast<double>(h_ramp)` tại `k == 2 * h_ramp`.
2. **Chọn thích ứng `h_ramp` qua tiền kiểm động học $O(H)$:**
   - Duyệt bậc thang hữu hạn `h_ramp` ∈ `{40, 80, 120, 180, 260, 400, 600, 900, 1400}` (chỉ nhận ứng viên thỏa `rem > h_ramp + 4` và `rem + h_ramp + 4 <= kMaxTotalSteps`).
   - Tiền kiểm từng bước đoạn ramp `1..2*h_ramp` và bước nối `overlap_step + h_ramp + 1` theo đúng giới hạn `q_min/q_max` (+ `ep.e1/e2` nếu 8 trục), `kVelM * qd_max`, `kAccM * qdd_max`, và trần tốc độ TCP `MaxTcpCap(sc, t1_req)`.
   - Giữ `h_ramp = 40` cho các ca giữa mối hàn bình thường (bảo toàn 100% tốc độ danh định & hiệu năng) và tự động giãn khi `overlap_step..overlap_step + h_ramp` chạm đoạn nâng rút / cầu PTP interpass / weave dốc / `q_err`.
3. **Fallback `DoubleSScalar` giới hạn động `v_tau`/`a_tau`/`j_tau`:**
   - Kích hoạt khi đuôi ngắn (`rem` nhỏ) hoặc không bậc `Smooth5` nào thỏa tiền kiểm động học.
   - Tính cực trị vận tốc khớp & TCP thực trên `source_traj[overlap_step..end]`, khởi tạo `v_rate`/`a_rate` hợp lệ, và lặp giảm tốc tối đa 6 vòng (`ratio > 1.0`) bao gồm cả bước phanh về vận tốc 0 ở cuối quỹ đạo; vượt `kMaxTotalSteps` hoặc 6 vòng vẫn không đạt -> fail-closed `PLAN_FAILED`.
4. **Hàng rào an toàn cuối cùng giữ nguyên 100%:**
   - Gọi nguyên bản `CheckTrajectoryWorkspaceZones` và `VerifyFullRtShieldN(pkg, rst, t1_req, max_spd)` (tuyệt đối `0` sửa `VerifyFullRtShieldN` hay `SafetyShield`).
5. **Ổn định test B18 & mở rộng bộ test `R3` 4 nhóm:**
   - `tests/test_spline_multipass_restart.cpp`: thêm regression tests Unit/Property/Fuzz/Timing cho `halted_step >= 3990` (cuối Pass 1 -> cầu nâng interpass), giữa cầu PTP interpass, Pass 2 weave, đuôi ngắn `200 mm/s`, `q_err = ±0.95e-3 rad`, 6R/8-trục/payload-derated, fuzz fail-closed và timing.
   - `tests/test_spline_cell_ipc_and_debt01.cpp:200-202`: thay `sleep(160 ms)` mù bằng vòng chờ ngắn có kiểm soát giữ đúng giữa Pass 1 (`arc_on == true` & `current_segment == 1`, `0` xóa/nới assertion cũ).

## 2. Files Allowed (`PROD_DIFF <= 150 L << 800 L`, `0` sửa `.hpp` & `CMakeLists.txt`)

1. `repo-controller-app/src/planning/SplineMultiPassAndRestartPlanner.cpp` *(<= `490 L <= 500 L`, `0` sửa `VerifyFullRtShieldN`)*
2. `repo-controller-app/tests/test_spline_multipass_restart.cpp`
3. `repo-controller-app/tests/test_spline_cell_ipc_and_debt01.cpp`
4. Docs: `docs/plans/B21-DEBT02-OVERLAP-RESTART-ADAPTIVE-RAMP.md`, `docs/plans/B21-DEBT02-OVERLAP-RESTART-ADAPTIVE-RAMP-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`.

## 3. Verification & Done Criteria (`R3`)

- MSVC Release `/W4 /WX` **`0W/0E`** (link `debug_output/HYBRID-AI-V6-RND/reloc_w2_consolidated`), `0` sửa `CMakeLists.txt` & `.hpp`.
- Red-Green proof: tái hiện `SAFETY_REJECTED` trước bản vá trên ca `halted_step` sát cầu nâng interpass, sau bản vá PASS `100%`.
- `test_spline_multipass_restart --gtest_repeat=3` PASS (`0` fail, đủ 4 nhóm `R3`).
- `test_spline_cell_ipc_and_debt01 --gtest_repeat=5` PASS (`0` flake, `LEAKED_PROCS = 0`).
- `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS`** (`9/9` checksums, `4/4 + 42/42 + 8/8`).
- Dual Independent Read-Only Review (`brand-spec-reviewer` & `brand-code-reviewer`): **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`).
- 1 local commit sạch trên nhánh `debt/b21-overlap-restart-adaptive` (`0` merge `main`, `0` push remote, `9/9` root code repos `dirty = 0`, dừng trình Human Safety Review `R3 Simulation`, giữ `PENDING_LINUX_HW`).
