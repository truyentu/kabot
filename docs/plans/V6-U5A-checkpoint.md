# Checkpoint Unit V6-U5A (`V6-U5A-CORE-SAFETY-SHIELD-V2-AND-RTCYCLE-V2`)

- **Trạng thái:** `COMMITTED_LOCAL_READY` *(PENDING **Human Safety Review `R3 Simulation`** trước merge/HW; `0` merge `m2/m2-03-geometric-jacobian`, `0` push remote; giữ nguyên `PENDING_LINUX_HW`)*
- **Ngày hoàn tất:** 2026-12-08
- **Risk Tier:** `R3` (Safety-critical Hard-RT `0`-heap/`0`-throw `SafetyShield v2` [`j_max` + tập bất biến khoảng phanh $\Omega$ + `WorkspaceZoneMonitor` độc lập, `0` bypass `ADR-004`] & `RtCycle v2` theo dõi gia tốc cát tuyến, CMake SDK `0.12.1 -> 0.12.2` — Antigravity V4 `AGENTS.md` #11–#14)
- **Kế hoạch liên quan:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U5A.md](V6-U5A.md), [V6-U4B-checkpoint.md](V6-U4B-checkpoint.md), [V6-U4A-checkpoint.md](V6-U4A-checkpoint.md), [ADR-004](../../repo-docs/decisions/ADR-004-safety-shield.md), [ADR-006](../../repo-docs/decisions/ADR-006-hard-rt-pod-v1.md), [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Thông Tin Git & Phạm Vi `V6-U5A` (`repo-core-kernel` SDK `0.12.1 -> 0.12.2`, `PROD_DIFF = 782 <= 800`)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u5a-core-safety-shield-v2-wt`
- **Nhánh:** `v6/u5a-core-safety-shield-v2`
- **Local Commit SHA:** `454454b8e54c45264b00a5cc9d665fc6548cd939` (`454454b`)
- **Parent SHA:** `be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0` (`V6-U4B`, `v6/u4b-core-fdcc-admittance`; `repo-core-kernel` root `m2/m2-03-geometric-jacobian @ fb14ba0e` giữ `dirty=0`)
- **Liên kết nguồn pin CMake cho test worktree:**
  - `robotcontracts 0.1.1`: `debug_output/HYBRID-AI-V6-RND/v6-u3-contracts-vla-wt @ 4ba2e49196101738b65a50cbeec89f7b5b636394`
  - `robot_hardware_sim 0.1.1`: `debug_output/HYBRID-AI-V6-RND/v6-u3-hardware-vla-wt @ 4e89d29dbaf44239a5930254334c25ad49d874b2`
- **Tổng diff (`13 files changed, 2185 insertions(+), 48 deletions(-)`):**
  1. **Mã GRC sản phẩm (`PROD_DIFF = 782 <= 800` trên `include/ + src/`, `3/3` public headers `< 100` dòng, `3/3` `.cpp <= 500` dòng):**
     - `include/robotcore/safety/SafetyShieldV2Types.hpp` (`69 < 100` L): `SafetyV2Reason` (`0..13` + `ToString` `noexcept`), `SafetyV2PolicyPod` (`8 B`, `alignof == 1`, mặc định `0` tương thích ngược 100% v1), `SafetyV2DiagnosticsPod` (`120 B`, `alignof == 8`, standard-layout, trivially-copyable, `0` Eigen/VLA/`SafetyDynamicLimits`/`WorkspaceZoneMonitor` headers).
     - `include/robotcore/safety/SafetyShield.hpp` (`85 < 100` L, `+19/-1`) & `src/safety/SafetyShield.cpp` (`377 <= 500` L, `+84/-11`): forward-declare `SafetyDynamicLimitsPod` & `WorkspaceZoneSetPod`, `SafetyInputV2` (`0` cờ bypass, mặc định `estop_active=true`), `alignas(8) uint8_t v2_ext_storage_[2432]{}` (`16 B` header @ `0` + `104 B` dyn @ `16` + `2312 B` zones @ `120`), giữ `std::is_trivially_copyable_v<SafetyShield>`, **`Verify(const SafetyInput&)` ủy thác thẳng sang `Verify(SafetyInputV2)` (`0` đường bypass `ADR-004`)**, thứ tự ưu tiên chuẩn (`E_STOP > SERVO_FAULT > COLLISION > INVALID_CONFIG > INVALID_INPUT > STALE_FEEDBACK > STALE_COMMAND > MISSING_CURRENT_QDD > joint loop > HARD_REJECT > v1 geometry > V2 zones`), và reset `diag.worst_joint_index = -1` khi `reason == NONE`.
     - `src/safety/SafetyShieldV2Internal.{hpp,cpp}` (`70 L`, `444 <= 500` L, private không cài đặt, `0` heap/`0` throw/`0` Eigen/`0` `<chrono>`): chuỗi cát tuyến `j_max` giải tích, tập bất biến phanh $\Omega$ (`ComputeJerkLimitedStoppingEnvelope` đơn điệu toàn cục, fast-path 1 lần gọi + safeguarded Illinois/bisection hỗ trợ cả hành lang nội tại hai phía + hậu kiểm 0-tolerance ULP kèm bước lùi `Ulp(a0)*dt` & `Ulp(j_max)*dt^2` chống triệt tiêu IEEE-754), `WorkspaceZoneMonitor` chạy **độc lập khỏi `geometryEnabled(c)`** cho cả 6R-DH và 3..11-DOF URDF và **luôn trả `REJECT`** trên cả 3 `Strictness`, ánh xạ đúng wire `abi_rt_v1.h` (`0..14`).
     - `include/robotcore/rt/RtCycle.hpp` (`76 < 100` L, `+12`) & `src/rt/RtCycle.cpp` (`221 <= 500` L, `+64/-8`): thêm 9 phương thức cấu hình/truy vấn v2 và theo dõi gia tốc cát tuyến `have_applied_qdd_` + `last_applied_qdd_` (đứng yên `fb.qd == 0` tự cấp `qdd = 0`, đang chuyển động thiếu `SetInitialAcceleration` fail-closed `MISSING_CURRENT_QDD` không che khuất `INVALID_ABI`/`STALE_COMMAND`/`STALE_FEEDBACK`, cập nhật chỉ khi `publish && RT_OP_SETPOINT && fb_seq_advanced`, bảo toàn `RT_OP_HOLD` đang giảm tốc, xóa trên `REJECT`/`STALE`/`INVALID_ABI`), giữ nguyên `PreparedCycle`, `RtRollbackEventPod` (`376 B`), và decoupling `RtCycle.hpp`.
  2. **CMake, Packaging, Docs & Tests:**
     - `CMakeLists.txt` (`0.12.1 -> 0.12.2`, `SameMinorVersion`), `README.md` (`34 .hpp`, `39` files, `45 .obj`).
     - `tests/test_safety_shield_v2_jerk_omega_zones.cpp` (`+1309` L): bộ `R3` 4 nhóm (`Unit` / `Property` 10,500 mẫu + `0`-heap 4 overloads + vòng kín `VlaRuckigAdapter`+`FdccAdmittance`+`RtCycle` tái dựng `clamped_qdd` sau `CLAMP` / `Fuzz` 10,500 mẫu / `Timing` v1 & v2 `ACCEPT` & v2 `CLAMP`) + 5 nhóm test hồi quy cho triệt tiêu IEEE-754, hành lang $\Omega$ nội tại, ưu tiên `INVALID_ABI`/`STALE_*`, và `worst_joint_index`.
     - `tests/test_rt_cycle_vla_decoupling.cpp` (`+8`: bổ sung `!IsComplete<WorkspaceZoneSetPod>` tổng `28` checks), `tests/sdk_consumer/{CMakeLists.txt,main.cpp}` (`0.12.2`, bổ sung `!IsComplete` cho `SafetyShieldV2Types` trong `config_only`, smoke v2).
  3. **Files Cấm Sửa (`0` diff):** `SafetyConfig.hpp` (`sizeof == 792`, `25 offsetof`), `SafetyDynamicLimits.{hpp,cpp}`, `WorkspaceZoneMonitor.{hpp,cpp}`, `FdccAdmittance.*`, `VlaRuckigAdapter.*`, `NdofKinematics.*`, `NdofSolverInternal.*`, `RtSeamCorrection.*`, `RobotPackageLoader.*`, `third_party/ruckig/`, `9/9` file niêm phong, `ADR-001..011`, và `9/9` code repos chính tại root (`dirty = 0`).

---

## 2. Bằng Chứng Kiểm Chứng Hậu Sửa Cuối (`454454b8`)

| Hạng mục kiểm chứng | Kết quả | Chi tiết |
|---|---|---|
| **Trần `PROD_DIFF` & Public Headers** | **PASS (`782 <= 800`)** | `SafetyShieldV2Types.hpp=69`, `SafetyShield.hpp=85`, `RtCycle.hpp=76` (`3/3 < 100 L`); `SafetyShield.cpp=377`, `SafetyShieldV2Internal.cpp=444`, `RtCycle.cpp=221` (`3/3 <= 500 L`); tổng `include/+src/` = `782 <= 800`. |
| **MSVC Release `/W4 /WX` & Worktree CTest** | **`0W/0E`, `41/41` PASS** | Toàn bộ 41 CTest trên `v6-u5a-build` (Release) PASS 100% (trực tiếp xác minh `test_safety_config_api` `sizeof==792` & `25 offsetof`, `test_rt_cycle_vla_decoupling` `1/1`, `test_safety_shield_v2_jerk_omega_zones` `10/10`). |
| **R3 4-nhóm (`test_safety_shield_v2_jerk_omega_zones`)** | **`10/10` PASS (`245 ms`)** | Bẫy `0`-heap 4 overloads **`0` alloc**; Property `10,500` mẫu `0` vi phạm 0-tolerance; Fuzz `10,500` mẫu `0` lỗi; vòng kín `VlaRuckigAdapter`+`FdccAdmittance`+`RtCycle` (`CLAMP` + `StepStop2`) PASS; **Timing (10k mẫu, Windows Release):** `Shield_v1_Geom_ACCEPT p50=3.9 / p99=6.2 µs`, `Shield_v2_All_ACCEPT p50=2.2 / p99=3.7 µs`, `Shield_v2_OmegaIllinois_CLAMP p50=4.0 / p99=6.8 µs`, `RtCycle_v2_All_ACCEPT p50=2.5 / p99=4.3 µs` (toàn bộ `<< 10 µs p50 / << 50 µs p99`). |
| **Adversarial Break Probes Độc Lập** | **`0` bugs (`3/3` PASS)** | `probe3` (`0` false-reject triệt tiêu IEEE-754 sau bản vá, giảm từ 455 về 0), `probe2` (`0` bugs, 2,000 điểm biên $\Omega$), `probe` (820k điểm đơn điệu + 60k mẫu cực biên `soundness_fails=0, false_rejects=0`). |
| **Isolated No-Exceptions Smoke & `/showIncludes`** | **PASS (`0/0/0` hits)** | `noexcept_shield_v2_smoke`: `rc=0` (`NOEXCEPT_SHIELD_V2_SMOKE_OK` với `/W4 /WX /EHs-c- /D_HAS_EXCEPTIONS=0`); `/showIncludes`: `v2_types_rc=0 / 0 hits`, `v2_internal_rc=0 / 0 hits`, `rt_rc=0 / 0 hits`; `rt_scan_hits = 0`. |
| **Relocated Split-Prefix Consumer `0.12.2` & Audit JSON** | **PASS (`6/6` pos, `10/10` neg, `0` leak)** | Bằng chứng [v6_u5a_audit.json](../../debug_output/HYBRID-AI-V6-RND/v6-u5a-reloc-audit/run3/v6_u5a_audit.json): `orig_*_absent = 4/4 true`; `6/6` positive consumers (`kdl_on_{012,0120,0121,0122}`, `kdl_off_{012,0122}`) đều PASS **`4/4` CTests**; **`10/10` negative fail-closed**; inventory **`39` files (`34 .hpp`, `0 .pdb`, `0` internal/Ruckig/ContactWallBench)**, **`45 .obj`** (`has_v2_internal_obj: true`); **`0` path leaks** (`0/5`, `0/118`, `0/118`). |
| **`./scripts/gate_local.sh --strict`** (Git Bash, Win/MSVC) | **`LOCAL_GATE: PASS`** | `Protected checksums: 9/9 PASS`; `0` token cấm RT/safety; `repo-contracts: 2/2`, `repo-core-kernel: 35/35 [16.73 s]`, `repo-hardware: 4/4` CTest PASS. |
| **Dual Independent Read-Only Subagent Review (`R3`)** | **`2/2 VERDICT: READY`** | `brand-spec-reviewer` (`46b1f185`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR`); `brand-code-reviewer` (`96ac302e`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 3 MINOR`). Các `MINOR` phi-chặn ghi tại `DEBT.md` (`V6-U5A-DEBT-01`). |
| **Vệ sinh Git & Sibling Repos** | **PASS (`9/9` clean)** | `git diff --cached --check` exit `0`, worktree sạch sau commit `454454b8e54c45264b00a5cc9d665fc6548cd939` (parent `be3fd0d67d0b4a56186ce6a459a03ed5fe769ab0`); `9/9` code repos chính tại root `dirty = 0`; `0` merge, `0` push, `0` xóa file. |

---

## 3. Giới Hạn Còn Lại, Cổng Bắt Buộc & Bước Tiếp Theo (`V6-U5B`)

- **Cổng bắt buộc còn hiệu lực:**
  1. **Human Safety Review (`R3 Simulation`)** bắt buộc trước khi merge chuỗi nhánh `V6-U4A @ 75daf99f` → `V6-U4B @ be3fd0d6` → `V6-U5A @ 454454b8` vào `m2/m2-03-geometric-jacobian` hoặc chạy phần cứng thật (`AGENTS.md` #12; `.claude/rules/safety.md` #6).
  2. Giữ nguyên **`PENDING_LINUX_HW`** (chưa có Linux `PREEMPT_RT` >= 60 s idle/loaded và GCC/`gcovr` 100% line+branch coverage thật; thuộc `V6-U9`).
- **Nợ kỹ thuật phi-chặn mới:** Ghi nhận **`V6-U5A-DEBT-01`** trong `DEBT.md` (3 điểm `MINOR` phi-chặn từ Dual Review + lưu ý vận hành dùng `VlaRuckigAdapter::StepStop2` thay vì lặp `RT_OP_HOLD` thô khi bật `enforce_jerk = 1u` + nhắc duyệt dọn thư mục audit cũ để nới dung lượng ổ `E:` hiện còn `~500 MB` trước `V6-U5B`).
- **Bước tiếp theo (`Unit V6-U5B`, `R3`, `repo-core-kernel` SDK `0.12.2 -> 0.13.0`):**
  - Tạo worktree xếp chồng từ `V6-U5A @ 454454b8e54c45264b00a5cc9d665fc6548cd939` (nhánh `v6/u5b-core-cbf-qp11`), triển khai clean-room C++17 `0`-heap **`NdofCbfQp11`** (`n <= 11`, `M <= 128`, Goldfarb-Idnani dual active-set với `2n <= 22` cận hộp ngầm `±e_i`, 2 chế độ `NOMINAL_JOINT_VEL_OSCBF` / `DESIRED_TWIST_WORKCELL`, 3 Jacobian tách bạch, 6-plane `OUTSIDE_STOP` + Euclidean SDF `INSIDE_STOP` + `AxisZonePod` + cầu va chạm `<= 16` cặp + $\mu(\mathbf{q})$ + Backup Braking có `j_max` + kiểm kín vòng `1 kHz` `Ruckig + FDCC 5A/5B + NdofCbfQp11 → SafetyShield v2 → RtCycle + ContactWallBench`).
