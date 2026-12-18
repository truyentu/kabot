# RF05-KIN-CHAR checkpoint — Standalone Legacy vs. Core Kinematics/IK Characterization

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; DECISION_BUILD_CLEAN_ROOM_FOR_RF06_RF07; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B2 (`E1-TRJ-SCALAR` → `E1-TRJ-PTP6` → `RF05-KIN-CHAR`), `local_commit: true`.
- **Risk:** `R2` (standalone characterization harness + báo cáo quyết định kiến trúc Batch B3; 0 sửa đổi production `CMakeLists.txt`/`src/`/`include/`).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-TRJ-KIN-B2-V4/u3-rf05-kin-workspace/repo-core-kernel`, nhánh `e1/rf05-kin-char`.
- **Parent commit:** `7e9a5cb655d075b4442d5dc2c2ba22b3565febe5` (`e1/trj-ptp6`).
- **Local commit:** `29beffc5f28ecc8e9444e49dd07cf8b029213945` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files mới, +591/-0 = 591 lines <= 800, 0 tracked modified)
1. `tests/characterization_kinematics/CMakeLists.txt` *(mới, 69 dòng)*: dự án CMake độc lập (0 GTest, 0 sửa `repo-core-kernel/CMakeLists.txt`), khóa cứng SHA-256 không-cache + `CMAKE_CONFIGURE_DEPENDS` trên `AnalyticalKinematics.{hpp,cpp}` tại `-DLEGACY_KINEMATICS_DIR` (fail-closed `FATAL_ERROR`), biên dịch harness + 3 `.cpp` động học core mới dưới `/W4 /WX /fp:precise /utf-8`, tách biệt file legacy chỉ đọc vào object target `legacy_analytical_kinematics`.
2. `tests/characterization_kinematics/test_kinematics_char.cpp` *(mới, 491 dòng < 500)*: đối chiếu 3 chiều (**Independent Analytic Standard-DH Oracle** ↔ **Core mới `ComputeForwardKinematics`/`ComputeGeometricJacobian`** ↔ **Legacy `AnalyticalKinematics`**) với tích lũy lỗi `NaN`-propagating (`MaxErr`), kiểm trực giao `IsRigidSO3` fail-closed, góc trắc địa Rodrigues `atan2` trên toàn miền `[0, π]`, `10` pre-flight oracle self-checks (gồm `planar quarter-turn` `q != 0` có `sign = ±1` và Jacobian FD có TCP khác 0), FK/Jacobian 3 chiều + Generic 6R non-zero ZYX TCP, multi-branch IK round-trip (tới 8 nhánh), `computeIKNearest`, `computeWeldingIK` non-trivial tool-Z spin (`|psi| > 0.1`), domain checks (unreachable, partial & full joint-limit rejection `raw > 0 && filt == 0`, Core fail-closed `NaN`/`±Inf`), và `8` `[OBS]` tách biệt (kỳ dị cổ tay/vai/khuỷu + `NaN`/zero-quat trên legacy).
3. `tests/characterization_kinematics/README.md` *(mới, 31 dòng)*: hướng dẫn build/chạy, SHA-256 pins, quy ước `mm`/`rad` + Standard-DH + ZYX TCP, ngân sách sai số cố định và cảnh báo tĩnh tránh `normalizeAngle(±Inf)`.
4. **Báo cáo ngoài core repo:** `docs/surveys/RF05-KIN-CHAR-results.md` (kết quả đo, kiểm toán tĩnh `KDLKinematics.{hpp,cpp}` + `AnalyticalIK.hpp` và bảng quyết định `KEEP`/`BUILD`/`DEFER` cho Batch B3 `RF06` + `RF07`).

## Verification Evidence (Windows/MSVC Release `/W4 /WX /fp:precise /utf-8`, VS 17 2022 x64, MSVC 19.40)
- **SHA-256 Lock & Negative Configure Checks (`debug_output/E1-TRJ-KIN-B2-V4/u3_checks.json`, `u3_neg_nodir.log`, `u3_neg_badhash.log`):**
  - 5/5 file legacy khớp SHA-256 100% trước và sau thực thi (`AnalyticalKinematics.{hpp,cpp}`, `KDLKinematics.{hpp,cpp}`, `AnalyticalIK.hpp`).
  - Thiếu `-DLEGACY_KINEMATICS_DIR` (`exit = 1`) và sai SHA-256 (`exit = 1`) đều fail-closed.
- **Standalone Clean Build & CTest (`u3_char_build.log`, `u3_char_ctest.log`, `u3_char_direct.log`):**
  - Clean rebuild (`--clean-first`) toàn bộ 5 TU: 0 warning / 0 error.
  - CTest `char_kinematics --no-tests=error`: **`1/1 PASS`**.
  - Tổng kiểm chứng: **`241` checks / `0` fail** (`oracle=10`, `fk=42`, `jac=42`, `ik=137`, `domain=10`) + **`8` `[OBS]`**.
  - `MAX_ERR`: `fk_core_pos_mm=0.000e+00`, `fk_leg_pos_mm=0.000e+00`, `fk_rot=6.661e-16`, `jac_core=0.000e+00`, `jac_leg=0.000e+00`, `jac_cross=0.000e+00`, `ik_pos_mm=1.031e-12`, `ik_ori_rad=7.270e-16`, `max_branches=8`.
- **Production Strict Gate (`debug_output/E1-TRJ-KIN-B2-V4/u3_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 13/13, `repo-hardware` 4/4).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` gắn 3 MAJOR + 4 MINOR; `brand-code-reviewer` gắn 2 MAJOR + 6 MINOR (mô tả `KDLKinematics.cpp` & `ASSET-D03`, `NaN`-safe `MaxErr`, thiếu `planar quarter-turn` trong pre-flight, chặn trên `8.527e-14`, `unreachable_with_limits`, non-trivial `welding_ik` spin, clean build log).
  - Sau khi khắc phục toàn bộ MAJOR + MINOR và re-verify (`--clean-first` + CTest + `u3_checks.json` + `gate_local.sh --strict`):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Quyết định cho Batch B3 & Giới hạn
- **Chốt tại `docs/surveys/RF05-KIN-CHAR-results.md`:** `KEEP` Core FK/Jacobian; `BUILD` `RF06` (home/workspace check dùng `ComputeForwardKinematics`); `BUILD` clean-room config-driven Pieper 6-DOF IK cho `RF07` (không copy legacy vì `license: UNVERIFIED` + lỗi `NaN` trả 8 nghiệm `NaN`, zero-quat trả 3 nghiệm giả, `normalizeAngle(±Inf)` treo vô hạn, `std::vector` heap, bỏ lọt kỳ dị vai/khuỷu); `DEFER` legacy `KDLKinematics` & `AnalyticalIK.hpp`.
- `SURVEY-DEBT-02` được bổ sung bằng chứng thực nghiệm và giữ `OPEN` chờ triển khai `RF06`/`RF07`; giữ nguyên `PENDING_LINUX_HW` và `license/provenance: UNVERIFIED` của nguồn controller cũ.
