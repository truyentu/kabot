# RF06-HOME-WS checkpoint — Home Position & Workspace AABB Validation (Close M2-DEBT-01)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-23

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B3 (`E1-KIN-CFG-B3-V4`: `RF06-HOME-WS` → `RF07-PIEPER-IK` → `E1-TRJ-CFG`), `local_commit: true`.
- **Risk:** `R3` (config safety validation gate quyết định nạp cấu hình robot; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-KIN-CFG-B3-V4/u1-rf06-home-ws-workspace/repo-core-kernel`, nhánh `e1/rf06-home-ws`.
- **Parent commit:** `29beffc5f28ecc8e9444e49dd07cf8b029213945` (`e1/rf05-kin-char`).
- **Local commit:** `daa27b896f22aa4bc29b700aa143c84714bf8be6` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files, +244/-4 = 248 lines << 800, 0 sửa CMakeLists.txt / SafetyConfig.hpp)
1. `include/robotcore/config/RobotPackageLoader.hpp` *(+4/-1, tổng 40 dòng < 100)*: cập nhật comment mô tả hợp đồng `kinematics.home_position_deg` và kiểm tra FK TCP trong workspace AABB (hệ base, không bắt chứa gốc `(0,0,0)`). 0 thay đổi struct/API/includes; giữ nguyên compile-time decoupling khỏi `SafetyShield.hpp` và `ForwardKinematics.hpp`.
2. `src/config/RobotPackageLoader.cpp` *(+47/-3, tổng 304 dòng)*: hợp nhất `ParseVector<N>` (chặn chuỗi ngoặc kép / `!!str` cho `home_position_deg`), thêm `ValidateHomeAndWorkspace` — optional `kinematics.home_position_deg` mặc định `{0..0}` rad, kiểm fail-closed `[q_min, q_max]`, gọi `ComputeForwardKinematics` kiểm TCP nằm trong AABB đóng `!(v >= lo && v <= hi)` (không bắt chứa `(0,0,0)`, không kiểm singularity/torch-angle tại home), publish nguyên tử sau khi mọi kiểm tra PASS (lỗi giữ nguyên `out`).
3. `tests/test_robot_package_loader.cpp` *(+193/-0, tổng 442 dòng)*: kiểm sentinel `home_position` trong `ExpectInvalid`; thêm regression tests cho AABB không chứa `(0,0,0)`, biên đóng bit-exact 6 mặt AABB, custom `home_position_deg` (`J1=+90°`) đối chiếu FK, biên đóng `q_min`/`q_max` đủ 6 khớp kèm `torch_angle_max_deg: 0`, vi phạm từng mặt AABB/joint limits, thiếu `home_position_deg` khi `0 ∉ [q_min, q_max]`, 15 case YAML lỗi/quoted/null/nonfinite, và collinear `+Z` FK overflow kiểm đích danh thông điệp `"home_position forward kinematics failed"`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **Clean Rebuild (`debug_output/E1-KIN-CFG-B3-V4/u1_clean_build.log`):** `--clean-first` 0 warning / 0 error.
- **Strict Local Gate (`debug_output/E1-KIN-CFG-B3-V4/u1_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `0` RT token cấm, `repo-contracts` 2/2, `repo-core-kernel` 13/13, `repo-hardware` 4/4).
- **Direct GTest:**
  - `debug_output/E1-KIN-CFG-B3-V4/u1_loader_test.log`: **12/12 PASSED** (`657 ms`).
  - `debug_output/E1-KIN-CFG-B3-V4/u1_safety_cfg_test.log`: **4/4 PASSED** (`SafetyConfig` 792 B & compile-time decoupling giữ nguyên).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` PASS (`0/0/4`); `brand-code-reviewer` gắn `1 MAJOR` (case `a1/a2 = 1e308` trực giao chưa kích nhánh FK overflow) + `5 MINOR`.
  - Sau khi sửa dứt điểm `MAJOR-1` + toàn bộ `MINOR` và re-verify (`--clean-first` + strict gate + direct tests):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Debt Disposition
- `M2-DEBT-01`: chuyển sang **`CLOSED_ON_BRANCH`** (`e1/rf06-home-ws` @ `daa27b896f22aa4bc29b700aa143c84714bf8be6`; chờ human safety review R3 & merge).
- Bảo toàn nguyên vẹn `SafetyConfig` 792 B, ABI 1, 7 public headers SDK `0.1.0`, `PENDING_LINUX_HW`, `M2-DEBT-02`, `STRUCT-DEBT-02`.
