# CHAR-02-SCALAR-V4 checkpoint — Independent Executable Characterization (`DoubleSCurveProfile`)

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; DECISION_ADAPT_CONDITIONAL; PENDING_LINUX_HW
Last updated: 2026-11-22

> Bản ghi lịch sử V3 (`REVIEW_PENDING`) được giữ nguyên chỉ đọc tại `docs/plans/CHAR-02-SCALAR-checkpoint.md` và `docs/surveys/CHAR-02-SCALAR-results.md`.

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B1-Dài (`RF03-CORE-PKG` → `RF04-SDK-CONSUMER` → `CHAR-02-SCALAR`), `local_commit: true`.
- **Risk:** `R2` (executable characterization harness độc lập; không sửa production `CMakeLists.txt`, `src/` hay `include/`; không sửa hay copy code controller cũ).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E0-SDK-PKG-V4/char02-workspace/repo-core-kernel`, nhánh `e1/char-02-scalar`.
- **Parent commit:** `224467b7d92bd3c822b6e0e35dbf1ab537d26dc5` (`e0/rf04-sdk-consumer`).
- **Local commit:** `145c2f9d66c2d749bde6e64e36ba26228b521dea` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files mới, +498/-0 = 498 lines << 800, 0 tracked modified)
1. `tests/characterization/CMakeLists.txt` *(mới, 47 dòng)*: standalone CMake C++17 (`CXX_EXTENSIONS OFF`), VS 17 2022 x64 Release `/W4 /WX /fp:precise /utf-8` (non-MSVC `-ffp-contract=off`), bắt buộc `-DLEGACY_TRAJECTORY_DIR=...`, khóa SHA-256 2 file legacy + `CMAKE_CONFIGURE_DEPENDS`, 0 `GTest`/FetchContent/install, đăng ký CTest.
2. `tests/characterization/test_double_s_scalar.cpp` *(mới, 418 dòng < 460)*: `SelfCheckOracleFixtures` (15 pre-flight fatal self-checks trên `seed.dur` trước SUT), independent analytic Heaviside evaluator (`O-A`), 3 fixture (`TRI`, `ACC`, `CRUISE`) × 4 biến thể (`base_rad`, `translated_q0_10`, `reflected`, `unit_deg`), frozen rad budgets, `T-minus` unclamped `q/v/a/j`, interior fractions, one-sided limits, 201-point timeline, analytic extrema, 54 domain/replan checks, và 11 `[OBS]` policy observations tách biệt.
3. `tests/characterization/README.md` *(mới, 33 dòng)*: hướng dẫn chạy (`--no-tests=error`), SHA-256 nguồn cũ, domain/budgets và giới hạn.
- Báo cáo phân tích & quyết định: `docs/surveys/CHAR-02-SCALAR-V4-results.md`.

## Verification Evidence (Windows/MSVC Release `/W4 /WX /fp:precise`)
- **Legacy SHA-256 Lock (`char02_checks.json`):** `legacy_sha256_pre_configure` và `legacy_sha256_post_run` khớp 100% cả 2 file (`DoubleSCurveProfile.hpp`: `26be061b...`, `DoubleSCurveProfile.cpp`: `0cf80ac2...`); negative test thiếu `LEGACY_TRAJECTORY_DIR` (`char02_neg_nodir.log`) fail-closed `exit_code=1`.
- **Standalone Build & CTest (`char02-scalar-build-v2`, `char02_ctest.log`, `char02_direct_run.log`):**
  - **1/1 CTest PASS** (`exit_code=0`, 0 warning).
  - **`math_checks = 23,751` (`0` fail)** (15 oracle pre-flight self-checks + 23,736 SUT checks); **`domain_checks = 54` (`0` fail)**; **`observations = 11`**.
  - Tái hiện thực nghiệm `CHAR-DEBT-01`: `valid_TRI(t=NaN) -> NONFINITE (nan, nan, nan, 8)`, `t=±Inf -> clamped finite`, `after_failed_replan -> stale qStart=0 finite`.
- **Strict Local Gate (`char02_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-code-reviewer` PASS (0 BLOCKER, 0 MAJOR, 4 MINOR); `brand-spec-reviewer` gắn 1 MAJOR (`SPEC-M1`: bổ sung fatal pre-flight self-check cho oracle fixtures) + 3 MINOR.
  - Sau khi khắc phục toàn bộ MAJOR + MINOR và re-verify đầy đủ (`char02-scalar-build-v2` + `char02_gate_strict.log` + `char02_checks.json`):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 blocking`).

## Decision & Debt Disposition
- **Quyết định cho Batch B2 (`E1` trajectory):** **`ADAPT_CONDITIONAL`** (xem chi tiết 4 điều kiện bắt buộc tại `docs/surveys/CHAR-02-SCALAR-V4-results.md`).
- Giữ nguyên `CHAR-DEBT-01..03` ở trạng thái **OPEN** (cập nhật thêm bằng chứng tái hiện thực nghiệm vào `CHAR-DEBT-01`), giữ `license/provenance: UNVERIFIED` và `PENDING_LINUX_HW`.
