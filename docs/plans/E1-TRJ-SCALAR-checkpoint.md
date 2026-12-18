# E1-TRJ-SCALAR checkpoint — Clean-Room 1D Double-S 7-Segment Trajectory Leaf

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; PENDING_HUMAN_SAFETY_REVIEW_R3; PENDING_LINUX_HW
Last updated: 2026-11-22

## Authorization & Isolated Branch
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`, Gemini 4 Neon trực tiếp + native read-only `brand-spec-reviewer` & `brand-code-reviewer`).
- **Batch:** Batch B2 (`E1-TRJ-SCALAR` → `E1-TRJ-PTP6` → `RF05-KIN-CHAR`), `local_commit: true`.
- **Risk:** `R3` (RT hot-path sampler `noexcept`/no-heap; 4 nhóm test safety; **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**).
- **Repo / Worktree / Branch:** `repo-core-kernel` tại `debug_output/E1-TRJ-KIN-B2-V4/u1-scalar-workspace/repo-core-kernel`, nhánh `e1/trj-scalar`.
- **Parent commit:** `145c2f9d66c2d749bde6e64e36ba26228b521dea` (`e1/char-02-scalar`).
- **Local commit:** `f8d3f6b36e2f2f6dbecc23ed1c74ad229d13f6c1` (`local_commit: true`, không push/merge/hardware).
- **Read-only siblings:** `repo-contracts` @ `be960cf7c5af539b2f7774121e24e288a37c6256`, `repo-hardware` @ `c2957cecd2168d9f16f528cdcf676d977219c37a` (sạch, HEAD không đổi).

## Files & Diff Summary (3 files mới, +795/-0 = 795 lines <= 800, 0 tracked modified)
1. `src/trajectory/DoubleSScalar.hpp` *(mới, 83 dòng, internal header — KHÔNG đặt trong `include/`)*: POD value structs `DoubleSScalarRequest`, `DoubleSScalarSample`, `DoubleSScalarPlan`, enums `DoubleSRegime`/`PlanStatus`/`SampleStatus`, free functions `PlanRestToRest` & `Sample` với `static_assert` cho `is_trivially_copyable_v` và `noexcept`.
2. `src/trajectory/DoubleSScalar.cpp` *(mới, 271 dòng < 500)*: cài đặt clean-room 100% (0 copy từ legacy `license: UNVERIFIED`), giải đóng O(1) cho đủ 5 chế độ rest-to-rest (`ZERO`, `TRI`, `ACC` khử cancellation, `CRUISE_TRI_ACCEL`, `CRUISE_TRAP_ACCEL`), snapshot bất biến (failure giữ nguyên `out`), kiểm chống sụp pha lượng tử hóa IEEE-754 và liên tục $C^2$ tại mọi knot, và `Sample()` fail-closed cho `!valid`, corrupted `knot_t`, `!isfinite(t)` (`NaN`/`±Inf`), và `t ∉ [0, T]`.
3. `tests/test_double_s_scalar.cpp` *(mới, 441 dòng < 500, auto-discovered, không sửa `CMakeLists.txt`)*: đủ 4 nhóm test R3 — Unit + Independent Analytic Oracle (pre-flight fatal self-check, 5 chế độ × biến thể dịch/phản xạ/đổi đơn vị độ/offset lớn, liên tục hai phía cả 8 mốc gồm `0+` & `T-`, fail-closed/phase-collapse/corrupted/replan), Property (quét biên `d_acc` & `d_ad` + tích phân Simpson độc lập trên `Sample()` + bounds), Fuzz (`10,000` trials seeded phủ đủ 6/6 fault specials cho cả `PlanRestToRest` & `Sample`), Timing (`100,000` calls + warmup + anti-DCE checksum).

## Verification Evidence (Windows/MSVC Release `/W4 /WX`, VS 17 2022 x64, MSVC 19.40)
- **RT-Prohibited Token Scan (`debug_output/E1-TRJ-KIN-B2-V4/u1_checks.json`):** `0` hits trên `src/trajectory/DoubleSScalar.{hpp,cpp}` theo đúng regex `scripts/gate_local.sh`.
- **Strict Local Gate (`debug_output/E1-TRJ-KIN-B2-V4/u1_gate_strict.log`):** **PASS** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 12/12, `repo-hardware` 4/4).
- **Direct GTest & Timing (`debug_output/E1-TRJ-KIN-B2-V4/u1_scalar_test.log`):** **6/6 PASS**, `DOUBLE_S_SCALAR_SAMPLE_NS avg=47.301 p50=0 p99=100 p999=400 max=10300` (`p50 < 10 µs`, `p99 < 50 µs`).
- **Native Subagent Cross-Review (Read-Only):**
  - Vòng 1: `brand-spec-reviewer` gắn 2 MAJOR (thiếu independent integration trong Property; modulo-aliasing `i % 6` trong Fuzz) + 3 MINOR; `brand-code-reviewer` gắn 2 MAJOR (phase-time quantization collapse trong `ValidateKnotsAndClosure`; modulo-aliasing + bỏ qua `Sample` fail trong Fuzz) + 4 MINOR.
  - Sau khi khắc phục dứt điểm toàn bộ 4 MAJOR + tất cả MINOR và re-verify (`u1_checks.json`, `u1_gate_strict.log`, `u1_scalar_test.log`):
    - `brand-spec-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).
    - `brand-code-reviewer` (Vòng 2): **PASS** (`0 BLOCKER`, `0 MAJOR`, `0 MINOR`).

## Limits & Debt Disposition
- `CHAR-DEBT-01`: chuyển sang **`CLOSED_ON_BRANCH`** (`e1/trj-scalar` @ `f8d3f6b36e2f2f6dbecc23ed1c74ad229d13f6c1`; chờ human safety review R3 & merge).
- Bảo toàn nguyên vẹn `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, allowlist 7 public headers SDK `0.1.0`, và giới hạn rest-to-rest (`v0 = v1 = 0`).
