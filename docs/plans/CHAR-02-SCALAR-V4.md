# CHAR-02-SCALAR-V4 — Independent Executable Characterization cho `DoubleSCurveProfile`

Trạng thái: COMMITTED_LOCAL; STRICT_GATE_PASS; DECISION_ADAPT_CONDITIONAL; PENDING_LINUX_HW
Last updated: 2026-11-22

## Task ID & Governance
- **Unit ID:** `CHAR-02-SCALAR` (Batch B1-Dài, Antigravity V4 — `AGENTS.md` sau `ORCH-11`)
- **Risk:** `R2` (executable characterization test harness độc lập; không sửa production `CMakeLists.txt`, `include/` hay `src/`; không sửa hay sao chép code controller cũ vào repo mới).
- **Repo & Branch/Worktree đích:** `repo-core-kernel`, nhánh mới `e1/char-02-scalar` từ parent `224467b7d92bd3c822b6e0e35dbf1ab537d26dc5` (`e0/rf04-sdk-consumer`) trên isolated worktree sạch `debug_output/E0-SDK-PKG-V4/char02-workspace/repo-core-kernel`.
- **Siblings chỉ đọc:** `repo-contracts` (detached `be960cf7c5af539b2f7774121e24e288a37c6256`), `repo-hardware` (detached `c2957cecd2168d9f16f528cdcf676d977219c37a`).
- **Standalone build ngoài repo:** `debug_output/E0-SDK-PKG-V4/char02-scalar-build`.
- **Legacy read-only inputs (khóa SHA-256, tuyệt đối không sửa/copy):**
  - `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/trajectory/DoubleSCurveProfile.hpp` (`SHA256: 26be061b7ffe0c95d07194e82c82f3026f0ba15ad270eb5249c547b5d1d04487`)
  - `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/trajectory/DoubleSCurveProfile.cpp` (`SHA256: 0cf80ac2167806deb45d259b6ba56650006ef320801e755527b81e67c465572f`)
- **Local commit authority:** `local_commit: true` chỉ trên nhánh `e1/char-02-scalar` sau khi toàn bộ Done Criteria và subagent review PASS (không push/merge/hardware).

## Goal
Xây dựng harness kiểm chứng toán học độc lập trên Windows/MSVC Release (`/W4 /WX /fp:precise`) cho 2 file gốc bất biến `DoubleSCurveProfile.hpp`/`.cpp` bằng analytic oracle tự dựng (kế thừa đầy đủ đặc tả toán học, 3 fixture `TRI`/`ACC`/`CRUISE`, phép biến đổi translation/reflection/rad↔deg, ngân sách sai số cố định `eps_q`/`eps_v`/`eps_a`/`eps_j`/`eps_t`, domain/replan checks và policy observations tách riêng từ `docs/plans/2026-11-22-CHAR-02-SCALAR.md`) để chốt bằng chứng thực nghiệm khuyến nghị `ADAPT` có điều kiện hay `DEFER` cho Batch B2 (`E1` trajectory).

## Files Allowed (3 product files, <= 800 dòng)
1. `repo-core-kernel/tests/characterization/CMakeLists.txt` *(mới)*: standalone CMake C++17 VS 2022 x64 Release (`/W4 /WX /fp:precise`), bắt buộc `-DLEGACY_TRAJECTORY_DIR=...`, kiểm SHA-256 đúng 2 file legacy lúc configure, 0 GTest/FetchContent/install, đăng ký CTest.
2. `repo-core-kernel/tests/characterization/test_double_s_scalar.cpp` *(mới, <460 dòng)*: independent analytic oracle (`TRI`, `ACC`, `CRUISE` × 4 variants), continuity/one-sided limits/extrema/unclamped terminal closure/T-minus, 7-arg domain/NaN/Inf/overflow/replan checks, và separate policy observations (không che lỗi toán học).
3. `repo-core-kernel/tests/characterization/README.md` *(mới)*: có `Trạng thái` + `Last updated`, hướng dẫn chạy, SHA-256 nguồn cũ, domain/units, frozen budgets và giới hạn evidence.
- Root docs/evidence: `docs/plans/CHAR-02-SCALAR-V4.md`, `docs/plans/CHAR-02-SCALAR-V4-checkpoint.md`, `docs/surveys/CHAR-02-SCALAR-V4-results.md` (giữ nguyên bản lưu trữ V3 `docs/surveys/CHAR-02-SCALAR-results.md`), `CURRENT_STATE.md`, `DEBT.md`, `debug_output/E0-SDK-PKG-V4/`.

## Scope OUT
- Không copy/sửa mã nguồn controller cũ (kể cả khi phát hiện lỗi); không sửa `repo-core-kernel/CMakeLists.txt`, `src/**`, `include/**`, `repo-contracts`, `repo-hardware`, 6 repo gốc, 9 file niêm phong hay archive V3 (`docs/plans/2026-11-22-CHAR-02-SCALAR.md`, `debug_output/CHAR-02-SCALAR/`).

## Done Criteria
1. SHA-256 2 file legacy khớp trước, trong lúc configure, và sau khi chạy harness.
2. Standalone build & CTest Release (`/W4 /WX /fp:precise`) tại `debug_output/E0-SDK-PKG-V4/char02-scalar-build` thực thi đầy đủ mọi fixture/transform/domain checks và policy observations; ghi nhận trung thực toàn bộ kết quả (không nới tolerance nếu fail).
3. `docs/surveys/CHAR-02-SCALAR-V4-results.md` chốt quyết định `ADAPT` có điều kiện hoặc `DEFER` dựa trên số đo thực tế (giữ nguyên archive V3 `docs/surveys/CHAR-02-SCALAR-results.md`).
4. `./scripts/gate_local.sh --strict` PASS trên `char02-workspace` (9/9 checksums, 2/2 + 11/11 + 4/4).
5. Read-only `brand-spec-reviewer` & `brand-code-reviewer`: 0 BLOCKER / 0 MAJOR, re-verify sau lần sửa cuối.
6. Local commit sạch trên `e1/char-02-scalar` (parent `224467b7d92bd3c822b6e0e35dbf1ab537d26dc5`), clean tree, siblings/6 repo gốc/9 file niêm phong/legacy 2 SHA-256 nguyên vẹn.
