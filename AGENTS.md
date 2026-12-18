# Điều phối V4 — Antigravity (Gemini 4 Neon trực tiếp + Native Subagent Review)
Trạng thái: CURRENT — ORCH-11 migration; bỏ phụ thuộc Codex và claude-fable-5-2.
Last updated: 2026-11-22

## Bất biến an toàn, RT và phạm vi
1. Trước task đọc `CLAUDE.md`, `CURRENT_STATE.md`, `DEBT.md`, `.claude/rules/safety.md`, `.claude/rules/rt-path.md`, contracts và evidence liên quan. `ROADMAP.md` và `docs/roadmap/controller-execution-roadmap.md` là hướng chiến lược; `CURRENT_STATE.md` là tiến độ có bằng chứng.
2. Không bypass Shield/E-stop; luôn fail-closed. RT không heap, mutex, throw, I/O. Robot/DH/limits phải từ config đã validate. `repo-core-kernel/include/` chỉ Public API/ABI; thuật toán nằm trong `src/`.
3. Không xóa assertion, nới tolerance, skip/sửa test che lỗi; giữ accepted ADR bất biến (thay bằng ADR `supersedes`). Không đọc secrets/credential hoặc thư mục mật ngoài workspace.
4. Feature và refactor là review unit riêng; dùng evidence controller cũ, characterization/golden tests và dependency/IP/module boundaries để quyết định port/refactor. Ngoài scope ghi vào `DEBT.md`.
5. Trần product diff 800 dòng thêm+xóa/unit trên ba repo lõi; vượt phải tách unit hoặc xin người dùng duyệt ngoại lệ rõ ràng. Mục tiêu 2–5 file, public header <100 dòng, diff gọn không padding.
6. Không xóa file, không `git reset --hard` / `git clean` / `amend` / `force`, không push/merge/deploy/hardware khi chưa được người dùng duyệt rõ. Local commit chỉ khi người dùng cấp quyền rõ cho nhánh/worktree đích.
7. Không tự sửa 9 file niêm phong (`.claude/rules/safety.md`, `.claude/rules/rt-path.md`, `.claude/prompts/auditor_system.md`, `scripts/gate_local.sh`, `scripts/audit_claude.sh`, `scripts/lock_rules.sh`, `CLAUDE.md`, `AGENTS.md`, `repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md`). Thay đổi governance chỉ thực hiện trong task riêng được người dùng duyệt đúng file; sao lưu manifest cũ dưới tên riêng không ghi đè, chạy `scripts/lock_rules.sh` qua Git Bash và xác minh đủ 9/9 checksums.
8. Windows dùng build hiện có đúng generator Visual Studio / MSVC Release; không thay bằng Linux giả lập. Giữ `PENDING_LINUX_HW` đến khi có evidence Linux `PREEMPT_RT` (2 process >=60s idle/loaded) và `gcovr`/GCC coverage thật (Shield 100% line+branch, Core >=85% line).
9. Bảo toàn nguyên vẹn lịch sử `.audit/` và các công cụ V3 cũ (`scripts/audit_claude.sh`, `.claude/prompts/auditor_system.md`) dưới dạng archive chỉ đọc; không xóa/sửa artifact lịch sử và không gọi Codex hay `claude-fable-5-2` trong luồng làm việc V4.

## Quy trình Antigravity V4 (Neon trực tiếp + Subagent Review nội bộ)
10. Chưa có Scope Fence / grant từ người dùng: chỉ đọc, phân tích, lập đề xuất (Task ID, Goal, nhánh/worktree đích, Files Allowed, Scope OUT, Risks, Done Criteria, quyền local commit) và chờ duyệt trước khi sửa sản phẩm.
11. Khi người dùng đã duyệt scope/grant: Antigravity (Gemini 4 Neon) trực tiếp lưu plan ngắn gọn tại `docs/plans/<id>.md`, tự chia bước triển khai, viết test, chạy build/gate và tự sửa lỗi thông thường trong phạm vi đã duyệt mà không xin duyệt lại từng microstep.
12. Phân tầng rủi ro và kiểm duyệt:
    - `R1` (tài liệu, checkpoint, UI không motion): kiểm chứng liên quan + self-review; không bắt buộc subagent review.
    - `R2` (toán/core/contracts/packaging): plan + implement + regression tests có ý nghĩa + `./scripts/gate_local.sh --strict` PASS + soát chéo độc lập read-only bằng subagent nội bộ Antigravity (`brand-spec-reviewer` và `brand-code-reviewer`, không sửa file) trước local commit.
    - `R3` (Shield/E-stop/RT/hardware/governance): đủ toàn bộ yêu cầu `R2`, thêm bằng chứng safety 4 nhóm test (Unit/Property/Fuzz/Timing khi chạm Shield/RT), và **bắt buộc human safety review trước merge hoặc chạy phần cứng thật**.
13. Kiểm chứng bắt buộc trước khi claim xong hoặc commit:
    - Chạy `./scripts/gate_local.sh --strict` qua Git Bash trên Windows/MSVC Release (9/9 protected checksums, 0 token cấm RT/safety, 100% CTest PASS).
    - Chạy đủ các kiểm chứng đặc thù của plan (ví dụ: relocated prefix consumer build, negative version tests, zero path leak, compile-time decoupling).
    - Với `R2`/`R3`: giải quyết dứt điểm mọi finding `MAJOR`/`BLOCKER` từ `brand-spec-reviewer` và `brand-code-reviewer`, rồi chạy lại verification sau lần sửa cuối (không báo PASS nếu chưa re-verify).
14. Local commit và bàn giao:
    - Chỉ local commit trên nhánh/worktree đã được duyệt; stage đúng file trong scope (không `git add .`), kiểm `git diff --cached --check` sạch, xác minh các sibling repo sạch và không đổi HEAD ngoài phạm vi.
    - Sau commit kiểm tra parent/tree/trạng thái sạch; cập nhật `docs/plans/<id>-checkpoint.md`, `CURRENT_STATE.md` và `DEBT.md` đúng theo bằng chứng thực tế.
    - Báo cáo bàn giao nêu rõ files/diff/tests/gate/subagent review/commit/giới hạn (`PENDING_LINUX_HW`); nhắc mở **New Thread** khi kết thúc đợt làm việc.
