# Milestone workflow V4 — Antigravity (Gemini 4 Neon + Native Subagent Review)
Trạng thái: CURRENT — ORCH-11; thay thế V3 (Codex + claude-fable-5-2 / scripts/audit_claude.sh).
Last updated: 2026-11-22

## Chuyển đổi từ V3 sang V4
- V4 chạy trực tiếp trên **Antigravity (Gemini 4 Neon)**, không còn dùng Codex hoặc proxy/wrapper `scripts/audit_claude.sh` (`claude-fable-5-2`).
- Toàn bộ lịch sử V3 (`ORCH-03..10`, `STRUCT-01`, `CHAR-02-SCALAR`, `SDK-SLICE-01`, `TIMEOUT-META-01`, `E0-FOUNDATION-01`, `E0-FOUNDATION-02`), thư mục `.audit/` và các file `scripts/audit_claude.sh`, `.claude/prompts/auditor_system.md` được giữ nguyên nguyên vẹn làm archive chỉ đọc (không xóa/ghi đè).
- Toàn bộ bất biến an toàn/RT/IP/Git/hardware/Linux-RT của dự án giữ nguyên 100%: `CLAUDE.md`, `.claude/rules/safety.md`, `.claude/rules/rt-path.md`, `M1_ACCEPTANCE.md`, `scripts/gate_local.sh --strict`, 9 file niêm phong SHA-256 và `PENDING_LINUX_HW`.

## Quyền hạn và Scope Fence
1. Trước khi sửa code sản phẩm, phải có Scope Fence / grant được người dùng duyệt gồm:
   - `Task ID`, `Goal`, `Risk` (`R1`/`R2`/`R3`), nhánh hoặc worktree cách ly đích.
   - `Files Allowed` (mục tiêu 2–5 file/unit, public header <100 dòng, trần diff 800 dòng thêm+xóa).
   - `Scope OUT` (rõ giới hạn không sửa, không chạm phần cứng/governance).
   - `Done Criteria` (kiểm chứng cụ thể, bắt được lỗi thật) và quyền `local_commit` tường minh.
2. Khi người dùng đã duyệt scope/grant: Neon trực tiếp lưu plan tại `docs/plans/<id>.md` và thực thi tự chủ trọn gói trong phạm vi đã duyệt (tự chia bước, viết test, chạy build/gate, sửa lỗi build/test thông thường) mà không hỏi lặp từng bước nhỏ.
3. Thay đổi governance (9 file niêm phong) luôn tách thành task riêng được người dùng duyệt đúng danh sách file, sao lưu manifest cũ rồi chạy `scripts/lock_rules.sh` qua Git Bash để reseal 9/9.

## Phân tầng rủi ro
- **R1 (Tài liệu, checkpoint, UI không motion):** Relevant checks + self-review.
- **R2 (Toán, core, contracts, packaging):**
  1. Plan ngắn gọn tại `docs/plans/<id>.md`.
  2. Triển khai + regression tests có ý nghĩa (không xóa assertion, không nới tolerance).
  3. Chạy `./scripts/gate_local.sh --strict` (Windows/MSVC Release) + kiểm chứng đặc thù theo plan.
  4. Soát chéo read-only bằng subagent nội bộ Antigravity (`brand-spec-reviewer` đối chiếu requirements/Scope Fence, `brand-code-reviewer` kiểm tra chất lượng, RT/ABI/safety và bằng chứng test). Nếu có lỗi `MAJOR`/`BLOCKER`, sửa trong scope và chạy lại verification + review trước khi commit.
- **R3 (Shield, E-stop, RT path, hardware, governance):**
  - Đủ toàn bộ quy trình `R2`, bổ sung bằng chứng 4 nhóm test safety (Unit/Property/Fuzz/Timing khi chạm Shield/RT).
  - **Bắt buộc human safety review trước merge hoặc chạy trên phần cứng thật** (không ngoại lệ).

## Vòng thực thi chuẩn cho mỗi unit
1. Đọc `CLAUDE.md`, `AGENTS.md`, `CURRENT_STATE.md`, `DEBT.md`, rules an toàn/RT và contracts liên quan.
2. Xác nhận nhánh/worktree đích, trạng thái sạch của các repo, tạo plan `docs/plans/<id>.md`.
3. Triển khai code và test đúng trong `Files Allowed` (không sửa `CMakeLists.txt` thủ công ở `repo-core-kernel` khi GLOB đã tự nhận).
4. Chạy `./scripts/gate_local.sh --strict` qua Git Bash (`9/9` protected checksums, scan RT/safety sạch, 100% CTest PASS trên MSVC Release) và mọi kiểm chứng đặc thù (consumer build, negative test, leak check...).
5. Với `R2`/`R3`: gọi `brand-spec-reviewer` và `brand-code-reviewer` (read-only) soát chéo diff thực tế và output test; sửa dứt điểm mọi finding `MAJOR`/`BLOCKER` và re-verify.
6. Nếu có quyền `local_commit`: stage đích danh file trong scope (không `git add .`), chạy `git diff --cached --check`, xác nhận sibling repos sạch, thực hiện `git commit` cục bộ và kiểm tra lại `git status` + parent/HEAD. Không push/merge/deploy/hardware.
7. Cập nhật `docs/plans/<id>-checkpoint.md`, `CURRENT_STATE.md` và `DEBT.md` đúng theo bằng chứng.

## Bàn giao
- Báo cáo đủ: từng unit, files/diff, kết quả build/CTest/`gate_local.sh --strict`, kết quả subagent review (`brand-spec-reviewer` + `brand-code-reviewer`), commit hash & nhánh, trạng thái nợ (`DEBT.md`) và giới hạn còn mở (`PENDING_LINUX_HW`).
- Không tuyên bố nghiệm thu milestone khi thiếu evidence (nhất là Linux `PREEMPT_RT` và `gcovr`/GCC coverage). Nhắc mở **New Thread** khi kết thúc đợt làm việc.
