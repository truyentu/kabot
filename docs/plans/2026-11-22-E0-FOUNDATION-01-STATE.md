# E0-FOUNDATION-01 / DOC-STATE-TRIM — nén CURRENT_STATE thành Active Snapshot

Trạng thái: HUMAN_SCOPE_APPROVED; R1_DOC_ONLY
Last updated: 2026-11-22

## Task ID

`E0-FOUNDATION-01` / Unit `DOC-STATE-TRIM` (Risk: `R1`, independent lane, `depends_on: []`).
No product repo edits, no live reviewer launch required under `AGENTS.md` #18, no commit.

## Goal

Thu gọn `CURRENT_STATE.md` thành một **Active State Snapshot** ngắn gọn (<60 dòng) và chuyển nguyên văn toàn bộ nhật ký các đợt lịch sử đã đóng (`ORCH-03..10`, `M2-01..03`, `SURVEY-01`, `ROADMAP-01`, `STRUCT-01` history, `REVIEW-REPAIR-01`, `AUDIT-COVERAGE-01` registration/candidate history) sang `docs/history/STATE_ARCHIVE.md`.

Lợi ích trực tiếp cho mọi đợt sau: `scripts/audit_claude.sh` (`plan_snapshot`) nhúng nguyên `CURRENT_STATE.md` vào mọi packet gửi reviewer; thu gọn file này giảm kích thước packet, loại bỏ các dòng *"next proposal"* lịch sử gây nhiễu nhưng vẫn giữ nguyên 100% sự thật hiện hành, các cờ pending và nợ mở.

## Files Allowed

- `CURRENT_STATE.md` (root workspace — rút gọn về Active Snapshot, trỏ link rõ tới archive)
- `docs/history/STATE_ARCHIVE.md` (tạo mới — lưu nguyên vẹn toàn bộ nội dung lịch sử đã chuyển từ `CURRENT_STATE.md`)
- `docs/plans/E0-FOUNDATION-01-checkpoint.md` (ghi checkpoint kết quả unit)
- `debug_output/E0-FOUNDATION-01/` (log kiểm chứng offline / integrity diff checks)

## Scope OUT

- Không sửa bất kỳ file nào trong `repo-core-kernel`, `repo-contracts`, `repo-hardware`, `repo-docs`, `repo-controller-app`, `repo-perception-ai`.
- Không sửa `DEBT.md`, `CLAUDE.md`, `AGENTS.md`, `scripts/*`, `.claude/*`, `.audit/*` hay 9 file niêm phong.
- Không xóa, rút gọn sai nghĩa, hay bỏ sót bất kỳ trạng thái `REVIEW_PENDING` (`STRUCT-01 CORE`, `CHAR-02-SCALAR`, `SDK-SLICE-01`, `TIMEOUT-META-01`), cờ `PENDING_LINUX_HW`, hoặc danh sách `DEBT` đang OPEN.
- Không claim Claude PASS, không tự commit/push/merge.

## Risks

- Mất ngữ cảnh bắt buộc nếu lược nhầm cờ pending, commit HEAD hiện hành, hoặc giới hạn `PENDING_LINUX_HW`. Giảm thiểu: giữ nguyên bảng trạng thái 6 repo (branch/HEAD/test baseline), toàn bộ pending list, danh sách debt OPEN và link trực tiếp tới `docs/history/STATE_ARCHIVE.md`; kiểm chứng bằng đối chiếu từng dòng (lossless archival check).
- Không chạy `DOC-STATE-TRIM` song song với bước freeze/check-code của một unit R2/R3 đang giữ receipt (vì `CURRENT_STATE.md` được bind vào context signature). Phải hoàn tất `DOC-STATE-TRIM` **trước khi** chạy `--plan` cho `RF01` và `RF02`, và giữ bất biến suốt thời gian review của 2 unit đó.

## Done Criteria

1. `CURRENT_STATE.md` gọn (<60 dòng), có header `Trạng thái` + `Last updated`, chứa đầy đủ: trạng thái 6 repo & HEAD/branch chuẩn, trạng thái triển khai `AUDIT-COVERAGE-01` (v2 opt-in), toàn bộ danh sách `REVIEW_PENDING` hiện hành, `PENDING_LINUX_HW`, các nợ OPEN, và link tới `docs/history/STATE_ARCHIVE.md`.
2. `docs/history/STATE_ARCHIVE.md` có header chuẩn R1 (`Trạng thái: ARCHIVE_READONLY`, `Last updated: 2026-11-22`) và lưu giữ đầy đủ toàn bộ các đoạn lịch sử đã chuyển ra từ `CURRENT_STATE.md` không mất dữ liệu.
3. Kiểm tra tự động offline xác nhận: 6 repo sản phẩm không đổi, 9 checksum niêm phong khớp 9/9, toàn bộ `.audit/` giữ nguyên, không liên kết hỏng; ghi rõ kết quả R1 checks + self-review (không báo là Claude PASS) trong checkpoint.

## Context

- `CURRENT_STATE.md` hiện dài 107 dòng dày đặc (~20 KiB), chứa nhiều mục *"next proposal"* lịch sử đã bị thay thế và được nhúng nguyên byte vào `plan_snapshot()` trong `scripts/audit_claude.sh`.
- Unit này thuộc Risk `R1` theo `AGENTS.md` #18, không đụng 3 repo lõi hay code trong `repo-docs`, cần 0 lượt reviewer, chạy đầu tiên trong batch `E0-FOUNDATION-01` trước khi khởi động `--plan` cho `RF01-SAFETY-CFG` và `RF02-CONTRACTS-PKG`.
