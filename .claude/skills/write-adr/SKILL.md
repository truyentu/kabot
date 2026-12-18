---
name: write-adr
description: Tạo Architecture Decision Record mới theo format chuẩn — dùng khi ra quyết định kiến trúc, KHÔNG sửa ADR cũ
argument-hint: "<tiêu đề quyết định, vd: 'chọn camera 3D model'>"
---

# Viết ADR mới

Quyết định cần ghi: **$ARGUMENTS**

## Rules (từ repo-docs/decisions/README.md)

- ADR **KHÔNG sửa** sau khi accept. Sai → tạo ADR mới + đánh dấu
  ADR cũ `Superseded by ADR-XXX`.
- Số thứ tự: đọc `repo-docs/decisions/README.md` → mục "Backlog", lấy số
  tiếp theo (hiện tại next = **ADR-006**).
- File: `repo-docs/decisions/ADR-XXX-<slug-tieng-anh-hoac-viet>.md`

## Workflow

### 1. Filter 3 nguyên tắc TRƯỚC khi viết
Đọc `repo-docs/research/3-NGUYEN-TAC-KIEN-TRUC.md`, trả lời:
1. Quyết định này có trộn AI vào RT không? (phải = FAIL, cân nhắc lại)
2. Có tạo/nạp dữ liệu không? Có time-sync + schema version không?
3. Khách hàng có hiểu giá trị không (nếu là quyết định sản phẩm)?

Nếu FAIL bất kỳ → báo user trước, ghi vào Context là "known trade-off".

### 2. Viết theo format

```markdown
# ADR-XXX: Tiêu đề

**Status:** Proposed          ← sau review đổi thành Accepted
**Date:** YYYY-MM-DD
**Deciders:** Chủ dự án
**Supersedes:** —             ← nếu thay ADR cũ
**Superseded by:** —          ← để trống

## Context
Vấn đề + tại sao phải quyết bây giờ. Đủ context để đọc sau 5 năm hiểu.

## Options
Ít nhất 2 options, mỗi option: ưu/nhược điểm cụ thể.
Option không chọn cũng phải ghi (biết tại sao loại).

## Decision
Rõ ràng, không mơ hồ ("chọn X", không "nên cân nhắc X").

## Consequences
- Tích cực: ...
- Tiêu cực: ...  ← BẮT BUỘC có phần negative
- Rủi ro + mitigation (bảng nếu được)

## References
Link ADR liên quan, architecture docs, research, nguồn ngoài.
```

### 3. Update index
- `repo-docs/decisions/README.md` → thêm dòng vào bảng, Status = `Proposed`
- Nếu supersede ADR cũ → sửa `Superseded by` ở ADR cũ (đây là trường hợp
  ĐƯỢC sửa ADR cũ)

### 4. Report
Tên file, số ADR, tóm tắt quyết định 1 dòng, chờ user review → đổi
`Proposed` → `Accepted`.

## Cấm

- Nhảy cóc số thứ tự / trùng số
- Viết "Decision: chưa rõ, cần research thêm" → nếu chưa quyết được thì
  đó là research task, không phải ADR
- Accept ADR khi chưa qua filter 3 nguyên tắc
