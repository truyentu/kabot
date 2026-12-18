---
name: implement
description: Chạy 1 task từ M1_TASKS.md theo đúng workflow (scope → spec → ADR → code → test → acceptance)
argument-hint: "[task-id, vd: T4.2]"
---

# Implement 1 task M1

Task được chỉ định: **$ARGUMENTS**

Nếu không có task-id, dừng và hỏi user chọn task từ
`repo-docs/roadmap/M1_core_data_plane/M1_TASKS.md` — KHÔNG tự chọn, KHÔNG
bắt đầu task khác.

## Workflow (bắt buộc, theo thứ tự)

### 1. Context
- Đọc `repo-docs/roadmap/M1_core_data_plane/M1_TASKS.md`, tìm task `$ARGUMENTS`
- Ghi lại Phase chứa task + dependencies (task trước đó trong phase đã xong chưa?)
- Đọc scope: `M1_PLAN.md` section "Scope — OUT" — xác nhận task KHÔNG nằm ngoài scope

### 2. Spec (đừng đoán)
- Task liên quan safety → `repo-docs/architecture/SAFETY_MODEL.md`
- Task liên quan IPC/contract → `repo-docs/architecture/IPC_CONTRACTS.md`
- Task liên quan data/log → `repo-docs/architecture/DATA_MODEL.md`
- Task liên quan kinematics/IK → `repo-docs/decisions/ADR-005-ik-generic-from-start.md`
- Task salvage code cũ → `repo-docs/archive/PROJECT_OLD_SURVEY_2026-11-20.md`

### 3. Code
- TDD nếu là test được viết trước trong M1_TASKS (safety, contract);
  ngược lại implement → test ngay sau
- Salvage: copy từ `E:\DEV_CONTEXT_PROJECTs\Robot_controller`, giữ nguyên logic,
  refactor theo spec mới (vd: AnalyticalKinematics → nhận DHTable từ constructor)
- KHÔNG thêm feature ngoài task. KHÔNG refactor code không liên quan.

### 4. Verify
- Chạy build + `ctest` — paste output thật, KHÔNG claim pass khi chưa chạy
- Task safety → check 4 nhóm test (unit/property/fuzz/timing)
- Đối chiếu acceptance criterion tương ứng trong `M1_ACCEPTANCE.md`

### 5. Report + update
- Đánh dấu `[x]` trong M1_TASKS.md kèm evidence (test output, file paths)
- Commit: `type(scope): mô tả (task T4.2)` — scope = repo name
- Report: task xong chưa, criterion nào pass, gì còn mở

## Cấm

- Claim "xong" khi chưa chạy test (verification-before-completion)
- Chạy nhiều task cùng lúc khi user chỉ giao 1 task
- Sửa acceptance criterion cho pass — criterion là contract
