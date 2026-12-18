# ADR-003: 5-Repo Split — ranh giới giao diện = ranh giới kiến trúc

Trạng thái: Accepted (owner-authorized sanitized version)
Last updated: 2026-11-21
Date: 2026-11-20
Deciders: Chủ dự án
Supersedes: —
Superseded by: —

---

## Context

Hệ thống cần tách các phần có vòng đời, yêu cầu thời gian thực và mức độ ổn định khác nhau:

1. Cô lập lỗi của perception và ứng dụng khỏi RT core.
2. Cho phép cập nhật từng phần mà không buộc build lại toàn bộ hệ thống.
3. Giữ Safety Shield và RT loop trong một boundary kiểm soát chặt.
4. Giao tiếp giữa các repo phải đi qua public API và contract versioned.
5. Mỗi repo có CI, test và release độc lập.

## Options

### Option A — Một monorepo

- Đơn giản khi phát triển một mình.
- Commit xuyên module dễ.
- Khó áp dụng quyền đọc/ghi theo boundary.
- Một checkout có thể chứa toàn bộ source và lịch sử.

### Option B — Năm repo độc lập

    workspace/
    ├── repo-core-kernel/
    ├── repo-controller-app/
    ├── repo-perception-ai/
    ├── repo-hardware/
    └── repo-docs/

- Boundary rõ giữa RT core, ứng dụng, perception, hardware và tài liệu.
- Mỗi repo có CI và release riêng.
- Cần contract versioning và kiểm thử liên repo.
- Đây là phương án được chọn.

### Option C — Core riêng, phần còn lại một monorepo

- Bảo vệ được RT core.
- Đơn giản hơn cho các module ngoài core.
- Boundary giữa controller, perception và hardware kém rõ hơn.
- Không phù hợp khi các module có vòng đời độc lập.

## Decision

Chọn Option B: năm repo độc lập. Thêm repo-contracts như một kho interface versioned dùng chung; kho này không chứa implementation của core.

    repo-core-kernel/       # Safety Shield, IK, trajectory, RT
    repo-controller-app/    # planning, IPC adapter, welding logic
    repo-perception-ai/     # camera, pose, scene graph, policy
    repo-hardware/          # firmware, fieldbus, hardware adapters
    repo-docs/              # architecture, decisions, roadmap, operations
    repo-contracts/         # C ABI và schema giao tiếp versioned

repo-core-kernel/include/ chỉ xuất public API/ABI. Implementation nằm trong src/ và được build thành binary. Mọi lệnh servo đều đi qua Safety Shield.

### Contract versioning

1. repo-contracts là nguồn chuẩn cho ABI và schema.
2. Mỗi consumer pin một version cụ thể.
3. Thay đổi breaking phải tăng major version và có ADR.
4. Thêm field tương thích phải tăng minor version.
5. CI liên repo phải kiểm tra build và round-trip theo version đang hỗ trợ.

### Atomic commit workaround

Các repo độc lập không yêu cầu commit nguyên tử. Khi contract thay đổi:

1. Tạo contract version mới.
2. Cập nhật producer và consumer theo thứ tự tương thích.
3. Chạy cross-repo contract test.
4. Chỉ release khi mọi repo dùng cùng version đã xác nhận.

## Consequences

### Tích cực

- Cô lập lỗi và vòng đời release.
- Public API rõ ràng.
- Safety Shield và RT path có boundary riêng.
- Contract drift có thể phát hiện bằng CI.

### Tiêu cực

- Cross-repo refactor cần quy trình versioning.
- Debug integration cần log correlation giữa các process.
- CI phải chạy riêng và có integration job định kỳ.

## References

- ARCHITECTURE.md
- IPC_CONTRACTS.md
- SAFETY_MODEL.md
- ADR-001: transport cho RT loop
- ADR-002: serialization format