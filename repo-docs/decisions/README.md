# Decisions — Architecture Decision Records

**Trạng thái:** Active
**Last updated:** 2026-11-29

---

> **Mục đích:** Ghi lại quyết định kiến trúc + lý do + hệ quả.
> **Quy tắc bất biến (R3 & `CLAUDE.md` Rule 6):** Tuyệt đối **KHÔNG sửa file ADR đã `Accepted`**. Khi cần mở rộng hoặc thay thế quyết định cũ, bắt buộc tạo file ADR mới và ghi trường `Extends: ADR-XXX` hoặc `Supersedes: ADR-XXX` ngay trong ADR mới (giữ nguyên bit-identical file ADR cũ).

---

## Format của ADR

```markdown
# ADR-XXX: Tiêu đề

**Trạng thái:** Proposed | Accepted | Deprecated
**Last updated:** YYYY-MM-DD
**Date:** YYYY-MM-DD
**Deciders:** (ai ra quyết định)
**Extends:** ADR-YYY (nếu mở rộng)
**Supersedes:** ADR-ZZZ (nếu thay thế)

## Context
Vấn đề / tình huống cần quyết định. Phải đủ context để người đọc
5 năm nữa hiểu tại sao có quyết định này.

## Options
Các lựa chọn được xem xét + trade-off của từng phương án.

## Decision
Quyết định cuối cùng và các bất biến kỹ thuật đi kèm.

## Consequences
Hệ quả tích cực + tiêu cực dự kiến.

## References
- Liên kết ADR liên quan, Master Spec và hợp đồng giao diện.
```

---

## ADR Index

### 2026-Q4 — Foundation & Hard-RT Boundary (`ADR-001..006`)

| ADR | Tiêu đề | Status | Ngày |
|---|---|---|---|
| [ADR-001](ADR-001-transport-cho-rt-loop.md) | Transport cho RT loop: Shared memory + FlatBuffers *(Hard-RT superseded bởi ADR-006)* | `Accepted` | 2026-11-20 |
| [ADR-002](ADR-002-serialization-format.md) | Serialization: FlatBuffers (RT) + JSON (HMI) + Parquet (Data) *(Hard-RT superseded bởi ADR-006)* | `Accepted` | 2026-11-20 |
| [ADR-003](ADR-003-repo-split.md) | 5 repo split: core-kernel / controller-app / perception-ai / hardware / docs (+ contracts) | `Accepted` | 2026-11-20 |
| [ADR-004](ADR-004-safety-shield.md) | Safety Shield: lớp software deterministic trước servo (`<= ±20%` AI trim) | `Accepted` | 2026-11-20 |
| [ADR-005](ADR-005-ik-generic-from-start.md) | IK generic ngay từ đầu: config-driven DH + multi-mode solver | `Accepted` | 2026-11-20 |
| [ADR-006](ADR-006-hard-rt-pod-v1.md) | Fixed POD ABI (`abi_rt_v1.h`) cho kênh Hard-RT 1 kHz (`Supersedes` phần Hard-RT của `ADR-001/002`) | `Accepted` | 2026-11-21 |

### 2026-Q4 — Master Architecture V5 Expansion (`ADR-007..010`)

| ADR | Tiêu đề | Mở rộng từ | Status | Ngày |
|---|---|---|---|---|
| [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) | Tách `repo-hmi` thành `.NET 8` Platform SDK (`.nupkg`) & 3 Git Repo UI độc lập (`kuka`, `cobot`, `studio`) | `ADR-003` | `Accepted` | 2026-11-29 |
| [ADR-008](ADR-008-hybrid-burst-ir-execution.md) | Thực thi thống nhất KRL (`F034`) & `SkillFlow` (`C08`) qua Non-RT `HybridBurstOrchestrator` + `BurstStepTrackerN` | `ADR-002, 004, 006` | `Accepted` | 2026-11-29 |
| [ADR-009](ADR-009-ndof-mixed-revolute-prismatic-units.md) | Hình thái nối tiếp `3..11` trục & quy ước đơn vị khớp hỗn hợp `Revolute (rad)` + `Prismatic (SI m)` | `ADR-005, 006` | `Accepted` | 2026-11-29 |
| [ADR-010](ADR-010-two-tier-bounded-autonomy.md) | Quyền tự chủ có biên 2 tầng (Design-Time SHA-256 Human Gate + Run-Time 8-Gate Bounded Autonomy) | `ADR-004` | `Accepted` | 2026-11-29 |

### Backlog (Sẽ viết khi đến ngưỡng kích hoạt thực tế)

| Mã dự kiến | Tiêu đề quyết định tương lai | Trigger kích hoạt |
|---|---|---|
| ADR-011 | Nền tảng CI/CD & Artifact Feed cho binary SDK / `.nupkg` | Khi thiết lập hạ tầng phát hành cho nhà thầu ngoài |
| ADR-012 | Lựa chọn cảm biến 3D thương mại & giao thức driver GigE/USB3 | Khi chốt BOM phần cứng buồng máy đầu tiên |
| ADR-013 | Định dạng lưu trữ dài hạn Data Lakehouse (Parquet vs MCAP vs Zarr) | Khi mở rộng pipeline huấn luyện ngoại tuyến quy mô lớn |
| ADR-014 | Kiến trúc `abi_rt_v2.h` cho cơ cấu song song Delta & Dual-Arm `> 11` trục | Khi bước sang Milestone `M6` |

---

## Nguyên tắc chung khi ra quyết định

1. **Tách "não AI" khỏi "tủy sống RT":** Mọi quyết định về AI/ML/UI phải giữ vòng lặp Hard-RT 1 kHz `0`-heap, tất định và đặt dưới quyền phủ quyết cuối cùng của `SafetyShield`.
2. **Data Flywheel từ ngày đầu:** Mọi luồng thực thi và can thiệp tự chủ phải để lại dấu vết đồng bộ thời gian `< 1 ms` trên `D1..D10`.
3. **Bán kết quả sản xuất & Bảo vệ IP lõi:** Phân tách rõ ranh giới nhị phân SDK (`repo-core-kernel` và `repo-hmi` `.nupkg`) để mở rộng nhanh hệ sinh thái giao diện/gói nghề mà không lộ thuật toán cốt lõi.

---

## Checklist khi viết ADR mới

- [ ] Context đủ rõ để kỹ sư đọc lại sau 5 năm vẫn hiểu trọn vẹn bài toán gốc
- [ ] Ít nhất 3 phương án (Options) kèm phân tích đánh đổi thực chất
- [ ] Decision khóa rõ các bất biến kỹ thuật, kích thước struct/đơn vị và phạm vi hoãn (Scope OUT)
- [ ] Consequences ghi trung thực cả mặt tích cực lẫn chi phí/hạn chế tiêu cực
- [ ] References liên kết hai chiều tới Master Spec (`docs/architecture/00..06_*.md`) và các ADR nền tảng
- [ ] Tuyệt đối không chỉnh sửa nội dung các file ADR đã `Accepted` trước đó
