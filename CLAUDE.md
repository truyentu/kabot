# CLAUDE.md — AI-Native Welding Workcell Platform

## Project

6-DOF MIG/MAG welding workcell platform, bán "kết quả hàn" cho xưởng
high-mix low-volume. Các repo độc lập là boundary kiến trúc:

| Repo | Vai trò | Source ai xem |
|---|---|---|
| `repo-core-kernel` | IK, trajectory, **Safety Shield**, RT loop | **Chỉ chủ dự án** (ship binary) |
| `repo-controller-app` | IPC, planning, welding logic, **Data Plane** | Chủ + team SW |
| `repo-perception-ai` | Camera, pose estimation, scene graph, policy | Chủ + team AI |
| `repo-hardware` | Firmware STM32, EtherCAT config | Chủ + team HW |
| `repo-docs` | Tài liệu (bạn đang ở trong này) | Mọi người đọc |
| `repo-contracts` | C ABI và schema giao tiếp versioned | Mọi consumer đọc |
| `repo-company-private` | Tài liệu CEO-private và workspace backup | Chỉ chủ dự án |

**Bắt đầu task nào cũng vậy:** đọc `repo-docs/00_INDEX.md` và contract version đang dùng trước.

---

## Rules bất biến (facts — không phải procedure)

1. **Safety Shield không bypass.** Mọi lệnh xuống servo qua Safety Shield
   deterministic. AI không bao giờ override verdict. (ADR-004)
2. **KHÔNG tạo bypass E-stop hoặc bypass Safety Shield trong production/public API.**
   Test phải điều khiển bằng input state hợp lệ; không dùng macro hay method bypass.
3. **KHÔNG hardcode DH / robot params.** Đọc từ config, thêm robot = thêm YAML.
   Solver tối ưu gọn cho robot đầu tiên trước, giữ interface mở rộng. (ADR-005)
4. **Public header sạch, implementation ẩn.** Trong `repo-core-kernel`,
   `include/` chỉ chứa public API/ABI; SafetyShield, IK và bù sai số cơ khí nằm
   trong `src/` để đóng gói binary và ẩn symbol.
5. **KHÔNG đưa point cloud / JSON / ảnh xuống RT loop.** Hard RT dùng C POD
   fixed-layout từ `repo-contracts`; batch waypoint/FlatBuffers chỉ ở Non-RT.
6. **KHÔNG sửa ADR đã accept.** Sai → tạo ADR mới + `supersedes: ADR-XXX`.
7. **Claim "xong" = phải pass hard gates** trong
   `repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md`
   (build, safety 100% test, timing p99 < 50μs, contract test).
8. **KHÔNG xóa file/folder, không git clean/reset/checkout -- .** (global rule)
9. **80% cổ điển / 20% AI.** IK, interpolation, bù sai số — không dùng AI học lại.

---

## Coding standards

- C++17. RT path: `noexcept`, không heap alloc, không exceptions/RTTI.
- Naming: `PascalCase` class, `camelCase` function/var, `SCREAMING_SNAKE` const.
- Test trước khi claim xong (`verification-before-completion`). Golden CSV =
  contract — port code sai là test fail ngay.
- Mọi file mới trong `repo-core-kernel/src/` tự động vào build (CMake GLOB) —
  KHÔNG sửa CMakeLists thủ công.
- ABI RT dùng kiểu độ rộng cố định, không con trỏ/string/vector/bool compiler-sized;
  phải có `static_assert` cho alignment, offset và kích thước.
- Docs: mọi file có `Trạng thái` + `Last updated` ở header (rule R1).
  ADR = bất biến. Status/plan tách riêng, không trộn.

---

## Task flow hiện tại (M1)

```
Task mới → repo-docs/roadmap/M1_core_data_plane/M1_TASKS.md (158 tasks, Phase 1-7)
   ↓
Đọc scope: M1_PLAN.md (IN/OUT — KHÔNG làm thừa)
   ↓
Đọc spec: repo-docs/architecture/*.md (SAFETY_MODEL / IPC_CONTRACTS / DATA_MODEL)
   ↓
Đọc lý do: repo-docs/decisions/ADR-*.md
   ↓
Code + test → ctest → check M1_ACCEPTANCE criterion → commit
```

Salvage code từ project cũ
(`E:\DEV_CONTEXT_PROJECTs\Robot_controller`): đọc bản khảo sát tương ứng trong
`repo-company-private` trước — danh sách asset Tier-1 (port được, có test) vs
debt (KHÔNG mang đi).

---

## Files tham chiếu nhanh

| Cần gì | File |
|---|---|
| Bảng điều hướng toàn docs | `repo-docs/00_INDEX.md` |
| Kiến trúc 4 tầng + IP boundary | `repo-docs/architecture/ARCHITECTURE.md` |
| Luồng dữ liệu + 3 transport | `repo-docs/architecture/PROCESS_MODEL.md` |
| IPC schema và Hard RT ABI | `repo-docs/architecture/IPC_CONTRACTS.md` + `repo-contracts/include/robotcontracts/abi_rt_v1.h` |
| Safety Shield spec + test strategy | `repo-docs/architecture/SAFETY_MODEL.md` |
| Data Plane schema + retention | `repo-docs/architecture/DATA_MODEL.md` |
| 3 năm, 7 milestones | `repo-docs/roadmap/ROADMAP.md` |
| M1 plan / tasks / acceptance | `repo-docs/roadmap/M1_core_data_plane/` |
| Tại sao ra quyết định X | `repo-docs/decisions/ADR-*.md` |
| Filter quyết định (AI/RT, data, sales) | `repo-docs/decisions/` |
| Project cũ: asset vs debt | `repo-company-private/` |

---

## Skills (gõ / để xem)

- `/implement <task-id>` — chạy 1 task từ M1_TASKS theo đúng workflow
- `/salvage <file>` — port code từ project cũ kèm test verify
- `/write-adr` — tạo ADR mới theo format
- `/m1-acceptance` — chạy full acceptance checklist, collect evidence

## Rules theo path (tự load khi đụng file)

- `.claude/rules/safety.md` — khi làm `src/safety/**` (safety-critical)
- `.claude/rules/rt-path.md` — khi làm `src/rt/**` (real-time constraints)
