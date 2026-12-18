# 00 — BẢNG ĐIỀU HƯỚNG

**Project:** AI-Native Welding Workcell Platform
**Horizon:** 3 năm (2027 → 2030)
**Last updated:** 2026-12-17
**Trạng thái:** STRUCT-01 + ARCH-MASTER-SPEC-V5-R1 — structure & V5 target architecture documented; product outcomes tracked in CURRENT_STATE

---

> **Đây là entry point duy nhất của toàn bộ tài liệu.**
> Không cần `ls docs/`. Bắt đầu từ đây.

---

## 1. Bạn đang ở đâu

| Bạn muốn | Đọc file này |
|---|---|
| Đọc Bộ Đặc tả Kiến trúc Đích V5 (`B20..B25`: Multi-UI SDK, Hybrid Burst IR, N-DOF `3..11`, 2-Tier Autonomy) | [Master Spec V5 Index](../docs/architecture/00_MASTER_SPEC_INDEX.md) |
| Bắt đầu từ module/physical structure và current-vs-target | [structure/README.md](structure/README.md) |
| Chọn việc theo execution roadmap/feature evidence | [controller execution roadmap](../docs/roadmap/controller-execution-roadmap.md) |
| Biết tiến độ có kiểm chứng và các giới hạn | [CURRENT_STATE](../CURRENT_STATE.md) |
| Hiểu tổng thể hệ thống chạy như thế nào | [architecture/ARCHITECTURE.md](architecture/ARCHITECTURE.md) |
| Biết dữ liệu đi đâu giữa các tầng | [architecture/PROCESS_MODEL.md](architecture/PROCESS_MODEL.md) |
| Hiểu giao tiếp giữa các process (contract) | [architecture/IPC_CONTRACTS.md](architecture/IPC_CONTRACTS.md) |
| Hiểu cơ chế an toàn (Safety Shield) | [architecture/SAFETY_MODEL.md](architecture/SAFETY_MODEL.md) |
| Biết dữ liệu nào tồn tại, định dạng ra sao | [architecture/DATA_MODEL.md](architecture/DATA_MODEL.md) |
| Biết 3 năm tới làm gì | [roadmap/ROADMAP.md](roadmap/ROADMAP.md) |
| Biết quyết định kiến trúc nào đã chốt & tại sao (gồm `ADR-013` Single Studio + 2 HMI & `ADR-014` Antigravity Gemini MCP Host cho `AI-TEACH-01`) | [decisions/README.md](decisions/README.md) |
| Chuẩn bị code M1 | [roadmap/M1_core_data_plane/M1_PLAN.md](roadmap/M1_core_data_plane/M1_PLAN.md) |
| Triển khai ra xưởng | [ops/DEPLOY.md](ops/DEPLOY.md) |
| Thu thập dữ liệu hiện trường | [ops/DATA_COLLECTION_PLAYBOOK.md](ops/DATA_COLLECTION_PLAYBOOK.md) |
| Tìm tài liệu ngoài (KUKA manual, CypWeld) | [reference/README.md](reference/README.md) |

---

## 2. Sáu quy tắc tổ chức tài liệu

| # | Quy tắc | Lý do |
|---|---|---|
| **R1** | Mọi file trong `architecture/` có **mốc thời gian + trạng thái** ở header. Cấm trộn `[CURRENT]` và `[TARGET]` trong cùng đoạn | Lỗi đã gặp ở `ARCHITECTURE_FOUNDATION.md` §2.1 — cùng nội dung nhưng gắn 2 tag khác nhau |
| **R2** | `architecture/` chỉ mô tả **hiện trạng**. Kế hoạch nằm ở `roadmap/` | Tài liệu "suông" = tài liệu vô dụng |
| **R3** | ADR **không sửa sau khi accept**. Sai → tạo ADR mới, mark `supersedes: ADR-XXX` | Giữ lịch sử quyết định — giá trị khi kỹ sư mới hỏi "tại sao?" |
| **R4** | File > 300 dòng phải tách. Status theo milestone, không phải 1 file khổng lồ | `PROJECT_STATUS.md` cũ 2.758 dòng — không ai đọc nổi |
| **R5** | `00_INDEX.md` là entry point duy nhất. Không ai phải `ls docs/` | 446 file cũ không ai tìm nổi |
| **R6** | Tài liệu lịch sử và nguồn riêng tư được quản lý ngoài kho kỹ thuật | Không đưa dữ liệu ngoài phạm vi vào repo này |

---

## 3. Cấu trúc thư mục

```
repo-docs/
├── 00_INDEX.md              ← BẠN ĐANG ĐỌC FILE NÀY
├── architecture/            ← SỰ THẬT HIỆN TẠI (living document)
├── structure/              ← module paths, README reservations, walkthroughs
├── decisions/               ← ADR — bất biến, không sửa sau accept
├── roadmap/                 ← KẾ HOẠCH (3 năm → milestone → task)
├── reference/               ← TÀI LIỆU NGOÀI (không tự viết)
└── ops/                     ← VẬN HÀNH THỰC ĐỊA

```

---

## 4. Các repo kỹ thuật

| Repo | Nội dung | Ai có source | Bán ra ngoài |
|---|---|---|---|
| `repo-core-kernel` | Kinematics, trajectory, **Safety Shield**, RT loop | **Chỉ chủ dự án** | Binary (`.so`/`.dll`/`.a`) + public headers |
| `repo-controller-app` | Orchestration, IPC server, planning, **Data Plane** | Chủ + team software | Source |
| `repo-perception-ai` | Camera, pose estimation, scene graph, policy, training | Chủ + team AI | Source |
| `repo-hardware` | Firmware STM32, EtherCAT config, hardware docs | Chủ + team HW | Theo từng phần |
| `repo-docs` | Tài liệu dùng chung | Chủ | Đọc-only cho team |
| repo-contracts | C ABI/schema versioned | Mọi consumer | Public interface |

**Quy tắc phân quyền chi tiết:** [decisions/ADR-003-repo-split.md](decisions/ADR-003-repo-split.md)

---

## 5. Kiến trúc đích (rút gọn; không phải current implementation)

```
┌─ HMI (C#, Windows pendant) ── ZeroMQ REQ/REP + PUB/SUB ──┐
│                                                            │
├─ controller-app (C++, Linux, non-RT) ─ shared memory ─────┤
│   └─ perception-ai (Python/C++, GPU) — thay thế được      │
│                                                            │
├─ core-kernel (C++, PREEMPT_RT, 1 kHz) ───────────────────┤
│   IK → Interpolation → ★ SAFETY SHIELD ★ → EtherCAT      │
│                                                            │
└─ servo drives                                             ┘
      ↕ Data Plane (cắt ngang): multi-modal logger + intervention capture
```

Diagram là target đã mô tả; current RT boundary theo [ADR-006](decisions/ADR-006-hard-rt-pod-v1.md): core↔simulator single C POD command/feedback; app→core planning là integration tương lai. HMI repository còn OPEN; không suy diagram là IK/interpolation/EtherCAT đã có. Chi tiết: [architecture/PROCESS_MODEL.md](architecture/PROCESS_MODEL.md)

---

## 6. Nguyên tắc bất di bất dịch (đọc trước khi code)

1. **AI không bao giờ chạm servo trực tiếp.** Lệnh AI phải đi qua Safety Shield deterministic.
2. **80% cổ điển / 20% AI.** IK, interpolation, bù sai số cơ khí — không bao giờ dùng AI học lại.
3. **Point cloud không bao giờ đi xuống RT loop.** Chỉ joint waypoints.
4. **Mọi thay đổi kiến trúc → ADR.** Không sửa ADR cũ, tạo ADR mới.
5. **Data Plane tồn tại từ ngày 1.** Dữ liệu hiện trường không thể thu lại sau này.

---

## 7. Trạng thái hiện tại

Nguồn tiến độ chuẩn là [CURRENT_STATE](../CURRENT_STATE.md); bảng này chỉ dẫn đến evidence, không thay milestone acceptance.

| Hạng mục | Hiện trạng / giới hạn |
|---|---|
|6 repo kỹ thuật và18 logical modules| [Structure map](structure/README.md); logical module không phải repo/process mới |
| Core/contracts/simulator | Loader6R/FK/Jacobian/Shield/RtCycle + ABI1/simulator có evidence Windows; không full motion/real driver |
| App/perception/trajectory | README responsibility placeholders; chưa có implementation mới trong STRUCT-01 |
| M1 logic / strategic M1 acceptance | Windows logic có evidence; Data Plane/Linux timing/GCC coverage còn thiếu; không ghi milestone M1 đã nghiệm thu |
| Hardware/EtherCAT | Simulator baseline; Linux RT/physical commissioning PENDING_LINUX_HW |
| Legacy salvage | Survey +4 boundary walkthroughs; next đề xuất characterization/oracle trước port |
| Reviewer tooling | CORE wrapper vẫn pending;3 README core đóng theo user exception, independent review và strict gate, không Claude PASS |

Workspace links sang root docs/roadmap/survey chỉ resolve trong checkout nhiều repo hiện tại; repo-docs clone riêng chưa là standalone outsource bundle. SDK/dependency/artifact/ACL acceptance còn cần evidence; không thay quyền source hoặc ship binary trong STRUCT-01.
