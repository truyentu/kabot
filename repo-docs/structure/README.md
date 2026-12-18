# Project structure — bắt đầu tại đây
Trạng thái: STRUCT-01 — DOCUMENTATION_COMPLETE_VIA_HUMAN_EXCEPTION; runtime targets còn thiếu
Last updated: 2026-11-22

Mục tiêu: biết feature nằm đâu, ai sở hữu, được phụ thuộc gì và kiểm chứng bằng cách nào trước khi port controller cũ. Giữ 6 repo kỹ thuật hiện có; 18 logical modules không tạo 18 repo/service.

| Cần xem | Tài liệu |
|---|---|
| Cây vật lý, phần đã có và phần giữ chỗ | [module-layout.md](module-layout.md) |
| Đi xuyên PTP/jog/weld/fault để tìm chỗ nối thiếu | [boundary-walkthroughs.md](boundary-walkthroughs.md) |
| Phân bổ đủ F001..F087 → 18 module → path | [modules.json](modules.json) |
| Trách nhiệm, C01..C08, outsource/IP | [module map](../../docs/roadmap/controller-module-map.md) |
| Thứ tự thực thi E0..E7, không thêm roadmap mới | [execution roadmap](../../docs/roadmap/controller-execution-roadmap.md) |
| Tiến độ có evidence | [CURRENT_STATE](../../CURRENT_STATE.md) |

CURRENT: core có loader/FK/Jacobian/Shield/RtCycle và simulator có trước STRUCT-01. App/perception và3 core README đã có; trajectory chỉ có reservation README, chưa có thuật toán. Chưa có code mới hoặc chuyển source cũ. Không thêm API/classes/build targets để lấp chỗ trống.

TARGET: contracts ở repo-contracts; thuật toán core ở private src; app nhận binary/public SDK; perception và adapter không có quyền servo. Khả năng module/SDK/IP độc lập phải được chứng minh bằng consumer/mock/artifact tests sau này, không thể suy từ folder.

Standalone handoff: thư mục structure nằm trong Git repo-docs; roadmap/survey/evidence ở workspace root vẫn là cross-repo inputs. Clone repo-docs riêng chưa chứa các inputs đó. Chưa xuất bundle, thay ACL hoặc bàn giao contractor. NEXT: characterization nhỏ theo structure, chốt oracle/gaps trước port; SDK packaging là một lane E0 riêng. PENDING_LINUX_HW và các debt cũ giữ nguyên.

STRUCT-01 được đóng phần tài liệu bằng ngoại lệ user duyệt một lần cho3 README core và HANDOFF, với kiểm tra độc lập và strict Windows gate. [Checkpoint](../../docs/plans/STRUCT-01-checkpoint.md) ghi kết quả/evidence; không có code motion, API hoặc build changes. CORE wrapper vẫn REVIEW_PENDING/plan2: không Claude PASS, không xóa report/counter và không retry. Ngoại lệ này không áp dụng cho future core implementation.
