# ADR-007: Tách `repo-hmi` thành `.NET 8` Platform SDK & 3 Git Repo Giao Diện Độc Lập

**Trạng thái:** Accepted (by owner `/grill-me` decision, 2026-11-29)
**Last updated:** 2026-11-29
**Date:** 2026-11-29
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-003](ADR-003-repo-split.md) *(bảo toàn nguyên vẹn `ADR-003`, không sửa file cũ)*
**Supersedes:** — *(đóng quyết định kiến trúc cho mục Backlog HMI đa nền tảng)*

---

## Context

Sau khi hoàn tất Wave 1–8 (`B11..B19`), hệ thống lõi điều khiển đã có giao thức `ipc/1.0` ổn định và một trạm kỹ thuật WPF nội bộ trong `repo-hmi`. Tuy nhiên, chiến lược sản phẩm thương mại đòi hỏi phục vụ đồng thời **3 phân khúc khách hàng có thiết bị phần cứng, thói quen vận hành và nhà thầu phát triển giao diện khác hẳn nhau**:

1. **Tủ điều khiển công nghiệp & Hàn hồ quang truyền thống (`KUKA SmartHMI`):** Thợ vận hành quen bàn phím/màn hình Windows SmartPAD, trình soạn thảo mã KRL (`AvalonEdit`) kèm 4 mũi tên đỏ `#BSTEP` và `59` màn hình chuẩn hóa đã duyệt bên dự án `Robot_controller`.
2. **Tay máy cộng tác & Tủ IPC cảm ứng Linux/Tablet (`Cobot`):** Cần chạy native trên **Linux Touchscreen** không có WPF, thao tác kéo-thả cây kỹ năng không mã lệnh kiểu `ABB OmniCore` + `UR PolyScope` và cắm gói nghề kiểu `URCap`.
3. **Trạm kỹ thuật máy tính để bàn (`Studio Digital Twin`):** Cần nạp CAD `.stl`, mô phỏng 3D đa trục, soạn kỹ năng có trợ lý AI/LLM kèm cổng duyệt 3D và vận hành Data Flywheel / Canary Model Rollout.

**Bài toán bảo vệ tài sản trí tuệ (IP Boundary):** Nếu nhét cả 3 giao diện vào chung 1 repo hoặc cho nhà thầu UI đọc trực tiếp mã nguồn `repo-hmi`/`repo-controller-app`, nhà thầu làm giao diện Cobot sẽ thấy toàn bộ mã nguồn SmartHMI KUKA/Studio, hoặc kéo ngược phụ thuộc God-file (`ViewportService` `4.222` dòng, `NetMQ`) vào dự án mới.

---

## Options

### Option A — Giữ 1 `repo-hmi` duy nhất chứa cả WPF SmartHMI, Avalonia Cobot và Studio
- **Ưu điểm:** Dễ chia sẻ class C# nội bộ trực tiếp qua `ProjectReference`.
- **Nhược điểm:** Mọi nhà thầu UI clone repo đều đọc được toàn bộ 3 dòng sản phẩm; lỗi build WPF Windows làm gãy pipeline build Avalonia trên Linux; nguy cơ rò rỉ logic giao thức nội bộ và tái lập God-project.

### Option B — Bỏ hẳn WPF kế thừa, viết lại từ đầu cả 3 dòng UI bằng Avalonia
- **Ưu điểm:** Đồng nhất một framework UI duy nhất trên mọi hệ điều hành.
- **Nhược điểm:** Vứt bỏ lãng phí `59` active baselines (`66` routes SmartHMI + Nabot `PendelWelding 1.0.3` + `1.008` bài test xUnit) đã được kiểm định khắt khe ở `Robot_controller`; chậm tiến độ thương mại hóa tủ hàn công nghiệp nhiều tháng.

### Option C — Biến `repo-hmi` thành `.NET 8` SDK Producer (`.nupkg`) nội bộ + 3 Git Repo UI Độc Lập ⭐
- **Ưu điểm:**
  - Bảo vệ IP tuyệt đối: `repo-hmi` do Chủ dự án giữ kín mã nguồn, chỉ xuất 4 gói `.nupkg` đã biên dịch (`Protocol` `0`-NuGet, `Scene3D.Core` headless, `Abstractions` `ITechPack`/`IShellHost`, `MockServer`) cấp cho bên ngoài.
  - Tái sử dụng 100% tài sản WPF đã duyệt trong `repo-hmi-kuka` (sau khi cắt sạch `EngineeringWorkspace*`/`ViewportService` và `NetMQ`), đồng thời dùng Avalonia + OpenGL đa nền tảng cho `repo-hmi-cobot` và `repo-hmi-studio`.
  - Nhà thầu UI làm việc độc lập với `0` C++ Core checkout nhờ `RobotHmi.MockServer`.
- **Nhược điểm:** Cần quản lý phiên bản SemVer cho các gói `.nupkg` và kiểm định tương thích trên cả WPF lẫn Avalonia.

---

## Decision

**Chọn Option C: Mở rộng [ADR-003](ADR-003-repo-split.md) ở tầng giao diện bằng mô hình `1 Internal SDK Repo + 3 Standalone Commercial UI Repos`.**

1. **`repo-hmi` (Sở hữu nội bộ — SDK Producer & Internal E2E Console):**
   - Xuất bản 4 gói `.nupkg` mục tiêu `net8.0`:
     * `RobotHmi.Protocol`: ZMTP 3.0 `REQ`/`SUB` **`0` phụ thuộc NuGet**, codec `ipc/1.x`, quy đổi đơn vị `HmiUnits` (`deg <-> rad`, `mm <-> m`, `F059 = 0`).
     * `RobotHmi.Scene3D.Core`: thư viện 3D không phụ thuộc UI (`System.Numerics`), nạp URDF/`.stl`, tính FK `3..11` trục, dựng OBB vùng an toàn và `world-snapshot/0.1`.
     * `RobotHmi.Abstractions`: hợp đồng `IShellHost`, `ITechPack`, `IScene3DViewportAdapter` và quy tắc an toàn chống hiển thị giả (`F058`).
     * `RobotHmi.MockServer`: máy chủ giả lập tất định `ipc/1.x` phục vụ phát triển và CI cô lập.
   - Giữ `RobotHmi.App` (`EngineeringConsole` WPF) làm công cụ kiểm thử E2E 3 tiến trình nội bộ, **không đóng gói phân phối**.
2. **Ba Git Repository Giao Diện Thương Mại Độc Lập (chỉ tiêu thụ `.nupkg`):**
   - `repo-hmi-kuka` (`.NET 8` WPF `net8.0-windows` + `AvalonEdit` + `HelixToolkit.Wpf`): kế thừa sạch `20/22` thư mục vận hành của `Robot_controller` (`66` routes, cắt bỏ `EngineeringWorkspace*`/`ViewportService`/`NetMQ`), nối qua `GenericDaemonIpcAdapter : IIpcClientService` và gắn thêm các `ITechPack` mới.
   - `repo-hmi-cobot` (`.NET 8` Avalonia UI Linux IPC Touchscreen + Windows Tablet + OpenGL): sảnh chọn ứng dụng kiểu OmniCore + cây kéo-thả `SkillFlow` kiểu PolyScope + cắm động `ITechPack` kiểu URCap.
   - `repo-hmi-studio` (`.NET 8` Avalonia UI PC + OpenGL Digital Twin): lập trình ngoại tuyến CAD `.stl`, AI/LLM Skill Composer (kèm cổng duyệt 3D SHA-256) và quản trị Data Flywheel / Canary Model Rollout.

---

## Consequences

### Tích cực
- Cô lập hoàn toàn quyền truy cập mã nguồn giữa từng nhà thầu UI và giữa UI với C++ Core/App/Perception.
- Loại bỏ trùng lặp toán học dựng cảnh 3D/FK/OBB giữa WPF (`HelixToolkit`) và Avalonia (`OpenGL`) nhờ `RobotHmi.Scene3D.Core`.
- Kế thừa nhanh tài sản SmartHMI KUKA đã đóng băng mà không mang theo nợ kỹ thuật `ViewportService` hay `NetMQ`.

### Tiêu cực
- Phải duy trì quy trình phát hành gói `.nupkg` nội bộ (local feed / artifact registry) và cổng kiểm tra chống rò rỉ đường dẫn build (`ZeroPathAndSourceLeakGate`).
- Khi bổ sung trường mới trên `ipc/1.1`, phải phát hành bản minor mới của `RobotHmi.Protocol` và `MockServer` trước khi cập nhật các repo UI.

---

## References
- [ADR-003: 5-Repo Split](ADR-003-repo-split.md)
- [01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md](../../docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md)
- [05_KUKA_BRIDGE_1TO1_MAPPING.md](../../docs/architecture/05_KUKA_BRIDGE_1TO1_MAPPING.md)
