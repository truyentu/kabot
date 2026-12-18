# 01 — HMI PLATFORM SDK (`repo-hmi`) & RANH GIỚI 3 GIT REPO GIAO DIỆN ĐỘC LẬP

**Trạng thái:** TARGET_SPEC — Quyết định 1a & 1b (`Extends: ADR-003`, chi tiết hóa bởi [ADR-007](../../repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md) và mở rộng gói thứ 5 Avalonia 3D bởi [ADR-012](../../repo-docs/decisions/ADR-012-avalonia-scene3d-sdk-package.md))
**Last updated:** 2026-12-11
**Modules liên quan:** `M-HMI`, `M-SDK`, `M-CON`, `M-WORLD` | **Boundaries:** `C02` (`ipc/1.x`), `C04`, `C07` (`world-snapshot/0.1`)

---

## 1. `[CURRENT]` Hiện Trạng Đã Kiểm Chứng (Baseline `B19` & Tham Chiếu `Robot_controller`)

1. **Trong `generic_robot_control/repo-hmi` (`HEAD = 3968489`):**
   - [RobotHmi.Protocol.csproj](../../repo-hmi/src/RobotHmi.Protocol/RobotHmi.Protocol.csproj): thư viện `net8.0` **`0` phụ thuộc NuGet**, tự cài đặt ZMTP 3.0 `REQ`/`SUB` thuần `.NET BCL` (`Socket` + `System.Text.Json`), bộ quy đổi đơn vị `HmiUnits` (`deg <-> rad`, `F059 = 0`) và các model giám sát chống hiển thị giả (`F058`) cho Wave 1–8.
   - `RobotHmi.App`: ứng dụng `net8.0-windows` WPF `EngineeringConsole` nội bộ chạy kiểm thử E2E 3 tiến trình thật (`robotcontroller_daemon` + `perception_daemon` + `RobotHmi.App`) và Python Flywheel CLI. Chưa tách thư viện 3D headless, chưa có `MockServer` đóng gói và chưa xuất `.nupkg`.
2. **Trong dự án tham chiếu chỉ đọc `Robot_controller` (`HEAD = 7ef036f` + `UI07 B02` working tree):**
   - Cây `src/ui/RobotController.UI/Hmi/` gồm `22` thư mục con thực thi **`66` routes** (`ApprovedRoutes.json`) và **`59` active / `76` all baselines** (`APPROVALS.md`), bao gồm KUKA SmartHMI (`KSS 8.3`) và gói công nghệ hàn **Nabot `PendelWelding 1.0.3`** *(alias `"Rabot Welding"` trong ghi chú trao đổi)*.
   - **Điểm nghẽn phụ thuộc ngầm đã phát hiện:** `20/22` thư mục vận hành SmartHMI + `HmiCodeEditor` (`AvalonEdit`) hoàn toàn sạch, nhưng **3 file** (`Hmi/Shell/EngineeringWorkspaceViewModel.cs`, `EngineeringWorkspaceView.xaml.cs`, `Hmi/Foundation/SessionRestoreDraft.cs`) khởi tạo trực tiếp God-file `Services/ViewportService.cs` (`4.222` dòng) cùng `10` View/ViewModel legacy ngoài `Hmi/`, và tầng truyền tải cũ vẫn dùng `NetMQ`.

---

## 2. `[TARGET]` Kiến Trúc `repo-hmi` Làm Nhà Sản Xuất SDK Đa Nền Tảng (`net8.0`)

`repo-hmi` thuộc quyền **sở hữu nội bộ tuyệt đối của Chủ dự án**, đóng vai trò tương đương `repo-core-kernel` nhưng ở phía `.NET 8`: biên dịch và xuất bản **5 gói NuGet (`.nupkg`) ký phiên bản SemVer** kể từ HMI SDK `v0.1.3` (gồm **4 gói lõi không phụ thuộc UI** theo [ADR-007](../../repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md) + **gói thứ 5 tùy chọn `RobotHmi.Scene3D.Avalonia`** theo [ADR-012](../../repo-docs/decisions/ADR-012-avalonia-scene3d-sdk-package.md) dùng chung cho các UI Avalonia đa nền tảng), đồng thời giữ lại `RobotHmi.App` (`EngineeringConsole`) làm trạm kiểm định E2E nội bộ (**không đóng gói `.nupkg`**).

| Dự án trong `repo-hmi` | Target Framework | Xuất `.nupkg`? | Phụ thuộc ngoài cho phép | Trách nhiệm kỹ thuật cốt lõi |
|---|---|---|---|---|
| `RobotHmi.Protocol` | `net8.0` | **Có (Lõi 1/4)** | **`0` NuGet** (`100%` `.NET BCL`, **cấm Avalonia/WPF/NetMQ**) | ZMTP 3.0 `REQ`/`SUB`, codec có kiểu `ipc/1.0` & `ipc/1.1`, kiểm chứng tính tươi `Epoch`/`Seq` (`F058`), quy đổi biên `HmiUnits` (`deg <-> rad` cho `REVOLUTE`, `mm <-> m` cho `PRISMATIC`, `F059 = 0`). |
| `RobotHmi.Scene3D.Core` | `net8.0` | **Có (Lõi 2/4)** | **`0` UI framework** (`System.Numerics` thuần, **cấm Avalonia/WPF/NetMQ**) | Nạp gói robot allowlisted (`robot.yaml` + `kinematics.urdf` + mesh `.stl` ASCII/Binary `<= 65.536` tam giác), tính FK chuỗi hỗn hợp `3..11` trục khớp với C++ Core `< 0.01 mm`, dựng hình hộp OBB `WorkspaceZone`, vết đường hàn, và bao hình `AllowedPoseEnvelope` từ `world-snapshot/0.1`. |
| `RobotHmi.Abstractions` | `net8.0` | **Có (Lõi 3/4)** | Chỉ phụ thuộc `Protocol` + `Scene3D.Core` (**cấm Avalonia/WPF/NetMQ**) | Hợp đồng cắm mở rộng `IShellHost`, `ITechPack`, `IScene3DViewportAdapter`, mô hình phân quyền `HmiUserRole` (`Operator`, `Expert`, `SafetyAdmin`) và cổng xác nhận 2 bước `ITwoStepSafetyPrompt`. |
| `RobotHmi.MockServer` | `net8.0` | **Có (Lõi 4/4)** | Chỉ phụ thuộc `Protocol` (**cấm Avalonia/WPF/NetMQ**) | Máy chủ giả lập tất định `ipc/1.1` trong bộ nhớ/TCP loopback (hỗ trợ bơm kịch bản lỗi `F058`, `F068`, `STOP 2`, `AUT EXT`, Vision/Bead QA) để nhà thầu UI phát triển và chạy CI với **`0` C++ Core checkout**. |
| `RobotHmi.Scene3D.Avalonia` | `net8.0` | **Có (Tùy chọn #5, `v0.1.3+`)** | Chỉ `Protocol` + `Scene3D.Core` + `Abstractions` + **`Avalonia 11.2.5`** (**cấm WPF, `NetMQ`, `MockServer`, `Avalonia.{Desktop,Win32,X11,Native,FreeDesktop}`, P/Invoke, `unsafe`**) | Engine 3D OpenGL 150 / GLES 300 Blinn-Phong 10-float dùng chung (`AvaloniaScene3DViewportControl`, `Scene3DViewportOverlayControl`, `Scene3DBufferComposer`, `Scene3DCameraRig`, `RobotMaterialPalette`): 7-STL robot thật, bàn xoay E1, Ghost FK, bảo toàn `obb:WorkspaceZone:`, ViewCube + nhãn chống chồng chéo, và chế độ `RenderingSuspended` (`OFF`) tiết kiệm GPU cho Teach Pendant FZ-G1 (Windows/Linux). |
| `RobotHmi.App` (`EngineeringConsole`) | `net8.0-windows` | **Không** (Nội bộ) | WPF nội bộ | Bảng kỹ thuật toàn quyền phục vụ R&D nội bộ và cổng hồi quy E2E 3 tiến trình thật trước khi phát hành SDK. |

### Hợp đồng Cắm Gói Nghề (`ITechPack` & `IScene3DViewportAdapter`)

```csharp
namespace RobotHmi.Abstractions;

public sealed record TechPackDescriptor(
    string PackId, string DisplayName, string SemVer,
    IReadOnlyList<string> RequiredIpcCapabilities, HmiUserRole MinConfigRole);

public interface ITechPack
{
    TechPackDescriptor Descriptor { get; }
    void RegisterRoutes(IShellRouteRegistry routes);
    void OnTelemetryTick(in TelemetrySnapshotV11 snapshot, Scene3DFrameBuilder sceneOverlay);
    ValueTask OnEmergencyOrModeChangeAsync(CellOperatingMode newMode, CancellationToken ct);
}

public interface IScene3DViewportAdapter
{
    void SyncSceneGraph(in ImmutableSceneGraphSnapshot graph); // 60 Hz diff-only mesh/transform sync
    void SetHighlightSpan(in SourceSpanDto activeSpan);        // Tô sáng đường chạy ứng với dòng KRL / khối Skill
    event EventHandler<ScenePickEventArgs>? EntityPicked;      // Chọn cạnh hàn .stl hoặc kéo gizmo 3D
}
```

---

## 3. `[TARGET]` Đặc Tả 3 Git Repo Giao Diện Thương Mại Độc Lập

Mỗi dòng giao diện nằm trong **1 Git repository vật lý riêng biệt**, chỉ cấu hình `PackageReference` tới **4 gói lõi** `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core`, `RobotHmi.Abstractions` (và `RobotHmi.MockServer` trong project `*.Tests`), cộng thêm gói tùy chọn thứ 5 **`RobotHmi.Scene3D.Avalonia`** (`v0.1.3+`, theo `ADR-012`) chỉ dành cho các repo UI Avalonia (`repo-hmi-cobot`, `repo-hmi-studio`, và `KUKA-Linux` tương lai; `repo-hmi-kuka` WPF giữ 0 gói Avalonia). **Cấm tuyệt đối** tham chiếu chéo mã nguồn giữa 3 repo UI hoặc nhúng nhị phân/header C++.

### 3.1. `repo-hmi-kuka` — Dòng Tủ Công Nghiệp & Hàn Hồ Quang Chuyên Sâu
- **Ngăn xếp công nghệ:** `.NET 8` WPF (`net8.0-windows`) + `AvalonEdit` (`HmiCodeEditor` kèm 4 mũi tên đỏ `#BSTEP` KSS §8.4) + `HelixToolkit.Wpf` (bọc qua `HelixScene3DViewportAdapter : IScene3DViewportAdapter`). **Xóa bỏ 100% gói `NetMQ`**.
- **Quy tắc kế thừa phẫu thuật sạch từ `Robot_controller`:**
  1. Nhập nguyên vẹn `20/22` thư mục vận hành đã đóng băng (`59` active / `76` all baselines ở mốc `UI07 B02`, `66` routes KUKA SmartHMI + Nabot `PendelWelding 1.0.3` catalog `1..99` recipes/weaves).
  2. **Cắt bỏ hoàn toàn** `Hmi/Shell/EngineeringWorkspaceViewModel.cs`, `EngineeringWorkspaceView.xaml(.cs)` và `EngineeringIpcAdapter.cs` (`1.005` dòng) để **không kéo theo God-file `ViewportService.cs` (`4.222` dòng)** hay 10 trang CNC/G-code cũ; nội địa hóa 2 DTO khôi phục phiên trong `SessionRestoreDraft.cs` vào `Foundation`.
  3. Nối vào `robotcontroller_daemon` qua cầu nối `GenericDaemonIpcAdapter : IIpcClientService` (đặc tả chi tiết tại [05_KUKA_BRIDGE_1TO1_MAPPING.md](05_KUKA_BRIDGE_1TO1_MAPPING.md)).
  4. Mở rộng thanh menu SmartHMI bằng khe cắm `ITechPack` cho 3 gói công nghệ mới: **`TechPack.Vision6D`** (định vị phôi ICP 6D & Hand-Eye), **`TechPack.CadMultiSeam`** (nhập `.stl` & xếp lịch Held–Karp), và **`TechPack.BeadQa`** (kiểm tra mối hàn 3D ISO 5817 & duyệt hàn sửa 1 lần).

### 3.2. `repo-hmi-cobot` — Dòng Tay Máy Cộng Tác & Tủ Cảm Ứng Đa Nền Tảng
- **Ngăn xếp công nghệ:** `.NET 8` **Avalonia UI `11.x`** (`net8.0` chạy native trên **Linux x86_64/ARM64 IPC Touchscreen** và **Windows Tablet**) + dựng hình OpenGL ES/Core qua gói dùng chung `RobotHmi.Scene3D.Avalonia` (`AvaloniaScene3DViewportControl` + `Scene3DViewportOverlayControl` triển khai `IScene3DViewportAdapter`) trên dữ liệu của `RobotHmi.Scene3D.Core`.
- **Kiến trúc trải nghiệm lai OmniCore + PolyScope:**
  1. **Sảnh ngoài kiểu ABB OmniCore App Launcher:** Màn hình ô vuông cảm ứng lớn (`>= 56x56 px` hit-target cho găng tay xưởng) phân tách trực quan các ứng dụng tác vụ: *Jog & Teach*, *Skill Program*, *Weld Assistant*, *Machine Tending (`E7`)*, *Workcell Frames & Zones*, *Logbook & Safety*.
  2. **Màn hình lập trình kiểu UR PolyScope:** Chia đôi màn hình: **cột trái** là cây kéo-thả có kiểu `SkillFlow` (`MoveJ`, `MoveL`, `ArcWeldSeam`, `LocatePart6D`, `WaitInput`, `IfCondition`, `GripperAction`) tự động tô sáng khối đang chạy theo `SourceSpan.node_id`; **cột phải** là biểu mẫu cấu hình tham số không mã lệnh kết hợp khung nhìn 3D Move/Jog trực quan (bắt buộc giữ nút Deadman ảo/vật lý có heartbeat `100 ms`).
  3. **Cơ chế cắm gói nghề kiểu URCap:** Nạp các assembly `ITechPack` đã ký xác thực để tự động sinh thêm nút lệnh mới trong cây `SkillFlow` và trang cài đặt thiết bị ngoại vi.

### 3.3. `repo-hmi-studio` — Trạm Lập Trình Ngoại Tuyến (OLP), AI Composer & Flywheel Ops
- **Ngăn xếp công nghệ:** `.NET 8` **Avalonia UI `11.x`** đa nền tảng cho máy trạm PC (Windows / Linux Workstation) + OpenGL 3D Digital Twin đa khung nhìn qua gói dùng chung `RobotHmi.Scene3D.Avalonia` trên `RobotHmi.Scene3D.Core`.
- **Bốn phân hệ chuyên biệt trên PC:**
  1. **CAD `.stl` Scan-to-Plan & Multi-Seam OLP:** Nhập mô hình chi tiết/đồ gá `.stl`, trích xuất ứng viên mối hàn (`EXTRACT_CAD_WELD_SEAMS`), kiểm tra nón tiếp cận mỏ hàn 3D, tối ưu thứ tự hàn Held–Karp và mô phỏng phối hợp 8–11 trục RTCP (`OPTIMIZE_RTCP_WELD_JOB`).
  2. **AI / LLM Skill Composer & Cổng Duyệt 3D (Design-Time Human Gate):** Trợ lý sinh nháp cây `SkillFlow` từ mô tả công nghệ và bản vẽ; hiển thị trực quan quỹ đạo danh định + hộp bao dung sai `AllowedPoseEnvelope`, chạy tiền kiểm va chạm và cấp nút ký đóng băng **`ApprovedSkillTemplate` (SHA-256)** (xem [04_VISION_VLA_TWO_TIER_AUTONOMY.md](04_VISION_VLA_TWO_TIER_AUTONOMY.md)).
  3. **Trình Phát Lại Đa Phương Thức (Session Replay `D1..D10`):** Tua đồng bộ `< 1 ms` trên trục thời gian giữa mô hình 3D 11 trục (`D1`), dòng/áp hồ quang (`D3`), ảnh/đám mây điểm (`D7`), can thiệp của thợ (`D8`), dự đoán AI (`D9`) và sự kiện `SafetyShield` (`D10`).
  4. **Quản Trị Data Flywheel & Canary Model Rollout:** Giao diện đóng gói tập dữ liệu huấn luyện, gọi `REGISTER_CANARY_MODEL`, bật chế độ chạy đối chiếu ngầm (`SHADOW_CANARY`), xem biểu đồ độ lệch Active vs Canary và bấm `PROMOTE` / `ROLLBACK`.

---

## 4. `[TARGET]` Cổng Kiểm Định Bàn Giao Cho Nhà Thầu UI (`Outsource Isolation Gate`)

Trước khi cấp quyền truy cập bất kỳ repo nào trong 3 repo UI cho nhân sự hoặc nhà thầu bên ngoài, pipeline đóng gói tại `repo-hmi` bắt buộc vượt qua 4 cổng tự động:
1. **`ZeroCoreCheckoutGate`:** Dự án UI biên dịch (`dotnet build --configuration Release`) và chạy `100%` unit/integration tests trên `RobotHmi.MockServer` trong môi trường cô lập hoàn toàn không có thư mục `repo-core-kernel`, `repo-controller-app`, `repo-perception-ai`, `repo-hardware`.
2. **`ZeroPathAndSourceLeakGate`:** Quét nhị phân `.dll`/`.nupkg` xuất ra đảm bảo `0` đường dẫn máy chủ nội bộ (`EmbedAllSources=false`, deterministic build `/pathmap`), `0` tham chiếu C++ P/Invoke/`unsafe` (`F059 = 0`).
3. **`CrossUiIsolationGate` (`CROSS_REPO_3UI`, mở rộng theo `ADR-012` từ `v0.1.3+`):** Kiểm chứng cây phụ thuộc của `repo-hmi-kuka`, `repo-hmi-cobot`, `repo-hmi-studio` hoàn toàn độc lập (`0` reference ngang hàng); SHA-256 của **4 gói lõi** trùng khớp **3/3 UI** (`Studio == KUKA == Cobot`), SHA-256 của gói thứ 5 **`RobotHmi.Scene3D.Avalonia`** trùng khớp **2/2 Avalonia UI** (`Studio == Cobot`), và `repo-hmi-kuka/local-sdk-feed/` chứa **0** gói Avalonia.
4. **`AntiFakeTelemetryGate` (`F058`):** Cưỡng bức bài test ngắt kết nối đột ngột `MockServer` giữa lúc đang Jog/Hàn — cả 3 giao diện phải chuyển ngay sang trạng thái `UNKNOWN / DISCONNECTED` trong `<= 250 ms`, khóa nút chuyển động và gửi `JOG_STOP` tức thì khi rớt focus/deadman.
