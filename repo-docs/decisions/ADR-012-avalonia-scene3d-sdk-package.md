# ADR-012: Bổ Sung Gói SDK Thứ 5 Dùng Chung `RobotHmi.Scene3D.Avalonia` (`v0.1.3+`)

**Trạng thái:** Accepted (by owner `AV3D-SDK-U1A` `D1=A` architecture approval & `AV3D-SDK-U1B` `D2=A`/`D3=A` approval, 2026-12-11)
**Last updated:** 2026-12-11
**Date:** 2026-12-11
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) *(bảo toàn nguyên vẹn `ADR-001..011`, không sửa file cũ)*
**Supersedes:** —

---

## Context

Sau khi hoàn tất chuỗi `REAL-ROBOT-U1..U4` (đồng bộ 4/4 repo HMI lên SDK `v0.1.2`), `repo-hmi-studio` đã có engine 3D OpenGL Blinn-Phong 10-float hiển thị 7-STL robot thật (KUKA KR10 R1420, Yaskawa MA2010, Yaskawa GP110), bàn xoay E1, ViewCube và nhãn 3D chống chồng chéo (`~974` dòng trong `Viewport3D/`). Trong khi đó, mục tiêu vận hành trên Teach Pendant công nghiệp 10.1" (Panasonic Toughpad FZ-G1, Windows/Linux) yêu cầu `repo-hmi-cobot` (1 màn hình `1280×800`) và dòng `KUKA-Linux` tương lai phải đạt năng lực mô phỏng 3D tương đương/vượt `TwinObserverSubView` của `Robot_controller`, bao gồm cả chế độ ngắt GPU (`RenderingSuspended` `OFF`) tiết kiệm pin/nhiệt độ và xem trước Ghost FK + vùng an toàn `WorkspaceZone`.

[ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) quy định `repo-hmi` là nhà sản xuất SDK duy nhất xuất bản 4 gói lõi `net8.0` không phụ thuộc UI framework (`Protocol`, `Scene3D.Core`, `Abstractions`, `MockServer`) và **cấm tuyệt đối** tham chiếu chéo mã nguồn giữa 3 repo UI (`repo-hmi-kuka`, `repo-hmi-cobot`, `repo-hmi-studio`). Nếu nhân bản gần 1.000 dòng engine OpenGL Blinn-Phong 7-STL từ `repo-hmi-studio` sang `repo-hmi-cobot` (và sau này `KUKA-Linux`), mã nguồn 3D sẽ nhanh chóng phân kỳ (drift) và vi phạm nguyên tắc nguồn sự thật duy nhất (SSOT).

---

## Options

### Option A — Nhân bản mã 3D OpenGL từ `repo-hmi-studio` sang `repo-hmi-cobot` (Copy-Paste giữa các UI repo)
- **Ưu điểm:** Không cần thay đổi số lượng gói trong `pack_hmi_sdk.ps1` hay `verify_*_isolation_gate.ps1`.
- **Nhược điểm:** Tạo ra 2–3 bản sao độc lập (~1.000 dòng/repo) cho shader Blinn-Phong, camera rig, ray-OBB, ViewCube và nhãn 3D; mọi bản vá hình học/safety/hiệu năng phải sửa lặp ở nhiều repo và dễ sinh sai lệch giữa Studio và Teach Pendant.

### Option B — Cho phép `repo-hmi-cobot` tham chiếu trực tiếp project/source của `repo-hmi-studio`
- **Ưu điểm:** Dùng chung mã 3D ngay lập tức.
- **Nhược điểm:** Vi phạm trực tiếp ranh giới IP và `CrossUiIsolationGate` của [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md); nhà thầu Cobot sẽ đọc được mã nguồn OLP/AI Composer/Flywheel của Studio.

### Option C — Phân tầng `repo-hmi` thành 4 gói lõi (`0` UI) + Gói SDK thứ 5 tùy chọn `RobotHmi.Scene3D.Avalonia` (`v0.1.3+`) ⭐
- **Ưu điểm:**
  - Bảo toàn 100% bất biến IP và tính độc lập 3 repo UI của [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md): `repo-hmi` vẫn là nhà sản xuất SDK duy nhất.
  - **4 gói lõi** (`Protocol`, `Scene3D.Core`, `Abstractions`, `MockServer`) giữ nguyên tuyệt đối **0 phụ thuộc Avalonia / WPF / NetMQ**, tiếp tục restore thuần offline cho cả `repo-hmi-kuka` (WPF Windows) lẫn các consumer headless.
  - **Gói thứ 5** (`RobotHmi.Scene3D.Avalonia`, `net8.0`) chỉ ghim đúng gói nền `Avalonia 11.2.5` (cấm `Avalonia.Desktop`/Win32/X11/Native/FreeDesktop, WPF, `NetMQ`, `MockServer`, `P/Invoke`, `unsafe`), cung cấp 1 engine OpenGL 150 + GLES 300 Blinn-Phong duy nhất cho `repo-hmi-studio`, `repo-hmi-cobot` và `KUKA-Linux` tương lai.
- **Nhược điểm:** Cần phân tầng cổng `pack_hmi_sdk.ps1` (Gate 1 thêm Consumer #3 dùng `packageSourceMapping`, Gate 2 tách danh sách cấm theo từng gói) và cập nhật `CROSS_REPO_3UI` kiểm tra 4 gói lõi trên 3/3 UI + gói thứ 5 trên 2/2 Avalonia UI (`0` gói Avalonia trên KUKA WPF).

---

## Decision

**Chọn Option C: Mở rộng [ADR-007](ADR-007-hmi-sdk-and-three-ui-repos.md) từ HMI SDK `v0.1.3` trở đi bằng kiến trúc 2 tầng gói SDK (`4 Core Headless + 1 Optional Avalonia 3D Adapter`):**

1. **Tầng 1 — 4 Gói Lõi Không Phụ Thuộc UI (bắt buộc trên cả 3 UI repo):**
   - `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core`, `RobotHmi.Abstractions`, `RobotHmi.MockServer` (`net8.0`).
   - Bất biến: **0** tham chiếu `Avalonia*`, WPF, `WinForms`, `NetMQ`, `P/Invoke`, `unsafe`, `0` phụ thuộc NuGet ngoài; Consumer #1 & #2 trong `pack_hmi_sdk.ps1` bắt buộc restore thuần offline chỉ từ local feed.
2. **Tầng 2 — Gói Thứ 5 Tùy Chọn `RobotHmi.Scene3D.Avalonia` (chỉ cấp cho UI Avalonia đa nền tảng):**
   - Phụ thuộc cho phép duy nhất: `RobotHmi.Protocol`, `RobotHmi.Scene3D.Core`, `RobotHmi.Abstractions` (khớp đúng SemVer `$Version`) và gói lõi nền tảng `Avalonia` (`11.2.5`, không kéo `Avalonia.Desktop`/Win32/X11).
   - Cấm tuyệt đối: WPF, `WinForms`, `NetMQ`, `RobotHmi.MockServer`, `Avalonia.{Desktop,Win32,X11,Native,FreeDesktop}`, `P/Invoke`, `InternalCall`, `Unmanaged`, `unsafe`, `.pdb`/`.cs`/rò rỉ đường dẫn host (ASCII & UTF-16LE chẵn/lẻ).
   - Cung cấp hợp nhất: `RobotMaterialPalette`, `Scene3DCameraRig` (6 preset + analytic double-precision pick ray + cấu hình `MinDistanceMmOverride`), `Scene3DProceduralMeshBuilder` (10-float Blinn-Phong), `Scene3DBufferComposer` (7-STL + procedural fallback + Ghost FK bảo toàn topo tách `PositionerLink` + cô lập 2 chiều CAD/Link + rotated OBB bounds/raycast + `obb:WorkspaceZone:`), `AvaloniaScene3DViewportControl` (OpenGL 150 / GLES 300 + 2D fallback + `RenderingSuspended` `OFF` tiết kiệm GPU FZ-G1 + F058 fail-closed clear), và `Scene3DViewportOverlayControl` (ViewCube + spiral labels tự ẩn khi suspended).
3. **Quy ước `CROSS_REPO_3UI` & Ranh Giới Feed (áp dụng từ `AV3D-SDK-U2`/`U3`):**
   - `repo-hmi-kuka/local-sdk-feed/`: **chính xác 4 gói lõi** (`0` gói `RobotHmi.Scene3D.Avalonia`).
   - `repo-hmi-studio/local-sdk-feed/` và `repo-hmi-cobot/local-sdk-feed/`: **chính xác 5 gói** (`4` gói lõi + `RobotHmi.Scene3D.Avalonia`).
   - `CROSS_REPO_3UI` xác minh SHA-256 của 4 gói lõi trùng khớp **3/3 UI** (`Studio == KUKA == Cobot`), SHA-256 của `RobotHmi.Scene3D.Avalonia` trùng khớp **2/2 Avalonia UI** (`Studio == Cobot`), và `KUKA` chứa **0** gói Avalonia.
4. **Scope OUT:** Không thay đổi `ADR-001..011`, không đụng Hard-RT C++ `1 kHz` / `SafetyShield`, không thay đổi `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## Consequences

### Tích cực
- Loại bỏ hoàn toàn ~900 dòng mã 3D nhân bản giữa `repo-hmi-studio`, `repo-hmi-cobot` và `KUKA-Linux` tương lai; mọi nâng cấp shader/STL/raycast/F058 chỉ phát triển và kiểm định một lần duy nhất trong `repo-hmi`.
- Đưa năng lực 3D trên Teach Pendant FZ-G1 10.1" (`repo-hmi-cobot`) đạt tương đương/vượt `TwinObserverSubView` mà vẫn giữ chặt `audit_modularity.py` và ranh giới IP của `ADR-007`.
- `repo-hmi-kuka` (WPF) không bị ô nhiễm bất kỳ phụ thuộc Avalonia nào.

### Tiêu cực
- Phải giữ đồng bộ phiên bản ghim `Avalonia` (`11.2.5`) giữa `RobotHmi.Scene3D.Avalonia` và các consumer Avalonia (`repo-hmi-studio`, `repo-hmi-cobot`).
- Consumer #3 của `pack_hmi_sdk.ps1` cần nguồn NuGet cho các gói nền tảng `Avalonia` (qua `packageSourceMapping` khóa `RobotHmi.*` vào local feed).

---

## References
- [ADR-007: Tách `repo-hmi` thành `.NET 8` Platform SDK & 3 Git Repo Giao Diện Độc Lập](ADR-007-hmi-sdk-and-three-ui-repos.md)
- [01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md](../../docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md)
- [AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE-checkpoint.md](../../docs/plans/AV3D-SDK-U1A-SCENE3D-AVALONIA-CORE-checkpoint.md)
