# Plan: `V3D-STUDIO-U2-VIEWCUBE-LABELS-LAYERS-AND-HUD` (`R2`)

- **Ngày tạo:** 2026-12-11
- **Phân tầng rủi ro:** `R2` (thuần lớp phủ 2D, thanh công cụ hiển thị/HUD và xử lý lỗi CLI trên `repo-hmi-studio`; `0` lệnh motion, `0` thay đổi safety/RT/IPC/SDK).
- **Baseline:** `repo-hmi-studio main @ 428a822f` (`V3D-STUDIO-U1` merged), `repo-controller-app main @ 098e22b8`, `repo-hmi main @ 0df849c1` (HMI SDK `v0.1.1`).
- **Worktree & Nhánh đích:** `debug_output/V3D-STUDIO/studio-u2-wt` — nhánh `feat/v3d-studio-u2-viewcube-labels-hud`.
- **Trần product diff:** `<= 450` dòng (`added + deleted`) trên đúng **4 product files** dưới `repo-hmi-studio/src/RobotHmi.Studio.App/`.

## Mục tiêu kỹ thuật
1. **`StudioViewportOverlayControl.cs` (mới):** Lớp phủ Avalonia 2D High-DPI thuần đa nền tảng (`win-x64` + `linux-x64`, `0` WPF / `0` P/Invoke / `0` `unsafe`):
   - **Interactive ViewCube:** chiếu 6 mặt lập phương theo hệ trực chuẩn camera thật (`TOP`/`BTM`/`FRT`/`BCK`/`RGT`/`LFT` khớp đúng góc nhìn của `StudioViewportCameraRig`), sắp xếp back-to-front, **normal-cull chữ mặt nghiêng `nDotV <= 0.28`** chống méo chữ, bấm mặt gọi `SetCameraPreset(...)`, và thực thi **`ICustomHitTest`** để mọi thao tác chuột ngoài vùng ViewCube xuyên thẳng xuống `StudioOpenGlViewportAdapter` (không cản Orbit/Pan/Zoom/Pick).
   - **AABB Anti-Overlap 3D Pill Labels (`PlaceLabelsWithoutOverlap`):** thuật toán xoắn ốc 5 vòng (`0..4`) đặt nhãn 3D (`TCP`, `Workpiece`, `Seam`, `ZONE VIOLATION`) bảo đảm `0 px` chồng lấn nhau và không đè lên vùng ViewCube.
2. **`StudioOpenGlViewportAdapter.cs` (sửa gọn):** Bổ sung sự kiện `ViewChanged` (bắn ngoài khóa khi đổi camera/scene/highlight/layer/trail), hàm snapshot chỉ-đọc `GetOverlayCameraState(width, height)` (hệ trực chuẩn `Right/Up/Forward` + `ViewProj` dưới `lock (_sync)`), `GetLabelAnchorsSnapshot()`, và `ProjectWorldPoint(...)`.
3. **`StudioMainWindow.cs` (sửa):**
   - Chồng `StudioViewportOverlayControl` lên `Viewport` trong `Grid`, hủy gắn sạch trong `OnClosed`.
   - Thêm thanh chip `ToggleButton` bật/tắt 7 lớp (`Robot`, `CAD`, `Zones`, `Path`, `Env`, `Frames`, `Grid`), nút chu kỳ màu vệt (`STATE` → `PATH` → `SPEED` → `OFF`) và nút `CLR` nối tới `DigitalTwinSync.ClearLiveTrail()`.
   - Thêm thanh **Pose / Mode / Arc HUD** chỉ-đọc ở đáy viewport hiển thị `TCP X/Y/Z mm`, chế độ vận hành & trạng thái hồ quang/dry-run, luôn fail-closed khi mất kết nối/stale.
4. **`Program.cs` (sửa gọn — đóng dứt điểm `C02-SIL-U1-DEBT-01 #1`):** Bọc `try/catch (ArgumentException)` cho `StudioLaunchOptions.ReadArg` trong `RunHeadlessSmoke` (cũng kiểm tra cặp `--rep`/`--pub`) để cờ lỗi cú pháp kiểu `--headless-smoke --rep=` in `[STUDIO_CLI_ERROR]` và thoát sạch mã `2` thay vì ném exception.
5. **Tests (`StudioViewportOverlayAndHudTests.cs`, mới):** TDD Red-Green dùng chung `[Collection("Test collection for RobotHmi.Studio.Tests.StudioOlpShellTests")]`: ViewCube face projection & normal-culling `nDotV <= 0.28` + hit-test & pass-through, `PlaceLabelsWithoutOverlap` `0 px` overlap & né ViewCube, chip lớp + trail cycle + `CLR`, Pose HUD connected/disconnected fail-closed, và `Program.Main(["--headless-smoke", "--rep="]) == 2`.

## Files Allowed & Scope OUT
- **Files Allowed:** đúng 4 product files (`StudioViewportOverlayControl.cs`, `StudioOpenGlViewportAdapter.cs`, `StudioMainWindow.cs`, `Program.cs`) + `tests/RobotHmi.Studio.Tests/StudioViewportOverlayAndHudTests.cs`.
- **Scope OUT:** `0` sửa `.csproj`, `local-sdk-feed`, `repo-hmi` (SDK `0.1.1`), `StudioViewportCameraRig.cs`, `StudioProceduralMeshBuilder.cs`, `DigitalTwinSilSyncService.cs`, 8 sibling repos khác, `cypweld`, `Robot_controller`, 9 file niêm phong, `ADR-001..011`; `0` xóa file; `0` push remote.

## Cổng kiểm chứng bắt buộc
1. 3-target Release (`net8.0`, `win-x64`, `linux-x64`, `TreatWarningsAsErrors=true`) `0W/0E`.
2. Headless xUnit PASS 100% (`0` skip) + Repeat-3 + `2/2` Live Dual-Client & 3-Process SW08 SIL E2E (`ROBOTHMI_E2E_REQUIRE_LIVE=1`).
3. `verify_studio_isolation_gate.ps1` `ALL 4 GATES PASSED` (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, `--headless-smoke` exit 0).
4. `./scripts/gate_local.sh --strict` PASS `9/9`.
5. Round-2 Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY`, re-verify hậu sửa cuối, local commit sạch trên nhánh `feat/v3d-studio-u2-viewcube-labels-hud` (chưa merge `main`).
