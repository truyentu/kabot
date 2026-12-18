# Plan: `KUKA-16X10-3D-U3-CARTESIAN-COORD-JOG` (`R2`)
Trạng thái: IN_PROGRESS
Last updated: 2026-12-13

## 1. Mục tiêu & Phạm vi
- **Repo đích:** `repo-hmi-kuka` (base `main @ 79ae9ab2`).
- **Branch / Worktree:** `feat/kuka-16x10-u3-cartesian-jog` tại `debug_output/KUKA-16X10-3D/kuka-u3-wt`.
- **Đóng nợ:** `KUKA-16X10-U2-DEBT-01 #1` + phần Jog Cartesian / RTCP của `B24-DEBT-02`.
- **Ràng buộc:** Product diff `src/` `< 800 L`, `0` Avalonia theo `ADR-012`, `0` NetMQ, `0` lặp toán xoay ngoài `RobotHmi.Scene3D.Core` (`Mat3d`/`Vec3d`/`RigidTransform3d`), `0` sửa 8 sibling repos / 9 file niêm phong / `ADR-001..012`, `0` xóa file, giữ `PENDING_LINUX_HW`.

## 2. Files Allowed
- `src/RobotHmi.Kuka.App/Hmi/Bridge/GenericDaemonIpcAdapter.cs` (lộ `internal int PollTimeoutMs`)
- `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` (thêm `JOG_CARTESIAN` chiếu vector `WORLD`/`BASE`/`TOOL` theo `I` / `R_world_base` / `R_world_tcp` từ daemon, `JOG_RTCP_COORDINATED`, `tcp_in_world` + active base transform helper)
- `src/RobotHmi.Kuka.App/Hmi/Jog/JogHoldController.cs` (mở rộng `BeginCartesianAsync`, `HeldFrame`, `IsCartesianHold`, fail-closed `A/B/C` `ORI LOCK`, bảo toàn 100% `BeginAsync`/`TickAsync`/`StopAsync`)
- `src/RobotHmi.Kuka.App/Hmi/Jog/RightJogRailView.cs` (đồng bộ hiển thị & jog `X/Y/Z` [mm, live Jog] + `A/B/C` [deg, `ORI LOCK` fail-closed] + `E1` khi `COORD 1:1 != JOINT`, tự động nghe `JogFrameLabel`)
- `src/RobotHmi.Kuka.App/Hmi/Shell/HmiShellViewModel.Presentation.cs` (chọn luồng Joint vs Cartesian `X/Y/Z` vs fail-closed `A/B/C` + `E1`, đọc TCP world/base live, kiểm `CanJogRightRailSlot`)
- `tests/RobotHmi.Kuka.Tests/Hmi/Viewport3D/Kuka16x10CartesianCoordJogU3Tests.cs` (unit, property, negative/adversarial, STA UI & Live 3-Process E2E)
- `scripts/verify_kuka_isolation_gate.ps1` (thêm `Kuka16x10CartesianCoordJogU3Tests` vào Gate 4 AntiFakeTelemetryGate)

## 3. Thiết kế Chi tiết
1. **`HmiSimOpTranslator` (`JOG_CARTESIAN` & `JOG_RTCP_COORDINATED`):**
   - `JOG_CARTESIAN`: tiền kiểm fail-closed giống `JOG_BEGIN` (`ConnectedFresh`, `!MotionLocked`, `ManualT1`, `WindowHasFocus`, `VirtualEnable`). Hỗ trợ 2 dạng đầu vào: `(axis ∈ {0,1,2}, direction ∈ {-1,+1}, step_mm)` hoặc `(dx_mm, dy_mm, dz_mm)`; mọi yêu cầu `axis ∈ {3,4,5}` hoặc `da_deg/db_deg/dc_deg != 0` trả `CARTESIAN_ORIENTATION_JOG_UNSUPPORTED` (0 RPC).
   - Chiếu vector $v_{\text{world}} = R_{\text{world\_frame}} \cdot v_{\text{local}}$ dùng `Mat3d`/`Vec3d` từ `RobotHmi.Scene3D.Core`:
     - `WORLD`: $R = I$
     - `BASE`: $R = I$ khi `ActiveBaseId ∈ {"world","base"}`, hoặc trích `R_world_base` trực tiếp từ `GET_CALIBRATION_STATE` (`transform_parent_to_frame` của `ActiveBaseId`, kiểm `IsOrthonormal()`, fail-closed `ACTIVE_BASE_TRANSFORM_UNAVAILABLE` nếu thiếu/hỏng)
     - `TOOL`: $R = R_{\text{world\_tcp}} = \text{Mat3d.FromRpy}(\text{jp.TcpRpyRad})$ từ snapshot daemon sống (fail-closed `INVALID_TCP_ORIENTATION` nếu không hữu hạn/không trực chuẩn)
   - Kẹp `speed_scale ∈ (0, 0.25]`, norm `∈ (1e-6, 200] mm`, gửi `JOG_CARTESIAN` xuống daemon, gán `HoldToken`/`JogFence` và `_adapter.SetJogOrBstepActive(true)` để `JOG_RENEW`/`JOG_STOP`/`F058` quản lý đồng nhất.
   - `JOG_RTCP_COORDINATED`: cùng tiền kiểm T1/Focus/Enable/Safety; hỗ trợ `LOCKED_TCP_POSITIONER` & `WORKPIECE_TWIST`, đổi `delta_e1_deg`/`delta_e2_deg` sang rad nếu caller dùng độ, kẹp `speed_scale ∈ (0, 0.25]` & `duration_s ∈ [0.05, 2.0]` (khớp `MultiSeamWeldPlanner.cpp`), gửi `JOG_RTCP_COORDINATED` xuống daemon (trả lỗi daemon minh bạch trên robot 6-DOF không trục ngoài).
2. **`JogHoldController` & `HmiShellViewModel.Presentation` & `RightJogRailView`:**
   - Khi `COORD 1:1 == JOINT`: giữ nguyên 100% `J1..J6` + `E1` (`1:1 JOG OK`).
   - Khi `COORD 1:1 ∈ {WORLD, BASE, TOOL}`:
     - Ô 1..3: `X`, `Y`, `Z` hiển thị `mm` sống (`tcp_in_world` ở `WORLD`, `tcp_in_base` ở `BASE`/`TOOL`; `"—"` khi offline/stale), bấm-giữ phát `JOG_CARTESIAN` + `JOG_RENEW` + `JOG_STOP` qua `JogHoldController.BeginCartesianAsync`.
     - Ô 4..6: `A` (`tcp[5]`), `B` (`tcp[4]`), `C` (`tcp[3]`) hiển thị `deg` sống + nhãn/khóa cứng **`ORI LOCK`** (`IsHitTestVisible = false`, fail-closed trong cả `RightJogRailView`, `HmiShellViewModel`, `JogHoldController`, `HmiSimOpTranslator` — `0` RPC).
     - Ô 7: `E1` luôn giữ nguyên hiển thị & jog trục ngoài (hoặc `LOCKED · NO E1` ở 6-DOF).
     - Chuyển `COORD 1:1`, mở `Cell Package` (`CELL LOCK`), nhả Deadman, hoặc mất kết nối `F058 <= 250 ms` lập tức phát `JOG_STOP` và khóa rail.

## 4. Cổng Kiểm chứng (`R2`)
- Release build `/WarnAsError`: `0W/0E`.
- `100%` headless xUnit (`Category!=Live3ProcessE2E`) + test hồi quy `Kuka16x10CartesianCoordJogU3Tests`.
- Live 3-Process E2E: `0.000 mm` FK parity, sống `JOG_CARTESIAN` trên `WORLD`/`BASE`/`TOOL` (đối chiếu hướng di chuyển TCP thực với `I` / `R_world_base` / `R_world_tcp`), `ORI LOCK` 0 chuyển động, `F058 <= 250 ms`, `0` leaked procs.
- `verify_kuka_isolation_gate.ps1` `4/4 PASS` + `verify_studio_isolation_gate.ps1` (`CROSS_REPO_3UI`).
- Dual Review (`brand-spec-reviewer` & `brand-code-reviewer` `2/2 READY`).
- `./scripts/gate_local.sh --strict` (`9/9 PASS`).
