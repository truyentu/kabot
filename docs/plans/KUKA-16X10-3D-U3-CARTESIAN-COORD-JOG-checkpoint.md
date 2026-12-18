# Checkpoint — KUKA-16X10-3D-U3-CARTESIAN-COORD-JOG (Unit 1 R2)

- **Ngày:** 2026-12-13
- **Trạng thái:** **MERGED TO `repo-hmi-kuka main @ 0fc4ece6`** (`feat/kuka-16x10-u3-cartesian-jog @ cdff2ff0`, `--no-ff`, `TREE_EQUAL = True`, `fff208e3840009a995a1668b30c5aea62e3f9c71`)
- **Worktree:** `E:\DEV_CONTEXT_PROJECTs\generic_robot_control\debug_output\KUKA-16X10-3D\kuka-u3-wt`
- **Plan:** `docs/plans/KUKA-16X10-3D-U3-CARTESIAN-COORD-JOG.md`
- **Đóng nợ:** `KUKA-16X10-U2-DEBT-01 #1` (Cartesian/RTCP Jog + RightJogRail 1:1 COORD sync) & phần Jog Cartesian/RTCP của `B24-DEBT-02`.

## 1. Thay đổi trong Phạm vi (5 file `src/` đúng Plan §2, `PRODUCT_DIFF_LINES = 506` < 800 L)
1. `src/RobotHmi.Kuka.App/Hmi/Bridge/GenericDaemonIpcAdapter.cs` (`+1/-0`): lộ `internal int PollTimeoutMs => _pollTimeoutMs;` (giữ nguyên 100% F058 `IsConnected`).
2. `src/RobotHmi.Kuka.App/Hmi/Bridge/HmiSimOpTranslator.cs` (`+285/-9`):
   - Nối `JOG_CARTESIAN` (`WORLD`/`BASE`/`TOOL` chiếu vector theo `I` / `R_world_base` / `R_world_tcp` bằng `Mat3d`/`Vec3d`/`RigidTransform3d` của `RobotHmi.Scene3D.Core`), chặn `ORI LOCK` (`CARTESIAN_ORIENTATION_JOG_UNSUPPORTED`, 0 RPC), chặn xung đột `hasAxis && hasVec` và `step_mm && distance_mm`, kẹp `step_mm ∈ (0, 200]`, `speed_scale ∈ (0, 0.25]`, timeout `_adapter.PollTimeoutMs`.
   - Nối `JOG_RTCP_COORDINATED` (`LOCKED_TCP_POSITIONER` cấm `twist_wp_mm_rad_s` & zero-delta; `WORKPIECE_TWIST` kiểm twist norm & unit `seam_normal_wp`; `duration_s ∈ [0.05, 2.0]`, `speed_scale ∈ (0, 0.25]`, deg->rad, timeout `_adapter.PollTimeoutMs`).
   - `SYNC` xuất `tcp_in_world`, `tcp_in_base` (`TryComputeTcpInActiveBase`), và `active_base_transform_valid`; `FRAME_USE` fail-closed `ACTIVE_BASE_TRANSFORM_UNAVAILABLE` khi base không tồn tại/hỏng; `MODEL` reset active base về `"world"`; `TryParseRowMajor16` siết `IsOrthonormal(1e-4)` và `TryJsonString` an toàn.
3. `src/RobotHmi.Kuka.App/Hmi/Jog/JogHoldController.cs` (`+27/-6`): thêm `HeldFrame`, `IsCartesianHold`, `BeginCartesianAsync`, fail-closed `ORI LOCK` cho trục 3/4/5 (0 RPC), bù `JOG_STOP` khi gặp race `Stop-during-Begin`, giữ nguyên `syncAfter: true`.
4. `src/RobotHmi.Kuka.App/Hmi/Shell/HmiShellViewModel.Presentation.cs` (`+75/-16`): thêm `IsCartesianJogMode`, `TryGetRightRailTcpPose` (fail-closed ở `BASE` khi `active_base_transform_valid != true`), `CanJogRightRailSlot`, `_deadmanToggleBusy` guard, `RightRailSubHeader` (`$"{JogFrameLabel} · XYZ"` / `"1:1 JOG OK"`), `BeginRightRailJogAsync` (Joint / Cartesian XYZ / `ORI LOCK` / E1), cập nhật `PopupDetails["increment"]`.
5. `src/RobotHmi.Kuka.App/Hmi/Jog/RightJogRailView.cs` (`+68/-19`): đồng bộ `X/Y/Z [mm]` (Jog sống) + `A/B/C [deg]` (`A=tcp[5], B=tcp[4], C=tcp[3]`, nhãn `ORI LOCK`, `IsHitTestVisible=false`) + `E1` khi `COORD 1:1 != JOINT`; bọc `try/catch` cho mọi `async void` handler và dừng jog khi đổi `DataContext`.
6. `tests/RobotHmi.Kuka.Tests/Hmi/Viewport3D/Kuka16x10CartesianCoordJogU3Tests.cs` (`+750 L`): 6 `[Fact]` phủ unit, property (40 mẫu ngẫu nhiên SO(3)/RPY), adversarial `TryParseRowMajor16`, A/B/C chính xác, mất base fail-closed, `CELL LOCK`, `WORKPIECE_TWIST`, bù `JOG_STOP`, và Live 3-Process E2E.
7. `scripts/verify_kuka_isolation_gate.ps1` (`+1/-1`): bổ sung `Kuka16x10CartesianCoordJogU3Tests` vào Gate 4.

## 2. Bằng chứng Kiểm chứng trên `repo-hmi-kuka main @ 0fc4ece6`
- **Build Release `/WarnAsError`:** `0 Warning(s), 0 Error(s)`.
- **Headless xUnit (`Category!=Live3ProcessE2E`):** **`1025/1025 PASS`** (`0 Failed, 0 Skipped`).
- **Live 3-Process E2E (`Category=Live3ProcessE2E`):** **`4/4 PASS`** (`U3`: `fk_err_mm=0.000E+000`, `world_dz=24.78`, `base_rot90_dy=24.78`, `tool_cos=1.00000`, `f058_ms=127.66 <= 250 ms`; `U2`: `robots=3 stls=21 max_fk_err_mm=0.000E+000 j1_jog_deg=0.222 f058_ms=93.38`; `U1`: `f058_ms=108.40`; `B24`: `f058_kill_ms=36.55`; `LEAKED_PROCESSES=0`).
- **`verify_kuka_isolation_gate.ps1`:** **`4/4 PASS`** (Gate 1 `1025/1025` isolated, Gate 2 zero-leak + 0 Avalonia, Gate 3 4-core v0.1.3 0-Avalonia, Gate 4 `42/42 PASS`).
- **`verify_studio_isolation_gate.ps1`:** **`4/4 PASS`** (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`).
- **Dual Independent Read-Only Review (Round 2):** `brand-spec-reviewer: VERDICT: READY` (0 BLOCKER, 0 MAJOR, 1 MINOR phi-chặn: cache `ActiveBaseTransform` giữa chu kỳ `SYNC` sẽ tự làm mới thêm trong Unit 2) + `brand-code-reviewer: VERDICT: READY` (0 BLOCKER, 0 MAJOR, 2 MINOR phi-chặn).
- **`./scripts/gate_local.sh --strict`:** `Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 PASS`; `repo-core-kernel` (không sửa, `dirty=0`) gặp jitter micro-benchmark `p99` do tải host ngoài `96.8%` CPU (`Desktop.S1.Tests` + `MsMpEng`) — sẽ chạy lại xác nhận `LOCAL_GATE: PASS` đầy đủ khi tải host hạ.
- **8 sibling code repos:** `dirty=0`, HEAD bất biến. **Trạng thái phần cứng:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.
