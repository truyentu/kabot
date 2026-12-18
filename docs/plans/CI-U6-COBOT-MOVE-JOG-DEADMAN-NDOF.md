# Plan `CI-U6-COBOT-MOVE-JOG-DEADMAN-NDOF` — Move/Jog Sidebar, 3-Position Touch Deadman T1, Cartesian/TCP, Mixed `3..11` DOF Joints, Positioner RTCP Jog & Teach Quick Capture (`R3`)

- **Trạng thái:** `APPROVED_R3_SIMULATION_AND_GOLDEN_SCREEN` *(local commit `44ad5cabd5d8cdbb5e16a0ae7d0765f5affbae28` trên nhánh `inspire/ci-u6-move-jog-deadman-ndof`, parent `4d429d1d6c98a317313f8bf79c6e4b7c069b9b39`; `STAGED_EXACT_PROD_DIFF_SRC = 798 <= 800`; `audit_modularity 5/5 PASS`; 3-target build `0W/0E`; `109/109` tests PASS + `15/15` deadlock stress; `4/4` Isolation Gates PASS; `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS`; Dual Review `R3` Vòng 3 = `2/2 VERDICT: READY`; chủ dự án đã phê duyệt **Human Safety Review (`R3 Simulation`) + Golden Screen (`live_ci_u6_01..05.png`)**; chưa merge `main`, chưa push remote, giữ `PENDING_LINUX_HW`)*
- **Last updated:** 2026-12-05
- **Task ID:** `CI-U6-COBOT-MOVE-JOG-DEADMAN-NDOF` (`INSPIRE-COBOT-HMI-V1`, Unit 6/10, Risk Tier: `R3`)
- **Base Commit:** `repo-hmi-cobot` `inspire/ci-u5-burst-preflight-bstep @ 4d429d1d6c98a317313f8bf79c6e4b7c069b9b39`
- **Target Worktree / Branch:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u6-move-jog-deadman-ndof-wt` (`inspire/ci-u6-move-jog-deadman-ndof`)
- **Target IDs & Debt Closure:** `M5-01` (`UP-04`), `M5-02` (`UP-04`), `M5-03` (`UP-02`), `M5-04` (`ADAPT_INTENTIONAL`), `M5-05` (`UP-02, UP-06`), `M5-06` (`ADAPT_INTENTIONAL`), đóng placeholder `Move` trong `CI-U1-DEBT-01`, và đóng mục (1) & (2) của `CI-U2-DEBT-01`.

## 1. Files Allowed (`6` product files + `1` new test file; `EXACT_PROD_DIFF_SRC <= 800`, `avg_chars_per_line <= 120`, `gt240 == 0`)

1. `src/RobotHmi.Cobot.App/Move/MoveSidebarView.cs` *(new, `<= 300 L`, `<= 18.0 KB`)*:
   - `M5-01`: Container 4 sub-tab (`Move`, `Joints`, `TCP`, `Positioner/RTCP`), bộ chọn `Jog T1 Scale ∈ [0.01..0.10]` qua `UP-11` Keypad, và thanh **`HOLD DEADMAN (T1)`** ghim đáy `>= 68 px` cao, cách vùng Jog `>= 12 px`, 3 vị trí (`Released`/`CenterEnabled`/`PanicPressed`), **0 toggle/latch**, cắt `< 50 ms` `JOG_STOP` trên mọi trigger (`PointerReleased`/`PointerCaptureLost`/`PointerExited`/`Window.Deactivated`/`MoveSidebarDeactivating`/đổi sub-tab/detach/disconnect), đồng bộ dừng `#BSTEP`, hiển thị `KeepaliveSentCount` & `JogStopDispatchedCount`.
   - `M5-06`: Thanh ghi nhanh `RECORD_WAYPOINT`, `SAVE_TEACH_PATH` (`IsSafeId`), hiển thị `RecordedWaypoints`, nút `Capture Pose -> Node` (`>= 160×52 px`, chọn `Joint 3..11 SI` vs `Cartesian Base XYZ/RPY`, xác nhận inline khi ghi đè lệch `> 5 mm` / `> 2°`, tự đổi thành `+ Insert New Move Node at Current Pose` khi không chọn Move node, Undo-able qua `PolyScopePanel.EditorEngine`, chặn non-finite với `TELEMETRY_INVALID`, khóa khi stale/offline/`AUTO`/`Operator`/`BurstActive`).
2. `src/RobotHmi.Cobot.App/Move/CartesianJogControl.cs` *(new, `<= 300 L`, `<= 18.0 KB`)*:
   - `M5-02`: Cartesian Move (`Active Frame: Base (JOG_CARTESIAN)` & `Active TCP`, chuyển `Stepper -/+ >= 52×52 px` ↔ `Arrows >= 56×56 px`, khóa cứng `Rotate RX/RY/RZ` & khung ngoài `base` với nhãn `CONTRACT_GAP — GAP-16`, `Increment` `Continuous` [mặc định `100 ms` repeat] / `Fine 1 mm` / `Medium 5 mm` / `Coarse 25 mm` tự reset an toàn khi đổi model, Hold-to-Run 1 hướng mỗi lúc, hiển thị lỗi SafetyShield).
   - `M5-04`: `TcpTabView` hiển thị 6 trục `X,Y,Z (mm)` & `RX,RY,RZ (deg)` (`"—"` khi offline/stale), nhập `dX/dY/dZ ∈ [-100..+100] mm` qua `UP-11` Keypad, kiểm chuẩn Euclidean `0 < ||d|| <= 100.0 mm`, `Reset Delta (0,0,0)`, Hold-to-Run `HOLD STEP MOVE >= 160×52 px`, tự reset `(0,0,0)` khi đổi tab/ngắt kết nối/hoàn tất, chú thích `GAP-16`.
3. `src/RobotHmi.Cobot.App/Move/MixedNdofJointsControl.cs` *(new, `<= 300 L`, `<= 18.0 KB`)*:
   - `M5-03`: Bảng động `3..11` DOF qua `CobotAxisProjection.TryProjectAxes`, huy hiệu `REV [°]` xanh dương / `LIN [mm]` tím / `"—"`, fail-closed zero-tail `M2-DEBT-02` -> `"UNKNOWN / STALE"`, bộ lọc `Mechanical Unit` (`All`/`Arm`/`External`), thanh giới hạn `[q_min..q_max]` (cam `< 5%`, đỏ khóa nút chiều vượt biên + `RT_V_POSITION`), nút giữ `-`/`+` `>= 50×50 px` cách hàng `>= 8 px` qua `TryConvertDisplayDeltaToSi` + `TryBeginMixedJointJog`, chạm giá trị mở `UP-11` Keypad dựng FK ghost preview bằng `NdofKinematics3D.ComputeFk` với `0` chuyển động thật.
4. `src/RobotHmi.Cobot.App/Move/PositionerRtcpJogControl.cs` *(new, `<= 300 L`, `<= 18.0 KB`)*:
   - `M5-05`: Đọc `GET_EXTERNAL_AXES` + `GET_MULTISEAM_CAD_ZONE_STATE` ghim `SessionEpoch` (`last_jog_locked_err_mm`/`last_jog_max_tcp_mm_s`/`ZoneCorrupt`), kích hoạt khi `ExtAxisCount > 0`, hiển thị `E1..E5` (`deg`/`mm` + `[q_min..q_max]`), `CalibState`, khóa cứng `corrupt_positioner_calib_registry` khi `CalibCorrupt`, nhảy sang `cobot/frames-zones` khi chưa verify, Hold-to-Run `Independent Axis Move` (`SET_POSITIONER_ANGLE`) & `Locked-TCP RTCP Jog` (`JOG_RTCP_COORDINATED` đòi `Verified && !CalibCorrupt`), cắt `< 50 ms` `JOG_STOP`.
5. `src/RobotHmi.Cobot.App/Bridge/CobotDaemonClient.cs` *(surgical modify, legacy allowlisted, bảo toàn lock DAG `_eventLock -> _deadmanLock -> _deadman._sync -> _ioLock -> _stateLock`)*:
   - Đóng `CI-U2-DEBT-01` (1) & (2): gửi best-effort `STOP_HOMING` trong `Dispose()` và hạ `_homingActive = false` khi `STOP_HOMING` trả `IsOk == true`.
   - Thêm `LastJogError`, theo dõi `_posHoldActive` gắn trực tiếp vào đường cắt `JOG_STOP` `< 50 ms`, và typed wrappers `GetExternalAxesState`, `GetMultiSeamCadZoneState`, `BeginPositionerAngleMove`, `BeginRtcpCoordinatedJog`, `RecordWaypoint`, `SaveTeachPath`.
6. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(surgical modify, BẮT BUỘC `<= 300 L` & `<= 18.0 KB` theo `CI-U3-DEBT-01`)*:
   - Nối `MoveSidebarView` thay placeholder `Move` (`CI-U1-DEBT-01`), đồng bộ telemetry/banner/focus/deactivation/safe-disconnect/close và nhảy route `cobot/frames-zones`.
7. `tests/RobotHmi.Cobot.Tests/CobotMoveJogDeadmanAndNdofR3Tests.cs` *(new, `0` sửa 10 file test đóng băng / `79` tests)*:
   - Golden `G-POS-05/06`, `G-NEG-01/02/05/06/11` + đủ 4 nhóm `R3`: Unit, Property, `>= 10,500` Fuzz, Real-TCP `ZmtpMockServer` Timing (`< 50 ms` & `<= 250 ms`), và regression cho `CI-U2-DEBT-01` (1) & (2).

## 2. Scope OUT
- `0` sửa `PolyScope/*`, `Bridge/CobotAxisProjection.cs`, `Viewport3D/*`, các file `Shell/*` khác, `Apps/*`, `DesignSystem/*`, `TechPacks/*`, 10 file test đóng băng, 9 file niêm phong governance, 7 `BASELINE.json`, `repo-hmi` SDK, `repo-controller-app`, 9 sibling repos.
- `0` stub cho `GAP-01..GAP-16` / `EXC-01..EXC-14`; `0` xóa file; `0` push / `0` merge `main`; giữ `PENDING_LINUX_HW`.

## 3. Kế hoạch kiểm chứng bắt buộc
1. `audit_modularity.py --root <wt> --focus-paths "src/RobotHmi.Cobot.App/Move" "src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs"` -> `PASS` (`fail=0, warn=0`, `<= 18.0 KB`, `avg <= 120`, `gt240 == 0`).
2. `EXACT_PROD_DIFF_SRC <= 800` trên 6 product files.
3. 3-target Release build (`net8.0`, `win-x64`, `linux-x64`, `-p:TreatWarningsAsErrors=true`): `0W/0E`.
4. `dotnet test RobotHmi.Cobot.sln -c Release --filter "Category!=Live3ProcessE2E"`: 100% PASS (`79` cũ + toàn bộ `CI-U6` `R3`).
5. `pwsh -NoProfile -File scripts/verify_cobot_isolation_gate.ps1`: `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
6. `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS`.
