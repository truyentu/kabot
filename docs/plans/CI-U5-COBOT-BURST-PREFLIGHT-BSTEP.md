# Plan `CI-U5-COBOT-BURST-PREFLIGHT-BSTEP` — Burst Compile, 6-Stage Preflight `P1..P6`, BCO/Block Select, Safe `#BSTEP` Retrace & Seam-Overlap Restart (`R3`)

- **Trạng thái:** `APPROVED_R3_SIMULATION_AND_GOLDEN_SCREEN` *(local commit `4d429d1d6c98a317313f8bf79c6e4b7c069b9b39` trên nhánh `inspire/ci-u5-burst-preflight-bstep`, parent `497092242cbcc7dbf1f476b2ecb655d32e983247`; `STAGED_EXACT_PROD_DIFF_SRC = 762 <= 800`; `audit_modularity 6/6 PASS`; 3-target build `0W/0E`; `79/79` tests PASS; `4/4` Isolation Gates PASS; `./scripts/gate_local.sh --strict` `LOCAL_GATE: PASS`; Dual Review `R3` = `2/2 VERDICT: READY`; Chủ dự án đã phê duyệt **Human Safety Review (`R3 Simulation`) + Golden Screen (`live_ci_u5_01..05.png`)**; chưa merge `main`, chưa push remote, giữ `PENDING_LINUX_HW`)*
- **Last updated:** 2026-12-05
- **Task ID:** `CI-U5-COBOT-BURST-PREFLIGHT-BSTEP` (`INSPIRE-COBOT-HMI-V1`, Unit 5/10, Risk Tier: `R3`)
- **Base Commit:** `repo-hmi-cobot` `inspire/ci-u4-skillflow-editor @ 497092242cbcc7dbf1f476b2ecb655d32e983247`
- **Target Worktree / Branch:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u5-burst-preflight-bstep-wt` (`inspire/ci-u5-burst-preflight-bstep`)
- **Target IDs (`2` + motion extensions + debt):** `M3-09` (`UP-05`), `M3-10` (`UP-05`, `R3` `#BSTEP`), `M3-05` (`circ`/`slin`/`ptp_spline` + `AuxXyzRpyMmRad`), Seam-Overlap Restart UX (`PausedInSeam`), và đóng `CI-U4-DEBT-01` mục (4).

## 1. Files Allowed (`7` product files — đã duyệt mở rộng thêm `PreflightDiagnosticsPanel.cs` theo `04_IMPLEMENTATION_UNIT_SLICING.md:22` + `1` new test file; `EXACT_PROD_DIFF_SRC <= 800`, `gt240 == 0`)

1. `src/RobotHmi.Cobot.App/PolyScope/SkillFlowTreeModel.cs` *(legacy_debt allowlisted, surgical modify, `<= 500 L`, `0` reverse deps)*:
   - Mở rộng `SkillFlowNodeKind` thêm `MoveCirc`, `MoveSlin`, `MovePtpSpline` (cuối enum giữ nguyên giá trị cũ `0..13`) và thêm `AuxXyzRpyMmRad`, `UseRtcp`, `ExAxIgnoreMask` trên `SkillFlowTreeNode` + `IsMotionKind`.
   - Cưỡng chế `BAD_CIRC_AUX` (mảng 6 phần tử hữu hạn `|v| <= MaxCoordAbs`) trong `Validate()` và chuẩn hóa tuần tự hóa/giải mã 100% khớp `SkillFlowFrontendCompiler.cpp` (`"circ"`, `"slin"`, `"ptp_spline"`, `"aux_xyz_rpy_mm_rad"`, `"use_rtcp"`, `"ex_ax_ignore_mask"`).
2. `src/RobotHmi.Cobot.App/PolyScope/PreflightDiagnosticsPanel.cs` *(new, non-legacy, `<= 350 L`, `<= 22.0 KB`)*:
   - `PreflightDiagnosticsPanel`: thanh trạng thái 6 tầng `P1..P6` (`IK/Weave`, `Vel/T1`, `$OUT`, `Collision`, `Zones`, `SafetyShield`), bộ phân tích fail-closed `code:line:message` (hỗ trợ cả `line_no == 0`, giữ nguyên toàn văn không cắt cụt, 0 throw trước fuzz) và danh sách lỗi bấm để nhảy trực tiếp tới `NodeId` / dòng active.
   - `BurstCompileState`, `PreflightDiagnosticItem`, `BstepGateEvaluation`, `SkillFlowPreflightRules` (`EvaluateBstepSixGates`, `SendCompileAndBco` với `load_into_orchestrator: false` + `bco_confirmed: false` và kiểm khớp `SourceSha256` & `SessionEpoch` trước `SELECT_PROGRAM_BCO`, `SendBlockSelect`, `SendOverlapRestart`, `ValidateBlockSelect`), `BarGates`, và `BurstLiveState` (gộp `eff` fail-closed trong `WithBanner`/`WithLive`).
3. `src/RobotHmi.Cobot.App/PolyScope/BurstExecutionAndBstepBar.cs` *(new, non-legacy, `<= 350 L`, `<= 22.0 KB`)*:
   - `BurstExecutionAndBstepBar` (`M3-09`): nút `Compile & BCO` (`>= 156×48 px`, cưỡng chế lọc bỏ 100% node `Suppressed` qua `TryExportCompileSkillFlowJson`, theo dõi `SessionEpoch` và vô hiệu hóa khi disconnect/reconnect, hiển thị `BlockCount`, `IsrCount`, `SourceSha256[..12]`, `BCO: YES/REQUIRED`, trạng thái `Modified (Recompile Required)`), `Block Select` (xác nhận inline nêu rõ dòng mục tiêu & cảnh báo BCO T1, khóa cứng ở `AUTO`/chạy/ISR/node bị suppress/chưa recompile/đổi session), chọn `StepMode` (`#GO`/`#MSTEP`/`#ISTEP`, khóa `#MSTEP`/`#ISTEP` ngoài `T1`).
   - `M3-10` Safe `#BSTEP` (`R3`): cụm 3 nút cam an toàn cao `>= 52 px` (`Ack BWD Warning`, Hold-to-Run `HOLD #BSTEP` gia hạn định kỳ `100 ms < 150 ms` với chốt chống race hậu-dừng và cắt tức thì `< 50 ms` qua `EndJogHold()`, `Switch → Forward (BCO)`), chọn tốc độ lùi qua `TouchNumericKeypadDialog` (nằm gọn 1 hàng ở `1280×800`), vô hiệu hóa `_tg` khi đổi mode/`Block Select`, xử lý sạch `AT_TRACE_START` và `BcoRequiredForForward`.
   - Seam-Overlap Restart UX cho `PausedInSeam`: thanh khôi phục inline 2 bước `WELD_ACK_INTERRUPT` -> `PREPARE_SEAM_OVERLAP_RESTART` (chỉ fallback `WELD_ACK_INTERRUPT(prepare_overlap_restart: true)` khi `UNSUPPORTED_COMMAND`, kiểm khớp cả `_ls.Snap` lẫn `_dc.LastSnapshot`).
4. `src/RobotHmi.Cobot.App/PolyScope/SkillFlowEditorEngine.cs` *(surgical modify, `<= 350 L`, `<= 22.0 KB`)*:
   - Mở rộng `Val` kiểm `MoveCirc`/`MoveSlin`/`MovePtpSpline` + `BAD_CIRC_AUX`, deep-clone `AuxXyzRpyMmRad`/`UseRtcp`/`ExAxIgnoreMask` trong `Cl1`, và bổ sung tra cứu 2 chiều `GetCompileLineNumber(nodeId)` ↔ `FindNodeIdByLineNumber(lineNo)` khớp 1:1 thứ tự pre-order active của `SkillFlowFrontendCompiler.cpp`.
5. `src/RobotHmi.Cobot.App/PolyScope/CommandsToolboxModal.cs` *(surgical modify, `<= 350 L`, `<= 22.0 KB`)*:
   - Thêm `MoveC (Circ)`, `SLIN`, `PTP Spline` vào nhóm `Move`, cập nhật `KCol`, `CatIdx`, `CreateDefaultNode`, `FormatNodeSummary` (`CultureInfo.InvariantCulture`), bỏ chú thích `circ/slin in CI-U5`; tiếp nhận helper tĩnh `BuildEditStrip`/`EditIcons` từ `SkillFlowInspectorView.cs` để giữ `SkillFlowInspectorView.cs <= 18.0 KB`.
6. `src/RobotHmi.Cobot.App/PolyScope/SkillFlowInspectorView.cs` *(surgical modify, BẮT BUỘC `<= 18.0 KB`)*:
   - Chuyển `Icons`/`BuildEditStrip` sang `CommandsToolboxModal.cs`; mở rộng Inspector cho `MoveCirc`/`MoveSlin`/`MovePtpSpline`, hiển thị & chỉnh `Aux TCP X/Y/Z/RX/RY/RZ` qua `HmiUnits` + `TouchNumericKeypadDialog`, và mở `CaptureCurrentPose()` (cùng `CaptureAuxPose()` cho `MoveCirc`).
7. `src/RobotHmi.Cobot.App/PolyScope/PolyScopeWorkspacePanel.cs` *(surgical modify, `<= 350 L`, `<= 22.0 KB`)*:
   - Gắn `BurstExecutionAndBstepBar` & `PreflightDiagnosticsPanel`, nối `MarkModifiedRecompileRequired()`, đồng bộ telemetry/banner/selection, cắt `#BSTEP` ngay lập tức khi `Window.Deactivated` / detach / unbind / `DeadmanReleased` / `StaleTelemetry` / `Disconnected`, chống tràn đè `_treeList` ở `1280×800` (`MinHeight = 96`, `ClipToBounds = true`), nối jump-to-node từ chẩn đoán, và đóng `CI-U4-DEBT-01` mục (4) (`if (rest < 0 && !_noInsp)`).
8. `tests/RobotHmi.Cobot.Tests/CobotBurstPreflightAndBstepR3Tests.cs` *(new, `0` sửa 9 file test đóng băng)*:
   - Golden tests `G-POS-02/03/04/07`, `G-NEG-01/02/07/09/11` + đủ 4 nhóm `R3`: Unit, Property (bảng chân trị 64 trạng thái 6 cổng `#BSTEP`), Fuzz (`>= 10,500` chuỗi lỗi & tham số dị dạng), Timing (`< 50 ms` cắt `#BSTEP` và `<= 250 ms` F058) + regression tests cho `SOURCE_SHA_MISMATCH`, cross-session reconnect, stale `ApplySafetyBanner`, và delayed `PollTrcBg`.

## 2. Scope OUT
- `0` sửa `OmniCoreMainWindow.cs`, `CobotDaemonClient.cs`, `PolyScopeXFooterBar.cs`, `Apps/ApplicationLauncherView.cs`, `Apps/SystemManagerModal.cs`, `AvaloniaOpenGlViewportAdapter.cs`, 9 file test đóng băng (`72` test cũ), 9 file niêm phong governance, 7 file `BASELINE.json`, `repo-hmi` SDK, `repo-controller-app`, và 9 sibling repo.
- `0` xóa file, `0` `git reset --hard`/`clean`/`amend`/`force`, `0` push remote, `0` merge `main`, chưa commit trước khi hoàn tất kiểm định độc lập và dual review `R3`.

## 3. Kế hoạch kiểm chứng bắt buộc
1. `EXACT_PROD_DIFF_SRC <= 800`, `gt240 == 0`, `SkillFlowTreeModel.cs <= 500 L`, `audit_modularity.py --root <wt> --focus-paths <6 non-legacy product files>` PASS (`fail=0, warn=0`).
2. `dotnet build -c Release -p:TreatWarningsAsErrors=true` cho `net8.0`, `win-x64`, `linux-x64` (`0W/0E`).
3. `dotnet test -c Release`: `72/72` test cũ + toàn bộ bộ test `CI-U5` `R3` 4 nhóm PASS 100%.
4. `pwsh scripts/verify_cobot_isolation_gate.ps1`: `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
5. `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS` (`9/9` checksums).
