# 04 — Lộ Trình Chia Nhỏ Unit Triển Khai Avalonia (`<= 800` Dòng Diff / Unit)

- **Trạng thái:** `DRAFT_PENDING_APPROVAL` (Chỉ lập kế hoạch; **CHƯA viết bất kỳ dòng code Avalonia nào** cho tới khi người dùng phê duyệt hồ sơ & cấp Scope Fence chính thức)
- **Last updated:** 2026-12-04
- **Repo đích sau khi duyệt:** `repo-hmi-cobot` (xuất phát từ `main @ f1d363b78a29f7d6735c657d8bbb63241eff1755`, `.NET 8`, Avalonia `11.2.5`, tiêu thụ 4 gói `.nupkg` HMI SDK v`0.1.0`)
- **Ràng buộc quản trị bắt buộc (`AGENTS.md` §5, §12–14):**
  - Trần product diff trên `src/`: **`<= 800` dòng (thêm + xóa) / Review Unit**; mục tiêu `2–6` file product / unit, không tạo God-file (`<= 500` dòng/file C# hoặc AXAML).
  - Bảo toàn `0` NetMQ / `0` WPF / `0` P/Invoke / `0` `unsafe` / `0` MockServer trong `RobotHmi.Cobot.App` / `0` cross-repo reference.
  - Mọi unit đều chạy build `net8.0` + `win-x64` + `linux-x64` (`0W/0E`), Headless UI + regression tests tương ứng trong `GOLDEN_COBOT_HMI_BENCHMARKS.md`, và soát chéo độc lập read-only (`brand-spec-reviewer` + `brand-code-reviewer`) trước local commit.
  - Các unit `R3` (chạm F058, Touch Deadman, Jog, `#BSTEP`, Safety Zones, `ADR-010`, Machine Tending `ArcOff`) bắt buộc đủ 4 nhóm test (Unit / Property / `>= 10,500` Fuzz / Timing) + **Human Safety Review (`R3`) sign-off** trước merge/phần cứng thật.

---

## 1. Bảng Phân Rã 10 Review Unit (`CI-U1` .. `CI-U10`)

| Unit ID | Rủi ro | Phạm vi ID (`M1..M8`) | Các file dự kiến trong `repo-hmi-cobot/src/RobotHmi.Cobot.App/` | Ước lượng `PROD_DIFF` | Kiểm chứng bắt buộc |
|---|---|---|---|---:|---|
| **`CI-U1`** | `R2` | `M1-01, M1-02, M1-03, M1-04, M2-06` + `UP-11` Keypad lõi | `Theme/PolyScopeXTheme.cs`, `Controls/TouchNumericKeypadDialog.cs`, `Shell/PolyScopeXHeaderBar.cs`, `Shell/PolyScopeXNavRails.cs`, `Shell/OmniCoreMainWindow.cs` (tái cấu trúc gọn sang 4 vùng PolyScope X) | `~680` (`<= 800`) | `G-POS-01`, `G-NEG-06` (IME/comma/NaN Keypad), Headless layout `1280×800` & `1920×1080` |
| **`CI-U2`** | `R3` | `M1-05, M1-06, M1-07, M1-08, M1-09` | `Shell/PolyScopeXFooterBar.cs`, `Shell/ModeRoleDrawerView.cs`, `Shell/RobotStatePopoverView.cs`, `Bridge/CobotDaemonClient.cs` (chỉ bổ sung wrapper đọc/gửi không phá DAG khóa) | `~640` (`<= 800`) | `G-POS-01`, `G-NEG-01` (`<=250ms` F058), `G-NEG-03` (Stop when stale), `G-NEG-11` (`T2` lock), R3 4 nhóm |
| **`CI-U3`** | `R2` | `M2-01, M2-02, M2-03, M2-04, M2-05, M8-06` | `Apps/ApplicationLauncherView.cs`, `Apps/SystemManagerModal.cs`, `Apps/RobotModelAndBackupView.cs`, `Shell/CobotShellHost.cs` (cập nhật tile/route registry) | `~700` (`<= 800`) | `G-POS-02`, `G-NEG-04` (RBAC), `G-NEG-09` (running program delete/rename block) |
| **`CI-U4`** | `R2` | `M3-01, M3-02, M3-03, M3-04, M3-05, M3-06, M3-07, M3-08` | `PolyScope/SkillFlowUndoHistory.cs`, `PolyScope/CommandsToolboxModal.cs`, `PolyScope/SkillFlowInspectorView.cs`, `PolyScope/PolyScopeWorkspacePanel.cs` (nâng lên pill-row + right edit strip + amber validation bar) | `~740` (`<= 800`) | `G-POS-02`, `G-POS-03`, `G-POS-04`, `G-NEG-06`, `G-NEG-11` (Schema/While/Arc balance) |
| **`CI-U5`** | `R3` | `M3-09, M3-10` | `PolyScope/BurstExecutionAndBstepBar.cs`, `PolyScope/PreflightDiagnosticsPanel.cs`, `PolyScope/SkillFlowTreeModel.cs` (thêm support đầy đủ `circ`/`slin`/`ptp_spline` khớp `SkillFlowFrontendCompiler.cpp` + lọc bỏ 100% node `Suppressed` trước biên dịch & sidecar draft) | `~580` (`<= 800`) | `G-POS-03`, `G-POS-04`, `G-POS-07`, `G-NEG-07` (`#BSTEP` 6 chốt fail-closed), `G-NEG-11`, R3 4 nhóm |
| **`CI-U6`** | `R3` | `M5-01, M5-02, M5-03, M5-04, M5-05, M5-06` | `Move/MoveSidebarView.cs`, `Move/CartesianJogControl.cs` (`Translate X/Y/Z` `Stepper` + `PolyScope 5 Arrows` + `Increment`, khóa `Rotate GAP-16`), `Move/MixedNdofJointsControl.cs` (`3..11` DOF `deg`/`mm` + Mechanical Unit + FK ghost), `Move/PositionerRtcpJogControl.cs` | `~750` (`<= 800`) | `G-POS-05`, `G-POS-06`, `G-NEG-02` (`<50ms` Deadman/Focus/Capture loss), `G-NEG-05` (ADR-009 zero-tail), `G-NEG-11` (`GAP-16`), R3 4 nhóm |
| **`CI-U7`** | `R2` | `M4-01, M4-02, M4-03, M4-04, M4-05, M4-06, M4-07` | `Viewport3D/Viewport3DHudOverlay.cs`, `Apps/EndEffectorsTcpPayloadView.cs`, `Apps/FramesCalibrationView.cs`, `Apps/MotionProfilesView.cs`, `Viewport3D/AvaloniaOpenGlViewportAdapter.cs` (thêm ghost preview & view presets) | `~740` (`<= 800`) | `G-POS-05`, `G-POS-08`, `G-NEG-01` (3D clear on disconnect), `G-NEG-06` (Payload inertia inequality) |
| **`CI-U8`** | `R2` | `M6-01, M6-02, M6-03, M6-04` | `Apps/CommunicationIoView.cs`, `Apps/DigitalIoBankGrid.cs`, `Apps/SubmitAndAutExtView.cs` | `~620` (`<= 800`) | `G-POS-09`, `G-NEG-09` (`SPS.SUB` `$OUT` lock + `AUTO` read-only) |
| **`CI-U9`** | `R3` | `M7-01, M7-02, M7-03, M7-04, M7-05, M7-06` | `Apps/SafetyApplicationView.cs`, `Apps/SafetyWorkspaceZonesView.cs`, `Apps/StructuredLogbookView.cs`, `Apps/RuntimeDiagAndSupportView.cs` | `~740` (`<= 800`) | `G-POS-10`, `G-NEG-10` (0 Clear All trên `SafetyProtected`, 0 `OVERRIDE_SAFETY`, `LogbookCorrupt` lock), R3 4 nhóm |
| **`CI-U10`** | `R3` | `M8-01, M8-02, M8-03, M8-04, M8-05` + Final Cold Audit & E2E | `Apps/OperatorAutonomyScreenView.cs`, `Apps/BeadRejectRecoveryModal.cs`, `TechPacks/WeldAssistantView.cs`, `TechPacks/MachineTendingAndVisionView.cs` | `~760` (`<= 800`) | `G-POS-11`, `G-POS-12`, `G-NEG-04` (`ADR-010`), `G-NEG-08` (`E7 ArcOff`), `G-NEG-12` (Isolation Gate 1–4 + Live 3-Proc E2E) + Cold Audit `54/54 LEVEL-0` |

---

## 2. Thứ Tự Phụ Thuộc & Quy Trình Hậu Kiểm (`inspire-implement` → `inspire-debug`)

1. **Pha A — Nền tảng Shell & An toàn (`CI-U1` → `CI-U2`):** Đổi vỏ `OmniCoreMainWindow` sang bố cục 4 vùng chuẩn UR PolyScope X kèm F058 Banner (`UP-01`), Touch Numeric Keypad (`UP-11`), Mode/Role Drawer (`UP-03`), và Footer Execution/Override (`UP-05`).
2. **Pha B — Vận hành & Lập trình Lõi (`CI-U3` → `CI-U4` → `CI-U5` → `CI-U6`):** Hoàn thiện Launcher, System Manager (`Programs`/`TechPacks`), Cây `SkillFlow` pill-row + Undo/Redo + Preflight/`#BSTEP`, và Move/Jog `3..11` DOF + Touch Deadman.
3. **Pha C — 3D, Cấu hình, I/O & An toàn (`CI-U7` → `CI-U8` → `CI-U9`):** Hoàn thiện 3D HUD/Overlays, End Effectors (TCP/Payload), Frames/Calibration, I/O 64 kênh + `SPS.SUB` + `AUT_EXT`, Safety Zones OBB + Structured Logbook 6×3.
4. **Pha D — Tự chủ `ADR-010`, 3 TechPacks & Nghiệm thu lạnh (`CI-U10`):** Hoàn thiện `Operator Screen` 8 cổng `G1..G8`, `Weld Assistant 1..99`, `Machine Tending E7`, `Vision 6D`, chạy toàn bộ `GOLDEN_COBOT_HMI_BENCHMARKS.md` + `verify_cobot_isolation_gate.ps1` + Live 3-Process E2E, và điền kết quả kiểm định lạnh vào `DISCREPANCY_LEDGER_COBOT_HMI.md` (`54/54` đạt `LEVEL-0` / `ADAPT_INTENTIONAL`, `0` stub/bỏ sót).

---

## 3. Nợ Kỹ Thuật & Điểm Giao Tiếp Cần Lưu Ý Trước Khi Triển Khai

- **Không sửa `repo-hmi` SDK v`0.1.0` hay `repo-controller-app` trong đợt UI này:** Mọi điểm `B25-DEBT-01` (long logbook compat), `B25-DEBT-02` (timeout wrapper & TechPack loop guard), `B24-DEBT-01` (`MANUAL_T2` & `SET_OPERATION_MODE("EXT")`), `B21-DEBT-01` (`SWITCH/CASE`), `F038/F039` (Freedrive), và `GAP-16` (`JOG_CARTESIAN` tịnh tiến-only & `Scene3D.Core` FK-only) tiếp tục được tôn trọng fail-closed đúng như bảng `GAP-01..GAP-16`.
- **Không xóa file cũ khi chưa được duyệt:** Khi tái cấu trúc `OmniCoreMainWindow.cs` / `PolyScopeWorkspacePanel.cs`, cập nhật tại chỗ theo đúng phạm vi unit hoặc giữ lớp adapter tương thích ngược với bộ 40 test hiện hữu của `repo-hmi-cobot` (không sửa/xóa test cũ để làm xanh build).
