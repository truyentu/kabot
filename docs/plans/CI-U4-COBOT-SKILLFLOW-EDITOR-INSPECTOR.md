# Plan `CI-U4-COBOT-SKILLFLOW-EDITOR-INSPECTOR` — Program Structure Sidebar, SkillFlow Pill-Row Tree, Undo/Redo, Commands Toolbox & Codeless Inspector (`R2`)

- **Trạng thái:** `DONE_LOCAL_COMMIT_PENDING_GOLDEN_GATE` (`inspire/ci-u4-skillflow-editor @ 497092242cbcc7dbf1f476b2ecb655d32e983247`, parent `50c54b3bf5dbd4e72a82a030f85024779580f9b2`, `EXACT_PROD_DIFF_SRC = 799 <= 800`, `72/72` PASS, `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`, `LOCAL_GATE: PASS`, Dual Review R2 **`VERDICT: READY`**)
- **Last updated:** 2026-12-05
- **Task ID:** `CI-U4-COBOT-SKILLFLOW-EDITOR-INSPECTOR` (`INSPIRE-COBOT-HMI-V1`, Unit 4/10, Risk Tier: `R2`)
- **Base Commit:** `repo-hmi-cobot` `inspire/ci-u3-apps-sysmgr-handoff @ 50c54b3bf5dbd4e72a82a030f85024779580f9b2`
- **Target Worktree / Branch:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u4-skillflow-editor-wt` (`inspire/ci-u4-skillflow-editor`)
- **Target IDs (`8`):** `M3-01`, `M3-02` (`UP-12`), `M3-03`, `M3-04` (`UP-10`), `M3-05`, `M3-06`, `M3-07` (`UP-10`), `M3-08` (`UP-11` + đóng `CI-U1-DEBT-01` mục 3 `ApplyKey(null!)`).

## 1. Files Allowed (`6` product files + `1` new test file; `EXACT_PROD_DIFF_SRC <= 800`)

1. `src/RobotHmi.Cobot.App/PolyScope/SkillFlowEditorEngine.cs` *(new, `<= 230 lines`, `< 18.0 KB`)*:
   - Quản lý lịch sử `Undo/Redo` sâu `50` bước (snapshot deep-clone lossless cho `ProgramId`, `ModuleName`, `RootNodes`, `SuppressedNodeIds`, `IsrSubroutines`, `SelectedNodeId`).
   - Toàn bộ lệnh biên tập có chốt `CanEdit` (`ManualT1 && Expert+ && !Running`): `InsertAfterSelected` (chèn sau node chọn hoặc vào nhánh `Then`/`Else`/`Body`, hỗ trợ tùy chọn ghép cặp `ArcStart + ArcEnd`), `MoveSelectedUp/Down`, `MoveNodeTo` (chống chu trình + trần sâu `32`), `ToggleSuppressSelected`, `CopySelected`, `CutSelected`, `PasteAfterSelected` (cấp `NodeId` hợp lệ không trùng + kiểm `MAX_NESTING_DEPTH`), `DeleteSelected` (yêu cầu xác nhận cho `If`/`While` có con), `EditSelectedNode`, `UpdateProgramMetadata` (kiểm `IsSafeId`).
   - Bất biến an toàn `Suppress`: `BuildActiveFilteredModel()` & `TryExportCompileSkillFlowJson()` lọc bỏ 100% node `Suppressed` trước biên dịch, tái kiểm `Validate()` (bắt `EMPTY_NODES`, `UNCLOSED_SEAM`, `ARC_STATE_ERR`), kèm sidecar draft JSON ghim `(program_id, source_sha256)`.
   - Kiểm tra chi tiết từng node (`ValidateDetailed()` gồm `UNCLOSED_ISR_SEAM` cho ISR & cảnh báo `MISSING_RECIPE` khi catalog recipe được cung cấp) và làm phẳng pre-order `BuildDisplayRows()` có `InsideSeam` mà giữ nguyên chỉ số hàng tương thích 8 file test đóng băng.
2. `src/RobotHmi.Cobot.App/PolyScope/CommandsToolboxModal.cs` *(new, `<= 220 lines`, `< 18.0 KB`)*:
   - `CommandsToolboxModal` (`M3-04`, `UP-10`): modal 2 cột với 6 danh mục (`All`, `Move`, `Logic & I/O`, `Welding`, `Machine Tending`, `Vision 6D`), lưới thẻ `112×88 px` mã màu theo nhóm, lọc động theo `ICobotTechPack` đã nạp hợp lệ (`HELLO` capability), tùy chọn ghép cặp `ArcEnd` khi thêm `ArcStart`, khóa `If`/`While` tại độ sâu `32` (`MAX_NESTING_DEPTH`), nút đóng `>= 48×48 px` + `Esc` hủy sạch, **`0` nút stub** (`Force Mode`, `Switch`, `Thread`, `Timer`, `Script`).
   - `ProgramStructureSidebarView` (`M3-01`): giao diện ngăn kéo `MultitaskSidebarTab.Structure` hiển thị `Main Program`, `ISR Subroutines` (xem chỉ đọc + phát hiện `UNCLOSED_ISR_SEAM`), metadata `program_id`/`module_name` (`IsSafeId` + Undo), trạng thái biên dịch và ghi chú `GAP-09` (`0` stub).
3. `src/RobotHmi.Cobot.App/PolyScope/SkillFlowInspectorView.cs` *(new, `<= 220 lines`, `< 18.0 KB`)*:
   - `SkillFlowInspectorView` (`M3-05`, `M3-06`, `M3-07`, `M3-08`): form không mã (codeless) đầy đủ 14 loại node `skill-flow/1.0`, mọi trường số đi qua `TouchNumericKeypadDialog` (`UP-11`, chặn IME/dấu phẩy/`NaN`/`Infinity` + kiểm biên + Undo + TOCTOU re-check `CanEdit`), nút `Capture Current Pose` lấy pose/khớp tươi (`ConnectedFresh`, không bịa `0.0`), quy đổi đơn vị `ADR-009` duy nhất qua `HmiUnits` (`F059 = 0`), nút gạt `HI/LO >= 64×44 px`, chọn Recipe kèm tóm tắt `A/V/mm/min`, chọn 7 kiểu `Weave` kèm minh họa quỹ đạo, và nút `+ Add to Else Branch` cho `IfCondition`.
4. `src/RobotHmi.Cobot.App/PolyScope/PolyScopeWorkspacePanel.cs` *(surgical modify, `<= 300 lines`, `< 18.0 KB`)*:
   - Nâng cấp lên bố cục PolyScope X nền sáng 3 cột: Cây Pill-Row (`>= 52 px`, thụt lề `24 px`, thanh trái cam `InsideSeam`, thanh trái hổ phách `4 px` lỗi validation, gạch mờ `[SUPPRESSED]`, huy hiệu `▶ ACTIVE`, nút `+` tròn `48×48 px`), thanh chỉnh sửa dọc 9 nút bên phải (`48×48 px`, khoảng hở bảo vệ `>= 20 px` trước `Delete`, thanh xác nhận xóa inline cho `If`/`While` có con), và cột phải `SkillFlowInspectorView` + `TouchDeadmanButton` (`>= 56×56 px`, luôn hiển thị ở chân cột phải).
   - Đồng bộ hai chiều `UP-12` qua `BindShellContext`/`UnbindShellContext` (`Tree -> Viewport.SetHighlightSpan` và `Viewport.EntityPicked -> Tree` có chốt `T1 + Expert` `ADR-010`), đóng sạch modal mở khi mất quyền `CanEdit` hoặc đóng cửa sổ.
   - Bảo toàn 100% public API cho 8 file test đóng băng.
5. `src/RobotHmi.Cobot.App/DesignSystem/TouchNumericKeypadDialog.cs` *(minimal modify, `~4` dòng)*:
   - Thêm null/empty guard trong `ApplyKey(string? key)` đóng `CI-U1-DEBT-01` mục 3.
6. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` *(minimal modify, `<= 293 lines`, `< 18.0 KB` tôn trọng `CI-U3-DEBT-01`)*:
   - Nối `PolyScopePanel.BindShellContext(...)` / `UnbindShellContext()`, hiển thị `PolyScopePanel.StructureSidebarView` trên `MultitaskSidebarTab.Structure`, cập nhật `PolyScopePanel.UpdateEditAccessGates(...)`, và đồng bộ `NavRails.SetValidationErrorCount(PolyScopePanel.ValidationErrorCount)`.
7. `tests/RobotHmi.Cobot.Tests/CobotSkillFlowEditorAndInspectorTests.cs` *(new, `0` sửa 8 file test đóng băng)*:
   - Bao phủ `G-POS-02`, `G-POS-03`, `G-POS-04`, `G-NEG-06`, `G-NEG-09`, `G-NEG-11`, `M3-01..M3-08`, và `ApplyKey(null!)`.

## 2. Scope OUT
- Không chạm `M3-09`/`M3-10` (`CI-U5`), `SkillFlowTreeModel.cs` (`0` diff), `CobotDaemonClient.cs`, `AvaloniaOpenGlViewportAdapter.cs`, 8 file test đóng băng, 9 file niêm phong governance, 7 file `BASELINE.json`, `repo-hmi` SDK, `repo-controller-app`, và 9 sibling repo. Không xóa file, không push/merge `main`, chưa tạo final git commit trước khi có kết quả dual review `VERDICT: READY`.

## 3. Kế hoạch kiểm chứng
1. `audit_modularity.py` (`0 fail, 0 warn`, `gt240 = 0`, cả 6 file `<= 300 lines` & `< 18.0 KB`, `EXACT_PROD_DIFF_SRC <= 800`).
2. `dotnet build -c Release -p:TreatWarningsAsErrors=true` (`net8.0`, `win-x64`, `linux-x64`) `0W/0E`.
3. `dotnet test -c Release`: 62/62 test cũ + toàn bộ test `CI-U4` PASS 100%.
4. `pwsh scripts/verify_cobot_isolation_gate.ps1` (`COBOT_ISOLATED_PASS`).
5. `./scripts/gate_local.sh --strict` (`LOCAL_GATE: PASS`, 9/9 checksums).
6. Live Desktop Visual QA trên `win-x64\RobotHmi.Cobot.exe` (`1280×800` & `1920×1080`) lưu PNG tại `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u4/` và mở xem trực tiếp qua `read_file`.
