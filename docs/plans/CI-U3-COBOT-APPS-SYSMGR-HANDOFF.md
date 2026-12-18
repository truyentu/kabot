# Kế hoạch Triển khai `CI-U3` — Application Launcher, System Manager (`Programs`/`TechPacks`), Robot Model/Backup & Studio Handoff
Trạng thái: DONE_LOCAL_COMMIT_PENDING_GOLDEN_GATE (`50c54b3bf5dbd4e72a82a030f85024779580f9b2`)
Last updated: 2026-12-04

## 1. Ngữ cảnh & Phạm vi đã duyệt (`INSPIRE-COBOT-HMI-V1` · `R2`)
- **Baseline khóa:** `docs/inspire/cobot-hmi/APPROVALS.md` & `BASELINE.json` (`status: APPROVED_FROZEN`, `sha256: c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`).
- **Base Commit:** `inspire/ci-u2-footer-mode-f058 @ 733719449c698e1ab152f9226c28a0618e42e680` (đã phê duyệt Human Safety Review `R3 Simulation` + Golden Screen).
- **Worktree / Nhánh đích:** `debug_output/INSPIRE-COBOT-HMI-V1/ci-u3-apps-sysmgr-wt` trên nhánh `inspire/ci-u3-apps-sysmgr-handoff` (`0` push remote, `0` merge `main`).
- **ID mục tiêu (`6` ID):** `M2-01` (Application Tab 2-Row 12-Tile Launcher `UP-10`), `M2-02` (System Manager Modal: Programs Catalog CRUD), `M2-03` (System Manager Modal: TechPacks/`ITechPack` Registry `UP-10`), `M2-04` (Robot Model & Morphology Selector `3..11` DOF), `M2-05` (Controller Backup & Atomic Restore), `M8-06` (Studio Handoff Compatibility `skill-flow/1.0` & `ApprovedSkillTemplate` Read-Only).
- **Trần bắt buộc:** `6` product files `<= 6`, `PROD_DIFF_SRC <= 800`, mọi UI/Shell view `<= 300` dòng, `<= 18.0 KB`, `avg_chars <= 120`, `gt240 = 0`; `0` sửa `CobotDaemonClient.cs` hay 7 file test cũ; `0` NetMQ/WPF/P/Invoke/`unsafe`/MockServer trong `*.App`; `0` tham chiếu chéo `repo-hmi-studio` (`ADR-007`); `0` nút `FREEZE_SKILL_TEMPLATE`/`PROMOTE_CANARY_MODEL` (`ADR-010`).

## 2. Files Allowed (`6` product files + `1` test file mới)
1. `src/RobotHmi.Cobot.App/Apps/ApplicationLauncherView.cs` (mới): `M2-01` lưới 12 thẻ (`176×112 px`, gap `14 px`, icon vector, chip khóa RBAC/T1 + thông báo thiếu quyền + nút mở ngăn kéo Mode/Role, thanh `← Application`, đồng bộ động `ICobotTechPack`, tạo route views, bảo toàn `window.LauncherButtons.Count == 6` cho bộ test B25 cũ).
2. `src/RobotHmi.Cobot.App/Apps/SystemManagerModal.cs` (mới): `M2-02` 3 cột Programs CRUD (`PROGRAM_CATALOG_LIST/CREATE/DUPLICATE/RENAME/ARCHIVE/DELETE`, `PROGRAM_SOURCE_GET/SAVE` có CAS `expected_revision` & `expected_sha256`, `IsSafeId`, khóa khi running / `MODE != T1` / `ROLE < Expert`), `M2-03` TechPacks Registry (`PackId`, `SemVer`, `MinConfigRole`, `CAPABILITY MATCH`/`MISSING CAPABILITY`, khối `SkillFlow`, `Open App`), và `M8-06` Import/Export `skill-flow/1.0 (.json)` (sandbox symlink/junction/ADS/`<= 64 KiB`/độ sâu `<= 32`/`NaN`) + bảng đọc-chỉ `ApprovedSkillTemplate` (`GET_SKILL_TEMPLATE_STATE`, `"Frozen in Studio — Read-Only on Pendant"`).
3. `src/RobotHmi.Cobot.App/Apps/RobotModelAndBackupView.cs` (mới): `M2-04` Robot Model Selector (`GET_ROBOT_CATALOG`, `GET_ACTIVE_ROBOT`, `SELECT_ROBOT_MODEL`, `3..11` DOF `REV`/`LIN`, hộp xác nhận reset `BstepRing`/homed, `T1 + Expert + IDLE`), `M2-05` Controller Backup & Atomic Restore (`CREATE_CONTROLLER_BACKUP`, `RESTORE_CONTROLLER_BACKUP`, `Create Backup >= 180×52 px` tách `>= 24 px` với nút cam `Restore Backup`, `T1 + SafetyAdmin + IDLE` + 2-step `ITwoStepSafetyPrompt` hiển thị nguyên văn `ManifestSha256`), và trang `System Info`.
4. `src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs` (sửa nhỏ): đăng ký đủ 12 route `M2-01` trong `RouteRegistry` đúng `MinRole`/`RequiresT1Mode`, bảo toàn 6 route B25 cũ.
5. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (sửa gọn, `<= 300` dòng & `<= 18.0 KB`): gắn `ApplicationLauncherView`, thanh `← Application`, nối `HeaderBar.ProgramNameButton` mở `SystemManagerModal`, nạp `skill-flow/1.0` vào `PolyScopePanel` + chuyển tab `Program`, và nối `RobotModelAndBackupView`.
6. `src/RobotHmi.Cobot.App/PolyScope/PolyScopeWorkspacePanel.cs` (sửa nhỏ): thêm `ReplaceTreeContents(SkillFlowTreeModel loaded)` để nạp lossless `skill-flow/1.0` từ `M2-02`/`M8-06`.
7. `tests/RobotHmi.Cobot.Tests/CobotAppsSystemManagerAndHandoffTests.cs` (mới, `0` sửa 7 file test cũ): `G-POS-02`, `G-NEG-04`, `G-NEG-09`, và toàn bộ test hành vi cho `M2-01..M2-05` & `M8-06`.

## 3. Kiểm chứng bắt buộc trước local commit
- `EXACT_PROD_DIFF_SRC <= 800`, `audit_modularity.py` `PASS` (`0 fail, 0 warn`, `gt240 = 0`).
- `dotnet build -c Release -p:TreatWarningsAsErrors=true` (`net8.0`, `win-x64`, `linux-x64`: `0W/0E`).
- `dotnet test -c Release`: `55/55` test cũ + toàn bộ test `CI-U3` mới PASS `100%`.
- `pwsh scripts/verify_cobot_isolation_gate.ps1`: `ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`.
- `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS` (`9/9` checksums, `100%` CTest).
- Live Desktop Visual QA (`win-x64\RobotHmi.Cobot.exe`, `1280×800` & `1920×1080`: 12-tile Launcher, System Manager Modal, Robot Model & Backup View).
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Local commit trên `inspire/ci-u3-apps-sysmgr-handoff`, không push, không merge `main`; dừng chờ Golden Screen Gate (`CI-U3`).
