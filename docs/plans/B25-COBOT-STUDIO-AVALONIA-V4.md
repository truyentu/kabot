# Plan: B25-COBOT-STUDIO-AVALONIA-V4 (`repo-hmi-cobot` + `repo-hmi-studio`)

- **Trạng thái:** R3_SIMULATION_SIGNED_OFF_CONSOLIDATED_MAIN (Dual Independent Read-Only Review Round-4 `VERDICT: READY` `0 BLOCKER / 0 MAJOR` trước `--no-ff` merge, tái kiểm chứng 100% PASS trực tiếp trên `main`; **Human Safety Review `R3 Simulation` ĐÃ KÝ DUYỆT chính thức `2026-12-09`** cho 14 commit `R3` `repo-hmi-cobot` & 12 commit `R3` `repo-hmi-studio`; `repo-hmi-cobot main` đã tiếp tục hợp nhất `--no-ff` trọn chuỗi `INSPIRE-COBOT-HMI-V1` `CI-U1..CI-U10` [`54/54` IDs] tại `fdc2606f`; giữ `PENDING_LINUX_HW`)
- **Merged Local Main:** `repo-hmi-cobot main @ f1d363b78a29f7d6735c657d8bbb63241eff1755` (B25) → `fdc2606ffdc86d40be17c3104565f7ac6fa9cc91` (`CI-U1..CI-U10`, `dirty=0`), `repo-hmi-studio main @ 671b787889863566129365731e360c3354042d22` (`dirty=0`), `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`
- **Last updated:** 2026-12-09
- **Workflow:** Antigravity V4 (`AGENTS.md` sau `ORCH-11`)
- **Kiến trúc tham chiếu:** `ADR-007`, `ADR-010`, `docs/architecture/01_HMI_SDK_AND_MULTI_REPO_BOUNDARY.md`, `docs/architecture/02_HYBRID_BURST_IR_EXECUTION.md`, `docs/architecture/04_VISION_VLA_TWO_TIER_AUTONOMY.md`, `docs/architecture/06_BATCH_EXECUTION_ROADMAP_B20_B25.md`, `repo-controller-app/src/exec/SkillFlowFrontendCompiler.cpp`
- **4 gói HMI SDK v0.1.0 nguồn:** `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/nupkg_r3fix3/` (`Protocol` `F6C6FF5F...`, `Scene3D.Core` `2416A757...`, `MockServer` `FC255032...`, `Abstractions` `A038B7E3...`)
- **2 Git repo độc lập mới:**
  - `e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-hmi-cobot` (`.NET 8` Avalonia UI `11.2.5`, `net8.0`, `win-x64` & `linux-x64`, nhánh chính `main`)
  - `e:/DEV_CONTEXT_PROJECTs/generic_robot_control/repo-hmi-studio` (`.NET 8` Avalonia UI `11.2.5`, `net8.0`, `win-x64` & `linux-x64`, nhánh chính `main`)
- **Worktrees & evidence:** `debug_output/B25-COBOT-STUDIO-AVALONIA-V4/`

## 1. Phân rã Review Units (Bắt buộc `PROD_DIFF <= 800` dòng trên `src/` cho từng unit)

1. **`B25-U0` (Commit 0 trên `main` cả 2 repo):**
   - Khởi tạo Git độc lập (`main`) + `./local-sdk-feed/*.nupkg` (`4` gói v`0.1.0`) + `SDK_FEED_SHA256.txt` + `nuget.config` (`packageSourceMapping` khóa cứng `RobotHmi.*` chỉ từ `./local-sdk-feed`) + `Directory.Build.props` deterministic (`PathMap`, `DebugType=none`, `EmbedAllSources=false`, `AllowUnsafeBlocks=false`, `TreatWarningsAsErrors=true`) + `.gitignore`.
2. **`B25-U1-COBOT-AVALONIA-SHELL` (`R2`, `repo-hmi-cobot`, nhánh `b25/cobot-avalonia-shell`):**
   - `RobotHmi.Cobot.sln`, `RobotHmi.Cobot.App` (`net8.0`, `0` MockServer/WPF/NetMQ/unsafe/PInvoke), `RobotHmi.Cobot.Tests` (`Avalonia.Headless.XUnit`).
   - `AvaloniaOpenGlViewportAdapter : OpenGlControlBase, IScene3DViewportAdapter` (managed `GlInterface`, `0` P/Invoke/`unsafe` + CPU projection/hit-test & headless fallback), `CobotShellHost : IShellHost`, sảnh ABB OmniCore Launcher (`>= 56x56 px`), thanh an toàn F058 (`[SIM]` / `[HW — CiA-402]`).
   - Build `0W/0E` cả `win-x64` & `linux-x64` + `Avalonia.Headless.XUnit` PASS.
3. **`B25-U2A-COBOT-DAEMON-SAFETY` (`R3`, `repo-hmi-cobot`, nhánh `b25/cobot-daemon-safety`):**
   - `CobotAxisProjection` (N-DOF `3..11` `deg`/`mm`/`"—"`, `F059 = 0`) + `CobotDaemonClient` (`_ioLock -> _stateLock`, 25 Hz SUB + F058 `<= 250 ms`, Deadman cảm ứng `< 50 ms` `JOG_STOP` + heartbeat `100 ms`, `#BSTEP` fail-closed T1/Focus/Deadman/ArcOff).
   - Bộ R3 4 nhóm test (Unit / Property / Fuzz `>= 10,500` / Timing F058 `<= 250 ms` & Deadman `< 50 ms`).
4. **`B25-U2B-COBOT-POLYSCOPE-TREE` (`R3`, `repo-hmi-cobot`, nhánh `b25/cobot-polyscope-tree`):**
   - Trình soạn kéo-thả cây `SkillFlow` (`skill-flow/1.0` khớp 100% `SkillFlowFrontendCompiler.cpp`) kiểu UR PolyScope tô sáng `SourceSpan.node_id`, nạp động 3 `ITechPack` kiểu URCap (`Welding`, `MachineTending E7`, `Vision6D`), `PolyScopeWorkspacePanel` gắn vào `OmniCoreMainWindow`, script `scripts/verify_cobot_isolation_gate.ps1`.
   - Headless UI tests + Live 3-Process E2E chạy cả Hàn `skill-flow/1.0` lẫn `MACHINE_TEND_PICK_PLACE` (`ArcOn == false`) + `LEAKED_PROCESSES = 0`.
5. **`B25-U3A-STUDIO-OLP-SHELL` (`R3`, `repo-hmi-studio`, nhánh `b25/studio-olp-shell`):**
   - `RobotHmi.Studio.sln`, `StudioOpenGlViewportAdapter` Digital Twin `.stl` CAD-to-Seam (`RobotPackageAndMeshLoader.LoadStl`), `StudioDaemonSession` (`_ioLock -> _stateLock`, 25 Hz SUB + F058 `<= 250 ms`), `CadToSeamOlpWorkflow` (`EXTRACT_CAD_WELD_SEAMS`, `REVIEW_CAD_SEAM_PROPOSALS`, `PLAN_MULTISEAM_WELD_JOB`, `OPTIMIZE_RTCP_WELD_JOB`).
6. **`B25-U3B-STUDIO-AI-COMPOSER-GATE` (`R3`, `repo-hmi-studio`, nhánh `b25/studio-olp-composer`):**
   - `AiSkillComposerAndGateService` (Design-Time Human Gate ADR-010: `DRAFT_PROPOSAL` cấm AUTO/EXT -> 3D Envelope Preview -> `REGISTER_SKILL_TEMPLATE` -> `VERIFY_SKILL_TEMPLATE_ENVELOPE` 64 đỉnh -> 2-step T1 Expert TOCTOU-safe `FREEZE_SKILL_TEMPLATE` SHA-256), `StudioShellHost : IShellHost` & `StudioMainWindow`.
   - Bộ R3 4 nhóm test (Unit / Property / Fuzz `>= 10,500` / Timing F058 `<= 250 ms`) + build `win-x64` & `linux-x64` `0W/0E` + Headless UI tests PASS.
7. **`B25-U4-STUDIO-FLYWHEEL-CANARY` (`R2`, `repo-hmi-studio`, nhánh `b25/studio-flywheel-canary`):**
   - `SessionReplayEngine` phát lại đa phương thức `D1..D10` đồng bộ `< 1 ms` (`11` trục + `D3/D7/D8/D9/D10`), `FlywheelCanaryController` & `FlywheelCanaryPanel` (`REGISTER_CANARY_MODEL`, `SET_CANARY_SHADOW_MODE` mặc định `SHADOW_CANARY`, độ lệch Active vs Canary từ `D9`, 2-step TOCTOU-safe `PROMOTE_CANARY_MODEL` & `ROLLBACK_MODEL`).
   - Script `scripts/verify_studio_isolation_gate.ps1` (Gate 1–4 + cổng 3-repo `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`), Live 3-Process E2E trọn luồng Studio + `LEAKED_PROCESSES = 0`.

## 2. Kiểm định, Hợp nhất & Bảo toàn Giới hạn
- Outsource Isolation Gate 1–4 PASS trên cả `repo-hmi-cobot` và `repo-hmi-studio` (`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`), Live 3-Process E2E thật cho cả 2 repo (`LEAKED_PROCESSES = 0`), và `./scripts/gate_local.sh --strict` PASS (`9/9`, `2/2 + 35/35 + 4/4`).
- Bảo toàn 8 sibling repo cũ (`0` sửa), `E:/DEV_CONTEXT_PROJECTs/Robot_controller` (`0` ghi), `9/9` file niêm phong, `0` xóa file/nhánh/worktree, `0` push remote, `0` chạy phần cứng thật.
- Bảo toàn `PENDING_LINUX_HW`, `STRUCT-DEBT-02`, `B21-DEBT-01/02`, `B22-DEBT-02`, `B23-DEBT-01`, `B24-DEBT-01/02/03`, `B25-DEBT-01/02`, `F038/F039 DEFER`. **Human Safety Review (`R3 Simulation`) cho toàn bộ danh sách commit `R3` của B25 đã được chủ dự án ký duyệt chính thức ngày `2026-12-09`** (`0` push remote, cấm chạy phần cứng thật).
