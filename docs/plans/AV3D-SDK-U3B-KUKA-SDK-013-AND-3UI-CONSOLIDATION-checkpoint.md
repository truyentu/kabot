# Checkpoint — AV3D-SDK-U3B: `repo-hmi-kuka` 4-Core SDK `v0.1.3` (`0` Avalonia) & Synchronized 3-UI Root Consolidation

- **Task ID:** `AV3D-SDK-U3B-KUKA-SDK-013-AND-3UI-CONSOLIDATION`
- **Risk Tier:** `R2`
- **Date:** `2026-12-11`
- **Approved Decisions:** `D1=A` (Pha 1 local commit KUKA `U3B` trên `debug_output/AV3D-SDK/kuka-u3b-wt` → Pha 2 hợp nhất `--no-ff` đồng bộ cả 3 repo UI vào root `main` + kiểm chứng trực tiếp trên root), `D2=A` (`KukaSdk012UpgradeTests.cs:166` 1 dòng `2 -> 3` + viết mới `KukaSdk013UpgradeTests.cs` sạch), `D3=A` (xóa đích danh đúng 4 `*.0.1.2.nupkg` trên `kuka-u3b-wt` thay bằng 4 gói lõi `.0.1.3.nupkg`, giữ nguyên `%TEMP%\*_iso_gate_*` & worktrees), `D4=A` (chạy tuần tự 3 bài Root Cobot Live E2E; ghi nhận minh bạch lỗi tiền-tồn `CTRL-BSTEP-DEBT-01` trên `CI-U10` mà không sửa assertion hay `repo-controller-app`)
- **Status:** **CONSOLIDATED ON ROOT `main` (`4/4` REPO HMI ĐỒNG BỘ SDK `v0.1.3` THEO `ADR-012`)** (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote)

## 1. Git Commits & Root Consolidation (`0` conflict, `TREE_EQUAL = True`, `DIFF_CHECK_RC = 0`, `9/9` root code repos `dirty = 0`)
- **Pha 1 — `repo-hmi-kuka` Feature Commit (`debug_output/AV3D-SDK/kuka-u3b-wt`, `feat/av3d-sdk-u3b-kuka-sdk-013`):**
  - Commit: **`6a4687b0`** (`6a4687b0686a5fa18f2504ec2af44ff6faf103d1`, parent `8aa62a08`, `15 files +393/-21`, `0` sửa `src/**/*.cs`, non-binary/non-test diff `56 L`, `WT_DIRTY = 0`).
  - Thay đích danh 4 `*.0.1.2.nupkg` bằng 4 gói lõi `.0.1.3.nupkg` từ `debug_output/AV3D-SDK/nupkg_013_main/` (`0` `RobotHmi.Scene3D.Avalonia` theo `ADR-012`) + `SDK_FEED_SHA256.txt` (`398 B`, 4 dòng UPPERCASE, no-BOM CRLF); pin `0.1.3` trên 2 `.csproj` (giữ `AvalonEdit 6.3.1.120`, no-BOM LF); hardening `scripts/verify_kuka_isolation_gate.ps1` (`BOM=False, CRLF=0, LF=241`, cấm `Avalonia` xuyên suốt feed/manifest/output/deps/binary/IL/src, thêm `"/XF", ".git"`, kiểm đủ 3 DLL lõi, cập nhật Gate 3 & thêm `KukaCleanCutContractTests|KukaSdk013UpgradeTests` vào Gate 4); nâng `KukaCleanCutContractTests.cs`, `KukaSdk012UpgradeTests.cs:166`, và thêm `KukaSdk013UpgradeTests.cs` (`339 L`, `4` tests: 4 core `0.1.3` & 0 Avalonia, feed/csproj, clean STA `robot:base` + F058 `RenderedNodeCount == 0`, và tách riêng E1 `PositionerFaceplate` `RigidTransform3d.ApproxEquals(..., 1e-9, 1e-9)`).
- **Pha 2 — Hợp nhất `--no-ff` đồng bộ 3 repo UI vào Root `main` (giữ `0` sửa 6 sibling repos khác):**
  1. **`repo-hmi-studio`:** `feat/av3d-sdk-u2-studio-shared-scene3d @ ba6a8bdf` → **`main @ 5e4f98b3`** (`5e4f98b3d8c7492c50b2c8ff4e9e831ed3c928c8`, parents `a3fee49c` + `ba6a8bdf`, `32 files +562/-1113`, `TREE_EQUAL=True`, `dirty=0`).
  2. **`repo-hmi-cobot`:** `feat/av3d-sdk-u3a-cobot-scene3d @ 6ef63d20` → **`main @ 60699728`** (`606997288345988170c3ca273fd9dee22d068750`, parents `6215c41a` + `6ef63d20`, `21 files +1160/-363`, `TREE_EQUAL=True`, `dirty=0`).
  3. **`repo-hmi-kuka`:** `feat/av3d-sdk-u3b-kuka-sdk-013 @ 6a4687b0` → **`main @ d8db3bc7`** (`d8db3bc75947c666a9286b1afb4eafe8cb368e2c`, parents `8aa62a08` + `6a4687b0`, `15 files +393/-21`, `TREE_EQUAL=True`, `dirty=0`).
- **Baseline 9/9 Root Code Repos sau hợp nhất (`dirty = 0`):** `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-controller-app @ aa5d591d`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 36bbf3a8`, `repo-hmi-studio @ 5e4f98b3`, `repo-hmi-cobot @ 60699728`, `repo-hmi-kuka @ d8db3bc7`.

## 2. Verification Evidence
### Pha 1 (`kuka-u3b-wt @ 6a4687b0`)
- Release build (`TreatWarningsAsErrors=true`): **`0W/0E`** (`10.64 s`); Full Headless: **`1013/1013 PASS`** (`25 s`); Repeat-3 (`KukaSdk013UpgradeTests|KukaCleanCutContractTests`): **`21/21 PASS`**; Live 3-Process E2E: **`1/1 PASS`** (`[B24_3PROC_E2E_PASS] f058_kill_ms=50.36`, `LEAKED_PROCESSES=0`).
- `verify_kuka_isolation_gate.ps1`: **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SHA-256 `0-Avalonia`, Gate 1 `1013/1013`, Gate 2 `0` Avalonia / `0` leak, Gate 3 `KUKA_ISOLATED_PASS; 4-core v0.1.3, 0-Avalonia per ADR-012`, Gate 4 `30/30`).
- Dry-run `verify_studio_isolation_gate.ps1` qua 3 worktrees (`studio-u2-wt`, `kuka-u3b-wt`, `cobot-u3a-wt`): **`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS; 4-core 3/3 + Scene3D.Avalonia 2/2 + KUKA 0-Avalonia`**.
- **Dual Independent Read-Only Review (`R2`):** `brand-spec-reviewer` (`a8255866`: **`0 BLOCKER / 0 MAJOR / 1 MINOR` — `VERDICT: READY`**) & `brand-code-reviewer` (`e82b704b`: **`0 BLOCKER / 0 MAJOR / 2 MINOR` — `VERDICT: READY`**); 3 `MINOR` phi-chặn ghi tại `DEBT.md` (`AV3D-SDK-U3B-DEBT-01`).

### Pha 2 (Trực tiếp trên 3 Root UI sau hợp nhất `--no-ff`)
1. **Root Cobot Modularity & Baseline:** `audit_modularity.py --root repo-hmi-cobot --focus-paths` (đủ `13` file: `6` `Autonomy/TechPacks` + `2` `Shell` + `3` `Viewport3D` + `Program.cs` + `App.cs`) **`PASS (scanned=13, fail=0, warn=0, legacy_debt=0, gt240=0)`**; `docs/inspire/cobot-hmi/BASELINE.json` SHA-256 nguyên vẹn (`c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`).
2. **`7/7` Root Release Builds (`TreatWarningsAsErrors=true`): `0W/0E`:**
   - Root KUKA `net8.0-windows` (`28.40 s`), Root Cobot `net8.0` (`9.89 s`) / `win-x64` (`5.05 s`) / `linux-x64` (`3.00 s`), Root Studio `net8.0` (`3.16 s`) / `win-x64` (`1.98 s`) / `linux-x64` (`1.63 s`).
3. **Full Root Headless xUnit (`0` skip):**
   - Root KUKA: **`1013/1013 PASS`** (`24 s`); Root Cobot (`xUnit.MaxParallelThreads=2`): **`159/159 PASS`** (`27 s`); Root Studio (`xUnit.MaxParallelThreads=4`): **`56/56 PASS`** (`4 s`).
4. **Live 3-Process Real-Robot E2E (nối daemon root `aa5d591d` & `ac0dc88b`, có `ROBOTHMI_PACKAGES_DIR` & `ROBOTHMI_REAL_ROBOTS_DIR`, `LEAKED_PROCESSES = 0`):**
   - Root KUKA: **`1/1 PASS`** (`[B24_3PROC_E2E_PASS] f058_kill_ms=42.42`).
   - Root Studio: **`3/3 PASS`** (`16.04 s`: `[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=167 f058_kill_ms=49.28`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=33.38 replay_max_skew_ns=0`).
   - Root Cobot: `CobotSdk013` **`1/1 PASS`** (`[AV3D_COBOT_3PROC_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000 f058_ms=78.83 <= 250.0`), `B25` **`1/1 PASS`** (`[B25_COBOT_3PROC_E2E_PASS] deadman_ms=1.78 f058_kill_ms=45.34`); riêng `CI-U10` chạm đúng lỗi tiền-tồn của daemon `CTRL-BSTEP-DEBT-01` (`SAFETY_MOTION_LOCKED FAULT_LATCHED` trên 3/3 lượt sạch, ghi nhận minh bạch theo `D4=A`).
5. **`3/3` Root Outsource Isolation Gates:**
   - Root KUKA (`verify_kuka_isolation_gate.ps1`): **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`4/4` SHA-256 `0-Avalonia`, `1013/1013`, `0` Avalonia / `0` leak, `30/30`).
   - Root Cobot (`verify_cobot_isolation_gate.ps1`): **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`5/5` SHA-256, `159/159`, `RobotHmi.Scene3D.Avalonia.dll`, `45/45`).
   - Root Studio (`verify_studio_isolation_gate.ps1` tự quét sibling root KUKA & Cobot): **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`5/5` SHA-256, `56/56`, `24/24`, **`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS; 4-core 3/3 + Scene3D.Avalonia 2/2 + KUKA 0-Avalonia`**).
6. **Strict Local Gate & Workspace Hygiene:**
   - `./scripts/gate_local.sh --strict` (`High`): **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.21 s]`, `repo-core-kernel: 43/43 [33.26 s]`, `repo-hardware: 8/8 [3.71 s]`).
   - `9/9` root code repos `dirty = 0`, `WORKSPACE_LEAKED_PROCS = 0`, `C: 13.58 GiB`, `E: 3.31 GiB`.

## 3. Debt Closed & Recommended Next Unit
- **Đóng trên root `main`:** `REAL-ROBOT-U3-DEBT-01` (`3/3` → `CLOSED_ON_CONSOLIDATED_MAIN` @ `5e4f98b3`) và `AV3D-SDK-U1B-DEBT-01 #5` (`PARTIALLY_CLOSED_ON_CONSOLIDATED_MAIN` @ `60699728`).
- **Đề xuất Unit kế tiếp:** **`CTRL-BSTEP-DEBT-01`** (`R3` trên `repo-controller-app`): vá tận gốc lỗi bước `#BSTEP` đầu tiên nhảy khoảng trống milestone kích `JOINT_ACC_LIMIT` tại `BackwardTraceRingBuffer.cpp:114-149` / `HybridBurstOrchestrator.cpp:409-439`, xác minh 4 nhóm test `R3` + lặp `CI-U10` Live 3-Process E2E `3/3 PASS` không flake (giữ nguyên toàn bộ assertion).
