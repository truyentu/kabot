# Checkpoint: `REAL-ROBOT-U4-SYNC-UI-SDK-012-AND-CONSOLIDATION` (`R2`)

Trạng thái: CONSOLIDATED_ON_MAIN — hoàn tất đồng bộ `4/4` repo HMI trên SDK `v0.1.2` tại root `main` (`repo-hmi @ 0bead549`, `repo-hmi-studio @ a3fee49c`, `repo-hmi-kuka @ 8aa62a08`, `repo-hmi-cobot @ 6215c41a`), khép trọn chuỗi `REAL-ROBOT-U1..U4` trên root `main`; `0` push remote; giữ nguyên `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`
Last updated: 2026-12-11

## 1. Phạm vi, Quyết định Đã khóa & 3 Merge Commit `--no-ff` trên Root `main`
- **Risk Tier:** `R2` (`0` sửa 6 sibling code repos: `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-controller-app @ aa5d591d`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0bead549`; `0` sửa 9 file niêm phong / `ADR-001..011` / `docs/inspire/cobot-hmi/BASELINE.json`).
- **Frozen Decisions:**
  - **`D1 = A`:** Pha 1 làm trên 2 worktree cô lập (`debug_output/REAL-ROBOT/{kuka-u4-wt,cobot-u4-wt}`), chỉ hợp nhất `--no-ff` đồng bộ cả 3 repo UI vào root `main` ở Pha 2 sau khi đạt Dual Independent Read-Only Review `2/2 VERDICT: READY` & toàn bộ cổng Pha 1 PASS.
  - **`D2 = A`:** Bổ sung `_activeRobotNodeIds.Add("robot:base");` tại `repo-hmi-cobot/src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs:179` (`+1 L`, `294 <= 350 L`, `16.45 <= 22.0 KB`, `audit_modularity.py` PASS) bịt kín lỗi F058 rò node `"robot:base"` dưới HMI SDK `v0.1.2`.
  - **`D3 = B`:** Xóa đích danh `88` thư mục Isolation Gate cũ tại `C:\Users\brand\AppData\Local\Temp\{kuka,cobot,studio,hmi}_iso_gate_*` (giải phóng ổ `C:` từ `1.05 GiB` → `19.72 GiB`; sau khi chạy xong đủ 2 pha còn `17.4 GiB`); thay thế đích danh `8` file `*.0.1.1.nupkg` cũ trên KUKA/Cobot (và `4` của Studio qua merge `b4b792e4`) bằng 4 gói chính thức `.0.1.2.nupkg` từ `debug_output/REAL-ROBOT/nupkg_012_main` (khớp `repo-hmi main @ 0bead5494c3c2572539db4e12d1bdaecf5946536`). `0` xóa bất kỳ file nào ngoài phạm vi được cấp quyền.
- **Tổng `PROD_DIFF` mới trên KUKA + Cobot (không tính `.nupkg` nhị phân & `tests/*.cs`):** **`37 <= 55 L`** (`KUKA = 18 / 25 L`, `Cobot = 19 / 30 L`), `git diff --cached --check = 0` & `git diff HEAD~1..HEAD --check = 0`.
- **3 Commit Feature & 3 Merge Commit `--no-ff` đồng bộ tại Root `main` (`0` xung đột, `TREE_EQUAL = True`, `DIRTY = 0`, `0` push remote):**
  1. **`repo-hmi-studio`:** `feat/real-robot-u3-studio-real-robots @ b4b792e444c3836be22985e49beee89b18c3c316` → **`main @ a3fee49c902f4fa4f4aa4cf506bc8017daf26ea5`** (`a3fee49c`, parents `90716f66` + `b4b792e4`, `21` files `+926/-68`, `TREE_EQUAL = True`, `DIRTY = 0`): đồng bộ Studio lên SDK `v0.1.2`, 3 robot thật 7/7 STL (21 STLs), bảng màu công nghiệp clean-room, và `WorkpieceAttachmentFrame.PositionerFaceplate` bám E1 động (`D2=A`).
  2. **`repo-hmi-kuka`:** `feat/real-robot-u4-kuka-sdk-012 @ 144433034ab3db5f956678744301d633472e043e` → **`main @ 8aa62a084b82b6c901f417bfb190e4716f98bdf2`** (`8aa62a08`, parents `6ae88de2` + `14443303`, `14` files `+290/-12`, `PROD_DIFF = 18 / 25 L`, `TREE_EQUAL = True`, `DIRTY = 0`): thay 4 `.0.1.1.nupkg` → 4 `.0.1.2.nupkg` + `SDK_FEED_SHA256.txt`, cập nhật `RobotHmi.Kuka.{App,Tests}.csproj` (`0.1.2`), nhãn dòng 31 `verify_kuka_isolation_gate.ps1` (`v0.1.2`, giữ LF/no-BOM), exact pin `0.1.2` tại `KukaCleanCutContractTests.cs:46-48`, thêm `KukaSdk012UpgradeTests.cs` (`278 L`, 3 tests: version `0.1.2`, `KukaShellHost` + `HelixScene3DViewportAdapter` render/xóa F058 `"robot:base"`, `PositionerFaceplate` E1 `< 1e-9 mm` + traversal fail-closed).
  3. **`repo-hmi-cobot`:** `feat/real-robot-u4-cobot-sdk-012 @ a113767f0843d95f93d274c16e516699b8b84606` → **`main @ 6215c41a5e0ee159d56975557f0f120e2c85ea41`** (`6215c41a`, parents `0d227276` + `a113767f`, `14` files `+276/-9`, `PROD_DIFF = 19 / 30 L`, `TREE_EQUAL = True`, `DIRTY = 0`): thay 4 `.0.1.1.nupkg` → 4 `.0.1.2.nupkg` + `SDK_FEED_SHA256.txt`, cập nhật `RobotHmi.Cobot.{App,Tests}.csproj` (`0.1.2`), nhãn dòng 29 `verify_cobot_isolation_gate.ps1` (`v0.1.2`, bảo toàn UTF-8 BOM + CRLF), vá `+1 L` `_activeRobotNodeIds.Add("robot:base");` tại `CobotShellHost.cs:179` (`294 <= 350 L`, `16.45 <= 22.0 KB`), thêm `CobotSdk012UpgradeTests.cs` (`266 L`, `0` sửa 16 file test cũ đóng băng, TDD Red → Green phủ 3 ngõ F058 `NotifyDisconnect`/`NotifyStaleTelemetry`/stale tick + E1 `PositionerFaceplate` + traversal fail-closed).

## 2. Bằng chứng Pha 1 (Worktrees) & Round-1 Dual Independent Read-Only Review (`R2`)
- **TDD Red → Green (`D2=A`):**
  - **Red** trên `cobot-u4-wt` trước khi vá `CobotShellHost.cs`: `CobotShellHost_F058DisconnectAndStale_ClearsRobotBaseNodeCompletely` **FAIL** đúng triệu chứng (`Expected: 0, Actual: 1`, `COBOT_TDD_RED_RC=1`, rò `"robot:base"` sau `NotifyDisconnect`).
  - **Green** sau khi thêm `_activeRobotNodeIds.Add("robot:base");`: `CobotSdk012UpgradeTests` **`3/3 PASS`** (`1.77 s`); `KukaSdk012UpgradeTests` + `KukaCleanCutContractTests` **`6/6 PASS`** (`6.23 s`).
- **Worktree Gates (`14443303`, `a113767f`, `b4b792e4`):**
  - `audit_modularity.py` (`cobot-u4-wt`, `7` focus paths `CI-U10` + `Shell/CobotShellHost.cs`): **`8/8 PASS`** (`fail=0, warn=0, legacy_debt=0`).
  - Release builds `0W/0E`: KUKA `net8.0-windows` + Cobot `net8.0`/`win-x64`/`linux-x64`.
  - Full + Live 3-Process E2E: `kuka-u4-wt` **`1010/1010 PASS`** (`[B24_3PROC_E2E_PASS] f058_kill_ms=55.65`, `LEAKED_PROCESSES=0`); `cobot-u4-wt` **`154/154` headless + `2/2` Live E2E (`CI_U10` + `B25`, `LEAKED_PROCESSES=0`) = `156/156 PASS`**.
  - 3 Outsource Isolation Gates (post-final-edit): `kuka-u4-wt` **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`1009/1009` + `23/23`); `cobot-u4-wt` **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`154/154` + `40/40`, post-BOM re-verify); `studio-u3-wt` + `kuka-u4-wt` + `cobot-u4-wt` **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** + **`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`** (`53/53` + `24/24`).
  - Root `./scripts/gate_local.sh --strict` (`High`): **`LOCAL_GATE: PASS`** (`1m47s`, `9/9` checksums, `4/4 [0.21 s] + 43/43 [31.30 s] + 8/8 [3.44 s]`).
- **Round-1 Dual Independent Read-Only Review (`2/2 VERDICT: READY`):**
  - `brand-spec-reviewer` (`49caf2ed-2395-4810-b4c0-225240a6fa81`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
  - `brand-code-reviewer` (`f1e86789-0b89-4dd3-90b0-3be27fa218d6`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 non-blocking MINOR`, ghi nhận tại `DEBT.md` `REAL-ROBOT-U4-DEBT-01`).

## 3. Bằng chứng Kiểm chứng Hậu Hợp nhất Trực tiếp trên 3 Root UI Repos (`2026-12-11`)
1. **Modularity & Baseline (root `repo-hmi-cobot @ 6215c41a`):**
   - `audit_modularity.py` (`7` `CI-U10` focus paths + `Shell/CobotShellHost.cs`): **`8/8 PASS`** (`fail=0, warn=0, legacy_debt=0`).
   - `docs/inspire/cobot-hmi/BASELINE.json`: **`sha256 = c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`** (nguyên vẹn).
2. **`7/7` Release Builds Trực tiếp trên Root (`-p:TreatWarningsAsErrors=true`):** **`0 Warning(s), 0 Error(s)`** trên đủ 7 mục tiêu:
   - Root KUKA `net8.0-windows` (`33.17 s`), Root Cobot `net8.0` (`8.45 s`) / `win-x64` (`5.65 s`) / `linux-x64` (`5.14 s`), Root Studio `net8.0` (`8.80 s`) / `win-x64` (`4.10 s`) / `linux-x64` (`3.59 s`).
3. **Full Headless + Live 3-Process E2E Trực tiếp trên 3 Root UI (`ROBOTHMI_E2E_REQUIRE_LIVE=1` nối daemon root `repo-controller-app @ aa5d591d` & `repo-perception-ai @ ac0dc88b`, fixtures `repo-controller-app/tests/fixtures` & real robots `repo-controller-app/config/robots`):**
   - **Root KUKA (`8aa62a08`):** **`1009/1009` headless (`27 s`) + `1/1` Live E2E (`9.72 s`, `[B24_3PROC_E2E_PASS] f058_kill_ms=37.84`, `LEAKED_PROCESSES=0`) = `1010/1010 PASS`** (`0` skip).
   - **Root Cobot (`6215c41a`):** **`154/154` headless (`36 s`, `xUnit.MaxParallelThreads=4`) + `2/2` Live E2E (`8.11 s`, `[B25_COBOT_3PROC_E2E_PASS] deadman_ms=2.33 f058_kill_ms=44.82 span_node=sf_appr tend_arc_off=true` & `[CI_U10_3PROC_E2E_PASS] gates=8/8_PASS audit_us=51.1 tend_arc_off=true b22_debt_02_hw_locked=true`, `LEAKED_PROCESSES=0`) = `156/156 PASS`** (`0` skip; ghi chú lượt chạy đầu `CI_U10` gặp 1 lần `FAULT_LATCHED` hậu `#BSTEP` thoáng qua và PASS sạch `2/2` ở lượt chạy riêng ngay sau `dotnet build-server shutdown`).
   - **Root Studio (`a3fee49c`):** **`53/53` headless (`4 s`, `xUnit.MaxParallelThreads=4`) + `3/3` Live E2E (`16.82 s`, `[REAL_ROBOT_U3_LIVE_E2E_PASS] robots=3 stls=21 max_fk_err_mm=0.000E+000`, `[C02_SIL_U1_DUAL_CLIENT_E2E_PASS] fresh_ticks=164 stale_before_kill=0 fk_samples=164 max_fk_err_mm=0.000E+000 f058_kill_ms=49.38 LEAKED_PROCESSES=0`, `[B25_STUDIO_3PROC_E2E_PASS] f058_kill_ms=36.24 frozen_sha=02f5ef6dcc7c shadow_d9_rows=2 replay_d1=9539 replay_max_skew_ns=0 LEAKED_PROCESSES=0`) = `56/56 PASS`** (`0` skip).
4. **3 Cổng Outsource Isolation Gate 1–4 Trực tiếp trên 3 Root UI + `CROSS_REPO_3UI`:**
   - Root KUKA (`verify_kuka_isolation_gate.ps1`): **`ALL 4 OUTSOURCE ISOLATION GATES PASSED`** (`4/4` v0.1.2 SHA-256, `0W/0E`, `1009/1009` [`34 s`] + `--sta-smoke` exit 0, `0` leaks, `23/23` Gate 4 [`1 s`]).
   - Root Cobot (`verify_cobot_isolation_gate.ps1`): **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`4/4` v0.1.2 SHA-256, `3/3` builds `0W/0E`, `154/154` [`35 s`] + `--headless-smoke` exit 0, `0` leaks, `COBOT_ISOLATED_PASS`, `40/40` Gate 4 [`6 s`]).
   - Root Studio (`verify_studio_isolation_gate.ps1`, tự đối chiếu 3 root repos `repo-hmi-studio`, `repo-hmi-kuka`, `repo-hmi-cobot`): **`ALL 4 STUDIO OUTSOURCE ISOLATION GATES PASSED`** (`4/4` v0.1.2 SHA-256 đồng nhất 3/3 UI, `3/3` builds `0W/0E`, `53/53` [`4 s`] + `--headless-smoke` exit 0, `0` leaks, **`CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`**, `24/24` Gate 4 [`4 s`]).
5. **Root `./scripts/gate_local.sh --strict` (Git Bash, Windows/MSVC Release, `High` priority):**
   - **`LOCAL_GATE: PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.19 s]`, `repo-core-kernel: 43/43 [31.52 s]`, `repo-hardware: 8/8 [3.31 s]`).
6. **Toàn vẹn Workspace Hậu Hợp nhất:**
   - **`9/9` root code repos `dirty = 0`**: `repo-contracts @ 6be4158c`, `repo-core-kernel @ 96dbb2af`, `repo-hardware @ fb76110e`, `repo-controller-app @ aa5d591d`, `repo-perception-ai @ ac0dc88b`, `repo-hmi @ 0bead549`, `repo-hmi-studio @ a3fee49c`, `repo-hmi-kuka @ 8aa62a08`, `repo-hmi-cobot @ 6215c41a`.
   - `WORKSPACE_LEAKED_PROCS = 0`, `C:` trống **`17.4 GiB`**, `E:` trống **`1.73 GiB`**.

## 4. Giới hạn Bảo lưu & Chặng Kế tiếp
- Giữ nguyên **`PENDING_LINUX_HW`** (chưa có benchmark Linux `PREEMPT_RT` >=60s idle/loaded và `gcovr`/GCC coverage thật), `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` push remote.
- Toàn chuỗi **`REAL-ROBOT-U1..U4`** đã hợp nhất hoàn chỉnh trên `main` ở root (`4/4` repo HMI đồng bộ SDK `v0.1.2`, 3 robot thật 21 STLs + E1 workpiece + 0.000 mm FK parity).
- Ứng viên đợt kế tiếp (chọn 1 khi mở New Thread):
  1. Đóng **`REAL-ROBOT-U1-DEBT-01`** (`#1..#5` trên `repo-controller-app`, nâng cấp seam-tracking/collision swept/scan-to-weld/MoveL jog cho 6R `urdf_ndof`), hoặc
  2. Chạy nghiệm thu tương tác thực tế / Live Desktop 3D Studio SW08 SIL với 3 robot thật + `WeldStudio.exe` (`cypweld`), hoặc
  3. Chạy thực nghiệm Cloud Linux GPU Wave 3 (`V6-U7B` + `V6-U8`) / chuẩn bị Linux `PREEMPT_RT` + `gcovr` đóng `PENDING_LINUX_HW`.
