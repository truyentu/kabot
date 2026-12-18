# Plan: `REAL-ROBOT-U4-SYNC-UI-SDK-012-AND-CONSOLIDATION` (`R2`)

Trạng thái: CONSOLIDATED_ON_MAIN — 4/4 repo HMI đồng bộ SDK v0.1.2 trên root `main` (`repo-hmi @ 0bead549`, `repo-hmi-studio @ a3fee49c`, `repo-hmi-kuka @ 8aa62a08`, `repo-hmi-cobot @ 6215c41a`), Dual Review `2/2 READY` (`49caf2ed` & `f1e86789`), `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS`, `gate_local.sh --strict` PASS `9/9`, `0` push remote, giữ `PENDING_LINUX_HW`
Last updated: 2026-12-11

## 1. Mục tiêu & Quyết định đã khóa
- **Risk Tier:** `R2` (`repo-hmi-kuka` & `repo-hmi-cobot` đồng bộ HMI SDK `v0.1.2` + hợp nhất `--no-ff` đồng bộ cả 3 repo UI vào `main` ở root; `0` sửa 6 sibling repos: `repo-contracts`, `repo-core-kernel`, `repo-hardware`, `repo-controller-app`, `repo-perception-ai`, `repo-hmi`).
- **`D1 = A`:** Thực thi trọn gói 2 pha có chốt chặn cứng: Pha 1 nâng gói + vá F058 + verify + Dual Independent Read-Only Review (`2/2 VERDICT: READY`) + local commit trên 2 nhánh feature KUKA/Cobot; chỉ sang Pha 2 hợp nhất `--no-ff` đồng bộ cả 3 repo UI (`repo-hmi-studio @ b4b792e4` + KUKA U4 + Cobot U4) vào `main` ở root khi Pha 1 đạt `100% PASS` & `2/2 READY`.
- **`D2 = A`:** Bổ sung `_activeRobotNodeIds.Add("robot:base");` tại `repo-hmi-cobot/src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs:179` (`+1 L`, `294 <= 350 L`, `16.45 <= 22.0 KB`, `audit_modularity.py` PASS) + TDD Red → Green bịt kín lỗi F058 sót node `"robot:base"` dưới SDK `0.1.2`.
- **`D3 = B`:** Xóa đích danh các thư mục Isolation Gate lịch sử `C:\Users\brand\AppData\Local\Temp\{kuka,cobot,studio,hmi}_iso_gate_*` trước khi chạy build/gate để giải phóng ổ `C:` (`1.01 GiB` ban đầu); `0` xóa bất kỳ file nào ngoài phạm vi được cấp quyền.

## 2. Worktrees, Nhánh & Files Allowed (`PROD_DIFF <= 55 L` mới trên KUKA + Cobot)
- **Pha 1 Worktrees:**
  - `debug_output/REAL-ROBOT/kuka-u4-wt` (`feat/real-robot-u4-kuka-sdk-012` từ `repo-hmi-kuka main @ 6ae88de2`)
  - `debug_output/REAL-ROBOT/cobot-u4-wt` (`feat/real-robot-u4-cobot-sdk-012` từ `repo-hmi-cobot main @ 0d227276`)
  - `debug_output/REAL-ROBOT/studio-u3-wt` (`feat/real-robot-u3-studio-real-robots @ b4b792e4`, chỉ đọc)
- **Nguồn gói chính thức:** `debug_output/REAL-ROBOT/nupkg_012_main` (4/4 `.0.1.2.nupkg`, khớp `repo-hmi main @ 0bead5494c3c2572539db4e12d1bdaecf5946536`).
- **`repo-hmi-kuka` (`PROD_DIFF <= 25 L`, bảo toàn LF / no-BOM):**
  1. `local-sdk-feed/`: thay thế đích danh 4 `*.0.1.1.nupkg` bằng 4 `*.0.1.2.nupkg` + cập nhật `SDK_FEED_SHA256.txt`.
  2. `src/RobotHmi.Kuka.App/RobotHmi.Kuka.App.csproj` & `tests/RobotHmi.Kuka.Tests/RobotHmi.Kuka.Tests.csproj` (`0.1.1 -> 0.1.2`).
  3. `scripts/verify_kuka_isolation_gate.ps1` (nhãn dòng 31 `v0.1.1 -> v0.1.2`).
  4. `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaCleanCutContractTests.cs` (exact pin `0.1.1 -> 0.1.2` dòng 46–48).
  5. `tests/RobotHmi.Kuka.Tests/Hmi/Bridge/KukaSdk012UpgradeTests.cs` *(mới, Gate 1 zero-core)*.
- **`repo-hmi-cobot` (`PROD_DIFF <= 30 L`, bảo toàn UTF-8 BOM + CRLF cho `.ps1`, CRLF cho `.cs`/`.csproj`):**
  1. `local-sdk-feed/`: thay thế đích danh 4 `*.0.1.1.nupkg` bằng 4 `*.0.1.2.nupkg` + cập nhật `SDK_FEED_SHA256.txt`.
  2. `src/RobotHmi.Cobot.App/RobotHmi.Cobot.App.csproj` & `tests/RobotHmi.Cobot.Tests/RobotHmi.Cobot.Tests.csproj` (`0.1.1 -> 0.1.2`).
  3. `scripts/verify_cobot_isolation_gate.ps1` (nhãn dòng 29 `v0.1.1 -> v0.1.2`).
  4. `src/RobotHmi.Cobot.App/Shell/CobotShellHost.cs` (`_activeRobotNodeIds.Add("robot:base");`).
  5. `tests/RobotHmi.Cobot.Tests/CobotSdk012UpgradeTests.cs` *(mới, `0` sửa 16 file test đóng băng, TDD Red → Green, Gate 1 zero-core)*.
- **Pha 2 Root Consolidation (`merge --no-ff` vào `main` ở root):**
  - `repo-hmi-studio` ← `feat/real-robot-u3-studio-real-robots @ b4b792e4`
  - `repo-hmi-kuka` ← `feat/real-robot-u4-kuka-sdk-012`
  - `repo-hmi-cobot` ← `feat/real-robot-u4-cobot-sdk-012`

## 3. Kiểm chứng Bắt buộc
- **Pha 1:** TDD Red → Green; `audit_modularity.py` `7/7` (`CI-U10`) + `1/1` (`CobotShellHost.cs`) PASS; Release `0W/0E` (`TreatWarningsAsErrors=true`); Full Headless + Live 3-Process E2E PASS (KUKA & Cobot nối daemon root `aa5d591d`/`ac0dc88b`, `LEAKED_PROCESSES=0`); Isolation Gate 1–4 trên `kuka-u4-wt`, `cobot-u4-wt`, và `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` chéo `studio-u3-wt` + `kuka-u4-wt` + `cobot-u4-wt`; `./scripts/gate_local.sh --strict` PASS `9/9`; Dual Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY`; local commit sạch.
- **Pha 2 (trực tiếp trên 3 root UI sau `merge --no-ff`):** `audit_modularity.py` PASS `7/7 + 1/1` & `BASELINE.json` nguyên vẹn; `7/7` Release builds `0W/0E`; Full Headless + Live 3-Process E2E PASS cả 3 root UI (gồm `REAL_ROBOT_U3_LIVE_E2E_PASS` 3 robot / 21 STLs / `0.000E+000 mm` FK parity trên root Studio, `LEAKED_PROCESSES=0`); Isolation Gate 1–4 trên 3 root UI + `CROSS_REPO_3UI=ALL_3_UI_ISOLATED_PASS` trỏ thẳng 3 root repos; `./scripts/gate_local.sh --strict` (`High`) **`LOCAL_GATE: PASS`** (`9/9` checksums, `4/4 + 43/43 + 8/8`); `9/9` root code repos `dirty = 0`, `0` push remote, giữ nguyên `PENDING_LINUX_HW`.
