# Checkpoint — `CI-U1` Cobot PolyScope X 4-Zone Shell & Touch Numeric Keypad

- **Task ID:** `CI-U1` (`INSPIRE-COBOT-HMI-V1` · `R2`)
- **Trạng thái:** `DONE_LOCAL_COMMIT_PENDING_GOLDEN_GATE` (chưa push remote, chưa merge vào `main`; dừng tại **Golden Screen Human Gate** theo `inspire-implement` trước khi mở `CI-U2`)
- **Last updated:** 2026-12-04
- **Repo / Worktree / Branch:**
  - Repo: `repo-hmi-cobot` (`main` giữ nguyên tại `f1d363b78a29f7d6735c657d8bbb63241eff1755`, `dirty=0`)
  - Worktree: `debug_output/INSPIRE-COBOT-HMI-V1/ci-u1-shell-wt`
  - Branch: `inspire/ci-u1-polyscope-shell`
  - Local commit: **`1824e926d2be8c0e01c43f0fb0f01dfbf5647230`** (parent: `f1d363b78a29f7d6735c657d8bbb63241eff1755`, worktree `dirty=0`)

## 1. Hồ sơ thiết kế đóng băng (`APPROVED_FROZEN`)
- `docs/inspire/cobot-hmi/APPROVALS.md` & `docs/inspire/cobot-hmi/BASELINE.json`: chuyển từ `DRAFT_PENDING_APPROVAL` → `APPROVED_FROZEN` (`approved_by: Brand (Project Owner)`, `approved_utc: 2026-12-04T03:49:31Z`, `BASELINE.json` `bytes=38669`, `sha256=c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`).
- Toàn bộ 7 file đặc tả được niêm phong trong `BASELINE.json` (gồm `DISCREPANCY_LEDGER_COBOT_HMI.md` `sha256=a36c724cc...`) được bảo toàn nguyên vẹn; theo dõi hậu kiểm thực thi ghi tại `debug_output/INSPIRE-COBOT-HMI-V1/LIVE_DISCREPANCY_LEDGER_COBOT_HMI.md`.

## 2. Phạm vi & Thay đổi sản phẩm (`EXACT_PROD_DIFF_SRC = 788 <= 800`)
- `src/RobotHmi.Cobot.App/DesignSystem/PolyScopeXTokens.cs` (`+87/-0`, `5.91 KB`, `avg=68.6`, `gt240=0`): bảng màu, kích thước 4 vùng PolyScope X, vector icons (`IconMenu..IconLock`), factory pill/button/launcher tile (`wrap: true`, `AutomationProperties.SetName`), `0` phụ thuộc Shell/Bridge/Features.
- `src/RobotHmi.Cobot.App/DesignSystem/TouchNumericKeypadDialog.cs` (`+157/-0`, `9.68 KB`, `avg=62.1`, `gt240=0`): bàn phím số cảm ứng `UP-11` (`>= 52×52 px` mọi nút kể cả `X`, `InputMethod.SetIsInputMethodEnabled=false`, `RoutingStrategies.Tunnel`, `MaxLength=32`, chuẩn hóa `-0.0 -> +0.0`, bảo toàn `0.##########` / `G8`, sanitize control char `U+XXXX`, chặn dấu `,`, chữ/IME/Unicode/NaN/Infinity/vượt biên).
- `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (`+177/-0`, `14.19 KB`, `avg=80.9`, `gt240=0`): thanh F058 `44 px` (fail-closed `ACK Fault` khóa khi `!connected || !IoState.Configured || EstopActive || DriveFaultPinActive || ESTOP_ACTIVE`, Mode/Role/sticky `[SIM]`/`[HW — CiA-402]`/`[DISCONNECTED]`), Header trắng `52 px` (`48 px` hit targets, `Wave8SupervisionFormatter.FormatRtBadge`, tên chương trình thật / `"Program: — (Offline)"`, `ComputeSafetyChecksumHex` 8-hex có `Configured && ActiveJoints > 0` + `PayloadRevision` + `Cia402Armed` + `zoneRevision`), Hamburger Menu `M2-06` (`52 px` items, mặc định Tiếng Việt `VI/EN`, khóa đơn vị `ADR-009`, REP/PUB endpoint boxes, Reconnect, About SDK/Schema, separator + nút đỏ Safe Disconnect), và Dark Navy Footer `60 px` phân biệt rõ `Stale (>250 ms)` vs `Disconnected`.
- `src/RobotHmi.Cobot.App/Shell/PolyScopeXNavRails.cs` (`+193/-0`, `13.90 KB`, `avg=72.7`, `gt240=0`): Left Main Nav (`Application / Program / 3D / Operator`, `64×68 px`, icon ổ khóa `IconLock` + tooltip `ADR-010`, badge lỗi hổ phách), Right Multitask Rail (`Mode / Move / Structure / Logbook / Diagnostics`, `64×64 px`, badge đỏ logbook, split-screen `42%` `380..560 px`, mutate `ActiveSidebarTab` trước `MoveSidebarDeactivating` chống đệ quy tái nhập, kiểm `Enum.IsDefined`).
- `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (`+91/-83`, `294 <= 300` dòng, `16.31 <= 18.0 KB`, `avg=55.8`, `gt240=0`): ghép 4 vùng responsive `1280×800` & `1920×1080`, nối toàn bộ sự kiện Header/Nav (`TryAckSafetyFault` kèm `{"operator_confirmed": true}`, `TryReconnectDaemon`, `OpenSafetyOverview`, `RequestSafeDisconnect` đọc `wasJog` trước cắt deadman + chống gọi kép `NotifyDisconnect`, `ApplyMainTab(Program)` khôi phục `PolyScopePanel`, chặn `Operator` mở `cobot/skill-program` từ tile), bảo toàn `100%` public API & 40 test B25 cũ.
- `tests/RobotHmi.Cobot.Tests/CobotPolyScopeShellAndKeypadTests.cs` (`+500/-0`, `0` sửa 5 file test cũ): `G-POS-01` (`1280×800` & `1920×1080` non-overlap + live `daemon -> Dispatcher -> UI`), hồi quy `Blocker1`/`Major1`/`Major2`/`Major4`, sticky `[HW — CiA-402]`, `G-NEG-06` + `10,500` fuzz inputs.

## 3. Bằng chứng Kiểm chứng Hậu Sửa Cuối (`100% PASS`)
1. **Modularity & Diff Ceiling:** `STAGED_PROD_DIFF_SRC = 788 <= 800`; `audit_modularity.py` = **`PASS`** (`0 fail, 0 warn, 0 legacy_debt`, `gt240 = 0` trên cả 5 file).
2. **Builds (`-c Release -p:TreatWarningsAsErrors=true`):** `net8.0` **`0W/0E`**, `win-x64` **`0W/0E`**, `linux-x64` **`0W/0E`**.
3. **Tests:** `dotnet test -c Release --no-build --filter "FullyQualifiedName!~LiveThreeProcessE2e"` = **`48/48` PASS** (`40` test B25 cũ nguyên vẹn + `8` test `CI-U1` mới, gồm `10,500` fuzz inputs).
4. **Cobot Outsource Isolation Gate 1–4 (`pwsh scripts/verify_cobot_isolation_gate.ps1`):** **`ALL 4 COBOT OUTSOURCE ISOLATION GATES PASSED`** (`PRECHECK` 4/4 `.nupkg` SHA-256, `Gate 1` `%TEMP%` `48/48` PASS + `win-x64`/`linux-x64`, `Gate 2` `0` PDB / `0` P/Invoke / `0` unsafe / `0` WPF / `0` NetMQ / `0` MockServer trong App, `Gate 3` `COBOT_ISOLATED_PASS`, `Gate 4` `40/40` Anti-Fake Telemetry PASS).
5. **Workspace Strict Gate (`./scripts/gate_local.sh --strict`):** **`LOCAL_GATE: PASS`** (`9/9` protected checksums, `repo-contracts` `2/2` + `repo-core-kernel` `35/35` + `repo-hardware` `4/4` CTest PASS).
6. **Live Desktop Visual QA (`RobotHmi.Cobot.exe` `win-x64`):**
   - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u1/live_01_final_1280x800.png` (`1282×832`)
   - `debug_output/INSPIRE-COBOT-HMI-V1/live_qa_ci_u1/live_02_final_1920x1080.png` (`1906×1073`)
   - Mở xem trực tiếp bằng `read_file`: bố cục 4 vùng rõ ràng, tiêu đề Tiếng Việt, `Program: — (Offline)`, `UNKNOWN · — DOF`, `RT: UNKNOWN`, `---- / ----`, icon ổ khóa + badge `1` trên `Program` không chồng lấp, `0` cắt chữ trên cả 6 Launcher tiles, thoát tiến trình sạch (`verified: true`).
7. **Dual Independent Read-Only Review (Round 2 trên mã nguồn cuối):**
   - `brand-spec-reviewer` (`6c921ce1-4751-4f89-bd2a-c9a1baebad00`): **`VERDICT: READY`** (`0 BLOCKER | 0 MAJOR | 2 MINOR` phi-chặn).
   - `brand-code-reviewer` (`4b383fb1-93b3-4f62-a00e-a1eb0b84faab`): **`VERDICT: READY`** (`0 BLOCKER | 0 MAJOR | 2 MINOR` phi-chặn — ghi tại `DEBT.md` `CI-U1-DEBT-01`).
8. **Tính toàn vẹn toàn workspace:** 9/9 sibling code repos sạch `dirty=0` và giữ nguyên HEAD (`repo-contracts 80cc42a4`, `repo-core-kernel fb14ba0e`, `repo-hardware 00080f74`, `repo-perception-ai 18544f2d`, `repo-controller-app 1ca1671e`, `repo-hmi 0ea5600b`, `repo-hmi-kuka 545c8efe`, `repo-hmi-cobot main f1d363b7`, `repo-hmi-studio 671b7878`); `repo-docs` giữ nguyên 5 file dirty sẵn có; `9/9` file niêm phong nguyên vẹn; `0` xóa file.

## 4. Giới hạn & Cổng chờ tiếp theo
- Giữ nguyên `PENDING_LINUX_HW` (chưa chứng nhận Linux `PREEMPT_RT` / GCC `gcovr` coverage).
- **Cổng chờ:** **Golden Screen Human Gate (`CI-U1`)** — người dùng xem 2 ảnh chụp thật `live_01_final_1280x800.png` và `live_02_final_1920x1080.png` trước khi phê duyệt Scope Fence `CI-U2` (Footer Robot State, Power/Homing, Play/Pause/Step/Stop, Speed Override, Mode/Role Auth Drawer — `M1-05..M1-09`).
