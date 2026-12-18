# Kế hoạch Triển khai `CI-U1` — Cobot PolyScope X 4-Zone Shell & Touch Numeric Keypad
Trạng thái: DONE_LOCAL_COMMIT_PENDING_GOLDEN_GATE (`1824e926` trên `inspire/ci-u1-polyscope-shell`)
Last updated: 2026-12-04

## 1. Ngữ cảnh & Phạm vi đã duyệt (`INSPIRE-COBOT-HMI-V1` · `R2`)
- **Baseline khóa:** `docs/inspire/cobot-hmi/APPROVALS.md` & `BASELINE.json` (`status: APPROVED_FROZEN`, `sha256: c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2`).
- **Repo / Worktree đích:** `repo-hmi-cobot` từ `main @ f1d363b78a29f7d6735c657d8bbb63241eff1755` → worktree `debug_output/INSPIRE-COBOT-HMI-V1/ci-u1-shell-wt`, nhánh `inspire/ci-u1-polyscope-shell`.
- **ID mục tiêu:** `M1-01`, `M1-02`, `M1-03`, `M1-04`, `M2-06`, `UP-11` (`M3-08` Touch Numeric Keypad lõi).
- **Trần bắt buộc:** `PROD_DIFF <= 800` dòng trên `src/`; mỗi UI file mới/sửa `<= 300` dòng, `<= 18 KB`, `avg_chars_per_line <= 120` (`audit_modularity.py`); `0` NetMQ / WPF / P/Invoke / `unsafe` / MockServer trong `*.App`.

## 2. Files Allowed (`5` product files + `1` test file mới)
1. `src/RobotHmi.Cobot.App/DesignSystem/PolyScopeXTokens.cs` (mới): bảng màu, kích thước 4 vùng, hit-target `>= 44/48/56 px`, factory pill/card.
2. `src/RobotHmi.Cobot.App/DesignSystem/TouchNumericKeypadDialog.cs` (mới): bàn phím số cảm ứng `UP-11` chống IME tiếng Việt, từ chối dấu `,`, chặn `NaN`/`Infinity` và biên `[min, max]`, `Esc` hủy.
3. `src/RobotHmi.Cobot.App/Shell/PolyScopeXHeaderBar.cs` (mới): dải F058 `44 px` (`ACK Fault >= 44 px`, Mode/Role/Backend sticky badge) + Header trắng `48 px` (Hamburger `M2-06` Settings/Reconnect/Safe Disconnect, DOF pill, Program name, RT badge `[SIM-WIN / PENDING_LINUX_HW]`, Checksum `4×2 hex`).
4. `src/RobotHmi.Cobot.App/Shell/PolyScopeXNavRails.cs` (mới): Left Main Nav 4 tab (`Application / Program / 3D / Operator`, `64×68 px`, badge lỗi hổ phách, khóa `ADR-010`) + Right Multitask Rail 5 mục (`Mode / Move / Structure / Logbook / Diagnostics`, `64×64 px`, split-screen `42%` `380..560 px`, cắt Deadman khi đóng/đổi sidebar).
5. `src/RobotHmi.Cobot.App/Shell/OmniCoreMainWindow.cs` (cập nhật): ghép 4 vùng responsive `1280×800` / `1920×1080`, bảo toàn `100%` public API & 40 test B25 cũ (`LauncherButtons` 6 tile `>= 56×56 px`, `ApplySafetyBannerCore`, `_uiBannerSeq`/`_uiTelemetrySeq`, `OnClosed` cleanup).
6. `tests/RobotHmi.Cobot.Tests/CobotPolyScopeShellAndKeypadTests.cs` (mới): `G-POS-01`, `G-NEG-06` (`>= 10,500` fuzz inputs cho Keypad), kiểm bố cục `1280×800` & `1920×1080`, khóa `ADR-010` & Safe Disconnect.

## 3. Kiểm chứng bắt buộc trước local commit
- `dotnet build -c Release -p:TreatWarningsAsErrors=true` (`net8.0`, `win-x64`, `linux-x64`: `0W/0E`).
- `dotnet test -c Release`: `40/40` test cũ + toàn bộ test mới PASS `100%`.
- `audit_modularity.py`: `0 FAIL` trên toàn bộ file mới/sửa.
- `scripts/verify_cobot_isolation_gate.ps1`: `COBOT_ISOLATED_PASS` (Gate 1–4).
- `./scripts/gate_local.sh --strict`: `LOCAL_GATE: PASS` (`9/9` checksums, `100%` CTest).
- Live Visual QA trên `RobotHmi.Cobot.exe` (`desktop_screenshot` + `read_file` tại `1280×800` & `1920×1080`) + cập nhật `DISCREPANCY_LEDGER_COBOT_HMI.md`.
- Dual Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`): `VERDICT: READY` (`0 BLOCKER / 0 MAJOR`).
- Dừng tại **Golden Screen Human Gate** sau local commit trên `inspire/ci-u1-polyscope-shell`.
