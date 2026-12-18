# Plan: `KUKA-16X10-3D-U2-CELL-PACKAGE-AND-JOG-RAIL` (`R2`)
Trạng thái: COMPLETED_CONSOLIDATED_MAIN (`2bd188d` + `fa0c9bc` -> merged `79ae9ab`)
Last updated: 2026-12-13

- **Task ID:** `KUKA-16X10-3D-U2-CELL-PACKAGE-AND-JOG-RAIL`
- **Risk Tier:** `R2`
- **Worktree / Branch:** `debug_output/KUKA-16X10-3D/kuka-u2-wt` (`feat/kuka-16x10-u2-cell-and-jog-rail` nối tiếp từ `repo-hmi-kuka main` sau khi hợp nhất Unit 1)
- **Product Diff Budget:** `< 800` lines added+deleted across `src/` (`0` Avalonia per `ADR-012`, `0` NetMQ, `0` duplicated FK/STL math).

## 1. Goal & Scope IN
1. **Màn `Start-up — Cell & Robot Package` (`UI06-CELL-PACKAGE-16X10`):**
   - Xây dựng `CellPackageViewModel` + `CellPackageView` (`515..1147 × 696 px`) hiển thị danh sách thẻ gói robot YAML+STL từ `KukaRobotVisualSyncService` (gồm `kuka_kr10r1420`, `yaskawa_ma2010`, `yaskawa_gp110`, và các gói N-DOF).
   - Hỗ trợ chọn nháp `DRAFT` (cam `#FF7F2C`) tách biệt với `APPLIED` (xanh `#1E7E45` `APPLIED rN`), dải `WriteLockStrip` khi chương trình đang chạy (`!IDLE`) hoặc rớt kết nối, và nút `Refresh` danh mục gói.
   - Đủ 6 softkeys đáy:
     1. `Station E1` (chuyển sang cấu hình trục ngoài `UI06-STATION-R09`)
     2. `STL: ON` / `STL: OFF` (bật/tắt nạp lưới STL trực quan vs hình học khung cơ bản)
     3. `Program KRL` (mở trình soạn thảo/màn chương trình KRL)
     4. `Navigator` (`UI03-NAVIGATOR-R05`)
     5. `3D: ON` / `3D: OFF` (bật/tắt khung 3D Split-Pane `0% GPU Mode`)
     6. `Apply SIM` (gửi `MODEL` -> `SELECT_ROBOT_MODEL` xuống `robotcontroller_daemon`, chỉ commit `APPLIED rN` + nạp YAML/7-STL khi daemon xác nhận `IsOk` & phiên còn `Fresh`, fail-closed giữ nguyên gói cũ nếu daemon từ chối hoặc đang chạy job).
   - Đăng ký route `UI06-CELL-PACKAGE-16X10` qua `HmiRouteCatalog.Resolve` (bảo toàn nguyên vẹn 66 baseline pins trong `ApprovedRoutes.json`) và nối nút Left Rail `⚙ Cell` mở trực tiếp `UI06-CELL-PACKAGE-16X10`.
2. **Cột `RightJogRailView` `92 px` (`92 × 750` dưới nút `COORD 1:1` `92 × 50` trên `TopbarView`):**
   - `TopbarView` slot phải `92 × 50`: nút `COORD 1:1` (`CycleJogFrameCommand` xoay `JOINT` / `WORLD` / `BASE` / `TOOL`).
   - `RightJogRailView` (`92 × 750`):
     - Hàng 0 (`17 px`): đèn trạng thái `1:1 JOG OK` / `LOCKED` — bật **đèn đỏ `CELL LOCK`** (`#A22C23`) khóa cứng mọi nút Jog khi đang mở trang `UI06-CELL-PACKAGE-16X10` (Cell Setup) hoặc khi F058 / mode khác `T1` / thiếu Deadman!
     - 6 ô trục tay máy `J1..J6` (`6 × 100 px`, tự thích ứng hiển thị đơn vị `deg`/`mm` hoặc `—` cho robot `< 6` trục theo `ProjectKuka8DisplayView`), dải ngăn `EXT · EN` (`36 px`, gồm nút giữ/bật Deadman Enable T1 fail-closed), và ô trục ngoài `E1` (`97 px`, khóa `—` khi gói 6 trục không có E1, mở Jog trục thứ 7 khi gói có E1 như 9-DOF Workcell).
     - Nối trực tiếp `JogHoldController` (`JOG_BEGIN` / `JOG_RENEW` / `JOG_STOP`) + Deadman `ENABLE` + F058 (`MouseUp` / `LostMouseCapture` / mất focus / rớt kết nối phát `JOG_STOP` tức thì `<= 250 ms`).

## 2. Verification Gates (`R2`)
1. `dotnet build RobotHmi.Kuka.sln -c Release -p:TreatWarningsAsErrors=true` -> `0W/0E`; `src/` product diff `< 800 L`.
2. `100%` headless xUnit PASS + Live 3-Process E2E (`21 STLs`, `Apply SIM` đổi live `kuka_kr10r1420 -> yaskawa_ma2010 -> yaskawa_gp110` trên daemon thật `0.000 mm` FK parity, `CELL LOCK` khóa Jog, `RightJogRailView` Jog `J1..J6 + E1` & F058 sudden kill `<= 250 ms`, `0` leaked procs).
3. `scripts/verify_kuka_isolation_gate.ps1` -> `4/4 PASS` (`TEMP` trên `E:`).
4. Dual independent read-only review (`brand-spec-reviewer` & `brand-code-reviewer`) -> `2/2 VERDICT: READY`, re-verified after final edit.
5. `./scripts/gate_local.sh --strict` -> `LOCAL_GATE: PASS (9/9)` -> local commit & `--no-ff` merge vào root `repo-hmi-kuka main`.
