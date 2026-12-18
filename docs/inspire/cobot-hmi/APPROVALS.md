# Hồ Sơ Phê Duyệt Thiết Kế UI/UX — Cobot HMI (`repo-hmi-cobot`)

> **TRẠNG THÁI:** **`APPROVED_FROZEN`** — Đã được Chủ đầu tư (Brand) phê duyệt chính thức **`APPROVE ALL`** (Khối A/B/C/D) ngày `2026-12-04T03:49:31Z`; khóa bất biến hồ sơ thiết kế và mở quyền triển khai Unit `CI-U1` trên nhánh/worktree cô lập của `repo-hmi-cobot`.
>
> - **Dossier ID:** `INSPIRE-COBOT-HMI-V1`
> - **Ứng dụng mục tiêu:** `repo-hmi-cobot` (Avalonia `.NET 8`, `RobotHmi.*` SDK v`0.1.0`, `ipc/1.1`)
> - **Commit quan sát ban đầu (Read-Only):** `repo-hmi-cobot @ f1d363b78a29f7d6735c657d8bbb63241eff1755`, `repo-hmi-kuka @ 545c8efe`
> - **Độ phân giải mục tiêu:** `1280×800` (Teach Pendant) và `1920×1080` (Operator Panel)
> - **Chuẩn thị giác chính:** `R04` — *UR PolyScope X Software Handbook (SW 10.15, 404 pp, 13 chương, 174 mục TOC)*
> - **3 Đối thủ đối chiếu có bằng chứng thật:** `R01`/`R02` ABB OmniCore FlexPendant + Wizard, `R03`/`R05`/`R06` UR PolyScope 5 + UR5e/UR10e, và `repo-hmi-kuka` (KUKA smartHMI/KRL)
> - **Bằng chứng hình ảnh đã mở xem trực tiếp (`read_file`):** **`79`** trang tài liệu gốc (`56` R04 + `12` R01 + `2` R02 + `9` R03 trong `_renders/r*`) + **`12`** ảnh render thực của `prototype/index.html` qua Edge headless (`1280×800` mở/đóng split-screen + `STALE`/`DISCONNECTED` & `1920×1080`)

---

## 1. Tóm Tắt Phạm Vi Kín 100% (`0` Bỏ Sót Im Lặng)

| Chỉ tiêu | Giá trị | Tài liệu nguồn |
|---|---:|---|
| Tổng chương `R04` đã quét kín | **`13 / 13`** | [02_ZERO_OMISSION_DISPOSITION_MATRIX.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/02_ZERO_OMISSION_DISPOSITION_MATRIX.md) |
| Tổng mục lục (TOC) `R04` đã phân loại kín | **`174 / 174`** (`0` bỏ sót) | [02_ZERO_OMISSION_DISPOSITION_MATRIX.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/02_ZERO_OMISSION_DISPOSITION_MATRIX.md) |
| Tổng ID chức năng vào phạm vi (`M1`..`M8`) | **`54` ID** (`5 ADOPT` + `36 UPGRADE` + `13 ADAPT_INTENTIONAL`) | [03_FUNCTION_BEHAVIOR_SHEETS.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/03_FUNCTION_BEHAVIOR_SHEETS.md) |
| Phiếu Hành Vi 6 Mặt hoàn chỉnh | **`54 / 54`** (đủ 6 mặt/ID, `0` thiếu) | [03_FUNCTION_BEHAVIOR_SHEETS.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/03_FUNCTION_BEHAVIOR_SHEETS.md) |
| Mục nâng cấp tường minh vượt chuẩn chính | **`12` (`UP-01..UP-12`)** | [01_BENCHMARK_UPGRADE_BEYOND_COPY.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/01_BENCHMARK_UPGRADE_BEYOND_COPY.md) |
| Mục hoãn do thiếu Backend RPC / Safety Gate | **`16` (`GAP-01..GAP-16`)** — **`0` nút rỗng/stub** | [02_ZERO_OMISSION_DISPOSITION_MATRIX.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/02_ZERO_OMISSION_DISPOSITION_MATRIX.md) |
| Mục loại trừ ngoài phạm vi (độc quyền UR / OS) | **`14` (`EXC-01..EXC-14`)** | [02_ZERO_OMISSION_DISPOSITION_MATRIX.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/02_ZERO_OMISSION_DISPOSITION_MATRIX.md) |
| Bộ kiểm định hậu kiểm đã tạo sẵn | `54` dòng `PENDING` Ledger + `24` Golden Tests (`12` Pos + `12` Neg/Safety) | [DISCREPANCY_LEDGER_COBOT_HMI.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/DISCREPANCY_LEDGER_COBOT_HMI.md), [GOLDEN_COBOT_HMI_BENCHMARKS.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/GOLDEN_COBOT_HMI_BENCHMARKS.md) |
| Lộ trình chia Unit triển khai Avalonia | **`10` Unit (`CI-U1..CI-U10`)**, mỗi unit `<= 800` dòng diff | [04_IMPLEMENTATION_UNIT_SLICING.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/04_IMPLEMENTATION_UNIT_SLICING.md) |

---

## 2. Danh Mục Quyết Định Cần Người Dùng Phê Duyệt

### 2.1 Quyết định A — 12 Nâng Cấp Vượt Chuẩn Chính (`UP-01..UP-12`)
Chi tiết phân tích đối thủ nằm tại [01_BENCHMARK_UPGRADE_BEYOND_COPY.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/01_BENCHMARK_UPGRADE_BEYOND_COPY.md).

| Mã | Tên nâng cấp | Đối thủ vượt trội | Mục tiêu `M1..M8` | Quyết định |
|---|---|---|---|---|
| `UP-01` | Dải F058 Safety Banner toàn chiều rộng (`<= 250 ms` fail-closed) + huy hiệu trung thực `[SIM]` / `[HW — CiA-402]` | KUKA smartHMI + ABB OmniCore | `M1-01, M1-02, M1-09` | `[x] Approve` |
| `UP-02` | Hỗ trợ động **`3..11` DOF hỗn hợp `deg` (REV) / `mm` (LIN)** theo `ADR-009` + bộ chọn `Mechanical Unit` | ABB OmniCore + KUKA smartHMI | `M4-02, M5-03, M5-05, M7-03` | `[x] Approve` |
| `UP-03` | Ngăn kéo hợp nhất QuickSet `Mode / Role / Power` + cấu hình bắt tay `AUT_EXT` PLC qua `CONFIGURE_AUT_EXT_CELL` (khóa cứng `MANUAL_T2` & ghi rõ `SET_OPERATION_MODE("EXT")` theo `B24-DEBT-01`) | ABB OmniCore + KUKA smartHMI | `M1-04, M1-08, M6-04` | `[x] Approve` |
| `UP-04` | Thanh giữ Touch Deadman 3 vị trí (`>= 68 px`, nhịp `100 ms`, `< 50 ms JOG_STOP`, hủy khi trượt ngón/mất focus) + mũi tên TCP tịnh tiến Base-frame kiểu PolyScope 5 + `Increment Step` (xoay `RX/RY/RZ` hoãn tại `GAP-16`) | ABB OmniCore + UR PolyScope 5 | `M5-01, M5-02` | `[x] Approve` |
| `UP-05` | Chạy từng bước công nghiệp (`#MSTEP`/`#ISTEP`), cưỡng chế `BCO`, chế độ `Dry-Run (Arc Off)` & lùi vết an toàn `#BSTEP` | KUKA smartHMI + ABB OmniCore | `M1-06, M3-09, M3-10` | `[x] Approve` |
| `UP-06` | Huy hiệu trực tiếp `Active TCP / Frame / Payload` trên 3D + dựng `<= 8` OBB / `<= 8` Axis Zones + Wizard hiệu chuẩn 4 điểm / Base / Positioner | ABB OmniCore + KUKA smartHMI | `M4-02, M4-03, M4-04, M4-06, M5-05, M7-02` | `[x] Approve` |
| `UP-07` | Bảng I/O 64 kênh có tìm kiếm & lọc chip (`DI/DO/HI/SPS`) + khóa chống xung đột chân thuộc `SPS.SUB` | ABB OmniCore + KUKA smartHMI | `M6-01, M6-03` | `[x] Approve` |
| `UP-08` | Logbook cấu trúc `6×3` (`6 LogbookMessageType × 3 LogbookUserClass`, mask `0x3FFFF`) bảo vệ bất khả xóa `SafetyProtected` (bỏ nút `Clear All` phá hủy) + Diagnostics (`Caller Stack`, `Interrupts`, `RT Badge`) | KUKA smartHMI + ABB OmniCore | `M1-04, M7-04, M7-05` | `[x] Approve` |
| `UP-09` | Màn hình `Operator Screen` theo `ADR-010` (chỉ chạy `APPROVED_FROZEN`, hiển thị 8 cổng `G1..G8` & `AllowedPoseEnvelope`) + giải khóa `Bead Reject Latch` 2 bước (`T1 Expert`) | ABB OmniCore + `ADR-010` | `M1-03, M8-01, M8-02` | `[x] Approve` |
| `UP-10` | Nâng cấp 3 gói `ITechPack` thành ứng dụng & hộp lệnh hạng nhất (`Weld Assistant 1..99`, `Machine Tending E7 Arc-Off`, `Vision 6D & Bead QA`) | UR PolyScope X + KUKA Welding | `M2-01, M2-03, M3-04, M3-07, M8-03, M8-04, M8-05` | `[x] Approve` |
| `UP-11` | Bàn phím số cảm ứng công nghiệp khóa lỗi bộ gõ IME tiếng Việt, từ chối dấu phẩy thập phân `,` và chặn `NaN`/`Infinity` | UR PolyScope X + Industrial Safety | `M3-08` (dùng chung toàn app) | `[x] Approve` |
| `UP-12` | Đồng bộ hai chiều qua `SourceSpan.node_id` giữa `Program Tree ↔ 3D Viewport ↔ Inspector ↔ Logbook` (tôn trọng khóa `ADR-010`) | UR PolyScope X + KUKA smartHMI | `M3-02, M4-01, M7-04` | `[x] Approve` |

### 2.2 Quyết định B — 13 Mục Điều Chỉnh Có Chủ Đích (`ADAPT_INTENTIONAL`)

| ID | Tính năng điều chỉnh | Lý do kiến trúc / an toàn | Quyết định |
|---|---|---|---|
| `M1-05` | Footer Robot State, Power/Homing & `CiA-402` Popover | Ánh xạ tới `STEP_CIA402_DRIVE_STATE` & `START_HOMING` thay vì chuỗi khởi động độc quyền tủ UR. | `[x] Approve` |
| `M1-07` | Footer Speed Override (`0–100%`) & T1 Speed Cap Indicator | Gắn trực tiếp giới hạn `<= 250 mm/s` T1 và cảnh báo `MANUAL_T2` bị khóa (`B24-DEBT-01`). | `[x] Approve` |
| `M2-04` | Robot Model & Morphology Selector (`3..11` DOF) | Phục vụ đa hình thái robot theo `ADR-009` qua `SELECT_ROBOT_MODEL` (UR chỉ có 1 họ 6R). | `[x] Approve` |
| `M2-05` | Controller Backup & Atomic Restore | Dùng `CREATE/RESTORE_CONTROLLER_BACKUP` có kiểm SHA-256 thay cho USB Disk Utility UR. | `[x] Approve` |
| `M2-06` | Hamburger Menu: General Settings, Reconnect & Safe Disconnect | Bỏ quản trị OS Linux, tập trung endpoint IPC `REP/PUB` và Safe Disconnect hút cạn `JOG_STOP`. | `[x] Approve` |
| `M3-01` | Program Structure Sidebar (`Main Program`, `ISR Subroutines`, Metadata) | Phản ánh đúng cây `skill-flow/1.0` + `InterruptTable` thay cho UR `Before Start` / `Modules` đa file. | `[x] Approve` |
| `M3-06` | Logic & I/O Command Nodes (`Wait / SetOut / If / WhileBounded`) | Giới hạn đúng các node `SkillFlowFrontendCompiler.cpp` hỗ trợ (`WhileBounded` chống treo vòng lặp; `Else If` biểu diễn bằng `if` lồng nhau). | `[x] Approve` |
| `M4-05` | End Effectors: Payload, CoG, Inertia & Payload Gate Status | Dùng `CONFIGURE_TOOL_PAYLOAD` + hiển thị `PayloadVerified` (không stub cân tự động `GAP-14`). | `[x] Approve` |
| `M5-04` | TCP Pose Readout & Relative Translation Step (`dX/dY/dZ <= 100 mm`) | `JOG_CARTESIAN` chỉ nhận bước tịnh tiến tương đối Base-frame (`dx_mm, dy_mm, dz_mm`) và SDK chưa có client-side IK; đọc chỉ-xem 6D thực tế + bước tịnh tiến tương đối, hoãn đích 6D tuyệt đối `Move Here` sang `GAP-16`. | `[x] Approve` |
| `M5-06` | Waypoint Recording & Teach-to-Tree Quick Capture | Thay thế Smart Skills Freedrive (`GAP-07`) bằng ghi điểm trực tiếp từ telemetry tươi `ConnectedFresh`. | `[x] Approve` |
| `M6-02` | Safety Configurable I/O & Cell Interlock Status Panel | Thẻ vàng **100% chỉ đọc** (khóa hoàn toàn lệnh ghi theo `CLAUDE.md` rule 2 & `abi_rt_v1.h`). | `[x] Approve` |
| `M7-01` | Safety Application Lock/Unlock Gate, Overview & Read-Only Kernel Limits | Hiển thị chỉ đọc giới hạn `SafetyConfig`; chỉ mở khóa ghi cho `CONFIGURE_WORKSPACE_ZONES` (chặn tuyệt đối `OVERRIDE_SAFETY`). | `[x] Approve` |
| `M8-06` | Studio Handoff Compatibility (`skill-flow/1.0` & Frozen Templates Read-Only) | Bảo vệ ranh giới `ADR-007` (`0` cross-ref Studio) và `ADR-010` (chỉ Studio được quyền Freeze/Canary). | `[x] Approve` |

### 2.3 Quyết định C — 16 Mục Hoãn (`DEFER (CONTRACT_GAP)`) & 14 Mục Loại Trừ (`EXCLUDE`)
- **Hoãn (`GAP-01..GAP-16`, `0` nút rỗng):** `GAP-01` (`MANUAL_T2` & `SET_OPERATION_MODE("EXT")` `B24-DEBT-01`), `GAP-02` (Freedrive/Backdrive `F038/F039`), `GAP-03` (Force Mode/Compliance `F038/F039`), `GAP-04` (Analog I/O & Tool I/O Voltage), `GAP-05` (Modbus/PROFINET/EtherNetIP/PROFIsafe), `GAP-06` (Runtime override Force/Power/Momentum/Stopping/Cones — bị `IpcDispatcher.cpp:58` chặn), `GAP-07` (Smart Skills contact), `GAP-08` (`Switch`/`Case` `B21-DEBT-01`), `GAP-09` (URScript/Thread/Timer/Comment/Expression/Assignment/Folder/Popup/Before Start/Program Modules/Logic Program/Logbook History Archive), `GAP-10` (Grids/OptiMove), `GAP-11` (`Direction/MoveUntil` & đổi TCP/Payload nội tuyến), `GAP-12` (Mounting tilt/Sidebar customization), `GAP-13` (Startup Program auto-boot), `GAP-14` (Payload auto-estimation bằng dòng động cơ), `GAP-15` (Đổi mật khẩu salted persistent `B21-DEBT-01`), `GAP-16` (Cartesian Orientation Jog `RX/RY/RZ`, Jog theo Feature/Tool/Custom Frame, đích tuyệt đối 6D `Move Here` & Client-side IK Ghost Preview — do `JOG_CARTESIAN` chỉ nhận `dx_mm, dy_mm, dz_mm` Base-frame).
- **Loại trừ (`EXC-01..EXC-14`):** Tài liệu pháp lý/giới thiệu UR, UR Disk Utility USB OS installer, kích hoạt bản quyền myUR/License Server, cấu hình NIC Linux/SSH/Firewall/Certificates, Export URScript, myUR Cloud Connect, đấu nối điện tủ UR, UR HTTP REST API, USB Firmware update, ABB Wizard Blockly & Screwdriving template.
- **Quyết định:** `[x] Approve Zero-Stub Deferral (GAP-01..16) & Exclusions (EXC-01..14)`

### 2.4 Quyết định D — Interactive Prototype & Lộ Trình Triển Khai 10 Unit (`<= 800` dòng/unit)
- **Mở thử trực tiếp trên trình duyệt (100% offline):** [prototype/index.html](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/prototype/index.html)
- **Ảnh render đã kiểm chứng trực quan (`12/12` ảnh):**
  - [cap_default_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_default_1280x800.png) (Program Tree + Inspector + Move Sidebar)
  - [cap_3d_9dof_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_3d_9dof_1280x800.png) (3D Viewport split-screen mở + 9-DOF hỗn hợp `deg`/`mm` + OBB/Seam/Envelope, 0 overlap)
  - [cap_3d_closed_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_3d_closed_1280x800.png) (3D Viewport toàn màn hình đóng split-screen ở `1280×800`, 0 overlap)
  - [cap_app_launcher_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_app_launcher_1280x800.png) (Application 2-Row Launcher — 12 Apps 6×2 gồm `Operator Screen`, 0 Stubs, 16 GAPs Deferred)
  - [cap_operator_adr010_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_operator_adr010_1280x800.png) (Operator Screen `ADR-010` 8-Gate `G1..G8` + Logbook `6×3` đủ `6 LogbookMessageType × 3 LogbookUserClass` + icon đa hình + `0x3FFFF`)
  - [cap_safety_obb_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_safety_obb_1280x800.png) (Safety Application Unlock/Apply + 3D OBB Zones `INSIDE_STOP` + Joint Limits)
  - [cap_disconnected_f058_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_disconnected_f058_1280x800.png) (F058 Fail-Closed `DISCONNECTED`: 3D Cleared, HUD/Frame/TCP/Move/BCO/RT/Mode về `UNKNOWN`/`—` & khóa cứng)
  - [cap_stale_f058_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_stale_f058_1280x800.png) (F058 Fail-Closed `STALE > 250ms`: xóa sạch dữ liệu cũ & khóa Jog/Deadman, giữ đỏ nút `Stop ■`)
  - [cap_io_sps_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_io_sps_1280x800.png) (Communication 64-ch Digital I/O + Yellow Safety I/O + `SPS.SUB` Lock)
  - [cap_weld_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_weld_1280x800.png) (Weld Assistant TechPack `1..99` Catalog + Pinned `ARC STOP`)
  - [cap_keypad_guard_1280x800.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_keypad_guard_1280x800.png) (Touch Numeric Keypad `UP-11` chặn dấu phẩy `,` / IME / `NaN`)
  - [cap_1920x1080.png](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/_renders/prototype_captures/cap_1920x1080.png) (Bố cục `1920×1080` hiển thị đủ 9 trục hỗn hợp đồng thời)
- **Lộ trình triển khai:** `10` Unit (`CI-U1..CI-U10`, mỗi unit `<= 800` dòng diff) tại [04_IMPLEMENTATION_UNIT_SLICING.md](file:///e:/DEV_CONTEXT_PROJECTs/generic_robot_control/docs/inspire/cobot-hmi/04_IMPLEMENTATION_UNIT_SLICING.md).
- **Quyết định:** `[x] Approve Prototype Layout & 10-Unit Slicing Plan (CI-U1..CI-U10)`

---

## 3. Bảng Niêm Phong SHA-256 (Tính Trực Tiếp Từ Tệp Trên Đĩa)

### 3.1 Tài Liệu Tham Chiếu Gốc (`docs/references/hmi-manuals/`)

| Mã | Đường dẫn tương đối | Dung lượng (bytes) | SHA-256 |
|---|---|---:|---|
| `R01` | `docs/references/hmi-manuals/ABB_OmniCore_Operating_Manual_3HAC065036-001.pdf` | `11,129,145` | `23613f0dd7bd775d6632b505b237be5f8028fcb619d468df039450f84c6368ad` |
| `R02` | `docs/references/hmi-manuals/ABB_Wizard_Easy_Programming_3HAC073766-001.pdf` | `2,867,108` | `e6f67f432539a2a4dd762884ce981754b4378dcc8e92b809535f9e532bd6e58a` |
| `R03` | `docs/references/hmi-manuals/UR_PolyScope5_Software_Handbook_SW5_23_en.pdf` | `10,425,833` | `b2d729922cd4e9503502a0217dc17da8812bb69114bc2e3e4559017d9025f9c5` |
| `R04` | `docs/references/hmi-manuals/UR_PolyScopeX_Software_Handbook_en.pdf` | `49,345,211` | `035b83f71c389313e1d3a46ba013f1cbbccf6b67ed8f737ea66a9495e3e77ad9` |
| `R05` | `docs/references/hmi-manuals/UR_PolyScope5_UR5e_User_Manual_en.pdf` | `21,189,293` | `7c0c6004939cfcf4e3ca15742f3d699148e554d1a9fa3efcfb87138d03b5d627` |
| `R06` | `docs/references/hmi-manuals/UR_PolyScope5_UR10e_User_Manual_en.pdf` | `21,523,326` | `fe1e8279557281ac67ffa696af9571bd3ca89045dcfde5fcc4bce623165739bc` |
| `INDEX` | `docs/references/hmi-manuals/SOURCES_INDEX.md` | `10,017` | `c69324a5d40d9e4f9d04e7519b409f0a22a2d6990dd0b40f23f2604411ab2117` |

### 3.2 Hồ Sơ Đặc Tả, Bộ Template Hậu Kiểm & Prototype (`docs/inspire/cobot-hmi/`)

| Tài liệu | Dung lượng (bytes) | SHA-256 |
|---|---:|---|
| `docs/inspire/cobot-hmi/01_BENCHMARK_UPGRADE_BEYOND_COPY.md` | `25,771` | `e127b8b9103d070e2899a6790715555b25aa912db82ff6fadced4e067a4b4c72` |
| `docs/inspire/cobot-hmi/02_ZERO_OMISSION_DISPOSITION_MATRIX.md` | `53,826` | `77717c45c915bb448bc7944317ba653c22da5e166d013d160c548e471f01d9c4` |
| `docs/inspire/cobot-hmi/03_FUNCTION_BEHAVIOR_SHEETS.md` | `112,648` | `9eb50f5292458d1686e6349fde50ccda338bfd322a4ae9174d1c42f0d04accff` |
| `docs/inspire/cobot-hmi/DISCREPANCY_LEDGER_COBOT_HMI.md` | `13,829` | `a36c724cc445485d7ca7abb5130072119356a68bf71706939df795377bddf7b7` |
| `docs/inspire/cobot-hmi/GOLDEN_COBOT_HMI_BENCHMARKS.md` | `13,373` | `691c33977f588f4edee524a1e1030cc3bbb4d741cf5363554a14c4f9c5b093d1` |
| `docs/inspire/cobot-hmi/04_IMPLEMENTATION_UNIT_SLICING.md` | `7,914` | `b39a41ea3ee6953ac4e14305d2ce78c61b26337279578a2880f379ba0dfd89d0` |
| `docs/inspire/cobot-hmi/prototype/index.html` | `157,082` | `fa96a6d1021bb18c6690bbde78a8a1fa36637f0e7f10610f42584097ea60d612` |
| `docs/inspire/cobot-hmi/BASELINE.json` | `38,669` | `c3a4970bf659f5c6b3a8ccef3ba2528af8103f8fb6db6b3918db084f6d4f91a2` |

### 3.3 Ảnh Chụp Kiểm Chứng Prototype Đã Mở Xem Trực Tiếp (`_renders/prototype_captures/`)

| Ảnh kiểm chứng | Dung lượng (bytes) | SHA-256 |
|---|---:|---|
| `cap_default_1280x800.png` | `114,523` | `e4eaf0dd4a8b917d5e3006e2b87a9ebe26a6e1a2ce6584edce7d92d9ed59e5ab` |
| `cap_3d_9dof_1280x800.png` | `262,208` | `850f94f6652cf9d9bd321596774bd6cfb3c58e43ac3ff08e5ae7a141d58505d6` |
| `cap_3d_closed_1280x800.png` | `357,956` | `2437065c94fe826846062b4cde73563439e3f0d370fac707cc345f2b6d24aff8` |
| `cap_app_launcher_1280x800.png` | `56,063` | `2cc9b220c3ce7d333795ff5c6fa767de0518b3ce8aadafe38fd939b587a00324` |
| `cap_operator_adr010_1280x800.png` | `162,234` | `6c76636474ed80f08957ab92101280c366d43181b9327ba34b39f25681714058` |
| `cap_safety_obb_1280x800.png` | `219,370` | `5ca5b9e82d2e56992c852f3157ff2eb2bfe28627bd41aa82c093af4e990d1a9d` |
| `cap_disconnected_f058_1280x800.png` | `133,467` | `323ead3aa5fbc2eac6f30ecf4d266836f9744751839a4d646180503c51e65ac2` |
| `cap_stale_f058_1280x800.png` | `133,066` | `697a9a6c938202e40121bb634634edd2829f62cf407f040fcc2020d0703c2f90` |
| `cap_io_sps_1280x800.png` | `55,082` | `fc9732245ef6289492fb0ab361a43f8de09167910e737d4e97368ec3ba382adf` |
| `cap_weld_1280x800.png` | `48,460` | `95697cbca8f667d42d4c61ef57eda4b9ac0f469543d550213f08ad250ae23945` |
| `cap_keypad_guard_1280x800.png` | `84,161` | `bcb6f4e88e24092f31c1347be0f9fd3db95dff62e9c143f414a219c6f4ddbad9` |
| `cap_1920x1080.png` | `161,964` | `ab8697c8dd5de9820d5edd9bb6afc999e64caf7fde16cfdd64e337a7b4a5223e` |

---

## 4. Khối Ký Duyệt Khóa Baseline (Đã Ký Duyệt & Đóng Băng)

- **Người phê duyệt:** Brand (Project Owner)
- **Ngày phê duyệt (UTC):** `2026-12-04T03:49:31Z`
- **Trạng thái chuyển đổi:** `DRAFT_PENDING_APPROVAL` → **`APPROVED_FROZEN`**
- **Các mục `UP-*` / `ADAPT_INTENTIONAL` được phê duyệt:** **`APPROVE ALL`** — Khối A (`UP-01..UP-12`), Khối B (`13` mục `ADAPT_INTENTIONAL`), Khối C (`GAP-01..GAP-16` & `EXC-01..EXC-14`), Khối D (`prototype/index.html` & `CI-U1..CI-U10`).
- **Phạm vi ủy quyền tiếp theo:** Đã cấp quyền mở Unit **`CI-U1`** trên worktree `debug_output/INSPIRE-COBOT-HMI-V1/ci-u1-shell-wt` (nhánh `inspire/ci-u1-polyscope-shell`, xuất phát từ `repo-hmi-cobot main @ f1d363b78a29f7d6735c657d8bbb63241eff1755`) kèm quyền local commit sau khi đạt đủ Done Criteria và dual read-only review (`READY`). Không push remote, không merge `main`, giữ nguyên 6 ảnh chụp nháp cũ (0 xóa file).
