# 05 — ĐỐI CHIẾU 1-1 CẦU NỐI KUKA SMARTHMI (`IIpcClientService` & `66` ROUTES ↔ `ipc/1.1`)

**Trạng thái:** TARGET_SPEC — Quyết định 5a (Chi tiết hóa cầu nối `repo-hmi-kuka`, liên kết [ADR-007](../../repo-docs/decisions/ADR-007-hmi-sdk-and-three-ui-repos.md) & [ADR-008](../../repo-docs/decisions/ADR-008-hybrid-burst-ir-execution.md))
**Last updated:** 2026-11-29
**Modules liên quan:** `M-HMI`, `M-ADAPT`, `M-APP`, `M-EXEC`, `M-WELD` | **Boundaries:** `C02` (`ipc/1.0` $\rightarrow$ `ipc/1.1`)

---

## 1. [CURRENT] Thống kê Thực chứng Hai Phía Cầu nối

Số liệu kiểm đếm trực tiếp trên mã nguồn hai dự án trước khi thiết kế `GenericDaemonIpcAdapter`:

- **Phía `E:/DEV_CONTEXT_PROJECTs/Robot_controller` (`HEAD = 7ef036f`, chuẩn hóa theo mốc `UI07 B02` `59` active / `76` all baselines):**
  - `IIpcClientService.cs` (`: IDisposable`): khai báo tổng cộng **`125` thành phần** (`114` methods, `1` property `IsConnected`, `10` events).
  - Toàn bộ `20/22` thư mục vận hành sạch của `src/ui/RobotController.UI/Hmi/**` **chỉ gọi trực tiếp `10` thành phần cốt lõi** (thành phần thứ `11` là `GetProgramStateAsync` chỉ nằm trong `EngineeringWorkspaceViewModel.cs` sẽ bị cắt bỏ ở `B24-U1`): `IsConnected` (`43` vị trí), sự kiện PUB/SUB `StatusReceived`, `Dispose()`, `ConnectAsync`, `Disconnect`, `GetStatusAsync`, `GetIoStateAsync`, `SetIoOutputAsync`, `BackwardStepAsync`, và `SendHmiRequestAsync("HMI_SIM", ...)`.
  - `EngineeringIpcAdapter.cs` (`1.005` dòng): chặn cứng **`78` điểm `Block(...)`** (các hàm CNC/G-code/Mach3/UDP cũ) và chuyển tiếp `37` thành phần.
  - Phía C++ cũ (`13` file `RobotController_Hmi*.cpp` gồm cả `HmiWeld` & `HmiTierP3`): xử lý **`136` tiểu lệnh `HMI_SIM` (`op`)** phục vụ trọn vẹn **`66` routes** trong `ApprovedRoutes.json`.
- **Phía `generic_robot_control` (`B19`):**
  - `repo-controller-app` hiện cung cấp **`94` lệnh nghiệp vụ `ipc/1.0`** (+ 1 bẫy âm tính `OVERRIDE_SAFETY`); `repo-perception-ai` cung cấp **`15` lệnh `perception-ipc/0.1`** (trong đó `REGISTER_CANARY_MODEL` đã có ở `PerceptionDaemonHost` nhưng chưa mở qua `FlywheelIpcCoordinator`).

---

## 2. [TARGET] Gỡ 3 Khóa Cứng (Hard-Locks) tại `Hmi/Foundation` trong `repo-hmi-kuka`

Khảo sát dòng lệnh tại `HmiSessionContext.cs:45-47` và `HmiSimRuntimeClient.cs:23-39` cho thấy nếu giữ nguyên 100% hai lớp nền này, phiên kết nối vào `robotcontroller_daemon` sẽ lập tức bị ngắt. Trong `repo-hmi-kuka` (`B24-U2`), thực hiện **bản nâng cấp tối thiểu có kiểm soát** trên 2 file này (giữ nguyên 100% layout XAML của `59` baselines):

| # | Khóa Cứng Hiện tại trong `Hmi/Foundation` | Hệ quả nếu Không Gỡ | Chuẩn hóa Đích trong `repo-hmi-kuka` |
|---|---|---|---|
| 1 | `status.DriverName != "FirmwareSimulator"` (`HmiSessionContext.cs:45`, `HmiSimRuntimeClient.cs:24`) | Từ chối kết nối ngay khi chạy với `SimulatedDrive` hoặc driver servo thật `CiA-402`. | Kiểm `ipc_schema_major == 1` và `backend_kind ∈ {"sim", "cia402_hw"}`; hiển thị trung thực nhãn `[SIM]` hoặc `[HW — CiA-402]` theo quy tắc chống hiển thị giả `F058`. |
| 2 | `sim_mode is not ("T1" or "AUT")` (`HmiSimRuntimeClient.cs:27`) | **Làm sập toàn bộ phiên HMI khi vặn khóa sang `T2` hoặc `AUT_EXT` (`EXT`)!** | Mở tập hợp lệ thành `("T1" or "T2" or "AUT" or "AUT_EXT")`, đồng bộ 1-1 với `CellModeAndAutExtEngine` của Wave 7. |
| 3 | `("joints", 8)` bắt buộc `GetArrayLength() == 8` (`HmiSimRuntimeClient.cs:38`) | Từ chối robot `SCARA 4-DOF`, `6R` không bàn xoay, `Cobot 7R` hoặc buồng `9..11` trục! | Chấp nhận `joints.Length ∈ [3, 11]` kèm `joint_types[3..11]` (`HmiUnits` đổi `rad->deg` & `m->mm`); các màn hình cố định `A1..A6, E1..E2` đọc qua hàm chiếu `ProjectKuka8DisplayView` (ô không cấu hình hiện `"—"`, không bịa số `0.0`). |

---

## 3. [TARGET] Bảng Đối chiếu 1-1 Mười Thành phần Trực tiếp của `IIpcClientService`

Lớp `GenericDaemonIpcAdapter : IIpcClientService` (khoảng `280` dòng, bọc `RobotHmi.Protocol.ZmtpIpcClient` `0`-NuGet) ánh xạ trọn vẹn 10 thành phần SmartHMI thực dùng và từ chối sạch 115 thành phần legacy ngoài phạm vi:

| Thành phần `IIpcClientService` | Tần suất / Vị trí Gọi trong SmartHMI | Ánh xạ Sang `RobotHmi.Protocol` & `robotcontroller_daemon` (`ipc/1.1`) |
|---|---|---|
| `bool IsConnected { get; }` | `43` vị trí trên Shell/ViewModels | `ZmtpIpcClient.IsConnected && !IsTelemetryStale` (tự động hạ `false` khi đứt heartbeat `F058`). |
| `event StatusReceived` | `HmiSessionContext.cs:29,85` | Kênh `SUB` `telemetry/1.1` (`20–50 Hz`) giải mã sang `StatusPayload` kèm `HmiMetadata` (`source_session`, `seq`, `context_revision`). |
| `ConnectAsync(req, sub)` | `HmiSessionContext.cs:41` | Mở cặp socket ZMTP 3.0 `REQ` + `SUB`, kiểm tra bắt tay `GET_STATUS` (`ipc/1.1`), không tự gửi cấu hình ngầm. |
| `Disconnect()` / `Dispose()` | `HmiSessionContext.cs:79,85` | Nếu đang giữ jog/bước lùi thì phát khẩn `JOG_STOP` trước khi đóng socket sạch sẽ. |
| `GetStatusAsync()` | `HmiSessionContext.cs:43` | Gọi `GET_STATUS` + tổng hợp cờ an toàn buồng máy (`CellMode`, `ShieldVerdict`, `PayloadGate`, `CiA402`). |
| `GetIoStateAsync()` | `UI08-IO-R11` (`IoWorkspaceVM`) | Gọi **`GET_DIGITAL_IO_BANK`** (`ipc/1.1` mở rộng từ trạng thái `$IN/$OUT` của `SubmitSupervisorEngine`). |
| `SetIoOutputAsync(idx, val)` | `UI08-IO-R11` (chỉ ở `T1`/`T2`) | Gọi **`SET_DIGITAL_OUTPUT_SAFE`** (từ chối fail-closed nếu đang `AUTO`/`AUT_EXT` hoặc chân `$OUT` thuộc quyền `SPS.SUB`). |
| `BackwardStepAsync(...)` | `ProgramBackwardHoldController` | Gọi **`STEP_BACKWARD_HOLD_LEASE`** (`lease_ms = 250`, `MANUAL_T1 <= 250 mm/s`, `arc_is_off`) trên `BackwardTraceRingBuffer`. |
| `SendHmiRequestAsync("HMI_SIM", p)` | `HmiSimRuntimeClient` & `MessageLogVM` | Bộ định tuyến bảng băm `HmiSimOpTranslator` dịch `120` tiểu lệnh `op` hợp lệ sang lệnh `ipc/1.0`/`1.1` tương ứng theo Mục 4. |
| `115` hàm CNC/G-code/UDP cũ | `0` vị trí trong `20/22` thư mục sạch | Trả `Task.FromException(new NotSupportedException("Blocked outside SmartHMI contract"))` gọn trong 1 helper. |

---

## 4. [TARGET] Đối chiếu Đầy đủ `66` Routes & `136` Tiểu lệnh `HMI_SIM` (`Nhóm A / B / C`)

Toàn bộ `66` routes của `ApprovedRoutes.json` và `136` tiểu lệnh `HMI_SIM` được phân hoạch kín thành 3 nhóm thực thi:

| Cụm Chức năng (`Routes` trong `ApprovedRoutes.json`) | Số Route | Tiểu lệnh `HMI_SIM` | Phân nhóm & Lệnh Đích trên `robotcontroller_daemon` |
|---|---|---|---|
| **1. Topbar, Status Popovers & Jog Khớp/Cartesian/Phối hợp** (`UI01-TOPBAR-R02`, `UI01-STATUS-POPOVERS-R13`, `UI02-*` `4` routes) | `6` | `18` op (`SYNC`, `SET_MODE`, `SET_OVERRIDE`, `JOG_*`) | **Nhóm A (Map trực tiếp `ipc/1.0`):** `GET_STATUS`, `SET_OPERATING_MODE`, `SET_SPEED_OVERRIDE`, `JOG_START`, `JOG_STOP`, `JOG_RTCP_COORDINATED` (`B17`), `SELECT_ROBOT_PACKAGE`. |
| **2. Quản lý File Chương trình & Trình soạn thảo KRL** (`UI03-*` `14` routes: Navigator, New, Duplicate, Archive, Rename, Delete, Inline PTP/LIN) | `14` | `26` op (`PROG_LIST`, `PROG_SAVE`, `TOUCH_UP_*`...) | **Nhóm B1 (Mở rộng `ipc/1.1` ở `B21-U5`):** `PROGRAM_CATALOG_LIST/CREATE/DUPLICATE/RENAME/DELETE/ARCHIVE`, `PROGRAM_SOURCE_GET/SAVE` (CAS `saved_revision` + `source_sha256`), `COMPILE_BURST_PROGRAM`. |
| **3. Thông dịch, Chế độ Chạy & Lùi Đường `#BSTEP`** (`UI04-*` `4` routes + `E05F-BACKWARD-R01`) | `5` | `16` op (`SELECT_BCO`, `BLOCK_SELECT`, `RUN`, `PAUSE`, `RESET`, `BWD_*`) | **Nhóm A + B1/B2 (`B21`):** Đã có `START_JOB`/`PAUSE_JOB`/`STOP_JOB`/`ACK_BACKWARD_WARNING`; bổ sung `SELECT_PROGRAM_BCO`, `BLOCK_SELECT_LINE`, `STEP_MODE_SET` (`#GO/#MSTEP/#ISTEP/#BSTEP`), `STEP_BACKWARD_HOLD_LEASE`, `GET_BACKWARD_TRACE_STATE`. |
| **4. Hệ Tọa độ `Tool`/`Base` & Hiệu chuẩn** (`UI05-*` `6` routes: XYZ 4-pt, ABC World/2-pt, Base 3-pt, Indirect 4-pt) | `6` | `14` op (`TOOL_UPSERT`, `CALIB_TCP_*`, `CALIB_BASE_*`) | **Nhóm A (`100%` đã có ở `B13` & `B16`):** `GET_FRAME_CATALOG`, `UPSERT_TOOL`, `UPSERT_BASE`, `CALIBRATE_TCP_4POINT`, `CALIBRATE_TCP_ORIENTATION_ABC`, `CALIBRATE_BASE_3POINT`, `CALIBRATE_BASE_INDIRECT_4PT`, `CONFIGURE_TOOL_PAYLOAD`. |
| **5. Trục Ngoài `E1/E2`, Gốc Bàn Xoay & Ghép nối RTCP** (`UI06-*` `6` routes: Ext Jog, Station, Root 4-pin, Offset 3-pt, Coupling) | `6` | `12` op (`EXT_ROOT_4PIN`, `EXT_OFFSET_3PT`, `COUPLE_*`) | **Nhóm A (`100%` đã có ở `B14`, `B16`, `B17`):** `CALIBRATE_POSITIONER`, `CALIBRATE_EXTERNAL_ROOT_4PIN`, `OPTIMIZE_RTCP_WELD_JOB`, `JOG_RTCP_COORDINATED`. |
| **6. Hàn Hồ quang Nabot `1..99` Recipes/Weaves & `SPS.SUB`** (`UI07-*` `5` routes: `RECIPE/CONTEXT/PROCESS/INLINE B02` + `SUBMIT-CONFIG`) | `5` | `20` op (`WELD_RECIPE_*`, `WELD_WEAVE_*`, `WELD_SET_DRY_RUN`, `WELD_ACK_INTERRUPT`, `SUBMIT_*`) | **Nhóm A + B3 (`B21-U5`):** `SPS.SUB` map thẳng `CONFIGURE_SUBMIT_TASK`/`CONTROL_SUBMIT_STATE` (`B19`); mở rộng catalog đơn thành mảng `1..99` CAS CRUD `WELD_RECIPE_CATALOG_*`, `WELD_WEAVE_CATALOG_*` (`Type 0/1/2`), `WELD_SET_DRY_RUN`, `WELD_ACK_INTERRUPT`. |
| **7. `Automatic External` (`AUT EXT`)** (`E06-AUTEXT-CONFIG-R01`, `E06-AUTEXT-MONITOR-R01`) | `2` | `6` op (`AUTEXT_GET/SET`, `CONFIG_SIM_STEP`) | **Nhóm A + C:** Cấu hình/PLC thật map thẳng `CONFIGURE_AUT_EXT_CELL` & `STEP_AUT_EXT_PLC_IO` (`B18`); riêng sơ đồ xung thử nghiệm `CONFIG_SIM` chạy cô lập tại UI (`motion_dispatched = FALSE`). |
| **8. Vùng Cấm `Workspace`, Chẩn đoán, Logbook, Stack/ISR, User & Backup** (`UI08-*` `10` routes) | `10` | `18` op (`ZONE_*`, `LOG_*`, `USER_*`, `BACKUP_*`, `STACK_*`) | **Nhóm A + B4 (`B21-U5`):** Zones, Logbook, RT Snapshot & SupportBundle đã có sẵn (`B17..B19`); bổ sung `GET_CALLER_STACK`, `GET_INTERRUPT_TABLE`, `GET_DIGITAL_IO_BANK`, `SET_DIGITAL_OUTPUT_SAFE`, `AUTH_SWITCH_USER_ROLE`, `CREATE/RESTORE_CONTROLLER_BACKUP`. |
| **9. Menu Tĩnh, Trợ giúp & Lược bỏ Test Hooks Nội bộ** (`UI01-MENU-R04`, `UI09-HELP-INFO-R01` + `10` routes phụ/dialog hộp thoại cục bộ) | `12` | `6` op nội bộ/test (`WELD_INJECT_RUNTIME_FAULT`...) | **Nhóm C (`0` lệnh IPC production mới):** Điều hướng menu/trợ giúp xử lý thuần UI (`0` IPC); các hook bơm lỗi giả chỉ mở trong binary test khi có cờ `--sim-fault-injection-test`. |
| **10. Mở rộng Mới cho Tech Packs & Studio/Cobot** *(Ngoài `66` routes gốc)* | `+TechPacks` | *(Lệnh native `ipc/1.1`)* | **Nhóm A + B4 (`B22`):** Đã có `LOCATE_WORKPIECE_6D`, `EXTRACT_CAD_WELD_SEAMS`, `ANALYZE_CURVED_WELD_GROOVE`, `INSPECT_POSTWELD_BEAD`; bổ sung `FREEZE_SKILL_TEMPLATE`, `RUN_APPROVED_SKILL_AUTONOMOUS`, **`REGISTER_CANARY_MODEL`**, `SET_CANARY_SHADOW_MODE`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL`. |

**Tổng đối soát:** `6 + 14 + 5 + 6 + 6 + 5 + 2 + 10 + 12 = 66/66` routes và `18 + 26 + 16 + 14 + 12 + 20 + 6 + 18 + 6 = 136/136` tiểu lệnh `HMI_SIM` được giải quyết trọn vẹn không sót một trường hợp nào.
