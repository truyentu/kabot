# Sổ Cái Hậu Kiểm 6 Trục (`DISCREPANCY_LEDGER_COBOT_HMI`) — Cobot HMI (`repo-hmi-cobot`)

- **Trạng thái:** `PRE_LOCKED_DRAFT_PENDING_APPROVAL` (Toàn bộ **54/54 ID vào scope** được điền sẵn `PENDING`, sẵn sàng cho Cold Audit sau triển khai)
- **Last updated:** 2026-12-04
- **Tham chiếu chuẩn:** `01_BENCHMARK_UPGRADE_BEYOND_COPY.md`, `02_ZERO_OMISSION_DISPOSITION_MATRIX.md`, `03_FUNCTION_BEHAVIOR_SHEETS.md`, `GOLDEN_COBOT_HMI_BENCHMARKS.md`
- **Khớp quy trình kiểm duyệt V4 (`AGENTS.md` §12–13):** Phục vụ soát chéo độc lập read-only bởi `brand-spec-reviewer` và `brand-code-reviewer` + Cold Audit trực tiếp trên ứng dụng Avalonia sống (`RobotHmi.Cobot.exe`).

---

## 1. Thang Điểm Hậu Kiểm (`LEVEL-0 .. LEVEL-3`) & Tiêu Chuẩn Đạt (`PASS Bar`)

| Mức độ | Định nghĩa nghiêm ngặt | Tác động nghiệm thu |
|---|---|---|
| **`LEVEL-0`** | Khớp `100%` tất cả 6 Mặt trong `03_FUNCTION_BEHAVIOR_SHEETS.md`, đạt đủ test `GOLDEN_COBOT_HMI_BENCHMARKS.md`, `0` lỗi hình ảnh/IME/focus/interlock. | **PASS** |
| **`ADAPT_INTENTIONAL`** | Khác biệt có chủ đích đã được phê duyệt trong `APPROVALS.md` và xác minh thực tế khớp đúng đặc tả thích ứng. | **PASS** |
| **`LEVEL-1`** | Sai lệch nhỏ về hiển thị, nhãn, khoảng cách chạm (`< 48 px`), hoặc thông báo lỗi chưa nêu đúng mã nhưng không ảnh hưởng an toàn. | **FAIL — Bắt buộc sửa trước commit/sign-off** |
| **`LEVEL-2`** | Sai lệch hành vi chức năng (mất đồng bộ 2 chiều, sai đơn vị `deg`/`mm`, thiếu Undo/Reload round-trip, thiếu lọc/validate đầu vào). | **FAIL (`MAJOR`) — Chặn hợp nhất** |
| **`LEVEL-3`** | Lỗi an toàn / stub / bỏ sót (bỏ sót ID, nút rỗng no-op, không fail-closed `<= 250 ms` khi mất kết nối, không cắt `JOG_STOP < 50 ms` khi mất focus/nhả Deadman, vượt quyền `ADR-010`, hở bypass `SafetyShield`/E-stop, rò `ArcOn=true` trên `E7`). | **FAIL (`BLOCKER` R3) — Dừng ngay lập tức** |

**Ngưỡng Đạt Bắt Buộc (`Post-Implementation Cold Audit PASS Bar`):**
- **`54 / 54` (`100%`)** ID vào scope đạt **`LEVEL-0`** hoặc **`ADAPT_INTENTIONAL`**,
- **`0`** mục ở `LEVEL-1`, `LEVEL-2`, hoặc `LEVEL-3`,
- **`0`** lệnh bị bỏ sót so với `02_ZERO_OMISSION_DISPOSITION_MATRIX.md`,
- **`0`** nút stub / no-op (mọi mục `GAP-01..GAP-16` và `EXC-01..EXC-14` không được vẽ nút giả).

---

## 2. Sổ Cái 6 Trục Điền Sẵn (`54 / 54` IDs — `M1-01` .. `M8-06`)

| ID | Module / Màn hình | Disposition | Axis 1: Selection & Multi-View Sync | Axis 2: Direct / Touch / Hold-to-Run (`>=48px`) | Axis 3: Keys / Esc / Focus / IME / Touch Guard | Axis 4: Visual / Icons / PolyScope X Parity | Axis 5: Lifecycle (Edit / Undo / Save-Reload) | Axis 6: Math / Protocol / F058 & Safety Interlock | Overall Verdict |
|---|---|---|---|---|---|---|---|---|---|
| `M1-01` | M1 · 4-Zone Responsive Shell (`1280×800`/`1920×1080`) | `UPGRADE (UP-01)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-02` | M1 · Header, Checksum & F058 Safety Banner | `UPGRADE (UP-01)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-03` | M1 · Left Main Navigation Hub & Validation Badges | `UPGRADE (UP-09)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-04` | M1 · Right Multitask Sidebar Rail & Split-Screen | `UPGRADE (UP-03, UP-08)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-05` | M1 · Footer Robot State, Power/Homing & CiA-402 Popover | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-06` | M1 · Footer Play / Pause / Step / Stop / BCO / Dry-Run | `UPGRADE (UP-05)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-07` | M1 · Footer Speed Override (`0–100%`) & T1 Cap | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-08` | M1 · Mode Selection & Role Auth Drawer (`T1/AUTO/EXT/T2-Gap`) | `UPGRADE (UP-03)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M1-09` | M1 · F058 Watchdog (`<=250ms`), Disconnect & Focus-Loss | `UPGRADE (UP-01)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-01` | M2 · Application Tab 2-Row Touch Tile Launcher | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-02` | M2 · System Manager: Programs Catalog CRUD & CAS | `ADOPT` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-03` | M2 · System Manager: TechPacks (`ITechPack`) Registry | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-04` | M2 · Robot Model & Morphology Selector (`3..11` DOF) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-05` | M2 · Controller Backup & Atomic Restore (`SafetyAdmin`) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M2-06` | M2 · Hamburger Menu: Settings, Reconnect & Disconnect | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-01` | M3 · Program Structure Sidebar (`Main` / `ISR` / Metadata) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-02` | M3 · SkillFlow Pill-Row Tree Canvas (`SourceSpan` Sync) | `UPGRADE (UP-12)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-03` | M3 · Right-Edge Vertical Tree Edit Strip & Undo/Redo | `ADOPT` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-04` | M3 · Categorized Commands Toolbox Modal (`skill-flow/1.0`) | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-05` | M3 · Motion Command Nodes (`MoveJ/L/Rel/Circ/Spline`) | `ADOPT` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-06` | M3 · Logic & I/O Command Nodes (`Wait/SetOut/If/While`) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-07` | M3 · TechPack Command Nodes (`Arc/Weave/Vision 6D`) | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-08` | M3 · Codeless Parameter Inspector & Numeric Keypad (IME) | `UPGRADE (UP-11)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-09` | M3 · Compile, Whole-Burst Preflight, BCO & Block Select | `UPGRADE (UP-05)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M3-10` | M3 · Safe Backward Path Retrace Strip (`#BSTEP`) | `UPGRADE (UP-05)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-01` | M4 · Interactive 3D Viewport (`AvaloniaOpenGlViewport`) | `UPGRADE (UP-12)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-02` | M4 · 3D Live HUD Overlays (`TCP / Payload / 3..11 Axes`) | `UPGRADE (UP-02, UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-03` | M4 · 3D Safety OBB Zones, Weld Seams & Envelope Layer | `UPGRADE (UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-04` | M4 · End Effectors: TCP Manager & 4-Pt/ABC Wizards | `UPGRADE (UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-05` | M4 · End Effectors: Payload, CoG, Inertia & Gate | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-06` | M4 · Frames (WorkObjects) & Base/Positioner Wizards | `UPGRADE (UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M4-07` | M4 · Motion Profiles App (`Joint/Linear/Process`) | `ADOPT` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-01` | M5 · Move Sidebar & Touch Deadman 3-Pos Hold (`>=68px`) | `UPGRADE (UP-04)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-02` | M5 · Cartesian Translate Tab (`Stepper/Arrows` & Increment) | `UPGRADE (UP-04)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-03` | M5 · Dynamic `3..11` DOF Mixed `deg`/`mm` Joints Tab | `UPGRADE (UP-02)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-04` | M5 · TCP Pose Readout & Relative Translation Step (`dX/dY/dZ`) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-05` | M5 · Positioner & Coordinated RTCP Jog | `UPGRADE (UP-02, UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M5-06` | M5 · Waypoint Recording & Teach-to-Tree Capture | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M6-01` | M6 · Digital I/O Bank (`DI/DO 1..64`) & Safe Toggle | `UPGRADE (UP-07)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M6-02` | M6 · Safety Configurable I/O & Cell Interlock (Read-Only) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M6-03` | M6 · Background Submit (`SPS.SUB`) & `$OUT` Conflict | `UPGRADE (UP-07)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M6-04` | M6 · External PLC (`AUT_EXT`) Config & Handshake Monitor | `UPGRADE (UP-03)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-01` | M7 · Safety App Lock/Unlock, Overview & Kernel Limits | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-02` | M7 · Safety 3D Workspace Zones (`8 OBB + 8 Axis`) | `UPGRADE (UP-06)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-03` | M7 · Joint Position & Velocity Limits (`3..11` Mixed) | `UPGRADE (UP-02)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-04` | M7 · Structured Logbook (`6×3`, `SafetyProtected`, Node Jump) | `UPGRADE (UP-08, UP-12)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-05` | M7 · Runtime Diagnostics (`CallerStack/Interrupts/RT`) | `UPGRADE (UP-08)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M7-06` | M7 · Support Bundle Export & DataPlane Health (`D10`) | `ADOPT` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-01` | M8 · Operator Screen (`ADR-010` 8-Gate `G1..G8` Console) | `UPGRADE (UP-09)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-02` | M8 · Bead Reject Latch & 2-Step T1 Expert Recovery | `UPGRADE (UP-09)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-03` | M8 · Weld Assistant TechPack (`1..99`, Weave, Overlap) | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-04` | M8 · Machine Tending (`E7`) TechPack (`ARC OFF`) | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-05` | M8 · Vision 6D & Post-Weld Bead QA TechPack | `UPGRADE (UP-10)` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |
| `M8-06` | M8 · Studio Handoff (`skill-flow/1.0` & Frozen Template) | `ADAPT_INTENTIONAL` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` | `PENDING` |

---

## 3. Kiểm Chứng Cấm Stub (`Zero-Stub Negative Audit Checklist`)

Khi thực hiện Cold Audit hậu triển khai, kiểm toán viên phải xác minh các mục sau **KHÔNG TỒN TẠI dưới dạng nút rỗng/giả** trong `repo-hmi-cobot`:
- [ ] `GAP-01`: `MANUAL_T2` không thể kích hoạt chạy thật (hiển thị nhãn `LOCKED — CONTRACT_GAP` trung thực), và `AUT_EXT` kích hoạt qua `CONFIGURE_AUT_EXT_CELL` chứ không gọi sai `SET_OPERATION_MODE("EXT")` (`B24-DEBT-01`).
- [ ] `GAP-02` / `GAP-03`: Không có nút Freedrive / Backdrive / Force Mode (`F038/F039 DEFER`).
- [ ] `GAP-04` / `GAP-05`: Không có tab rỗng Analog I/O / Tool Voltage / Modbus / PROFINET / EtherNet-IP.
- [ ] `GAP-06`: Không có trường cho phép ghi/bypass Force/Momentum/Torque hay gọi `OVERRIDE_SAFETY`.
- [ ] `GAP-07..GAP-11`: Không có nút `Switch/Case`, `Comment`, `URScript`, `Thread`, `Timer`, `Smart Skills F/T`, `Grid Iterator`, `OptiMove` trong `Commands Toolbox`.
- [ ] `GAP-16`: Không có nút giả `Rotate RX/RY/RZ`, chọn khung Cartesian ngoài `base`, hay `Move Here` đích 6D tuyệt đối + IK client (chỉ mở `JOG_CARTESIAN` tịnh tiến `dx_mm, dy_mm, dz_mm`).
- [ ] `M3-03`: Mọi node `Suppressed == true` bị lọc bỏ 100% trước `COMPILE_BURST_PROGRAM` và cây sau lọc được kiểm tra lại `Validate()`.
- [ ] `M7-04`: Không tồn tại nút `Clear All` có khả năng xóa bản ghi `SafetyProtected == true`.
