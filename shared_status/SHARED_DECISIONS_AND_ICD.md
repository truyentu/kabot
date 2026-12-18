# SHARED_DECISIONS_AND_ICD — Quyết định Chung & Hợp đồng Giao diện Liên Dự Án

**Trạng thái:** `CURRENT` — Sổ quyết định chung giữa `generic_robot_control` và project Teach Pendant (chỉ cập nhật theo phê duyệt của Chủ dự án)
**Last updated:** 2026-12-14
**Approver:** Chủ dự án (Owner)

---

## 1. Quy ước sử dụng thư mục `shared_status/`

| File | Quyền ghi | Quyền đọc | Mục đích |
|---|---|---|---|
| `FROM_GENERIC_CONTROLLER.md` | Chỉ `generic_robot_control` | Cả 2 project | Hiện trạng controller/HMI/IPC và yêu cầu từ Generic |
| `FROM_TEACH_PENDANT.md` | Chỉ `teach_pendant_project` | Cả 2 project | Hiện trạng SOM/PCB/TB_SAFE/STM32 và mốc phần cứng |
| `SHARED_DECISIONS_AND_ICD.md` | Chỉ khi Chủ dự án chốt | Cả 2 project | Quyết định chiến lược đã phê duyệt & trạng thái các mục ICD |

- **Ràng buộc:** Không thay thế `CURRENT_STATE.md`, `DEBT.md` hay `ADR-001..013`; mỗi file giữ gọn `<= 150` dòng; không đưa secrets/credentials hay source IP lõi (`repo-core-kernel`) vào thư mục này.

---

## 2. Quyết định chiến lược đã đồng thuận (2026-12-13 đến 2026-12-14)

| ID | Nội dung quyết định | Trạng thái |
|---|---|---|
| `DEC-01` | `generic_robot_control` là nền tảng controller thương mại dài hạn duy nhất cho toàn bộ dòng KABOT. | `ALIGNED` |
| `DEC-02` | `Robot_controller` là thế hệ pilot; chỉ migrate có chọn lọc (`5-DOF+E1`, `SMC606-IEC`, `3D Laser`, `KBT-001 HID`) qua characterization & golden evidence. | `ALIGNED` |
| `DEC-03` | Tạm dừng sản xuất `KABOT_BRIDGE_PCB` (139 dòng BOM) dành riêng cho FZ-G1; dồn nguồn lực cho Carrier PCB Teach Pendant tự chủ của Generic. | `ALIGNED` |
| `DEC-04` | Không duy trì 2 hệ sinh thái controller hay dual-protocol adapter trên Teach Pendant; `ipc/1.1+` của Generic là chuẩn giao tiếp HMI duy nhất. | `ALIGNED` |
| `DEC-05` | **Thế hệ 1** dùng một Carrier PCB x86 chung. Industrial chạy Windows IoT Enterprise/WPF (`repo-hmi-kuka`), Cobot chạy Linux x64/Avalonia (`repo-hmi-cobot`). Giữ `ADR-007/012/013` và `CROSS_REPO_2UI`. Chỉ xét lại **Option 2** (KUKA trên Linux/Avalonia, mở hướng ARM64) sau benchmark Linux 3D thực tế và ADR mới thay thế các điều khoản liên quan. | **APPROVED — Option 1** (Owner, 2026-12-14) |

---

## 3. Ma trận Hợp đồng Giao diện (ICD)

| ICD | Nội dung | Phía sở hữu | Trạng thái |
|---|---|---|---|
| `ICD-01` | SOM x86 thương mại cho Windows IoT và Linux x64. FZ-G1 Mk4 + `Intel I210` là pilot Rev 4 (`PENDING_G0_I210`). | Teach Pendant + Generic | `OPEN` — Chờ chọn SOM thương mại và xác minh driver hai OS. |
| `ICD-02` | Cáp rốn `24V_ISO + Ethernet native + TB_SAFE` và một Carrier PCB (Industrial có keypad, Cobot DNP). Rev 4 dùng Gigabit `Cat6 S/FTP` đủ 4 cặp, 8 lõi riêng, **cấm chập 4–5 hoặc 7–8**. Đoạn nội bộ 10–15 cm dùng 4 cặp vi sai 100 Ω bọc giáp. Module `KBT-001` độc lập (5 trái + 14 phải), FFC 29–30 chân bọc giáp, `ISOUSB211` Full-Speed và DC/DC cách ly 1–2 W. | Teach Pendant | `ALIGNED_TARGET` |
| `ICD-03` | `TB_SAFE` độc lập, 14 lõi (4+4+6), E-Stop hai kênh, Enabling ba vị trí. **Owner chọn Phương án A** cho bốn mode `MANUAL_T1/T2/AUTO/EXT`. Giữ chìa `T1/T2/AUT`. `EXT` yêu cầu `AUT` hợp lệ và permit cứng từ tủ qua Safety Controller. `MODE_INVALID` (`0xE017`) phải fail-closed. | Teach Pendant + Generic (`R3`) | `PENDING_G2_SAFETY_SIGN_OFF` — Chờ thẩm định phần cứng tại `G2`, vẫn là blocker trước khi khóa schematic safety. |
| `ICD-04` | `KBT-001` khớp hợp đồng HID Rev 4 §4.6 và bitmap `Kbt001HidReport.cs` (19 phím, 8 byte, 50 Hz, `CRC-16/CCITT-FALSE`, strict sequence, freshness 60 ms). | Teach Pendant + Generic | **Đã xác nhận hợp đồng, verified offline `8999e3c1`** — Chờ firmware STM32, VID/PID và `G3-HW`. |
| `ICD-05` | Controller IPC `ipc/1.1` → `ipc/1.2` (capability negotiation 4 nhóm, tách backend identity khỏi CiA-402) | Generic (`repo-controller-app` + `repo-hmi`) | **`4/4 TẦNG DONE` (controller `2da6f198`, SDK `v0.1.6` `b7d15275`, KUKA `bba1ff70`, Cobot `d17c4112`; đối xứng hai chiều `CROSS_REPO_2UI = PASS` ở `v0.1.6`)** |
| `ICD-06` | Native Linux x64 GUI (`repo-hmi-cobot @ d17c4112`, SDK `v0.1.6` / `ipc/1.2` + `ICD-07`) & benchmark `Scene3D.Avalonia` | Generic + Teach Pendant | `READY_FOR_LINUX_X64_HW` |
| `ICD-07` | Exclusive Control Mastership Lease (`ACQUIRE`/`RENEW`/`RELEASE_CONTROL_MASTERSHIP`, `GET_CONTROL_AUTHORITY_STATE`, TTL `250..10000 ms`, 128-bit CSPRNG token, tự cắt motion & reset `OPERATOR`) & Server-side `ADR-013` Studio Allowlist (6 `EMERGENCY_STOP` luôn vô điều kiện; KHÔNG thay thế `TB_SAFE` `ICD-03`) | Generic (`repo-controller-app` + `repo-hmi` + 2 HMI) | **`4/4 TẦNG DONE`: Controller `U1` (`R3`, `2da6f198`, R3 Sim signed off) + HMI SDK `v0.1.6` `U2` (`R2`, `b7d15275`) + KUKA `U3A` (`R2`, `bba1ff70`) + Cobot `U3B` (`R2`, `d17c4112`) — `CROSS_REPO_2UI = PASS` đối xứng hai chiều ở `v0.1.6`** |

---

## 4. Bất biến bảo toàn trên toàn bộ quá trình đồng bộ

- Không tự ý sửa `ADR-001..013`, 9 file niêm phong, `CROSS_REPO_2UI`, `SafetyShield`, `RtCycle`, `abi_rt_v1.h`.
- Không coi Touch Deadman hay USB HID là kênh an toàn phần cứng; không tự suy diễn chứng nhận PL/SIL từ tài liệu/simulation.
- Bảo toàn trạng thái `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false` cho tới khi đủ bằng chứng phần cứng thật.
