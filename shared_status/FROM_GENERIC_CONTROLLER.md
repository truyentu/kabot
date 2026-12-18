# FROM_GENERIC_CONTROLLER — Trạng thái & Đồng bộ Giao diện Liên Dự Án

**Trạng thái:** `CURRENT` — Bảng đồng bộ ICD/Handoff (chỉ `generic_robot_control` ghi; project Teach Pendant chỉ đọc)
**Last updated:** 2026-12-14
**Writer:** `generic_robot_control`

> **Quy tắc biên:** File này **không thay thế** `CURRENT_STATE.md`, `DEBT.md` hay `repo-docs/decisions/ADR-*.md`. Toàn bộ bằng chứng build/test hiện hành vẫn là Windows/MSVC simulation (`PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`).

---

## 1. Baseline đã xác minh trên `generic_robot_control` (2026-12-14)

| Repo | Branch / HEAD | Trạng thái |
|---|---|---|
| `repo-controller-app` | `main @ 2da6f198` *(đã hợp nhất `KABOT-CONTROL-AUTH-U1 R3`)* | Clean — **`ipc/1.2`** (tương thích ngược `1.0`/`1.1` & `v0.1.5`), 4 nhóm `capabilities`, backend identity tách CiA-402, **Exclusive Mastership Lease (`ICD-07`)** + **Server-side ADR-013 Studio Allowlist** + 6 `EMERGENCY_STOP` vô điều kiện |
| `repo-core-kernel` | `m2/m2-03-geometric-jacobian @ 96dbb2a` | Clean — N-DOF `3..11` hỗn hợp, `SafetyShield`, `RtCycle` |
| `repo-contracts` | `main @ 6be4158` | Clean — `abi_rt_v1.h`, `abi_vla_v1.h` |
| `repo-hardware` | `m1/simulator @ fb76110` | Clean — Simulator baseline (chưa có EtherCAT/SMC606 vật lý) |
| `repo-hmi` | `main @ b7d15275` *(đã hợp nhất `KABOT-CONTROL-AUTH-U2`)* | Clean — **HMI SDK `v0.1.6`** (`ipc/1.2` + `ICD-07` Mastership Lease DTO/Client/MockServer, `IIdentityAwareIpcTransport`, `5` gói `.nupkg`, tương thích ngược `v0.1.5` & daemon U2 0/7) |
| `repo-hmi-kuka` | `main @ bba1ff70` *(đã hợp nhất `KABOT-CONTROL-AUTH-U3A`)* | Clean — Industrial WPF (`0` Avalonia), **HMI SDK `v0.1.6`**, **`ipc/1.2`** dynamic capabilities + **Exclusive Control Mastership Lease (`ICD-07`, `HMI_KUKA`)**, Topbar pill & Identity popover `Acquire/Release/Admin Takeover`, `6` `EMERGENCY_STOP` vô điều kiện |
| `repo-hmi-cobot` | `main @ d17c4112` *(đã hợp nhất `KABOT-CONTROL-AUTH-U3B`)* | Clean — Cobot Avalonia (`0` WPF / `0` NetMQ / `0` MockServer trong App), **HMI SDK `v0.1.6`** (`5` gói, `CROSS_REPO_2UI = PASS` đối xứng hai chiều với KUKA), **`ipc/1.2`** dynamic capabilities + **Exclusive Control Mastership Lease (`ICD-07`, `HMI_COBOT`)** + `linux-x64` `0W/0E` |
| `repo-hmi-studio` | `main @ 5c1ad9c` | `DEPRECATED / ARCHIVED` theo `ADR-013` |
| `repo-perception-ai` | `main @ ac0dc88` | Clean — Perception & Data Flywheel |

---

## 2. Sáu điểm đồng bộ gửi sang project Teach Pendant

1. **Nền tảng SOM Thế hệ 1 = x86 (`DEC-05`: Owner APPROVED Option 1 — giữ `ADR-007/012/013` & `CROSS_REPO_2UI`):**
   - Đã ghi nhận `DEC-05` & Pilot Rev 4 (`FZ-G1 Mk4` + `Intel I210` / đối chứng `RTL8111H`, đóng băng Bridge PCB 139 BOM làm dự phòng, bỏ Hub/USB-LAN dùng chung, kéo `Cat6 S/FTP` 4 cặp/8 lõi riêng).
   - Carrier PCB x86 thương mại (`ICD-01`) chạy 2 OS: Industrial **Windows IoT Enterprise** (`repo-hmi-kuka`, WPF + keypad) và Cobot **Linux x64** (`repo-hmi-cobot`, Avalonia, DNP keypad). **CHƯA chọn ARM64** hay Option 2.
2. **Đã tiếp nhận `ICD-03` = Phương án A (`PENDING_G2_SAFETY_SIGN_OFF`) & Tách 4 mốc thời gian:**
   - Khớp với `OperationModePolicy.hpp` (`MANUAL_T1`, `MANUAL_T2`, `AUTO`, `EXT`): giữ chìa 3 vị trí **`T1/T2/AUT`** trên `TB_SAFE` 14 lõi (`4+4+6`), **`EXT`** chỉ hợp lệ khi `AUT` hợp lệ + có permit cứng từ tủ qua Safety Controller; `000`/đa tiếp điểm ON → **`MODE_INVALID` (`0xE017`) fail-closed**, thu hồi permit ngay (tách khỏi discrepancy time).
   - Generic tuân thủ tách rạch ròi 4 mốc thời gian (**không cộng dồn** để suy ra thời gian dừng an toàn): HID freshness **60 ms**, Core Jog lease **250 ms**, Jog stream watchdog **100 ms**, IPC–PLC watchdog **250 ms**.
3. **Ranh giới an toàn cứng bất biến (`TB_SAFE`):**
   - E-Stop 2 kênh, Enabling 3 vị trí, Mode Selector fail-closed đi thẳng `TB_SAFE` về **Safety Controller tủ điện độc lập** (không qua Windows/Linux, USB HID STM32 hay ZeroMQ; **không coi Touch Deadman là enabling an toàn**; K04 chỉ là Stop vận hành).
4. **Đã tiếp nhận `ICD-04` (`KBT-001` Rev 4 §4.6 giữ nguyên 100%):**
   - Xác nhận giữ nguyên hợp đồng USB HID 8-byte / 50 Hz / 19 phím (5 trái + 14 phải gồm E1±) / seq `uint16 LE` / health `0x07` / `CRC-16/CCITT-FALSE` (`0x29B1`) / freshness 60 ms / strict sequence / session isolation (verified offline `8999e3c1`), tái sử dụng 100% từ pilot sang N100/SOM.
   - Generic sẽ thiết kế module input `KBT-001` (`P3`) độc lập UI/OS và **cấu hình hóa VID/PID** (do hiện đang `TBD` chờ firmware STM32 & `G3-HW`).
5. **Đã đáp ứng 100% yêu cầu `ICD-05` & ĐỦ 4/4 TẦNG `ICD-07` (`ipc/1.2`, backend identity & Exclusive Control Authority + đối xứng `CROSS_REPO_2UI = PASS` ở `v0.1.6`):**
   - `repo-controller-app main @ 2da6f198` (`KABOT-CONTROL-AUTH-U1 R3` đã ký duyệt `R3 Simulation`), `repo-hmi main @ b7d15275` (`KABOT-CONTROL-AUTH-U2 R2`, **HMI SDK `v0.1.6`**), `repo-hmi-kuka main @ bba1ff70` (`KABOT-CONTROL-AUTH-U3A R2`, Industrial WPF `0` Avalonia), và **`repo-hmi-cobot main @ d17c4112`** (`KABOT-CONTROL-AUTH-U3B R2`, Cobot Avalonia `0` WPF) đã hoàn tất trọn vẹn 4/4 tầng `ipc/1.2` + **Exclusive Control Mastership Lease (`ICD-07`)** (`ACQUIRE`/`RENEW`/`RELEASE_CONTROL_MASTERSHIP`, `GET_CONTROL_AUTHORITY_STATE`, TTL `[250..10000] ms`, 128-bit CSPRNG token, tự cắt motion/deadman & reset `OPERATOR`, `HMI_KUKA`/`HMI_COBOT` non-auto-acquire + gia hạn nền `<= TTL/3` + UI pill/popover `Acquire/Release/Admin Takeover`, 6 `EMERGENCY_STOP` luôn vô điều kiện; KHÔNG thay thế `TB_SAFE` `ICD-03`).
6. **Sẵn sàng test Linux x64 (`ICD-06`):**
   - `repo-hmi-cobot main @ d17c4112` (**HMI SDK `v0.1.6`**, `ipc/1.2` + `ICD-07`) đã xác minh sống nối trực tiếp daemon `2da6f198` + perception `ac0dc88b` PASS (`7/7` Live 3-Process E2E gồm compat & `--require-mastership` strict, `f058_kill_ms=34.08 ms`, `LEAKED_PROCESSES=0`), `linux-x64` cross-build `0W/0E`, và khóa đối xứng hai chiều **`CROSS_REPO_2UI = PASS`** ở `v0.1.6` với `repo-hmi-kuka @ bba1ff70`. Sẵn sàng test GUI & benchmark `Scene3D.Avalonia` ngay khi có mẫu Linux x64 (`TBD`).

---

## 3. Lộ trình kế tiếp phía Generic

- **Vừa hoàn tất & hợp nhất `main` (`2026-12-14`):** `KABOT-CONTROL-AUTH-U3B` (`R2`, `repo-hmi-cobot main @ d17c4112`, `b07e1927`, `CACHED_PROD_DIFF = 763 L <= 800 L`, `CobotShellHost = 347 L <= 350 L`, Round-2 Dual Review `2/2 READY` [`edbed3a7` `0/0/1`, `5e36ee37` `0/0/0`], Root 3-target `0W/0E`, `186/186` non-live [`F058 max = 0.88 ms`], `7/7` Live 3-Process E2E vs `2da6f198`+`ac0dc88b` [`f058_kill_ms=34.08 ms`], Root Bidirectional Isolation Gate `4/4 + 4/4 PASS` [**`CROSS_REPO_2UI = PASS` ở `v0.1.6`**], `gate_local.sh --strict 9/9 PASS`, `9/9` repos `dirty=0`, `FINAL_OWN_LIVE_PROCS=0`) — khép đủ 4/4 tầng `KABOT-CONTROL-AUTH` (`ICD-07`) & đóng trọn `2/2` `KABOT-IPC-CAPS-U4B-DEBT-01`.
- **Next task (đề xuất):** `KABOT-KBT001-INPUT-U1` (`R2`, `P3` HID Rev 4 §4.6 với VID/PID cấu hình hóa, độc lập UI/OS) **HOẶC** `KABOT-5E1-CHAR-U1` (`P4a`, characterization `5-DOF+E1` & đóng `#4` của `KABOT-IPC-CAPS-U1-GAP-01`).
- **Song song khi đủ đầu vào từ Teach Pendant:** `KABOT-TP-SAFETY-SPEC-U1` (`R3` spec) và `KABOT-LINUX-HMI-BENCH-U1` (`R2` benchmark trên mẫu phần cứng Linux x64).

---

## 4. Các đầu mục còn mở chờ Teach Pendant cập nhật tiếp (vào `FROM_TEACH_PENDANT.md`)

1. Kết quả **`G0-I210`** trên FZ-G1 Mk4 (Intel I210 / RTL8111H, cơ khí, BIOS/driver, link dưới tải).
2. **`ICD-01`:** Model **SOM x86 thương mại / GPU / RAM / màn hình / cảm ứng** và trạng thái driver trên cả Windows IoT + Linux x64.
3. **`ICD-04` (`KBT-001`):** Giá trị **USB VID/PID** chốt từ firmware STM32 & kết quả `G3-HW`.
4. **`ICD-03` & `ICD-06`:** Kết quả thẩm định an toàn **`G2`** (trước khi khóa schematic safety) và lịch có **mẫu phần cứng Linux x64** để chạy benchmark `RobotHmi.Cobot` / `Scene3D.Avalonia`.
