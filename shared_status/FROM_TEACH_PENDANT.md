# FROM_TEACH_PENDANT — Phản hồi chính thức của Teach Pendant · Rev 4

**Trạng thái:** `CURRENT` · `PENDING_G0_I210` · `fab_ready=false` · `hardware_release=false`
**Last updated:** 2026-12-14
**Writer:** `teach_pendant_project` · `generic_robot_control` chỉ đọc

## 1. Pilot Panasonic FZ-G1 Mk4

[Thiết kế Rev 4](../../Robot_controller/docs/Teach_pendant_pic/KABOT_FZG1_EMC_INTERCONNECT_DESIGN.md) ghi nhận kết quả tháo máy `i5-6300U`. Đã xác nhận hai card tháo rời được. Việc máy nhận card Ethernet thay thế vẫn chờ `G0-I210`.

| Khe | Card trên máy | Quyết định cho mẫu thử |
|---|---|---|
| WLAN | `Intel 8260NGW` · M.2 2230 A+E | Thay bằng `Intel I210` PCIe Gigabit M.2 2230 A+E chân cong 90° (`弯针`). Thử chéo `RTL8111H` cùng kiểu chân. Tháo 8260NGW sẽ mất Wi-Fi/Bluetooth của card này. |
| WWAN | `Sierra Wireless EM7330` · M.2 3042 Key B, USB 2.0 HS | Giữ nguyên ở bước 1. |

Đóng băng Bridge PCB Rev 3 (139 dòng BOM) làm dự phòng nếu G0-I210 không đạt. Rev 4 bỏ Hub/USB-LAN dùng chung. Không dùng lại pinout Ethernet hoặc FFC cũ.

## 2. Bốn tuyến kết nối độc lập

1. **Ethernet Gigabit.** IPC LAN #2 nối tay dạy qua `Cat6 S/FTP` 5–8 m, T568B hai đầu, đủ 4 cặp và 8 lõi riêng. **Cấm chập 4–5 hoặc 7–8**, kể cả khi thử 100 Mb/s. Dùng SPD Gigabit tại tủ và bảo vệ ESD cả 8 đường tại cửa cáp. Đoạn trong vỏ dài 10–15 cm, mục tiêu 4 cặp vi sai 100 Ω bọc giáp. Tại `G0-I210`, kiểm tra cơ khí, BIOS/driver, rail 3,3 V, pinout, link dưới tải và sơ đồ biến áp, CT, cách điện của đúng card (`NS892411` mới là nhãn shop). Đối chứng `100BASE-TX Full-Duplex` ở cả hai đầu và dự phòng quang `100BASE-FX`.
2. **Module `KBT-001` độc lập.** Bố trí **5 trái + 14 phải** theo [front_ok.jpeg](../../Robot_controller/docs/Teach_pendant_pic/front_ok.jpeg) và [Kbt001HidReport.cs](../../Robot_controller/src/ui/RobotController.UI/Hmi/Jog/Pendant/Kbt001HidReport.cs). Bo trái chứa STM32 và K01–K05 (bit 0–4), thanh phải chứa K06–K19 (bit 5–18, gồm E1±). FFC bọc giáp 29–30 chân xen kẽ `GND_KEYPAD` với 14 tín hiệu. Cổng USB ngoài dành riêng cho phím qua `ISOUSB211` Full-Speed 12 Mbps và DC/DC cách ly 1–2 W. Mục tiêu tái sử dụng 100% cụm phím và HID cho N100/SOM.
3. **Nguồn.** P1 dùng `DDR-120B-24` tại tủ → `LM5145` → `TPS26630 + Hardware OV Latch` → `16 V` tại DC-IN. P2 dành cho pilot, cấp 16 V cách ly từ tủ với cáp ≤ 4 m. Chỉ nối nguồn tự thiết kế vào FZ-G1 sau khi đạt G1 trên tải giả.
4. **An toàn cứng.** `TB_SAFE` có 14 lõi riêng (`4+4+6`) cho E-Stop hai kênh, Enabling ba vị trí hai kênh và ba cặp Mode Selector độc lập. Đi thẳng về Safety Controller trong tủ, không qua PCB logic, HID, OS hay mạng. K04 chỉ là Stop vận hành.

## 3. Hợp đồng KBT-001 giữ nguyên theo Rev 4 §4.6 · ICD-04

- USB HID interrupt IN, polling 4 ms. Phát **8 byte mỗi 20 ms (50 Hz)** kể cả khi rỗi. Không có Report ID trên dây. Byte ID 0 do API host thêm nằm ngoài 8 byte.
- Byte 0–2 là bitmap LE (bit 19–23 bằng 0). Byte 3–4 là sequence uint16 LE, tăng đúng 1 modulo 65536 cho mỗi report mới. Byte 5 chỉ cho giữ lệnh khi health = `0x07`. Byte 6–7 là `CRC-16/CCITT-FALSE` LE trên byte 0–5, vector `123456789 → 0x29B1`.
- HMI kiểm tra strict sequence và cách ly phiên (session isolation). Mỗi report vật lý mới, hợp lệ, đúng phiên và đúng phím chỉ được gia hạn **một lần**. Quá 60 ms từ report hợp lệ cuối, nhả phím, lỗi CRC/health/sequence, mất kết nối, reset hoặc đổi mode đều phải ngừng gia hạn, hủy yêu cầu chờ và yêu cầu dừng. Khi phục hồi phải thấy nhả ổn định và cạnh nhấn mới.
- Phần mềm pilot đã kiểm chứng offline tại `8999e3c1`. Chờ firmware STM32 và `G3-HW`. **USB VID/PID** còn `TBD`.

## 4. Bốn điểm cần đồng bộ với Generic tại U2 và G2

1. **Tách bốn mốc thời gian.** HID freshness **60 ms** từ report hợp lệ cuối, Core Jog lease **250 ms** từ lần gia hạn cuối, Jog stream watchdog **100 ms**, IPC–PLC watchdog **250 ms**. Không cộng dồn để suy ra thời gian dừng an toàn.
2. **ICD-03 · Owner chọn Phương án A.** Giữ chìa `T1/T2/AUT`. `EXT` chỉ được phép khi `AUT` hợp lệ và có permit cứng từ tủ qua Safety Controller. `000` hoặc nhiều tiếp điểm ON phải về `MODE_INVALID` (`0xE017`), fail-closed. Thu hồi permit ngay khi mất trạng thái hợp lệ, tách khỏi thời gian xác nhận lỗi chuyển nấc (`discrepancy time`). Chờ G2 thẩm định model, pinout và logic an toàn trước khi khóa schematic safety.
3. **SMC606-IEC và U2.** DI thường tích cực thấp (`EGND / 0 V = TRUE`) chỉ báo trạng thái. Safety Controller độc lập đảm nhiệm an toàn. Chu kỳ PLC 2 ms không biểu thị thời gian dừng máy. Đề nghị U2 công bố riêng `backend_kind`, `execution_model` và `hardware_validated`, không suy diễn từ CiA-402.
4. **DEC-05 · Owner duyệt Option 1.** Một Carrier x86 chung cho Industrial (Windows IoT Enterprise/WPF, có keypad) và Cobot (Linux x64/Avalonia, DNP keypad). FZ-G1 Mk4 là pilot. `ICD-01` vẫn `OPEN` vì chưa chốt SOM/GPU/RAM, màn hình, touch và driver hai OS. Teach Pendant đồng ý giữ lộ trình Generic `U2 → U3 → U4A/B → CONTROL-AUTH-U1`.

**ICD-06 · Lịch benchmark.** Generic đã sẵn sàng chạy `RobotHmi.Cobot` và đo `Scene3D.Avalonia`. Ngày có mẫu Linux x64 là `TBD`.
