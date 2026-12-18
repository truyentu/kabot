# Data Collection Playbook — Thu thập dữ liệu thực địa

**Trạng thái:** Draft — chi tiết sẽ cập nhật ở M4
**Last updated:** 2026-11-20
**Milestone:** M4 (Data Flywheel)

---

> **Mục đích:** Chuẩn hóa cách thu thập dữ liệu từ xưởng khách hàng.
> **Nguyên tắc:** Data = Moat. Không thu thập đúng = không train được = không có AI.

---

## 1. Tại sao playbook này quan trọng

Trích [tài liệu nội bộ]:

> *"AI học bắt chước rất nhạy với dữ liệu nhiễu (Garbage In, Garbage Out). Nếu thu
> dữ liệu từ 5 ông thợ làm theo 5 phong cách trái ngược nhau — thậm chí cùng một
> người nhưng lúc đầu giờ làm kỹ, cuối giờ làm ẩu — mô hình sẽ bị 'bối rối' và sinh
> ra hành động trung bình cộng (thường là sai)."*

**3 nguyên tắc:**
1. **Chọn 1-2 thợ chuẩn nhất** (không phải 5 người)
2. **Thống nhất trình tự** thao tác trước khi thu
3. **Đồng bộ time** giữa mọi sensor (ảnh + lực + joint)

---

## 2. Phương pháp thu thập — Chọn theo mục đích

### 2.1 Phương pháp 1: Ghi từ robot chạy production (Human-in-the-loop)

**Khi nào:** Robot đã bán, chạy production 80-90%.

**Cách làm:**
1. Robot chạy bình thường với công nhân giám sát
2. Khi công nhân **can thiệp** (jog, chỉnh, override) → **tự động ghi data:**
   - 10s trước intervention (context)
   - During intervention (action)
   - 5s sau intervention (result)
3. Cuối tuần: extract dataset → train → deploy

**Data thu được:**
```
{observation: [camera_frame, joint_state, force], 
 action: operator_intervention, 
 correction: what_operator_did,
 outcome: before/after quality}
```

**Ưu điểm:**
- ✅ Không chiếm dụng robot để "thu data riêng"
- ✅ Đúng 10-20% ca khó → data value cao nhất
- ✅ Tự động, không cần effort công nhân

**Nhược điểm:**
- ❌ Cần robot đã chạy production
- ❌ Cần monitor intervention events (Data Plane)

**Milestone:** M4 (Data Flywheel)

---

### 2.2 Phương pháp 2: UMI Handheld Rig (cho tay nghề thợ)

**Khi nào:** Cần data từ thợ thủ công, không cần robot.

**Cách làm:** (từ [tài liệu nội bộ])

> *"In 3D hoặc gia công một ngạm gắn camera góc rộng, IMU và cảm biến lực
> **trực tiếp lên chính tay cầm dụng cụ thật** (mỏ hàn, máy mài). Người thợ giỏi
> cứ làm việc bình thường hàng ngày, hệ thống tự ghi lại toàn bộ quỹ đạo không gian
> và lực tay của họ."*

**Hardware cần:**
| Component | Spec | Chi phí (ước tính) |
|---|---|---|
| Ngạm (grip) | Gia công/in 3D, gắn vào mỏ hàn MIG/MAG | $50-100 (tự gia công) |
| Camera | Wide-angle GoPro hoặc equivalent (góc nhìn bao quát) | $200-400 |
| IMU | 6-axis (accel + gyro), gắn vào grip | $50-100 |
| Load cell / force sensor | 3-axis (grip force) hoặc 6-axis F/T | $100-500 |
| Data logger | Raspberry Pi hoặc ESP32 + SD card | $50-100 |
| **Tổng** | | **$450-1,200** |

**Data thu được:**
- Camera frame + depth (nếu có)
- Quỹ đạo 6-DoF của grip (từ IMU + SLAM)
- Grip force (từ load cell)
- Joint angles "giả" (inverse từ pose)

**Hiệu suất:**
- 35 recordings/giờ (từ UMI benchmark)
- 48% tốc độ tay người
- Cần **parallel jaw stroke > 85mm** cho transfer (không áp dụng nếu dùng trên mỏ hàn)

**Thiết kế cho mỏ hàn (project này):**
```yaml
umi_weld_rig:
  mount:
    tool: "MIG welding torch"
    attachment: "grip clamp (gia công theo torch geometry)"
  sensors:
    camera:
      type: "wide_angle"  # GoPro Hero hoặc industrial
      mount: "top of grip, 30° down-angle"
      fps: 30
      resolution: "1080p (hoặc 4K nếu cần detail)"
    imu:
      type: "6-axis (accel + gyro)"
      mount: "bottom of grip, near torch tip"
      sample_rate: 1000 Hz
    force:
      type: "3-axis load cell"  # grip force
      mount: "between grip and torch handle"
      sample_rate: 100 Hz
    audio:  # optional
      type: "microphone"
      mount: "near arc"
      sample_rate: 16 kHz
  logger:
    device: "Raspberry Pi 4 + SD card 128GB"
    software: "robotcore-data-logger (Python)"
    time_sync: "hardware trigger hoặc PTP"
    format: "MCAP + Parquet"
```

**Workflow thu data:**
```
1. Thợ mount ngạm lên mỏ hàn (1 phút, quick-release)
2. Bật logger (1 nút)
3. Thợ hàn bình thường (không thay đổi workflow)
4. Logger ghi: camera + IMU + force + audio đồng bộ
5. Hết ca → tắt logger → export data
6. Data scientist: clean → annotate → train
```

**Ưu điểm:**
- ✅ Không chiếm dụng robot
- ✅ Thợ làm việc bình thường (không phải "diễn" cho robot)
- ✅ Data thực tế 100% (tay nghề thật)
- ✅ Chi phí thấp (self-built)
- ✅ **Lợi thế cơ khí thuần túy** — dân AI không làm được

**Nhược điểm:**
- ❌ Pose accuracy kém hơn robot encoder (cần SLAM, có drift)
- ❌ Transfer learning cần verify (từ tay người → robot)
- ❌ Cần thợ phối hợp (1-2 người chuẩn)

**Milestone:** M4 (cùng với Human-in-the-loop)

---

### 2.3 Phương pháp 3: Leader-Follower (teleoperation)

**Khi nào:** Cần data chính xác hơn UMI, có robot sẵn.

**Cách làm:**
1. Công nhân cầm "leader arm" (bản nhỏ hoặc copycat)
2. Robot "follower" bắt chước realtime
3. Ghi: leader pose + follower joint + camera + force

**Ưu điểm:**
- ✅ Pose chính xác (encoder trực tiếp)
- ✅ Real-time feedback (robot phản hồi)
- ❌ Chi phí cao (leader arm hardware)
- ❌ Chiếm dụng robot

**Milestone:** Optional M4/M5

---

### 2.4 Phương pháp 4: Synthetic data (Sim-to-Real)

**Khi nào:** Cần scale data nhanh, augmentation.

**Cách làm:**
1. Mô phỏng workcell (Isaac Lab / MuJoCo / Gazebo)
2. Domain randomization: 
   - Backlash ngẫu nhiên
   - Sai số phôi
   - Ma sát bề mặt
   - Ánh sáng xưởng (noise, reflection)
   - Độ mòn dụng cụ
3. Train policy trong sim → transfer real

**Ưu điểm:**
- ✅ Không tốn data thật
- ✅ Scale hàng triệu episodes
- ✅ **Domain randomization = lợi thế cơ khí** (biết sai số thực)

**Nhược điểm:**
- ❌ Sim-to-real gap (physics sai)
- ❌ Cần model vật lý accurate

**Milestone:** M4 (song song với real data)

---

## 3. Bốn kỷ luật kỹ thuật (hard requirements)

Từ [tài liệu nội bộ]:

### Kỷ luật 1 — Time-synced multi-modal logging

```
BẮT BUỘC ghi đồng bộ mili-giây:
  ├── Camera frames (RGB + depth)      @ 30 Hz
  ├── Joint state (q, qd, qdd)         @ 1 kHz
  ├── Force/torque (6-axis)            @ 1 kHz
  ├── Weld process (current, voltage)  @ 100 Hz
  ├── Vibration (IMU)                  @ 1 kHz
  ├── Audio (mic)                      @ 16 kHz
  └── Operator intervention            @ event

Time base: CLOCK_MONOTONIC (uint64 ns)
Sync marker: hardware trigger (nếu camera có) hoặc PTP
```

**Tại sao:** "Video đối thủ quay lén được; **Hình ảnh khớp với Cảm giác lực → không thể sao chép**."

### Kỷ luật 2 — Làm sạch thói quen thợ

```
TRƯỚC khi thu data:
  □ Chọn 1-2 thợ chuẩn nhất (không phải 5 người)
  □ Thống nhất trình tự thao tác (checklist)
  □ Training session: thợ thực hành quy trình mới
  □ Pilot run: thu 10 samples → review → adjust

TRONG khi thu:
  □ Nếu thợ deviate → đánh dấu (flag trong data)
  □ Nếu mệt / cuối ca → pause (không thu data quality kém)

SAU khi thu:
  □ Data quality check: time-sync OK, no drop frame
  □ Annotation: label intervention (nếu có)
  □ Split: train/val/test = 70/15/15
```

### Kỷ luật 3 — Safety Shield

Xem [ADR-004](../decisions/ADR-004-safety-shield.md). AI output PHẢI qua Safety Shield.

### Kỷ luật 4 — Hạ tầng tính toán

```
Recommended setup (startup budget):
  GPU workstation: 1-2× RTX 4090 hoặc 5090
  RAM: 64-128 GB
  Storage: 2-4 TB NVMe (data cache) + 8-16 TB HDD (cold storage)
  
  Alternative: Cloud GPU (RunPod, Lambda) theo giờ
  
  Workflow: thu ban ngày → train ban đêm → test sáng hôm sau
```

---

## 4. Data schema chuẩn

Xem [../architecture/DATA_MODEL.md](../architecture/DATA_MODEL.md) cho schema đầy đủ.

**Tóm tắt:**
- Time-series: **Parquet** (joint, weld, force, IMU)
- Multi-modal: **MCAP** (camera + metadata)
- Events: **JSONL** (operator intervention, safety)

---

## 5. Storage & retention

```
data/
├── 2026-11-20/                    ← theo ngày
│   ├── session_001/
│   │   ├── meta.json              ← robot, operator, job, models
│   │   ├── joints.parquet         ← D1
│   │   ├── weld.parquet           ← D3
│   │   ├── camera.mcap            ← D4
│   │   ├── operator_events.jsonl  ← D7 (CRITICAL - không xoá)
│   │   └── summary.json           ← totals cho dashboard
│   └── ...
```

**Retention (xem [DATA_MODEL §7](../architecture/DATA_MODEL.md)):**
- 0-7 ngày: hot (SSD), chưa compress
- 7-30 ngày: warm, ZSTD compress (5×)
- 30-90 ngày: cold (HDD/Cloud)
- >90 ngày: cold storage (summary + safety events + sampled)
- **Safety events: FOREVER**

---

## 6. Data annotation (cho training)

### Annotation types

| Type | Tool | Label |
|---|---|---|
| Intervention | Auto (từ Data Plane) | `operator_jog`, `operator_accept`, `operator_reject` |
| Seam quality | Manual (review video) | `good`, `defect_1`, `defect_2` |
| Object pose | Semi-auto (FoundationPose) + review | 6-DoF pose |
| Action | Manual (thợ replay) | `weld_start`, `adjust_angle`, `reduce_speed` |

### Tooling (sẽ chọn ở M4)

| Tool | Type | License |
|---|---|---|
| CVAT | Image/video annotation | MIT |
| Label Studio | Multi-modal | Apache 2.0 |
| Roboflow | Image + video | Commercial (free tier) |
| Custom (Python) | Log parsing + auto-label | Self-built |

**Recommendation:** Label Studio (Apache 2.0, multi-modal, self-hostable)

---

## 7. Training pipeline (draft — M4 chi tiết)

```
┌─────────────────────────────────────────────────────────────────┐
│ 1. Extract                                                       │
│    data/2026-11-20/session_*/  → dataset/                        │
│    Filter: intervention_count > 0 (hoặc target criterion)        │
├─────────────────────────────────────────────────────────────────┤
│ 2. Clean                                                          │
│    - Remove: drop frame, bad time-sync, NaN                      │
│    - Flag: deviation from protocol                               │
│    - Split: train/val/test = 70/15/15                            │
├─────────────────────────────────────────────────────────────────┤
│ 3. Annotate                                                       │
│    - Auto-label: intervention events                              │
│    - Manual review: quality labels                                │
│    - Export: Label Studio format → JSONL                          │
├─────────────────────────────────────────────────────────────────┤
│ 4. Train                                                          │
│    - Method: Residual Learning (80% classic, 20% AI)              │
│    - Model: Diffusion Policy / ACT / fine-tune VLA               │
│    - Hardware: GPU workstation                                    │
│    - Validation: Safety Shield reject rate = 0%                   │
├─────────────────────────────────────────────────────────────────┤
│ 5. Deploy                                                          │
│    - Model registry: model@v1.3 + SHA                            │
│    - Canary: 1 robot 24h                                         │
│    - Fleet-wide: OTA hoặc USB                                     │
│    - Monitor: intervention rate ↓? safety events = 0?             │
└─────────────────────────────────────────────────────────────────┘
```

---

## 8. Privacy & consent

| Loại data | Consent cần? | Anonymize? |
|---|---|---|
| Camera (ghi người) | **Có** (GDPR nếu EU, contract nếu VN) | Face blur trước khi train |
| Audio (giọng nói) | **Có** | Remove / replace |
| Joint + process | Không (không personal) | N/A |
| Operator ID | Contract specify | Hash nếu cần |
| Customer config | Contract specify | N/A |

---

## 9. Checklist trước khi thu data (mỗi session)

```
PRE-FLIGHT
[ ] 1. Data Plane service đang chạy (check systemd)
[ ] 2. Disk space > 50% (check: df -h)
[ ] 3. Camera calibrated (extrinsic verify)
[ ] 4. Force sensor zeroed
[ ] 5. Time sync verified (test: trigger all sensors, check timestamp)
[ ] 6. Thợ đã training protocol (nếu là session đầu)
[ ] 7. Session meta có đủ info (robot, operator, job, seam)

DURING
[ ] 1. Monitor drop frame (nếu camera không ghi → alert)
[ ] 2. Đánh dấu deviation (nếu có)
[ ] 3. E-stop test (đảm bảo an toàn)

POST
[ ] 1. Verify: mọi topic có data (joint, weld, camera, events)
[ ] 2. Verify: time-sync accuracy < 1 ms
[ ] 3. Verify: intervention events captured (nếu có)
[ ] 4. Generate summary.json
[ ] 5. Upload to cold storage (nếu có cloud sync)
```

---

## 10. Liên kết

- Data model: [../architecture/DATA_MODEL.md](../architecture/DATA_MODEL.md)
- Strategy: [tài liệu nội bộ]
- Roadmap M4: [../roadmap/ROADMAP.md](../roadmap/ROADMAP.md)
- UMI reference: https://umi-gripper.github.io/
