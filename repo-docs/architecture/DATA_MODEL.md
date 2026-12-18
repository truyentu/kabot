# Data Model — Dữ liệu của hệ thống

**Trạng thái:** `[TARGET]` — chưa implement
**Last updated:** 2026-12-07
**Milestone:** [M1](../roadmap/M1_core_data_plane/M1_PLAN.md)

---

> **Data Flywheel là moat.** Không có dữ liệu = không có AI = không có sản phẩm
> "AI-native". Data Plane tồn tại từ ngày 1, không phải "sau khi có AI".

---

## 1. Các loại dữ liệu chính

| # | Loại | Nguồn | Tần suất | Dung lượng/giờ | Lưu ở đâu |
|---|---|---|---|---|---|
| **D1** | Joint state (q, qd, qdd) | Servo encoder | 1 kHz | ~100 MB | Parquet |
| **D2** | Force/torque (6-axis) | F/T sensor | 1 kHz | ~100 MB | Parquet |
| **D3** | Weld process (current, voltage, wire) | Weld controller | 100 Hz | ~10 MB | Parquet |
| **D4** | Camera frames (RGB + depth) | RGB-D camera | 30 Hz | ~5 GB | MCAP / compressed |
| **D5** | IMU vibration | IMU (robot wrist) | 1 kHz | ~50 MB | Parquet |
| **D6** | Audio | Microphone (optional) | 16 kHz | ~100 MB | WAV → compress |
| **D7** | Operator intervention events | HMI | event-driven | <1 MB | JSONL |
| **D8** | UI events (edit, accept, reject) | HMI | event-driven | <1 MB | JSONL |
| **D9** | AI predictions + confidence | perception-ai | 1-30 Hz | ~10 MB | JSONL |
| **D10** | Safety events (violation, recovery) | Safety Shield | event-driven | <1 MB | JSONL + critical log |

**Tổng:** ~6 GB/giờ hoạt động → cần disk strategy (xem §7)

---

## 2. Time base — BẮT BUỘC dùng CLOCK_MONOTONIC

```
Mọi timestamp = uint64 nanoseconds, lấy từ CLOCK_MONOTONIC

  ✅ 1699999999999123456  (ns since boot, monotonic)
  ❌ wall clock time      (có thể nhảy khi NTP sync)
  ❌ System.currentTimeMillis()  (có thể revert)
```

**Lý do:**
- Sync dữ liệu đa phương thức: cần so sánh chính xác giữa 2 topic
- Monotonic = không nhảy, không revert, so sánh được
- Khi lưu ra file: kèm wall-clock offset 1 lần (để người đọc hiểu thời gian)

**Sync markers:**
- Nếu camera có hardware trigger → dùng cùng trigger với servo cycle
- Nếu không → ghi drift estimate, correction khi post-process

---

## 3. Định dạng lưu trữ

### 3.1 Chọn format

| Dữ liệu | Format | Lý do |
|---|---|---|
| **Time-series** (D1, D2, D3, D5) | **Apache Parquet** | Columnar, nén tốt, query nhanh (Pandas/DuckDB) |
| **Multi-modal** (D4 + metadata) | **MCAP** | ROS2 native, streaming, seek được, metadata embedded |
| **Event log** (D7, D8, D9, D10) | **JSONL** | Append-only, dễ parse, human-readable |
| **Camera-only** (nếu tách) | **Zarr / HDF5** | Chunked, hỗ trợ partial read |

### 3.2 Tại sao Parquet cho time-series

```python
# Query nhanh (DuckDB, Pandas)
import duckdb
df = duckdb.query("""
    SELECT ts_ns, q1, q2, q3, torque_wrist
    FROM 'data/2026-11-20/*.parquet'
    WHERE ts_ns BETWEEN ? AND ?
    AND torque_wrist > 10.0  -- tìm điểm lực cao
""").df()
```

- ✅ Nén ZSTD: 5-10× nhỏ hơn CSV
- ✅ Pushdown predicate: không đọc toàn bộ file
- ✅ Schema evolution: thêm column không break consumers cũ
- ✅ Native support trong Python, C++, Rust, Spark

### 3.3 MCAP cho camera + multi-modal

```
record.mcap
├── schema: sensor_msgs/Image
├── schema: sensor_msgs/CameraInfo
├── schema: sensor_msgs/PointCloud2
├── schema: robotcore/JointState
├── schema: robotcore/WeldProcess
└── schema: robotcore/OperatorEvent
    ├── Channel: /camera/color/image_raw
    ├── Channel: /camera/depth/image_raw
    ├── Channel: /robot/joint_states
    ├── Channel: /weld/process
    ├── Channel: /events/operator_intervention
    └── Channel: /predictions/pose
```

- ✅ Zero-copy đọc (chunked index)
- ✅ Seek được theo time range
- ✅ Multi-schema trong 1 file
- ✅ ROS2 native (nếu dùng ROS2 sau này)

---

## 4. Schema chi tiết

### 4.1 D1 — JointState (Parquet)

```
schema: robotcore.JointState
  ts_ns:            uint64     (CLOCK_MONOTONIC, ns)
  seq:              uint32     (khớp với RT cycle)
  q:                double[11] (6 robot + 5 external, rad)
  qd:               double[11] (rad/s)
  qdd:              double[11] (rad/s², optional — estimate nếu sensor không có)
  torque_est:       double[11] (Nm, optional — estimate từ motor current)
  cmd_q:            double[11] (target, để so với actual)
  safety_verdict:   uint8      (ACCEPT=0, CLAMP=1, REJECT=2)
  violation_code:   uint16     (xem SafetyModel)
```

### 4.2 D2 — ForceTorque (Parquet)

```
schema: robotcore.ForceTorque
  ts_ns:            uint64
  frame:            string     ("tcp" | "flange" | "base")
  fx:               double     (N)
  fy:               double     (N)
  fz:               double     (N)
  tx:               double     (Nm)
  ty:               double     (Nm)
  tz:               double     (Nm)
  raw_or_filtered:  uint8      (0=raw, 1=filtered)
```

### 4.3 D3 — WeldProcess (Parquet)

```
schema: robotcore.WeldProcess
  ts_ns:             uint64
  arc_current_a:     float32
  arc_voltage_v:     float32
  wire_feed_mm_min:  float32
  travel_speed_mm_s: float32
  gas_flow_l_min:    float32   (optional)
  arc_on:            bool
  weave_active:      bool
  weave_amplitude_mm: float32  (nếu active)
  weave_frequency_hz: float32
  temperature_torch: float32   (optional, nếu có sensor)
```

### 4.4 D4 — CameraFrame (MCAP)

```
topic: /camera/color/image_raw
schema: sensor_msgs/Image
  height, width: uint32
  encoding: string ("rgb8" | "bgr8" | "mono8")
  data: bytes (Có thể nén PNG/JPEG để giảm size)

topic: /camera/depth/image_raw
schema: sensor_msgs/Image
  encoding: "16UC1" (mm) hoặc "32FC1" (m)
  data: bytes

metadata (embedded):
  camera_intrinsics: {fx, fy, cx, cy, distortion[]}
  camera_extrinsics: 4x4 matrix (camera → flange, hand-eye calibrated)
```

### 4.5 D7 — OperatorEvent (JSONL)

```jsonl
{"ts_ns": 1699999999999123456, "event": "operator_intervention", "user_id": "welder_01", "job_id": "uuid", "action": "jog_override", "reason": "seam_misaligned", "joint_idx": 2, "delta_rad": 0.05}
{"ts_ns": 1699999999999123457, "event": "operator_accept", "user_id": "welder_01", "seam_id": "uuid", "confidence_reported": 0.92}
{"ts_ns": 1699999999999123458, "event": "operator_reject", "user_id": "welder_01", "seam_id": "uuid", "reason": "wrong_side"}
```

### 4.6 D9 — AI_Prediction (JSONL)

```jsonl
{"ts_ns": 1699999999999123456, "model": "foundationpose_v1", "object_id": "part_123", "pose_6dof": {"x": 100.0, "y": 200.0, "z": 50.0, "qx": 0, "qy": 0, "qz": 0, "qw": 1}, "confidence": 0.87, "inference_ms": 45.2}
{"ts_ns": 1699999999999123457, "model": "seam_segmentation_v3", "seam_candidates": [{"polyline": [[x,y,z],...], "confidence": 0.92}], "inference_ms": 120.5}
```

### 4.7 D10 — SafetyEvent (JSONL + critical log)

```jsonl
{"ts_ns": 1699999999999123456, "severity": "CRITICAL", "violation": "JOINT_POS_LIMIT", "joint_idx": 3, "limit_rad": 2.7, "actual_rad": 2.75, "action": "CLAMP", "recovery_hint": "Reduce jog delta"}
{"ts_ns": 1699999999999123457, "severity": "ERROR", "violation": "E_STOP", "trigger": "hardware_button", "recovery": "operator_reset"}
```

**Bắt buộc:** Mọi SafetyEvent cũng ghi vào **critical log riêng** (không xoá, không rotate) — phục vụ audit.

---

## 5. Data layout trên disk

```
data/                                       ← KHÔNG commit (gitignore)
└── 2026-11-20/                             ← theo ngày
    ├── session_001/                        ← 1 buổi chạy workcell
    │   ├── meta.json                        ← metadata (robot, operator, job)
    │   ├── joints.parquet                   ← D1
    │   ├── force.parquet                    ← D2
    │   ├── weld.parquet                     ← D3
    │   ├── camera.mcap                      ← D4 (có thể tách nếu quá lớn)
    │   ├── imu.parquet                      ← D5
    │   ├── audio.wav.gz                     ← D6 (optional)
    │   ├── operator_events.jsonl            ← D7
    │   ├── ui_events.jsonl                  ← D8
    │   ├── ai_predictions.jsonl             ← D9
    │   ├── safety_events.jsonl              ← D10 (critical, KHÔNG xoá)
    │   └── summary.json                     ← tổng hợp cuối session
    ├── session_002/
    └── ...
```

### 5.1 `meta.json` (mỗi session)

```json
{
  "schema_version": "session/1.0",
  "session_id": "uuid",
  "started_ts_ns": 1699999999999123456,
  "ended_ts_ns": 1699999999999999999,
  "duration_s": 3600.5,
  "robot_package": "ma2010",
  "tcp_id": "welding_torch",
  "operator_id": "welder_01",
  "job_id": "uuid",
  "seam_id": "uuid",
  "workpiece": "D51_dim20",
  "camera_model": "realsense_d455",
  "ai_models": ["foundationpose_v1", "seam_seg_v3"],
  "intervention_count": 5,
  "weld_length_m": 12.3,
  "weld_accept_rate": 0.95,
  "sensor_health": {
    "force_sensor": "ok",
    "camera": "ok",
    "audio": "dropped"
  }
}
```

### 5.2 `summary.json` (tổng hợp session — cho dashboard)

```json
{
  "schema_version": "summary/1.0",
  "session_id": "uuid",
  "totals": {
    "weld_length_m": 12.3,
    "arc_on_time_s": 1800,
    "travel_speed_avg_mm_s": 245.5,
    "intervention_count": 5,
    "intervention_rate_per_hour": 5.0,
    "safety_events": 3,
    "avg_ai_confidence": 0.89,
    "audio_quality": 0.85
  },
  "breakdown": {
    "by_seam_type": { "fillet": 8.1, "butt": 4.2 },
    "by_hour": [ {"hour": 9, "weld_m": 4.2}, ... ]
  }
}
```

---

## 6. Data flywheel workflow

```
┌─────────────────────────────────────────────────────────────────┐
│ DAYTIME: Collect (ở xưởng khách)                                │
│  • Workcell chạy 80-90% tự động                                 │
│  • 10-20% ca khó → operator can thiệp                            │
│  • MỌI sự can thiệp được ghi: D7 (OperatorEvent)                │
│  • MỌI dữ liệu sensor ghi đồng bộ (D1-D6)                        │
│  • Camera ghi RGB-D song song với joint state                    │
│  + Force-GELLO (<$600) → thu data hàn/tiếp xúc (cấm UMI 6.1 mm) │
│  + HIL-UMI (Quest 3) → chỉ dùng cho OOD machine tending thô     │
└─────────────────────────────┬───────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│ NIGHT: Train (GPU workstation)                                   │
│  • Query: "tìm session có intervention > 3 lần"                  │
│  • Extract: trước intervention, operator làm gì?                 │
│  • Dataset: {(obs, intervention, correction)}                    │
│  • Train: fine-tune policy (DAgger / Residual)                   │
│  • Validate: safety shield vẫn reject invalid output?            │
└─────────────────────────────┬───────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────────┐
│ NEXT DAY: Deploy (push tới fleet)                                │
│  • Model registry: model@v1.3, SHA-signed                       │
│  • Push qua OTA (nếu có internet) hoặc USB (air-gapped)         │
│  • Canary: 1 robot chạy 24h trước khi fleet-wide                 │
│  • Monitor: safety events rate, intervention rate ↓?              │
└─────────────────────────────────────────────────────────────────┘
```

**Bắt buộc cho flywheel:**
1. **Mọi intervention được ghi** — đây là dữ liệu giá trị nhất
2. **Time-sync** — ảnh phải khớp với lực + joint state
3. **Schema versioned** — train sau này vẫn parse được
4. **Retention policy** — không xoá data cũ, chỉ nén/retained

---

## 7. Disk & retention

### 7.1 Capacity planning

| Scenario | Data/giờ | Dữ liệu/tháng (200h) |
|---|---|---|
| Chỉ joint + process | ~120 MB | ~24 GB |
| + camera RGB-D (compressed) | ~5 GB | ~1 TB |
| + audio (WAV) | ~5.2 GB | ~1 TB |
| + full (không compress) | ~6 GB | ~1.2 TB |

### 7.2 Retention policy

| Age | Action | Giữ lại |
|---|---|---|
| 0-7 ngày | Hot (SSD) | Full, chưa compress |
| 7-30 ngày | Warm (SSD) | Full, ZSTD compress (5×) |
| 30-90 ngày | Cold (HDD/Cloud) | Full, ZSTD compress |
| > 90 ngày | cold storage (cold storage) | Summary + safety events + sampled data |
| **Safety events** | **Forever** | **KHÔNG BAO GIỜ XOÁ** |

### 7.3 Cloud sync (optional)

- Nếu có internet: periodic upload đến S3/GCS/MinIO
- Nếu air-gapped: USB export theo tuần
- Encryption: AES-256 cho data khách hàng

---

## 8. Access control

| Data | Ai được xem | Ghi chú |
|---|---|---|
| Safety events | Mọi người (audit) | KHÔNG được filter |
| Operator events | Operator, supervisor | Chứa user_id |
| Camera frames | Team AI, Data scientist | Có thể chứa hình ảnh nhạy cảm (xưởng) |
| Joint + process | Mọi engineer | Không nhạy cảm |
| AI predictions | Team AI | |
| Raw point cloud | Team AI | Có thể nhận diện được thiết bị → bảo mật |

---

## 9. Compliance & quy định

| Yêu cầu | Cách handle |
|---|---|
| **GDPR (EU)** | Nếu có camera ghi người → cần consent; anonymize trước khi train |
| **NDA khách hàng** | Data khách hàng = IP khách hàng → contract specify |
| **Bảo mật** | Encrypt at rest (AES-256), TLS khi sync cloud |
| **Audit** | Safety events + operator actions = immutable log |

---

## 10. Liên kết

- Process model: [PROCESS_MODEL.md](PROCESS_MODEL.md) (Data Plane cắt ngang)
- background source: [tài liệu nội bộ] (Data Flywheel nguyên tắc)
- Playbook: [../ops/DATA_COLLECTION_PLAYBOOK.md](../ops/DATA_COLLECTION_PLAYBOOK.md)
- ADR: [../decisions/](../decisions/) (gồm [ADR-011](../decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md) cho `LeRobotDataset v3.0` & quy trình thu mẫu `Force-GELLO`)
