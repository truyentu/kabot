# Process Model — Luồng dữ liệu giữa các tầng

**Trạng thái:** `[TARGET]` — chưa implement
**Last updated:** 2026-11-21

---

## 1. Bốn process, ba transport

```
╔═════════════════════════════════════════════════════════════════════════╗
║  PROCESS 1: hmi-app   (Windows, WPF, C#)                                ║
║  - Teaching pendant, monitor, job selection                             ║
║  - Nhận: status, joint positions, warnings, job progress                ║
║  - Gửi: jog command, teach waypoint, job start, config                  ║
║  Tần suất: 10-100 Hz (không phải real-time)                             ║
╚═════════════════════════════════════════════════════════════════════════╝
                              │
                              │ ZeroMQ (REQ/REP :5555, PUB/SUB :5556)
                              │ JSON payload + envelope versioned
                              │ IPC contract v1.0 — xem IPC_CONTRACTS.md
                              │
╔═════════════════════════════════════════════════════════════════════════╗
║  PROCESS 2: controller-app   (Linux, non-RT, C++)                        ║
║                                                                          ║
║  ┌──────────────────────────────────────────────────────────────────┐   ║
║  │ • IPC server (ZeroMQ REP + PUB)                                   │   ║
║  │ • Job orchestration (weld job state machine)                      │   ║
║  │ • Offline motion planning (OMPL / FCL)                            │   ║
║  │ • Welding logic (recipe, weave params)                            │   ║
║  │ • CAD/OLP (OCCT — tách plugin, có thể crash)                      │   ║
║  │ • Vision bridge (laser profile 2D + seam tracker)                 │   ║
║  │ • ★ DATA PLANE — multi-modal logger                              │   ║
║  └──────────────────────────────────────────────────────────────────┘   ║
║                                                                          ║
║  ┌──────────────────────────────────────────────────────────────────┐   ║
║  │ PROCESS 2b: perception-ai (Python/C++, GPU)  ← ĐỘC LẬP          │   ║
║  │   Camera driver → FoundationPose / SAM3 → Scene graph            │   ║
║  │   → Multi-branch IK selection + collision check                   │   ║
║  │   → JOINT WAYPOINTS                                              │   ║
║  │   Tần suất: 1-30 Hz                                              │   ║
║  └──────────────────────────────────────────────────────────────────┘   ║
╚═════════════════════════════════════════════════════════════════════════╝
                              │
                              │ SHARED MEMORY (fixed C POD; ADR-006)
                              │ SPSC ownership, one setpoint/cycle
                              │ CHỈ truyền: JointWaypoint[] + SeamOffset + Commands
                              │ KHÔNG truyền: point cloud, JSON, images
                              │
╔═════════════════════════════════════════════════════════════════════════╗
║  PROCESS 3: core-kernel   (Linux PREEMPT_RT, C++, 1 kHz)                ║
║                                                                          ║
║  Kiểu (mỗi 1 ms):                                                        ║
║    1. Sync EtherCAT (Distributed Clocks)                                 ║
║    2. Đọc encoder feedback                                               ║
║    3. [Có goal?] → IK solve (in-RT)                                      ║
║    4. Interpolation (Double-S curve, look-ahead)                         ║
║    5. ★ SAFETY SHIELD — verify limit + singularity + workspace           ║
║    6. Write servo target position                                        ║
║    7. Ghi log (lock-free ring buffer) → Data Plane                       ║
║                                                                          ║
║  Bắt buộc:                                                              ║
║    - mlockall(MCL_CURRENT | MCL_FUTURE)                                  ║
║    - SCHED_FIFO priority 80                                              ║
║    - isolcpus=2,3                                                        ║
║    - malloc-guard: chặn dynamic heap alloc trong RT thread               ║
║                                                                          ║
║  Tần suất: 1 kHz (1 ms cycle), jitter target < 50 μs                     ║
╚═════════════════════════════════════════════════════════════════════════╝
                              │
                              │ EtherCAT (IgH EtherLab, Distributed Clocks)
                              │ CiA402 CSP mode, 1 kHz sync
                              │
                      ┌───────▼───────┐
                      │ Servo drives  │  6 axes + up to 5 external axes
                      │ Delta B3-E    │
                      └───────────────┘
```

---

## 2. Ba transport — tại sao chọn từng loại

| Transport | Tầng | Tại sao |
|---|---|---|
| **ZeroMQ** (REQ/REP + PUB/SUB) | HMI ↔ controller-app | Đã có sẵn, đã test, contract ổn định. Request/response + broadcast. JSON OK vì không real-time. |
| **Shared memory + C POD** (POSIX) | core-kernel ↔ hardware simulator (M1) | Fixed layout, one setpoint/cycle; target timing must be measured. Controller integration remains M2 scope. |
| **EtherCAT** (IgH, DC sync) | core-kernel ↔ servo | Hard real-time, DC sync <100ns hardware. Chuẩn công nghiệp. |

**Tại sao không dùng 1 transport cho tất cả:**

- ZeroMQ JSON ở 1 kHz → CPU serialize/deserialize → jitter
- Shared memory cho HMI → phức tạp hóa UI không cần thiết, UI không real-time
- EtherCAT cho planning → không có semantics cho message复杂

→ 3 mức tần số khác nhau (10 Hz / 1-30 Hz / 1 kHz) → 3 transport khác nhau.

---

## 3. Chi tiết shared memory contract

### 3.1 Cấu trúc

```
┌─ Shared Memory Region: /rw_command (controller-app → core-kernel) ─────┐
│  FlatBuffer: CommandEnvelope                                           │
│  - timestamp_ns      (uint64)                                          │
│  - sequence_id       (uint32)                                          │
│  - goal: one joint target (q[11], qd[11])                           │
│  - seam_offset: CartesianDelta (optional)                              │
│  - override_pct: float [0.0-1.0]                                       │
│  - command_type: PAUSE | RESUME | STOP | JOG | PATH_FOLLOW | ...      │
└────────────────────────────────────────────────────────────────────────┘
                     ↓ release/acquire ownership (1 kHz)

┌─ Shared Memory Region: /rw_feedback (core-kernel → controller-app) ────┐
│  FlatBuffer: FeedbackEnvelope                                          │
│  - timestamp_ns      (uint64)                                          │
│  - current_q         (double[N])                                       │
│  - current_qd        (double[N])                                       │
│  - status_flags: RUNNING | STOPPED | SAFETY_VIOLATION | SINGULAR | ... │
│  - safety_verdict: ACCEPT | CLAMPED | REJECTED                         │
│  - cycle_jitter_ns   (uint32)                                          │
│  - error_code        (enum)                                            │
└────────────────────────────────────────────────────────────────────────┘
```

### 3.2 Current M1 simulation interface

ADR-006 supersedes the earlier RT batch/lockstep design. The executable simulation connects core-kernel to hardware using one C POD target per cycle, not a controller-app batch.

- /robotcore_cmd: RtCommandV1, 256 bytes.
- /robotcore_fb: RtFeedbackV1, 320 bytes.
- Separate ownership word: EMPTY -> producer write -> FULL; consumer copy -> EMPTY.
- Numeric ABI header (magic/version/size), exact version/size matching.
- No blocking waits or allocations in cycle processing.
- Older than 2 ms command triggers simulated HOLD; three timeout cycles latch FAULT.
- Controller planning, FlatBuffers batch loading (up to 256 waypoints), persistent Data Plane and real EtherCAT remain future work.

Detailed authoritative layout and timing definitions: [IPC_CONTRACTS section 3](IPC_CONTRACTS.md), [ADR-006](../decisions/ADR-006-hard-rt-pod-v1.md). The Linux runtime has not been executed on the current Windows host.

---

## 4. Chi tiết ZeroMQ contract (HMI ↔ controller-app)

### 4.1 Pattern

```
HMI                          controller-app
 │                                │
 ├── REQ: "GET_STATUS" ──────────►│
 │◄──── REP: {status_json} ───────┤
 │                                │
 │◄──── SUB: {event_json} ────────┤   (PUB broadcasts events)
 │      (JOINT_UPDATED,          │
 │       SAFETY_EVENT,           │
 │       JOB_PROGRESS,           │
 │       LOG_ENTRY)              │
 │                                │
 ├── REQ: "JOG_JOINT" ───────────►│
 │◄──── REP: {ack_json} ─────────┤
```

### 4.2 Envelope versioning

```json
{
  "schema_version": "ipc/1.0",
  "type": "JOG_JOINT",
  "correlation_id": "uuid-v4",
  "ts": 1699999999999,
  "payload": {
    "joint_idx": 2,
    "delta_rad": 0.05
  }
}
```

**Quy tắc:**
- Core và HMI có thể chạy version khác nhau
- Controller-app từ chối envelope thiếu `schema_version`
- Thêm field mới → backward compatible (không cần version bump)
- Xóa/đổi ý nghĩa field → bump major version

Chi tiết đầy đủ: [IPC_CONTRACTS.md](IPC_CONTRACTS.md)

---

## 5. Data Plane — luồng cắt ngang

```
                  ┌─────────────── Data Plane (lock-free) ───────────────┐
                  │                                                       │
   HMI event ─────┤                                                       │
   (user override)│                                                       │
                  │                                                       │
   controller-app ┤─► multi-modal time-synced logger                     │
   (weld recipe)  │   ├─ camera frames (RGB-D)              @30 Hz       │
                  │   ├─ joint q, qd, torque_est            @1 kHz       │
                  │   ├─ force/torque (6-axis sensor)       @1 kHz       │
                  │   ├─ weld current, voltage, wire speed  @100 Hz      │
                  │   ├─ vibration (IMU)                    @1 kHz       │
                  │   ├─ audio (mic)                        @16 kHz      │
                  │   ├─ operator intervention events       @event       │
                  │   └─ UI events (edit/accept/reject)     @event       │
                  │                                                       │
   perception-ai  ┤─► predictions + confidence                           │
   (scene graph)  │                                                       │
                  │   → Parquet / HDF5 / MCAP                             │
                  │   → Time base: CLOCK_MONOTONIC (ns)                   │
                  │   → Sync marker: hardware trigger nếu có               │
                  └───────────────────────────────────────────────────────┘
                                        │
                        ┌───────────────▼───────────────┐
                        │  Weekly: train pipeline (GPU) │
                        │  → model registry             │
                        │  → push update to fleet       │
                        └───────────────────────────────┘
```

**Bắt buộc:**
- Mọi topic có timestamp `CLOCK_MONOTONIC` (không dùng wall clock)
- Sync marker chung (khi camera trigger sẵn)
- Data format: **Parquet** cho time-series, **MCAP** cho multi-modal

Chi tiết: [DATA_MODEL.md](DATA_MODEL.md)

---

## 6. Tại sao tách perception-ai thành process riêng

| Lý do | Chi tiết |
|---|---|
| **Crash isolation** | Python/GPU crash không làm sập controller-app |
| **Update riêng** | Đổi model AI không cần recompile C++ core |
| **Dependency riêng** | Python 3.11 + PyTorch + CUDA tách khỏi Linux RT |
| **Runtime riêng** | GPU inference 10-30 Hz, không ảnh hưởng planning 1 Hz |
| **Đội ngũ riêng** | Team AI không cần biết C++ motion planning |

**Không tách vì:**
- ❌ Không phải real-time (nó 10-30 Hz, không phải 1 kHz)
- ❌ Không phải performance critical (planning mới là)

---

## 7. Chi tiết core-kernel RT loop

```
every 1 ms (1 kHz):
  ┌────────────────────────────────────────────────────┐
  │ 1. ecrt_master_receive() — sync EtherCAT           │
  │ 2. ecrt_master_send() — send previous cycle cmds    │
  │                                                    │
  │ 3. Read feedback:                                  │
  │    - Joint position, velocity from drives          │
  │    - External axis feedback                        │
  │    - Safety signals (E-stop, limit switches)       │
  │                                                    │
  │ 4. [cmd available?]                                │
  │    a. Check sequence_id                            │
  │    b. If new: update trajectory buffer             │
  │    c. If STALE → SAFETY_HOLD                       │
  │                                                    │
  │ 5. Interpolation:                                  │
  │    - Look-ahead 250 ms                             │
  │    - Double-S curve (jerk-limited)                 │
  │    - Output: target_q                              │
  │                                                    │
  │ 6. IK solve (nếu input là Cartesian)              │
  │    - Analytical (config-driven DH)                 │
  │    - Fallback: KDL LMA numerical                   │
  │    - Check: joint limits, singularity margin       │
  │                                                    │
  │ 7. ★ SAFETY SHIELD ★ (xem SAFETY_MODEL.md)         │
  │    - verify(): ACCEPT / CLAMP / REJECT             │
  │    - Nếu REJECT → hold current position + alarm   │
  │                                                    │
  │ 8. Write servo target:                             │
  │    ecrt_slave_config_pdos_write()                  │
  │                                                    │
  │ 9. Log to ring buffer (lock-free, no malloc)       │
  └────────────────────────────────────────────────────┘
```

**Bắt buộc code style:**
- Không dùng `new`/`delete`/`malloc` trong RT thread → dùng static pool
- Không dùng `std::vector::push_back` ( có thể realloc ) → reserve ở init
- Không dùng `LOG_INFO` (mutex) → lock-free queue, flush bên ngoài
- Toàn bộ stack allocation hoặc pre-allocated

---

## 8. Failure modes & xử lý

| Failure | Xử lý |
|---|---|
| HMI disconnect | controller-app giữ state hiện tại, không dừng job |
| perception-ai crash | controller-app fallback sang mode manual (không có AI) |
| core-kernel detect safety violation | Safety Shield → SAFETY_HOLD, gửi event về HMI |
| EtherCAT lost sync | core-kernel ngay lập tức disable servo, E-stop |
| Data Plane disk full | Ưu tiên safety log, drop old camera frames |
| controller-app crash | core-kernel detect stale command → SAFETY_HOLD sau 2ms |
| E-stop vật lý | Hardware path, không qua software (deterministic, không fail) |

---

## 9. Liên kết

- Chi tiết contract: [IPC_CONTRACTS.md](IPC_CONTRACTS.md)
- Chi tiết safety: [SAFETY_MODEL.md](SAFETY_MODEL.md)
- Chi tiết data: [DATA_MODEL.md](DATA_MODEL.md)
- Reference: [tài liệu nội bộ]
