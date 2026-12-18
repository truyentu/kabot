# IPC Contracts — Hợp đồng giao tiếp giữa các process

**Trạng thái:** `[TARGET]` — design đã chốt, chưa implement
**Last updated:** 2026-11-21
**Milestone:** [M1](../roadmap/M1_core_data_plane/M1_PLAN.md)

---

> **Quy tắc:** Mọi thay đổi contract phải tạo ADR mới.
> HMI và core-kernel phát triển độc lập — contract là ranh giới duy nhất.

---

## 1. Ba contract trong hệ thống

| # | Contract | Ai nói chuyện | Transport | Version |
|---|---|---|---|---|
| **C1** | `ipc/1.0` | HMI ↔ controller-app | ZeroMQ REQ/REP + PUB/SUB | `schema_version` |
| **C2** | ABI 1 | core-kernel ↔ hardware simulator | Shared memory + fixed C POD | uint32_t abi_version |
| **C3** | `cypweld/0.1` | CypWeld ↔ controller-app | File (JSON) hoặc gRPC | `schema_version` |

---

## 2. C1 — HMI ↔ controller-app (ZeroMQ)

### 2.1 Envelope chung

Mọi message đều bọc trong envelope:

```json
{
  "schema_version": "ipc/1.0",
  "type": "GET_STATUS",
  "correlation_id": "550e8400-e29b-41d4-a716-446655440000",
  "ts_ms": 1699999999999,
  "payload": { }
}
```

| Field | Type | Bắt buộc | Ghi chú |
|---|---|---|---|
| `schema_version` | string | ✅ | Format: `ipc/<major>.<minor>` |
| `type` | string | ✅ | Message type, UPPER_SNAKE |
| `correlation_id` | string (UUID) | ✅ | Request-response matching |
| `ts_ms` | int64 | ✅ | `CLOCK_MONOTONIC` ms |
| `payload` | object | ✅ | Type-specific, schema theo `type` |

**Backward compatibility:**
- Thêm field mới trong `payload` → minor bump, KHÔNG break
- Xóa field hoặc đổi ý nghĩa → major bump, PHẢI ADR
- Core từ chối nếu thiếu `schema_version` hoặc major không hỗ trợ

### 2.2 Endpoint

| Channel | Direction | Address | Dùng cho |
|---|---|---|---|
| REQ/REP | HMI → controller | `tcp://*:5555` | Request/response, command |
| PUB/SUB | controller → HMI | `tcp://*:5556` | Broadcast events, status |

### 2.3 Message types (tóm tắt, sẽ mở rộng khi implement)

**Connection & heartbeat**
- `PING` / `PONG`
- `HELLO` (handshake, negotiate version)

**Status & monitor**
- `GET_STATUS` / `STATUS`
- `GET_JOINT_POSITIONS` / `JOINT_POSITIONS`
- `GET_IO_STATE` / `IO_STATE`

**Teaching**
- `DRAG_TEACH_START` / `DRAG_TEACH_STOP`
- `RECORD_WAYPOINT` / `WAYPOINT_RECORDED`
- `SAVE_TEACH_PATH` / `TEACH_PATH_SAVED`
- `REPLAY_TEACH_PATH`

**Jog**
- `JOG_JOINT` (single joint, delta)
- `JOG_CARTESIAN` (XYZ delta)
- `JOG_STOP`

**Job execution**
- `LOAD_JOB` / `JOB_LOADED`
- `START_JOB` / `PAUSE_JOB` / `RESUME_JOB` / `STOP_JOB`
- `JOB_PROGRESS` (broadcast)

**Robot package & config**
- `GET_ROBOT_CATALOG` / `ROBOT_CATALOG`
- `SELECT_ROBOT_MODEL` / `SELECT_ROBOT_MODEL_ACK`
- `GET_ACTIVE_ROBOT` / `ACTIVE_ROBOT`

**Tool & calibration**
- `GET_TOOL_LIST` / `TOOL_LIST`
- `START_TCP_CALIBRATION` / `RECORD_CALIBRATION_POINT` / `FINISH_CALIBRATION`
- `START_BASE_CALIBRATION` / `RECORD_BASE_POINT` / `FINISH_BASE_CALIBRATION`

**Homing & modes**
- `START_HOMING` / `STOP_HOMING` / `HOMING_STATE`
- `SET_OPERATION_MODE` / `OPERATION_MODE_CHANGED` (T1/T2/AUT/EXT)

**Welding**
- `SET_WELD_RECIPE` / `WELD_RECIPE_ACK`
- `WELD_ARC_START` / `WELD_ARC_STOP`
- `WEAVE_CONFIG` / `WEAVE_ACK`

**External axes**
- `GET_EXTERNAL_AXES` / `EXTERNAL_AXES`
- `SET_POSITIONER_ANGLE` / `POSITIONER_ACK`

**Safety (broadcast từ core)**
- `SAFETY_EVENT` (broadcast từ controller qua PUB)
- `E_STOP_TRIGGERED`
- `LIMIT_VIOLATION`
- `SINGULARITY_WARNING`
- `THERMAL_WARNING`

**Scan / AI workflow** (tương lai, có thể thêm sau)
- `SCAN_START` / `SCAN_PROGRESS` / `SCAN_RESULT`
- `AI_PLAN_REQUEST` / `AI_PLAN_RESULT`
- `JOB_PREFLIGHT_RESULT`

### 2.4 Sample payloads

```jsonc
// Request: JOG_JOINT
{
  "schema_version": "ipc/1.0",
  "type": "JOG_JOINT",
  "correlation_id": "uuid",
  "ts_ms": 1699999999999,
  "payload": {
    "joint_idx": 2,
    "delta_rad": 0.05,
    "max_speed_rad_s": 0.5
  }
}

// Response: JOG_JOINT_ACK
{
  "schema_version": "ipc/1.0",
  "type": "JOG_JOINT_ACK",
  "correlation_id": "uuid",
  "ts_ms": 1699999999999,
  "payload": {
    "success": true,
    "applied_delta_rad": 0.05,
    "new_position_rad": 1.2345,
    "safety_verdict": "ACCEPT"
  }
}

// Broadcast: SAFETY_EVENT
{
  "schema_version": "ipc/1.0",
  "type": "SAFETY_EVENT",
  "ts_ms": 1699999999999,
  "payload": {
    "severity": "WARNING" | "ERROR" | "CRITICAL",
    "code": "JOINT_LIMIT",
    "joint_idx": 3,
    "limit_rad": 2.7,
    "actual_rad": 2.75,
    "action_taken": "CLAMP",
    "recovery_hint": "Reduce jog delta and retry"
  }
}
```

---

## 3. C2 — Fixed Hard RT ABI, v1 (M1 simulation)

### 3.1 Regions

| Region | Producer | Consumer | Rate | Payload |
|---|---|---|---|---|
| /robotcore_cmd | core-kernel | hardware simulator | 1 kHz | RtCommandV1, one setpoint |
| /robotcore_fb | hardware simulator | core-kernel | 1 kHz | RtFeedbackV1 |

Controller-to-core planning and FlatBuffers batch loading (up to 256 waypoints) are Non-RT M2 scope. They are not part of these two simulation regions.

### 3.2 Fixed C POD

Source: repo-contracts/include/robotcontracts/abi_rt_v1.h (package v0.1.0, ABI version 1).
Sizes: RtHeaderV1=16 B, RtCommandV1=256 B, RtSafetyStateV1=64 B, RtFeedbackV1=320 B. The three message/state types align to 64 B; the embedded header aligns to 4 B.

Each top-level frame starts with uint32_t magic, abi_version, struct_size and reserved. Layout is asserted in C11 and C++17. Supported hosts are little-endian IEEE-754 float/double. No pointers, bool, strings or variable arrays.

- RtCommandV1: header; seq; ts_ns; opcode; override_pct (0..1); q[11] in rad; qd[11] in rad/s; seam_offset[6] (base-frame mm then rad); seam_offset_enabled.
- RtSafetyStateV1: verdict (ACCEPT=0, CLAMP=1, REJECT=2, UNKNOWN=3); violation_code; reserved bytes.
- RtFeedbackV1: header; seq; ts_ns; status_flags bit mask; safety; q[11]; qd[11]; cycle_jitter_ns; last_cmd_seq.

Safety Shield always verifies the candidate setpoint and hardware state. Active seam offsets are rejected in M1 until an M2 transform/IK adapter can apply them. E-stop/fault comes from simulator feedback bits, never from a command. Inactive joints/reserved bytes are zero.

### 3.3 Ownership and watchdogs

A separate cache-line control word is outside the ABI payload. Single producer writes only when EMPTY, publishes FULL with release ordering; consumer acquires FULL, copies then releases EMPTY. Unread frames cannot be overwritten. No allocation or wait occurs in cycle processing.

Timestamps are uint64_t CLOCK_MONOTONIC nanoseconds. Sequence comparisons handle uint32 wrap. Duplicate/out-of-order frames do not refresh watchdogs. Header mismatch rejects with numeric INVALID_ABI diagnostics.

Commands older than 2 ms cause hold and STALE_COMMAND. Stale feedback causes the core to reject and publish no fresh motion target, allowing the simulator watchdog to hold. Three consecutive timeout cycles latch FAULT until simulation restart. Production reset is outside scope.

### 3.4 Timing and scope

Each frame is below 2 KB: one target, no batch. JSONL, Parquet, camera data and FlatBuffers stay outside RT.
Linux benchmark reports absolute-schedule wake lateness p50/p99/p99.9/max, execution, round-trip latency, Safety Shield timing and missed deadlines. M1_ACCEPTANCE has no numerical jitter threshold; no jitter PASS threshold is invented. ADR-006 supersedes the old RT format.

---

## 4. C3 — CypWeld ↔ controller-app (File JSON)

### 4.1 WeldJob schema

Theo [CypWeld contract](../reference/CYPWELD_INTEGRATION.md):

```jsonc
{
  "schema_version": "weld-job/0.1",
  "job_id": "uuid",
  "source_provenance": {
    "project_id": "uuid",
    "scan_asset_id": "uuid",
    "scan_revision": 3,
    "producer": "cypweld",
    "content_hash": "sha256:..."
  },
  "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
  "workpiece_frame": { ... },
  "seams": [
    {
      "seam_id": "uuid",
      "geometry": { "type": "polyline3d", "points": [[0,0,0],[100,0,0]] },
      "weld_side": "left",
      "review_status": "accepted",
      "confidence": 0.95,
      "source_cloud_revision": 3
    }
  ],
  "torch_path": {
    "status": "proposal",
    "samples": [
      {
        "position_mm": [0, 0, 0],
        "orientation": { "format": "xyzw", "value": [0, 0, 0, 1] },
        "approach": false,
        "retract": false,
        "process": { "travel_speed_mm_s": 250.0 }
      }
    ]
  },
  "robot_requirements": {
    "tcp_id": "welding_torch",
    "external_axes": ["positioner_E2"],
    "orientation_policy": "powermill_resolves"
  },
  "validation": {
    "geometry_checked": true,
    "ik_checked": false,       // CypWeld KHÔNG tính IK
    "collision_checked": false,
    "dry_run": false,
    "hardware_validated": false
  }
}
```

### 4.2 Contract rules (từ CypWeld)

1. Không default ngầm cho units, frame, quaternion order
2. `accepted` chỉ nghĩa operator chấp thuận trong CypWeld — **KHÔNG** nghĩa reachable
3. `ik_checked`, `collision_checked` phải phản ánh evidence thật
4. Mọi transform ghi rõ chiều (`parent_to_frame`) + test inverse
5. Adapter từ chối schema/frame không hỗ trợ với diagnostic có cấu trúc

---

## 5. Test strategy cho contract

### 5.1 Contract test — bắt buộc trong CI

```bash
# Cross-check C++ enum ↔ C# constant
scripts/contract-check.sh

# Fixture: cùng message, verify cả 2 side parse cùng kết quả
tests/fixtures/ipc/v1/
  ├── status_request.json
  ├── jog_joint_request.json
  └── safety_event.json
```

### 5.2 Backward compatibility test

```bash
# Test với version cũ — phải từ chối hoặc degrade gracefully
scripts/contract-compat.sh --old-version 1.0 --new-version 1.1
```

### 5.3 Fuzzing (đặc biệt cho SafetyShield)

```bash
# Gửi random invalid payload — phải từ chối, KHÔNG crash
scripts/contract-fuzz.sh --iterations 10000
```

---

## 6. Liên kết

- Process model: [PROCESS_MODEL.md](PROCESS_MODEL.md)
- Safety: [SAFETY_MODEL.md](SAFETY_MODEL.md)
- Data: [DATA_MODEL.md](DATA_MODEL.md)
- ADR: [../decisions/ADR-001-transport-cho-rt-loop.md](../decisions/ADR-001-transport-cho-rt-loop.md)
