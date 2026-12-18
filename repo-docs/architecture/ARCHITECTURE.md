# Architecture — Tổng quan hệ thống

**Trạng thái:** `[TARGET]` — phần lớn chưa implement
**Last updated:** 2026-11-20
**Milestone liên quan:** [M1](../roadmap/M1_core_data_plane/M1_PLAN.md), [M2](../roadmap/)

> **Quy tắc R1:** Tài liệu này mô tả **mục tiêu kiến trúc**. Phần hiện trạng
> đã được verify nằm riêng trong section 7. Khi phần `[TARGET]` được implement,
> phải đổi tag thành `[CURRENT]` kèm ngày verify.
>
> **Cảnh báo:** Đây là tài liệu ĐỊNH HƯỚNG. Nó không chứng minh điều gì chạy được.

---

## 1. Sản phẩm đang bán

**AI-Native Welding Workcell** — trạm hàn tự thích ứng cho xưởng sản xuất
high-mix low-volume.

Khách hàng nhận: **met hàn đạt chuẩn / ngày** (không nhận thông số robot).

Kiến trúc 3 nguyên tắc (từ [tài liệu nội bộ]):

1. Tách "não AI" khỏi "tủy sống RT"
2. Data Flywheel — mọi giờ chạy phải tạo dữ liệu
3. Bán kết quả, không bán thông số

---

## 2. Bốn tầng và ranh giới IP

```
╔═══════════════════════════════════════════════════════════════════════╗
║  TẦNG A — HMI                                                         ║
║  RobotController.UI (C#, WPF, Windows pendant)                        ║
║  Teaching, monitor, job management                                    ║
║  IP: THẤP → cho team software                                        ║
╚════════════════════╦══════════════════════════════════════════════════╝
                     │ ZeroMQ REQ/REP :5555 + PUB/SUB :5556 (JSON)
                     │ → contract versioned: ipc/1.0
                     │ → core-kernel KHÔNG phụ thuộc HMI
╔════════════════════╩══════════════════════════════════════════════════╗
║  TẦNG B — controller-app (C++, Linux, non-RT)                         ║
║  Job orchestration · IPC server · Motion planning · Welding logic     ║
║  ┌────────────────────────────────────────────────────────────────┐   ║
║  │ TẦNG B2 — perception-ai (Python/C++, GPU)                      │   ║
║  │ Camera → FoundationPose/SAM3 → Scene graph → Multi-branch IK   │   ║
║  │ Output: JOINT WAYPOINTS (không phải Cartesian)                 │   ║
║  │ IP: TRUNG BÌNH → team AI, nhưng policy/mapping giữ riêng      │   ║
║  └────────────────────────────────────────────────────────────────┘   ║
║  IP: THẤP → cho team software                                         ║
╚════════════════════╦══════════════════════════════════════════════════╝
                     │ shared memory + fixed C POD (ADR-006)
                     │ → chỉ JOINT WAYPOINTS + SeamOffset + Commands
                     │ → point cloud KHÔNG BAO GIỜ đi qua đây
╔════════════════════╩══════════════════════════════════════════════════╗
║  TẦNG C — core-kernel (C++, Linux PREEMPT_RT, 1 kHz)                  ║
║  IK in-RT · Interpolation · ★ SAFETY SHIELD ★ · EtherCAT CSP         ║
║  malloc-guard (chặn heap alloc trong RT thread)                       ║
║  IP: CAO — CROWN JEWEL → CHỈ CHỦ DỰ ÁN CÓ SOURCE                    ║
╚════════════════════╦══════════════════════════════════════════════════╝
                     │ EtherCAT (IgH EtherLab, 1 kHz, DC sync)
              ┌──────▼──────┐
              │ Servo drives │  Delta B3-E (CiA402 CSP)
              └─────────────┘
```

---

## 3. Ranh giới IP = ranh giới kiến trúc

> **"Ranh giới IP = ranh giới kiến trúc. Bảo vệ IP tốt đến từ tách module
> sạch, không phải từ giấu giếm."**

| Repo | Source ai được xem | Ship ra ngoài dưới dạng |
|---|---|---|
| `repo-core-kernel` | **Chỉ chủ dự án** | Binary `.so` + public API headers |
| `repo-controller-app` | Chủ + team software | Source (nếu cần) |
| `repo-perception-ai` | Chủ + team AI | Source, policy weights giữ riêng |
| `repo-hardware` | Chủ + team HW | Cấu hình + docs |
| `repo-docs` | Tất cả | Đọc-only |

**Giao diện phân phối:** core-kernel xuất binary và public API/ABI; implementation nằm trong src. Consumer dùng repo-contracts để pin phiên bản. Mỗi repo có build, test và release riêng.

Chi tiết: [decisions/ADR-003-repo-split.md](../decisions/ADR-003-repo-split.md)

---

## 4. Quy tắc bắt buộc khi code

### 4.1 Dependency direction (bắt buộc)

```
HMI ──────► contract ◄────── controller-app
                                  │
                                  ├──► core-kernel   (binary link)
                                  └──► perception-ai (contract)

core-kernel KHÔNG BAO GIỜ include header từ controller-app
core-kernel KHÔNG BAO GIỜ include header từ HMI
```

**Bất kỳ import ngược nào = ADR mới, không phải "chấp nhận được" khi review.**

### 4.2 Quy tắc an toàn

| # | Quy tắc |
|---|---|
| 1 | Mọi lệnh xuống servo **PHẢI** qua Safety Shield |
| 2 | Point cloud **KHÔNG BAO GIỜ** đi qua shared memory tới RT |
| 3 | RT loop **KHÔNG BAO GIỜ** cấp phát động (malloc) — dùng malloc-guard |
| 4 | AI output phải qua **clamping deterministic** trước khi clamp |
| 5 | Mọi safety test phải có trong CI — fail = không merge |

### 4.3 Quy tắc kiểm soát chất lượng

| Kiểm tra | Tool | Gate |
|---|---|---|
| Unit test core-kernel | GTest + golden CSV | **Bắt buộc pass 100%** |
| Contract test (C++ ↔ C#) | Script validate enum/string | **Bắt buộc pass** |
| Safety property test | Custom fuzzing + limit test | **Bắt buộc pass** |
| Code review | AI auditor + human | 2 người approve |
| RT性能 (jitter, latency) | cyclictest + bench | Theo milestone |

---

## 5. Công nghệ đã chọn

### 5.1 Dependency chính (core-kernel)

| Thư viện | Version | Lý do | License |
|---|---|---|---|
| Eigen | 3.4+ | Linear algebra, không có runtime dep | MPL2 |
| orocos-kdl | 0.15+ | IK fallback, LMA solver | LGPL2.1 |
| spdlog | 1.x | Logging (non-RT thread) | MIT |
| nlohmann-json | 3.x | JSON (non-RT thread) | MIT |
| FlatBuffers | 24.x | M2 Non-RT trajectory loading only | Apache2.0 |
| Ruckig | 0.9+ | Jerk-limited trajectory (fallback) | Apache2.0 |
| GTest | 1.14+ | Test framework | BSD3 |
| yaml-cpp | 0.8+ | Config parsing | MIT |

**Không dùng:**
- ❌ OCCT (chỉ ở repo-controller-app, tách process riêng)
- ❌ Hikrobot SDK (chỉ ở controller-app, tách plugin)
- ❌ Any Python runtime trong core-kernel

### 5.2 Hardware target

| Thành phần | Chọn | Trạng thái |
|---|---|---|
| Controller PC | x86-64 IPC, kernel 6.12 PREEMPT_RT | `[TARGET]` |
| NIC EtherCAT | Intel I350-T4 (4 port) | `[DECIDED]` hardware chưa mua |
| Servo drives | Delta B3-E EtherCAT, CiA402 CSP | `[DECIDED]` |
| Teach pendant | x86 mini PC, Windows, touch UI | `[DECIDED]` |
| Camera 3D | RGB-D (chưa chọn model) | `[UNKNOWN]` |

---

## 6. Mối quan hệ với 3 nguyên tắc chiến lược

| Nguyên tắc | Phản ánh ở đâu |
|---|---|
| **1. Tách não AI / tủy sống RT** | Tầng B2 (AI) và Tầng C (RT) tách process. Contract là shared memory, không phải source link |
| **2. Data Flywheel** | Data Plane cắt ngang mọi tầng. Log đồng bộ time-ms: ảnh + lực + dòng + rung + joint |
| **3. Bán kết quả** | HMI hiển thị "met hàn đạt chuẩn/giờ" không phải "độ chính xác ±0.1mm" |

---

## 7. Hiện trạng `[CURRENT]` — đã verify

> Cập nhật: 2026-11-20. Verify: grep source, đọc file.

| Thành phần | Trạng thái | Bằng chứng |
|---|---|---|
| Kinematics multi-robot (URDF + factory) | ✅ `CURRENT` | `IRobotKinematics.hpp`, `KinematicsFactory.hpp` trong Robot_controller cũ |
| Analytical IK (MA2010 hard-coded) | ⚠️ `CURRENT` nhưng cần generic | 25 tests pass, DH hard-code ở `AnalyticalKinematics.cpp:49` |
| Multi-branch IK (NDofIKResults) | ✅ `CURRENT` | `IRobotKinematics::computeAllIK` |
| Trajectory (Double-S, APO blend) | ⚠️ `CURRENT` nhưng chưa wire vào production | 20+ tests pass, `DoubleSCurveProfile` dead |
| Golden CSV test harness | ✅ `CURRENT` | 20 file CSV |
| ZeroMQ contract (REP:5555/PUB:5556) | ✅ `CURRENT` | 115+ message types, `MessageTypes.hpp` |
| RT core Linux | ❌ `NOT IMPLEMENTED` | grep `PREEMPT_RT` trong Robot_controller = 0 |
| EtherCAT (IgH) | ❌ `NOT IMPLEMENTED` | 0 file trong repo |
| Safety Shield | ❌ `NOT IMPLEMENTED` | 0 file |
| Data Plane logger | ❌ `NOT IMPLEMENTED` | TrajectoryRecorder chỉ ghi joint (không ảnh/lực/rung) |
| Kinesthetic teaching | ⚠️ `EXISTS` nhưng **KHÔNG BUILD** | `src/teach/` — grep CMakeLists = 0 refs |
| Welding state machine | ⚠️ `HEADER-ONLY` | `src/welding/*.hpp` — không có `.cpp` |
| Camera 3D + perception | ❌ `NOT IMPLEMENTED` | chỉ có `ILaserProfiler` (2D laser profile) |
| Vision/CAD (OCCT) | ⚠️ `CURRENT` nhưng cần tách process | trong build, nhưng chạy cùng process |

---

## 8. Liên kết quan trọng

- **Chiến lược:** [tài liệu nội bộ]
- **ADR:** [../decisions/README.md](../decisions/README.md)
- **Roadmap:** [../roadmap/ROADMAP.md](../roadmap/ROADMAP.md)
- **Hiện trạng chi tiết (project cũ):** [tài liệu nội bộ]
