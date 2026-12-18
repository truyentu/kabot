# Deploy — Hướng dẫn triển khai ra xưởng

**Trạng thái:** Draft — sẽ cập nhật chi tiết ở M2/M3
**Last updated:** 2026-11-20
**Milestone:** M2 (RT commissioning), M3 (khách hàng đầu tiên)

---

> **Mục đích:** Chuẩn hóa quy trình deploy → giảm lỗi, giảm time-to-productive,
> phục vụ audit khi cần.

---

## 1. Overview: 3 môi trường

| Môi trường | Mục đích | Hardware |
|---|---|---|
| **Dev** | Developer laptop | Windows/WSL2 |
| **Staging** | Test trước khi ra xưởng | Lab IPC + robot simulatetor |
| **Production** | Xưởng khách hàng | IPC Linux + robot thật |

---

## 2. Deploy lên Staging (M2 — commissioning)

### 2.1 Hardware checklist

```
[ ] 1. IPC x86-64 (mục tiêu: ≥4 core, 8GB RAM, Intel i210/i211/I350 NIC)
[ ] 2. Intel I350-T4 NIC (4-port, cho EtherCAT + camera + HMI + spare)
[ ] 3. Delta B3-E servo drives (6 axes robot + external axes)
[ ] 4. Servo motors + encoder cables
[ ] 5. E-stop button + safety relay (Pilz PNOZ hoặc tương đương)
[ ] 6. Teach pendant (x86 mini PC + touch screen)
[ ] 7. Camera 3D (RGB-D, GigE hoặc USB — chưa chọn model)
[ ] 8. Power supply, wiring, grounding
[ ] 9. Network switch (cho HMI ↔ IPC ↔ camera)
```

### 2.2 Software checklist

```
[ ] 1. OS: Ubuntu 22.04 LTS (hoặc Debian 12)
[ ] 2. Kernel: 6.12 PREEMPT_RT (mainline, có RT integrated)
[ ] 3. Boot params: isolcpus=2,3, nohz_full=2,3, rcu_nocbs=2,3
[ ] 4. BIOS: disable C-states, disable Turbo Boost, set Performance governor
[ ] 5. EtherCAT: IgH EtherLab kernel module (ec_ethercats.ko)
[ ] 6. Dependencies: Eigen, KDL, FlatBuffers, spdlog, yaml-cpp, GTest
[ ] 7. Build: cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build
[ ] 8. Install: sudo cmake --install build
[ ] 9. Systemd services: robotcore-kernel, robotcore-controller, hmi-bridge
[ ] 10. Config: load RobotPackage for actual robot (DH, limits, TCP)
```

### 2.3 RT commissioning sequence

> ⚠️ **Chưa được verify trên hardware.** Đây là draft procedure cho M2.

```
Phase A: OS + RT setup
  1. Install Ubuntu 22.04 + kernel 6.12-rt
  2. Verify: uname -a (có -rt suffix)
  3. Config boot params (isolcpus, nohz_full)
  4. Config BIOS (disable C-states)
  5. Verify: cyclictest -m -Sp90 -i1000 -l1000000
     → Target: max latency < 50 μs (chưa verify trên hardware thật)

Phase B: EtherCAT setup
  1. Install IgH EtherLab
  2. Bind I350-T4 port 0 to ec_igb.ko (unbind from Linux)
  3. Verify: ethercat master (show 0 slaves)
  4. Power on servos → verify: ethercat slaves (show 6 drives)
  5. Verify: PDO mapping (CiA402 CSP: 0x6040, 0x6041, 0x607a, 0x6064...)
  6. DC sync: ecrt_master_application_time, sync0Shift tuning
     → Target: jitter < 100 ns (hardware-bound, master jitter không degrade)

Phase C: Servo commissioning (CHẬM, có người giám sát)
  1. DISABLE servo power (E-stop pressed)
  2. Enable one axis at a time (J1 first)
  3. Jog each axis manually (very slow, e.g. 1°/s)
  4. Verify direction (sai direction = reverse motor wires)
  5. Verify encoder feedback khớp lệnh (actual ≈ target)
  6. Test limit switches (soft + hard limit)
  7. Test E-stop → verify servo power cut
  8. Repeat cho mọi axis

Phase D: Robot homing + TCP calibration
  1. Power on full robot
  2. Home từng axis (using limit switches hoặc laser)
  3. TCP calibration (6-point method hoặc 3-point + orient)
  4. Base frame calibration (3-point method)
  5. Verify FK: home position → TCP expected
  6. Verify IK: known pose → expected joint angles

Phase E: RT loop commissioning
  1. Start robotcore-kernel (SCHED_FIFO, mlockall)
  2. Verify: cyclictest song song → không spike
  3. Test: low-speed jog qua HMI
  4. Verify: Safety Shield test cases (mọi violation → hold)
  5. Test: E-stop → hold → recovery
  6. Soak test: 1h jog loop, monitor jitter + temp

Phase F: Safety validation
  1. Test mọi safety case trong SAFETY_MODEL.md
  2. Verify: hardware E-stop < 50 ms (theo IEC 60204-1)
  3. Verify: software E-stop → hold, recover OK
  4. Verify: joint limit → clamp/reject
  5. Verify: singular avoidance → warn
  6. Document: safety test report với evidence
```

---

## 3. Deploy lên Production (M3 — khách hàng đầu tiên)

### 3.1 Pre-deployment checklist

```
[ ] 1. Staging soak test 72h pass (jitter, temp, memory leak)
[ ] 2. Safety test report completed + reviewed
[ ] 3. RobotPackage for customer's robot configured + verified
[ ] 4. TCP + base frame calibrated (trên robot khách)
[ ] 5. Operator training completed (xem OPERATOR_TRAINING.md)
[ ] 6. Field issue log template ready (xem FIELD_ISSUES.md)
[ ] 7. Backup: config, RobotPackage, calibration data
[ ] 8. Rollback plan: nếu fail → revert về version trước
```

### 3.2 Deployment procedure

```
1. Ship: IPC (pre-installed OS + software), pendant, cables, docs
2. Onsite: install hardware (mount IPC, wire EtherCAT, connect servos)
3. Power on + verify: OS, RT, EtherCAT (Phase A-C above)
4. Calibrate: TCP + base frame (Phase D)
5. RT commissioning (Phase E)
6. Safety validation (Phase F)
7. Training: operator (1-2 ngày)
8. Pilot: chạy 1-2 ngày với giám sát
9. Handover: documentation + support contact
10. Follow-up: 1 tuần, 1 tháng check-in
```

### 3.3 Rollback plan

Nếu deploy fail:
```
1. Stop: E-stop → disable servo power
2. Diagnosis: đọc logs (journalctl -u robotcore-kernel)
3. Option A: hot-fix → rebuild + deploy (nếu trivial)
4. Option B: rollback → install previous binary version
5. Option C: full reinstall → từ backup image
6. Report: FIELD_ISSUES.md → root cause + fix
```

---

## 4. Monitoring & support

### 4.1 Metrics phải monitor

| Metric | Target | Alert |
|---|---|---|
| RT jitter (p99) | < 50 μs | > 100 μs |
| CPU temp | < 80°C | > 85°C |
| Disk usage | < 80% | > 90% |
| Safety events | 0 critical | Any critical |
| Intervention rate | < 10% | > 20% |
| Weld quality (operator report) | ≥ 95% | < 90% |

### 4.2 Log collection

```bash
# Local: systemd journal
journalctl -u robotcore-kernel --since "1 hour ago"

# Data Plane: safety events (never deleted)
ls -la /var/lib/robotcore/data/*/safety_events.jsonl

# Remote (nếu có internet): periodic upload to S3/MinIO
```

### 4.3 Support tiers

| Tier | Vấn đề | Xử lý |
|---|---|---|
| **T1** (operator) | Restart, E-stop recovery, basic config | Document → OPERATOR_TRAINING.md |
| **T2** (field support) | Hardware issue, calibration | Onsite hoặc remote (SSH) |
| **T3** (dev) | Software bug, RT issue | Log analysis → bug fix → patch deploy |

---

## 5. Liệt kê biến thể deployment

| Variant | Hardware | Software | Dùng cho |
|---|---|---|---|
| **Simulator-only** | PC bất kỳ | core-kernel + FirmwareSimulator | Dev, CI |
| **Staging** | IPC + servos | Full stack | Commissioning, safety test |
| **Production (single robot)** | IPC + 1 robot + pendant | Full stack | Khách hàng đơn lẻ |
| **Production (multi-robot)** | IPC + 2+ robots | Full stack + multi-robot coordinator | M6 |

---

## 6. Liên kết

- Safety: [../architecture/SAFETY_MODEL.md](../architecture/SAFETY_MODEL.md)
- Process model: [../architecture/PROCESS_MODEL.md](../architecture/PROCESS_MODEL.md)
- Roadmap M2: [../roadmap/ROADMAP.md](../roadmap/ROADMAP.md)
- Operator training: [OPERATOR_TRAINING.md](OPERATOR_TRAINING.md) (sẽ viết ở M3)
- Field issues: [FIELD_ISSUES.md](FIELD_ISSUES.md) (sẽ viết ở M3)
