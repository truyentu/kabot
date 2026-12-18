# robotcore-hardware

**Trạng thái:** Skeleton (2026-11-20)
**Vai trò:** Firmware + EtherCAT + hardware configs

## Scope (theo [ADR-003](../repo-docs/decisions/ADR-003-repo-split.md))

- **firmware/**: STM32H743ZI firmware (FreeRTOS + LwIP) — từ project cũ, sẽ migrate
- **ethercat/**: IgH EtherLab configs, ESI files (Delta B3-E)
- **configs/**: Servo tuning params, network configs, boot params
- **docs/**: Hardware wiring, commissioning procedure

## Hardware target

| Thành phần | Chọn | Trạng thái |
|---|---|---|
| Controller PC | x86 IPC, kernel 6.12 PREEMPT_RT | [TARGET] |
| NIC EtherCAT | Intel I350-T4 (4 port) | [DECIDED] chưa mua |
| Servo drives | Delta B3-E EtherCAT, CiA402 CSP | [DECIDED] |
| Teach pendant | x86 mini PC, Windows touch | [DECIDED] |

## Milestone

- M1: Migration firmware từ project cũ (optional, chưa cần cho software-only)
- M2: EtherCAT setup, RT commissioning (xem [ops/DEPLOY.md](../repo-docs/ops/DEPLOY.md))

## Safety

Hardware safety (E-stop, safety relay) là **bắt buộc theo standard** (ISO 13849, IEC 60204-1).
Safety Shield software KHÔNG THAY THẾ hardware E-stop.

Xem [../repo-docs/architecture/SAFETY_MODEL.md](../repo-docs/architecture/SAFETY_MODEL.md)
