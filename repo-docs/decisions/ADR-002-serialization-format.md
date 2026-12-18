# ADR-002: Serialization by channel

**Trạng thái:** Accepted; owner-authorized revision 2026-11-21
**Last updated:** 2026-11-21
**Date:** 2026-11-20
**Related decision:** ADR-006

## Decision

| Channel | Format | Scope |
|---|---|---|
| HMI to controller, 10–100 Hz | JSON over ZeroMQ | Non-RT versioned envelope |
| Hard RT at 1 kHz | Fixed C POD over shared memory | One setpoint per cycle, M1 simulation |
| Trajectory batch loading | FlatBuffers, at most 256 waypoints | Non-RT, M2 |
| Time-series persistence | Parquet | Non-RT Data Plane |
| Multimodal persistence | MCAP | Non-RT Data Plane |
| Events | JSONL | Non-RT append-only logging |

Hard RT uses repo-contracts/include/robotcontracts/abi_rt_v1.h. Each top-level frame begins with uint32_t magic, abi_version and struct_size. Each structure is aligned to 64 bytes and smaller than 2 KB. No schema-version strings or variable arrays enter the cycle.

## Rationale and consequences

A fixed setpoint resolves the earlier conflict between 256 waypoints and a roughly 2 KB command region. Layout, offsets, numeric codes and size form a versioned interface contract, verified in C11 and C++17. Incompatible versions and malformed inputs fail closed.

C POD does not provide automatic schema evolution. Adding/reinterpreting fields requires a version change. Consumers pin the contract version. This ABI targets little-endian IEEE-754 binary32/binary64 hosts, not heterogeneous networks.

Copying POD does not make shared memory race-free; the ownership protocol in ADR-006 is mandatory. Timing and failure recovery require measured evidence.

FlatBuffers code generation and batches remain M2 Non-RT scope. Original acceptance items F2/F4 stay pending rather than being marked PASS by fixed-ABI tests. Data Plane persistence and HMI are not implemented by this change.

## References

- [IPC_CONTRACTS](../architecture/IPC_CONTRACTS.md)
- [DATA_MODEL](../architecture/DATA_MODEL.md)
- [ADR-001 original transport](ADR-001-transport-cho-rt-loop.md)
- [ADR-006 current Hard RT decision](ADR-006-hard-rt-pod-v1.md)
