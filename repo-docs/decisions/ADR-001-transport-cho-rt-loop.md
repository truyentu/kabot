# ADR-001: Transport cho RT loop — Shared memory + FlatBuffers

**Status:** `Accepted`
**Date:** 2026-11-20
**Deciders:** Chủ dự án (CEO/Architect)
**Supersedes:** —
**Superseded by:** —

---

## Context

Cần chọn transport cho luồng dữ liệu giữa `controller-app` (non-RT, Linux) và
`core-kernel` (PREEMPT_RT, 1 kHz).

**Yêu cầu:**
- Deterministic: latency ổn định, không jitter từ allocator/scheduler
- Low latency: mỗi cycle 1 ms, transport phải < 5% budget = < 50 μs
- Zero-copy: tránh serialize/deserialize trong RT thread
- Persistence-friendly: FlatBuffers đọc được field mà không decode toàn bộ

**Payload truyền:** Joint waypoint (up to 256 samples), seam offset, commands.
**KHÔNG truyền:** point cloud, JSON, images (xem [PROCESS_MODEL §3](../architecture/PROCESS_MODEL.md)).

---

## Options

### Option A — ZeroMQ REQ/REP (dùng chung contract HMI)

```
Controller ──ZeroMQ──► core-kernel
```

- ✅ Đã có, đã test (100+ tests pass)
- ✅ Developer quen thuộc
- ❌ JSON serialize/deserialize mỗi cycle → CPU spike
- ❌ Không deterministic (malloc, GC của allocator)
- ❌ Kernel-level TCP stack → jitter không kiểm soát
- ❌ Quá chậm cho 1 kHz (typically 100-500 μs)

**→ Không đạt yêu cầu.**

### Option B — gRPC / Protobuf streaming

- ✅ Quen thuộc, codegen tốt, backward-compatible
- ❌ Phải copy để deserialize (protobuf không zero-copy)
- ❌ gRPC adds HTTP/2 overhead
- ❌ Reflection + string operations = không deterministic

**→ Không đạt yêu cầu.**

### Option C — POSIX shared memory + custom binary protocol

- ✅ Zero-copy, < 1 μs
- ✅ Không thêm dependency
- ❌ Tự viết protocol = dễ lỗi (endianness, versioning, alignment)
- ❌ Không có codegen → C++/Python/C# phải tự map

**→ Đạt, nhưng tốn công tự viết.**

### Option D — POSIX shared memory + FlatBuffers ⭐

- ✅ Zero-copy: đọc field trực tiếp từ buffer
- ✅ < 1 μs latency
- ✅ Schema codegen (C++, C#, Python, Rust)
- ✅ Versioning + forward/backward compatible (thêm field không break)
- ✅ Apache 2.0 license
- ✅ Đã dùng trong production bởi Intrinsic (icon-shared-memory)
- ✅ Dùng chung pattern với `icon-shared-memory` tham chiếu (Apache 2.0 OK)
- ❌ Learning curve (fbs schema, build codegen)
- ❌ Không auto-marshal như protobuf (explicit struct access)

**→ Đạt + bonus có production reference.**

### Option E — iceoryx2 / cyclonedds (DDS)

- ✅ < 1 μs, flat latency, zero-copy
- ✅ Publish-subscribe semantics
- ❌ iceoryx2 là Rust, learning curve
- ❌ DDS overhead cho simple 2-process
- ❌ Phức tạp hơn cần thiết cho use case này

**→ Overkill.**

---

## Decision

**Chọn Option D: POSIX shared memory + FlatBuffers.**

**Implementation pattern:**
- Vùng memory: `/robotcore_cmd`, `/robotcore_fbk`, `/robotcore_evt`
- FlatBuffers schema: `rt_contract.fbs` (xem [IPC_CONTRACTS §3](../architecture/IPC_CONTRACTS.md))
- Sync: binary futex (lockstep, per-cycle)
- Reference implementation: `intrinsic-ai/icon-shared-memory` (Apache 2.0)

**Không dùng ZeroMQ cho RT loop** — giữ ZeroMQ cho HMI ↔ controller-app (10-100 Hz).

---

## Consequences

### Tích cực
- Latency < 1 μs, deterministic
- Không có JSON/serialize overhead trong RT thread
- Codegen tự động → C++/C#/Python dùng chung schema
- Intrinsic đã dùng production → pattern đã chứng minh
- Dễ migrate sang iceoryx2 nếu cần sau này (pattern tương tự)

### Tiêu cực
- Developer phải học FlatBuffers + futex
- Tự viết sync layer (futex, timeout, recovery)
- Debug khó hơn: shared memory không inspect được như TCP dump
- Cần test kỹ: race condition, deadlock, timeout recovery

### Rủi ro & mitigation

| Rủi ro | Mitigation |
|---|---|
| Futex deadlock | Timeout 2 ms → fallback hold; test crash recovery |
| Race condition (write while read) | Lock-free SPSC pattern; sequence ID detect |
| Version skew | `schema_version` trong envelope; từ chối major không hỗ trợ |
| Developer không quen | Đóng gói thành library `robotcore::shm`, hide futex detail |

---

## References

- [Intrinsic icon-shared-memory](https://github.com/intrinsic-ai/icon-shared-memory) — production reference, Apache 2.0
- [FlatBuffers official docs](https://google.github.io/flatbuffers/)
- [PROCESS_MODEL §3](../architecture/PROCESS_MODEL.md)
- [IPC_CONTRACTS §3](../architecture/IPC_CONTRACTS.md)
- ADR-002 (Serialization format choice)
