---
paths:
  - "repo-core-kernel/src/rt/**"
  - "**/rt_loop*"
  - "**/RtLoop*"
---

# Real-time path zone (1 kHz cycle)

Code trong vùng này chạy mỗi 1 ms. Budget toàn cycle: 1000 μs,
trong đó IK < 100 μs, interpolation < 200 μs, Safety Shield < 50 μs.

## Cấm trong RT thread

| Cấm | Lý do | Thay bằng |
|---|---|---|
| `new` / `delete` / `malloc` | Có thể block → jitter | Static pool, pre-allocate |
| `std::vector::push_back` | Realloc possibility | `reserve()` ở init, fixed array |
| `std::string` construction | Alloc | `const char*`, pre-built buffer |
| `LOG_INFO` / spdlog direct | Mutex trong RT thread | Lock-free ring buffer, flush từ thread khác |
| Exceptions (`throw`) | Unwind không deterministic | `noexcept` + return code |
| Filesystem, network | Blocking không kiểm soát | Queue sang non-RT thread |
| System clock (`system_clock`) | Có thể nhảy (NTP) | `CLOCK_MONOTONIC` |

## Bắt buộc

1. `mlockall(MCL_CURRENT | MCL_FUTURE)` ở init.
2. `SCHED_FIFO` priority, CPU isolation (`isolcpus`).
3. Mọi allocation **trước khi** vào vòng lặp — trong loop chỉ đọc/ghi buffer
   đã cấp phát.
4. Sequence ID cho mọi input — detect stale/lost messages.
5. Benchmark test trong CI: cycle p99 < 50 μs, fail nếu vượt.

## Thứ tự vòng lặp (theo PROCESS_MODEL §7)

```
EtherCAT sync → read feedback → get target → interpolate
→ IK (nếu Cartesian) → SAFETY SHIELD → write servo → log ring buffer
```

Safety Shield **không bao giờ** bị skip, kể cả khi cycle gần hết budget
(khi đó → hold position, không phải "chạy nhanh hơn").

## Tham chiếu

- Spec: `repo-docs/architecture/PROCESS_MODEL.md` (§7)
- ADR-001 (shared memory transport), ADR-004 (Safety Shield)
