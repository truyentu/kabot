# Robot contracts v0.1.1

Trạng thái: ABI 1 (RT + VLA additive); C11/C++17 layout tests verified on Windows MSVC.
Last updated: 2026-12-07

Source of truth: include/robotcontracts/abi_rt_v1.h (bit-identical since v0.1.0) and include/robotcontracts/abi_vla_v1.h (ADR-011 SERVO_STREAM_VLA + 6-axis F/T wrench feedback, pure C11, 0 atomics). Consumer versions use SameMinorVersion (`0.1` / `0.1.1`). Hosts must use little-endian IEEE-754 binary32/binary64. Arrays contain 11 slots; active joint count and axis types must match the out-of-band configuration on both sides. M1 fixture uses revolute joint units rad and rad/s; ADR-009 uses rad (revolute) and SI m (prismatic).

| Type | Size | Alignment |
|---|---:|---:|
| RtHeaderV1 | 16 | 4 |
| RtCommandV1 | 256 | 64 |
| RtSafetyStateV1 | 64 | 64 |
| RtFeedbackV1 | 320 | 64 |
| VlaActionWaypointV1 | 320 | 64 |
| VlaChunkHeaderV1 | 128 | 64 |
| VlaChunkPacketV1 | 20608 | 64 |
| FtWrenchFeedbackV1 | 128 | 64 |

Reserved fields and inactive axes are zero. Command opcode 1 is HOLD, 2 is SETPOINT; opcode 0 is not a valid motion command. override_pct is a fraction from 0 to 1. The core applies it before Safety Shield; simulator receives the resulting command with override 1. Active seam offsets are rejected in M1. Sequence counters wrap modulo 2^32; differences in (0, 2^31) are forward progress. timestamps are CLOCK_MONOTONIC nanoseconds in one boot/time namespace.

status_flags is a bit mask: IDLE=1, RUNNING=2, FAULT=4, SAFETY_HOLD=8, STALE_COMMAND=16, ESTOP=32. Safety codes and verdict numeric values are defined in the header. E-stop state comes only from trusted feedback.

Aligning the first member aligns the enclosing struct in both C11 and C++17. FFI consumers must respect the asserted offsets and explicitly allocate 64-byte-aligned buffers; a native language default struct layout is insufficient.

Build: cmake -S . -B build; cmake --build build --config Release; ctest --test-dir build -C Release --output-on-failure.

The contract is independent of any core implementation. POSIX ownership support used by the simulation lives in repo-hardware/simulation; the ABI does not contain synchronization primitives. Linux build/benchmark still requires target execution.
