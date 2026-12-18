# ADR-006: Fixed POD ABI for the 1 kHz simulation channel

**Trạng thái:** Accepted by owner request, 2026-11-21
**Last updated:** 2026-11-21
**Supersedes:** ADR-001 serialization/synchronization for Hard RT and ADR-002 RT format.

One fixed setpoint per cycle travels in C11/C++17 POD structures from repo-contracts. Regions are /robotcore_cmd and /robotcore_fb, each smaller than 2 KB. Header fields magic, abi_version and struct_size are uint32_t. Exact version/size mismatches fail closed. Appending fields requires a version bump.

The core produces commands to the hardware simulator; the simulator produces feedback. Controller-to-core planning is a separate future integration. Only simulation is connected here.

Each region uses single-producer/single-consumer ownership: EMPTY -> write -> FULL (release); FULL (acquire) -> copy -> EMPTY (release). A producer cannot overwrite an unread frame. Atomic control words belong to transport metadata outside the payload. No blocking futex lockstep or unprotected seqlock copy is used in the RT cycle.

Batch loading of up to 256 waypoints and FlatBuffers move to M2 Non-RT trajectory loading. JSON, dynamic arrays, strings, pointers and camera data never enter these RT messages.

The benchmark uses an absolute CLOCK_MONOTONIC schedule. It records wake lateness, execution time, round-trip latency, safety timing and deadline misses. Performance is measured, not inferred from format. Windows tests do not certify Linux timing. Original acceptance F2/F4 remain pending; fixed ABI tests do not substitute for FlatBuffers codegen/forward compatibility.

E-stop/fault state comes from trusted simulator feedback and cannot be overridden by a command or test method. REJECT sends a hold only with fresh finite feedback; otherwise no fresh command is published and the simulator watchdog holds. No real hardware driver is included.
