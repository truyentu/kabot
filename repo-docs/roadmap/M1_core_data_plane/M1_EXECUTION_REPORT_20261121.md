# Báo cáo triển khai nền tảng M1

Trạng thái: VERIFIED_LOCAL; chưa nghiệm thu M1
Last updated: 2026-11-21

## Kết quả bốn bước

| Bước | Kết quả | Bằng chứng |
|---|---|---|
| 1. Backup và tách kho | PASS | 6 bundle hợp lệ; root Git đã gỡ; lịch sử kỹ thuật init sạch; keyword/object scan = 0 |
| 2. Luật và đặc tả | PASS | CLAUDE rules, IPC POD, ADR-002 revision và ADR-006 |
| 3. Contracts và Safety Shield | PASS_LOCAL | ABI v0.1.0: 256/64/320 B; 21 safety tests PASS; no bypass API |
| 4. RT simulation/benchmark | WINDOWS_FALLBACK | Native tests PASS; Linux source/script có sẵn; POSIX target chưa chạy |

Bản gốc thực tế có 21 file kỹ thuật gồm metadata, không phải 22. Kho sạch được tạo từ toàn bộ 21 file đó; sau đó thêm ADR-006 và runbook theo thay đổi đã duyệt.

## Build/test thực tế

- Core: 6/6 CTest targets, 30 GTest cases plus two ABI executables.
- Hardware: 4/4 targets, five simulator tests and two mailbox tests plus ABI tests.
- Contracts: 2/2 targets (C11, C++17).
- Safety: 21/21 tests, 10k property and 10k fuzz iterations.
- Integration: 1000 shield-to-simulator cycles in one process; mailbox: 100k concurrent frames.
- Windows safety timing (ns): p50=1600, p99=2700, p99.9=8100, max=106600. This is not target jitter.

Logs/XML: debug_output/m1_windows_20261121 at workspace root. Safety/hardware code remains uncommitted on feature branches for review. Contract package is committed/tagged v0.1.0. No remote push or hardware deployment occurred.

## Phạm vi và giới hạn

Standard-DH geometry supports six revolute joints with configured TCP. Unsupported geometry fails closed. Mesh collision detection is not implemented: the shield checks trusted collision state. Seam offset application is reserved/rejected in M1. Simulated HOLD does not implement physical braking/STO.

Ubuntu WSL2 cannot start because Virtual Machine Platform/Hyper-V is unavailable. No changes were made to virtualization settings. One Linux entry script runs at least 60,000 cycles idle and loaded and produces a table for every criterion; its Bash syntax and embedded Python report code were checked, but the Linux programs were not compiled or executed here.

Coverage 100% line/branch is not established. Human review is pending. Full IK/trajectory salvage, persistence/Data Plane and remote CI requirements remain outside this foundation implementation. These criteria are left open rather than passed by unit tests.

## Từng tiêu chí nghiệm thu gốc

| ID | Trạng thái | Tiêu chí gốc | Evidence / giới hạn |
|---|---|---|---|
| A1 | NOT_RUN | `cmake -B build && cmake --build build` pass trên **Ubuntu 22.04** (evidence: CI log) | Chưa có bằng chứng cho tiêu chí này. |
| A2 | PASS_LOCAL | `cmake -B build && cmake --build build` pass trên **Windows MSVC** (evidence: CI log) | MSVC 19.40, Release x64; core_build.log. CI remote chưa chạy. |
| A3 | PASS | `ctest` pass **100%** — 0 fail, 0 skip (evidence: ctest output) | Core 6/6; hardware 4/4; contracts 2/2 CTest targets, 0 fail/skip. |
| A4 | NOT_RUN | Coverage: `gcovr` report cho core-kernel **≥ 85% line** (evidence: coverage.html) | Chưa có bằng chứng cho tiêu chí này. |
| A5 | NOT_RUN | Coverage: SafetyShield **= 100% line + 100% branch** (evidence: coverage report) | Chưa có bằng chứng cho tiêu chí này. |
| B1 | NOT_RUN | Load 7 robot packages (ma2010, gp110, kr10r1420, kuka_kr6_r900, generic_6axis, +2) — 0 fail (evidence: test log) | Chưa có bằng chứng cho tiêu chí này. |
| B2 | NOT_RUN | FK khớp analytical vs URDF: position error **< 0.01mm** cho 15 test configs (evidence: test output) | Chưa có bằng chứng cho tiêu chí này. |
| B3 | NOT_RUN | FK khớp analytical vs URDF: orientation error **< 0.001 rad** (RPY) (evidence: test output) | Chưa có bằng chứng cho tiêu chí này. |
| B4 | NOT_RUN | IK `mode=CONTINUOUS_PROCESS`: solve 1 solution, allow tool-Z rotation, verify psi optimization hoạt động (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| B5 | NOT_RUN | IK `mode=RIGID_6DOF`: collect up to **8 solutions** cho wrist-spherical robot (evidence: test count) | Chưa có bằng chứng cho tiêu chí này. |
| B6 | NOT_RUN | IK `mode=RIGID_6DOF` cho wrist-offset robot: **fallback numerical**, không crash (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| B7 | NOT_RUN | `dh_convention: "modified_dh"` → analytical detect incompatible → throw (evidence: negative test) | Chưa có bằng chứng cho tiêu chí này. |
| B8 | NOT_RUN | Golden IK test: 25 test cases pass (từ project cũ) (evidence: test output) | Chưa có bằng chứng cho tiêu chí này. |
| B9 | NOT_RUN | Benchmark: analytical IK **< 100 μs** p99 (evidence: benchmark log) | Chưa có bằng chứng cho tiêu chí này. |
| C1 | NOT_RUN | Golden trajectory test: 20 CSV files pass (tolerance 1e-6) (evidence: test output) | Chưa có bằng chứng cho tiêu chí này. |
| C2 | NOT_RUN | Double-S curve: jerk-limited, boundary acceleration = 0 — 20 unit tests pass (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| C3 | NOT_RUN | Coordinated motion + APO blend: 15 + 8 tests pass (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| C4 | NOT_RUN | Benchmark: interpolation per cycle **< 200 μs** (evidence: benchmark) | Chưa có bằng chứng cho tiêu chí này. |
| C5 | NOT_RUN | External axes sync: joint + positioner đồng bộ (evidence: golden test case `ptp_with_external`) | Chưa có bằng chứng cho tiêu chí này. |
| D1 | NOT_RUN | Unit tests: **100% line coverage**, mọi ViolationCode test (evidence: coverage) | Chưa có bằng chứng cho tiêu chí này. |
| D2 | PASS | Property tests: 4 invariants (clamped in bounds, NaN → REJECT, ...) pass 10k random (evidence: test log) | 10k property iterations: bounds, velocity, acceleration, determinism; nonfinite input checks. |
| D3 | PASS | Fuzz tests: 10k random input → **0 crash, 0 throw** (evidence: test log) | 10k random bit-pattern fuzz cases; no crash/throw. |
| D4 | PASS_LOCAL | Timing: p50 **< 10 μs**, p99 **< 50 μs** (evidence: benchmark) | Windows safety timing only; no Linux RT timing evidence. |
| D5 | NOT_RUN | Integration test: mọi servo write PHẢI qua Safety Shield — **grep test pass** (evidence: test log) | Chưa có bằng chứng cho tiêu chí này. |
| D6 | PASS | 3 strictness modes: SOFT_CLAMP, HARD_REJECT, MIXED behave đúng (evidence: test) | Three strictness modes tested; E-stop always rejects. |
| D7 | NOT_RUN | Safety analysis document hoàn thành (threat model, failure modes) (evidence: docs/SAFETY_ANALYSIS.md) | Chưa có bằng chứng cho tiêu chí này. |
| D8 | PENDING_HUMAN | Human review: Safety Shield code review bởi ít nhất **1 người khác AI** (evidence: review comment) | Cần human review có bằng chứng trước merge/nghiệm thu safety. |
| D9 | NOT_RUN | AI peer review: Claude Code review với chuyên gia an toàn (nếu có) (evidence: review log) | Independent reviewer could not start in this environment. |
| E1 | NOT_RUN | Ghi simulated data 1 giờ (joint @1kHz, weld @100Hz, operator events) — 0 fail (evidence: log files) | Chưa có bằng chứng cho tiêu chí này. |
| E2 | NOT_RUN | Parquet: query DuckDB < **100 ms** cho 10k rows (evidence: query timing) | Chưa có bằng chứng cho tiêu chí này. |
| E3 | NOT_RUN | Time-sync: accuracy **< 1 ms** giữa joint topic và weld topic (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| E4 | NOT_RUN | JSONL events: append + parse round-trip pass (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| E5 | NOT_RUN | Retention policy: rotate + compress chạy đúng schedule (evidence: test với fake clock) | Chưa có bằng chứng cho tiêu chí này. |
| E6 | NOT_RUN | **Safety events KHÔNG BAO GIỜ bị xoá** bởi retention policy (evidence: negative test) | Chưa có bằng chứng cho tiêu chí này. |
| E7 | NOT_RUN | Disk monitoring: alert khi > 80% (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| E8 | NOT_RUN | Schema versioning: filename + migration script skeleton (evidence: docs + test) | Chưa có bằng chứng cho tiêu chí này. |
| F1 | PARTIAL | Shared memory: 2 process round-trip **1000 iterations** — 0 fail (evidence: test log) | 1000 cycles in one process pass; two POSIX processes not run here. |
| F2 | DEFERRED_M2 | FlatBuffers codegen: C++ + Python/C# generate OK (evidence: build log) | ADR-006 moves FlatBuffers codegen to Non-RT M2; original criterion not passed. |
| F3 | PASS_LOCAL | Version negotiation: major mismatch → **reject có diagnostic** (evidence: test) | Wrong ABI version/magic/size rejects with numeric INVALID_ABI diagnostics. |
| F4 | DEFERRED_M2 | Forward compat: thêm field → old reader **không crash** (evidence: test) | Fixed ABI rejects incompatible changes; no FlatBuffers forward-compat test. |
| F5 | PASS_LOCAL | Fuzz: 10k invalid payload → reject, 0 crash (evidence: test log) | 10k malformed ABI commands rejected with hold; no crash. |
| F6 | PARTIAL | Timeout: controller-app chậm 2 ms → core-kernel detect `STALE_COMMAND` → hold (evidence: test) | Simulator 2 ms command watchdog/three-timeout latch tested; controller integration absent. |
| F7 | PARTIAL | Timeout: core-kernel chậm → controller-app detect `SAFETY_HOLD` → pause (evidence: test) | Core stale-feedback hold/no-publish tested; controller-app pause absent. |
| F8 | NOT_RUN | ZeroMQ envelope: request/response round-trip, 115+ message types parse (evidence: test) | Chưa có bằng chứng cho tiêu chí này. |
| F9 | NOT_RUN | Contract test = merge gate: fail PR không merge được (evidence: CI config + test fail demo) | Chưa có bằng chứng cho tiêu chí này. |
| G1 | NOT_RUN | GitHub Actions (hoặc GitLab CI) chạy cho **mỗi repo** (evidence: CI badges) | Chưa có bằng chứng cho tiêu chí này. |
| G2 | NOT_RUN | Core-kernel CI: build Linux + Windows + test + coverage (evidence: CI log) | Chưa có bằng chứng cho tiêu chí này. |
| G3 | NOT_RUN | Safety test = **merge gate** — demo: fail test → PR không merge được (evidence: demo) | Chưa có bằng chứng cho tiêu chí này. |
| G4 | NOT_RUN | Contract test = merge gate (evidence: demo) | Chưa có bằng chứng cho tiêu chí này. |
| G5 | NOT_RUN | Coverage threshold enforced: < 85% → fail (evidence: demo) | Chưa có bằng chứng cho tiêu chí này. |
| G6 | NOT_RUN | Cross-repo integration test nightly (evidence: scheduled workflow) | Chưa có bằng chứng cho tiêu chí này. |
| G7 | NOT_RUN | Docs CI: markdown lint + link check (evidence: CI log) | Chưa có bằng chứng cho tiêu chí này. |
| H1 | NOT_RUN | `ARCHITECTURE.md`: phần kinematics + trajectory + safety + data plane đổi tag `[TARGET]` → `[CURRENT]` với ngày verify (evidence: diff) | Chưa có bằng chứng cho tiêu chí này. |
| H2 | NOT_RUN | `PROCESS_MODEL.md`: confirm implementation khớp design, update nếu lệch (evidence: diff) | Chưa có bằng chứng cho tiêu chí này. |
| H3 | PASS_LOCAL | `IPC_CONTRACTS.md`: confirm schema match implementation (evidence: diff) | C POD source, sizes, offsets and IPC document reconciled; POSIX run pending. |
| H4 | PARTIAL | `SAFETY_MODEL.md`: confirm test coverage + timing match (evidence: diff) | Living safety model updated; line/branch coverage and target timing pending. |
| H5 | NOT_RUN | `DATA_MODEL.md`: confirm format + query examples chạy được (evidence: diff + query script) | Chưa có bằng chứng cho tiêu chí này. |
| H6 | PARTIAL | ADR 001-005 review: còn đúng? có supersede không? (evidence: ADR review log) | ADR-006 records RT supersession; full milestone ADR review not accepted. |
| H7 | PASS | ADR mới (nếu có): đã viết + accepted (evidence: new ADR files) | ADR-006 records owner-approved C POD transport. |
| H8 | PARTIAL | Public API headers doc (Doxygen hoặc equivalent) (evidence: docs/api/) | Contract README and safety API documentation available; full API documentation pending. |
| I1 | NOT_RUN | IK service API ready → M2 wire vào RT (evidence: API doc) | Chưa có bằng chứng cho tiêu chí này. |
| I2 | PARTIAL | Safety Shield ready → M2 wire vào RT loop (evidence: API doc + test) | Safety implementation/tests available; coverage/human review/target validation pending. |
| I3 | NOT_RUN | Trajectory ready → M2 dùng trong interpolation (evidence: API doc) | Chưa có bằng chứng cho tiêu chí này. |
| I4 | NOT_RUN | RT-safe primitives ready: malloc-guard, static pool, lock-free queue (evidence: code + test) | Chưa có bằng chứng cho tiêu chí này. |
| I5 | PARTIAL | Shared memory library ready → M2 dùng làm IPC (evidence: library + test) | POSIX channels and ownership tests supplied; target runtime not executed. |
| I6 | NOT_RUN | Data Plane ready → M2 ghi RT log (evidence: library + test) | Chưa có bằng chứng cho tiêu chí này. |

## Linux entrypoint

    bash repo-core-kernel/scripts/run_m1_benchmark_linux.sh

See [runbook](../../ops/M1_SIMULATION_RUNBOOK.md). The target report separates measured jitter/deadline misses from pass/fail requirements and never substitutes C POD layout tests for deferred FlatBuffers criteria.
