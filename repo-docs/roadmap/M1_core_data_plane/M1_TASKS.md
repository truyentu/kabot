# M1 — Task Checklist

**Updated:** 2026-11-20
**Định dạng:** Checkbox `[ ]` pending, `[x]` done, `[~]` in progress

> **Quy tắc:** Task hoàn thành khi code + test pass + được verify (không phải chỉ "viết xong").

---

## Phase 1: Foundation (Tuần 1-4)

### T1.1 — Repo & scaffolding
- [ ] Tạo 5 repo private trên GitHub/GitLab (theo [ADR-003](../../decisions/ADR-003-repo-split.md))
- [ ] Push skeleton từ local (`git remote add` + `git push`)
- [ ] Setup branch protection: `main` protected, PR required
- [ ] Setup CODEOWNERS per repo (theo permission matrix)
- [ ] Create org/group: `robotcore` (hoặc tên khác)

### T1.2 — Build system
- [ ] `repo-core-kernel/CMakeLists.txt`: build static lib + install
- [ ] CMake: option cho platform (Linux/Windows)
- [ ] CMake: GLOB test files tự động (không khai báo thủ công — lesson từ project cũ)
- [ ] `repo-controller-app/CMakeLists.txt`: build exe
- [ ] `repo-perception-ai/pyproject.toml`: Python package skeleton
- [ ] Verify: `cmake -B build && cmake --build build && ctest` pass

### T1.3 — Contract skeleton
- [ ] `repo-docs/schemas/ipc_envelope.schema.json` (JSON schema)
- [ ] `repo-docs/schemas/rt_contract.fbs` (FlatBuffers skeleton)
- [ ] `repo-docs/schemas/weld_job.schema.json` (CypWeld)
- [ ] Contract test skeleton: validate envelope có `schema_version`
- [ ] Test fixture: `tests/fixtures/ipc/v1/*.json`

### T1.4 — CI skeleton
- [ ] `repo-core-kernel/.github/workflows/ci.yml` (build + test)
- [ ] `repo-controller-app/.github/workflows/ci.yml`
- [ ] `repo-perception-ai/.github/workflows/ci.yml` (pytest)
- [ ] `repo-docs/.github/workflows/ci.yml` (markdown lint)
- [ ] Verify: push trigger CI, pass

**Phase 1 exit:** Mọi repo có CI pass, build skeleton OK.

---

## Phase 2: Kinematics Salvage (Tuần 5-10)

### T2.1 — Salvage interfaces
- [ ] Port `MathTypes.hpp` từ project cũ → `include/robotcore/kinematics/`
- [ ] Port `IRobotKinematics.hpp`
- [ ] Port `KinematicsFactory.hpp` (registry pattern)
- [ ] Port `RobotKinConfig.hpp` + **thêm field DH** (project cũ thiếu!)
- [ ] Test: instantiate factory, resolve `generic` fallback

### T2.2 — Analytical IK refactor
- [ ] Port `AnalyticalKinematics.cpp` → **refactor: nhận `DHTable` từ constructor**
- [ ] Bỏ `initMA2010()` hard-code
- [ ] Support `DHConvention::STANDARD_DH` + `MODIFIED_DH` (project cũ chỉ standard)
- [ ] Port FK: `dhTransform()` chain
- [ ] Port IK: arm-plane derivation (lưu ý bug cũ `h3/h4 sign` — xem [tài liệu nội bộ])
- [ ] Port `IKSolution` (multi-branch, up to 8)
- [ ] Test: FK khớp với analytical reference values

### T2.3 — Numerical IK
- [ ] Port `KDLKinematics.cpp` (LMA solver)
- [ ] Port residual reject logic (>1 mm, >0.57°)
- [ ] Test: converge trên known poses
- [ ] Benchmark: < 1 ms typical

### T2.4 — URDF FK
- [ ] Port `UrdfForwardKinematics.cpp`
- [ ] Test: 15 configs (position <0.01mm, RPY <0.001 rad)

### T2.5 — Config parsing
- [ ] Parse `dh_convention` trong `RobotPackage` (project cũ có field nhưng không đọc!)
- [ ] Parse `ik_solver`, `wrist_type`, `ik_modes`
- [ ] Validation: `ik_solver=auto` + `wrist_type=spherical` → analytical hợp lệ?
- [ ] Validation: FK khớp analytical vs URDF, nếu sai → throw
- [ ] Port 7 robot packages (config/robots/*.yaml): ma2010, gp110, kr10r1420, kuka_kr6_r900, generic_6axis + 2 khác
- [ ] Test: load 7 packages, FK khớp

### T2.6 — KinematicsService (gộp adapter)
- [ ] Viết `KinematicsService` unified API
- [ ] Gộp `AnalyticalIKAdapter` vào service (hết type duplication — xem [tài liệu nội bộ])
- [ ] `SolveIK(mode=CONTINUOUS_PROCESS)`: allow tool-Z, DLS
- [ ] `SolveIK(mode=RIGID_6DOF)`: lock 6-DoF, multi-branch
- [ ] Test: mỗi mode → expected behavior

### T2.7 — Golden IK tests
- [ ] Port golden test fixtures (project cũ: `test_analytical_kinematics` 25 tests, `test_analytical_ik_adapter` 19 tests)
- [ ] Test: known pose → expected joint angles
- [ ] Test: multi-branch → count solutions (1, 2, 4, 8 tùy config)

**Phase 2 exit:** Load 7 robots, FK khớp analytical vs URDF, 3 IK modes chạy.

---

## Phase 3: Trajectory Salvage (Tuần 11-14)

### T3.1 — Double-S curve
- [ ] Port `DoubleSCurveProfile.cpp/.hpp`
- [ ] Port unit tests (project cũ: 20 tests pass)
- [ ] **Wire vào production-like interpolation** (project cũ: dead code, chưa ai gọi)
- [ ] Test: jerk-limited, boundary acceleration = 0

### T3.2 — Coordinated motion
- [ ] Port `CoordinatedMotion.cpp/.hpp` (APO blend, look-ahead)
- [ ] Port `BlendZone.cpp/.hpp`
- [ ] Port `ContinuousPath.cpp/.hpp`
- [ ] Port unit tests (project cũ: 15 tests + 8 APO tests)
- [ ] Test: PTP + external axes sync

### T3.3 — Golden trajectory
- [ ] Port 20 golden CSV files
- [ ] Test: expected joint sequence khớp (tolerance e.g. 1e-6)
- [ ] Cases: PTP, LIN, CIRC, APO, external axes

### T3.4 — Benchmark
- [ ] Benchmark: interpolation per cycle
- [ ] Target: < 200 μs
- [ ] Nếu chậm → optimize (pre-allocate, avoid dynamic)

**Phase 3 exit:** Golden test pass, benchmark < 200 μs.

---

## Phase 4: Safety Shield (Tuần 15-22) ⭐

### T4.1 — Design
- [ ] API design review: `SafetyShield.hpp` (xem [SAFETY_MODEL §3.1](../../architecture/SAFETY_MODEL.md))
- [ ] Config struct: `SafetyConfig` với limits từ `RobotPackage`
- [ ] Enum: `Verdict` (ACCEPT/CLAMP/REJECT), `ViolationCode` (10 codes)
- [ ] Design review với AI (peer review) — trước khi viết implementation
- [ ] Documentation: safety analysis document (tại sao mỗi check tồn tại)

### T4.2 — Implementation
- [ ] Implement check #1: `STALE_FEEDBACK`
- [ ] Implement check #2: `JOINT_POS_LIMIT`
- [ ] Implement check #3: `JOINT_VEL_LIMIT`
- [ ] Implement check #4: `JOINT_ACC_LIMIT`
- [ ] Implement check #5: `SINGULARITY` (σ_min từ SVD)
- [ ] Implement check #6: `PROCESS_LIMIT` (torch angle, travel speed)
- [ ] Implement optional: `CARTESIAN_LIMIT` (FK + workspace bounds)
- [ ] Implement optional: `COLLISION` (self-collision, nếu có mesh)
- [ ] Implement 3 strictness modes: SOFT_CLAMP, HARD_REJECT, MIXED
- [ ] Constraint: `noexcept`, no heap alloc, deterministic
- [ ] Static pool cho detail strings (không `std::string::append` trong RT)

### T4.3 — Unit tests (100% coverage)
- [ ] Test: Accept normal command
- [ ] Test: Clamp joint pos limit (mỗi joint)
- [ ] Test: Clamp joint vel limit
- [ ] Test: Clamp joint acc limit
- [ ] Test: Reject stale feedback
- [ ] Test: Reject singularity (σ_min < threshold)
- [ ] Test: Reject process limit (torch angle)
- [ ] Test: Reject Cartesian limit
- [ ] Test: Reject collision (nếu implement)
- [ ] Test: 3 strictness modes behave đúng
- [ ] Coverage: 100% line + 100% branch

### T4.4 — Property tests
- [ ] Invariant: clamped_q luôn trong [q_min, q_max]
- [ ] Invariant: target trong limits → verdict = ACCEPT
- [ ] Invariant: target vượt limits → verdict ≠ ACCEPT
- [ ] Invariant: NaN/Inf input → REJECT (không bao giờ ACCEPT)
- [ ] Invariant: verdict = CLAMP → clamped_q khác target_q (nếu có violation)
- [ ] Random input: 10k cases

### T4.5 — Fuzz tests
- [ ] 10k random input (doubles, incl. NaN, Inf, denormal)
- [ ] Verify: không crash, không throw
- [ ] Verify: verdict ∈ {ACCEPT, CLAMP, REJECT} (không có giá trị lạ)
- [ ] Verify: output valid (không NaN trong clamped_q)

### T4.6 — Timing tests
- [ ] Benchmark: 1M Verify() calls
- [ ] Target: p50 < 10 μs, p99 < 50 μs
- [ ] Test trong CI: fail nếu exceed
- [ ] Nếu chậm → optimize (O(1) checks, avoid SVD nếu không cần)

### T4.7 — Integration test
- [ ] Test: mọi servo write PHẢI qua Safety Shield (grep test: `write_servo` chỉ được gọi sau `Verify()`)
- [ ] Test: mock servo → verify safety semantics
- [ ] Test: violation → log event → publish

### T4.8 — Documentation
- [ ] Update [SAFETY_MODEL.md](../../architecture/SAFETY_MODEL.md): `[TARGET]` → `[CURRENT]` (cho phần verify)
- [ ] API doc: every public method
- [ ] Safety analysis document: threat model, failure modes, mitigations
- [ ] Test coverage report

**Phase 4 exit:** 100% test pass (unit + property + fuzz + timing), audit trail sẵn, documentation done.

---

## Phase 5: Data Plane (Tuần 23-26)

### T5.1 — Ring buffer
- [ ] Lock-free SPSC ring buffer (cho RT log)
- [ ] Pre-allocated (không malloc trong RT)
- [ ] Test: concurrent write/read, no race
- [ ] Benchmark: write < 1 μs

### T5.2 — Time-synced logger
- [ ] `CLOCK_MONOTONIC` timestamp (uint64 ns)
- [ ] Multi-topic: joint, weld, force, IMU, camera (metadata)
- [ ] Sync marker: hardware trigger (nếu có) hoặc drift estimate
- [ ] Test: time accuracy < 1 ms giữa 2 topic

### T5.3 — Parquet writer
- [ ] Integrate `parquet-cpp` hoặc Arrow
- [ ] Schema: `JointState`, `WeldProcess`, `ForceTorque`, `IMU`
- [ ] ZSTD compression
- [ ] Test: write 1M rows, query < 100 ms (DuckDB)

### T5.4 — JSONL writer
- [ ] Append-only cho events: `OperatorEvent`, `SafetyEvent`, `UIEvent`
- [ ] Test: append + parse round-trip

### T5.5 — Disk management
- [ ] Retention policy: hot/warm/cold/cold storage (xem [DATA_MODEL §7](../../architecture/DATA_MODEL.md))
- [ ] Rotate: daily folder, compress after 7 days
- [ ] Safety events: **KHÔNG BAO GIỜ XOÁ** (test: retention policy không touch safety events)
- [ ] Disk monitoring: alert khi > 80%

### T5.6 — Query tooling
- [ ] DuckDB integration
- [ ] Example queries: find session có intervention > 3, time range filter, weld length
- [ ] Python helper: `robotcore_data.query(...)`

### T5.7 — Schema versioning
- [ ] Schema version trong filename: `joints_v1_2026-11-20.parquet`
- [ ] Migration script skeleton (khi đổi schema)

### T5.8 — Performance test
- [ ] Write: 1 giờ data simulated (6 GB nếu có camera, 120 MB nếu không)
- [ ] Query: < 1 s cho 10k rows
- [ ] Retention: rotate + compress chạy đúng

**Phase 5 exit:** Ghi data simulated 1 giờ, query OK, retention chạy, safety events không bị xoá.

---

## Phase 6: Integration + Contract (Tuần 27-30)

### T6.1 — Shared memory library
- [ ] `robotcore::shm`: POSIX shm_open, mmap
- [ ] Futex sync: lockstep, timeout, recovery
- [ ] Sequence ID: detect stale
- [ ] Error handling: shm creation fail, futex timeout
- [ ] Test: 2 process round-trip

### T6.2 — FlatBuffers schema
- [ ] `rt_contract.fbs` đầy đủ (theo [IPC_CONTRACTS §3.2](../../architecture/IPC_CONTRACTS.md))
- [ ] Codegen: C++ (`flatc --cpp`)
- [ ] Codegen: Python (hoặc C#) — cho controller-app
- [ ] Version check: `schema_version` mismatch → reject

### T6.3 — Contract test
- [ ] Round-trip: controller-app → core-kernel → controller-app
- [ ] Version negotiation: major mismatch → reject
- [ ] Forward compat: thêm field → old reader OK
- [ ] Backward compat: remove field → new reader handle gracefully

### T6.4 — Fuzz test
- [ ] 10k random invalid payload
- [ ] Verify: reject, không crash
- [ ] Verify: log violation

### T6.5 — Timeout + recovery
- [ ] Test: controller-app chậm 2 ms → core-kernel detect `STALE_COMMAND` → hold
- [ ] Test: core-kernel chậm → controller-app detect `SAFETY_HOLD` → pause
- [ ] Test: 3 lần fail → `FAULT` → cần manual reset

### T6.6 — ZeroMQ envelope
- [ ] Port `MessageTypes.hpp` (115+ types) từ project cũ
- [ ] Envelope versioning: `schema_version`
- [ ] Test: request/response round-trip
- [ ] Test: broadcast event (PUB/SUB)

**Phase 6 exit:** 2 process giao tiếp OK, contract tested, timeout handling OK, fuzz pass.

---

## Phase 7: CI Hardening + Docs (Tuần 31-36)

### T7.1 — CI complete
- [ ] Core-kernel: build Linux (Ubuntu) + Windows, test, coverage, safety test
- [ ] Controller-app: build, test, contract test
- [ ] Perception-ai: pytest + mypy + ruff lint
- [ ] Docs: markdown lint (markdownlint) + link check (lychee)
- [ ] Hardware: (nếu có) build firmware STM32
- [ ] Cross-repo integration: nightly workflow (clone cả 5, build, run)

### T7.2 — CI gates
- [ ] Safety test = **merge gate** (fail = không merge)
- [ ] Contract test = **merge gate**
- [ ] Coverage threshold: core-kernel > 85%, SafetyShield = 100% (fail nếu dưới)
- [ ] Timing test: fail nếu p99 > 50 μs

### T7.3 — Documentation update
- [ ] `ARCHITECTURE.md`: đổi `[TARGET]` → `[CURRENT]` cho phần verify (kinematics, trajectory, safety, data plane)
- [ ] `PROCESS_MODEL.md`: verify vs implementation, update nếu lệch
- [ ] `IPC_CONTRACTS.md`: confirm schema đã match
- [ ] `SAFETY_MODEL.md`: confirm test coverage, timing
- [ ] `DATA_MODEL.md`: confirm format, query examples
- [ ] ADR review: 5 ADR cũ còn đúng? có ADR mới cần không?

### T7.4 — Acceptance test
- [ ] Chạy [M1_ACCEPTANCE.md](M1_ACCEPTANCE.md) full checklist
- [ ] Fix mọi fail item
- [ ] Record evidence (screenshots, logs, test output)
- [ ] Update `PROJECT_STATUS.md` (hoặc milestone report)
- [ ] Review với AI (peer review) + self-review

**Phase 7 exit:** Mọi CI pass, coverage target, acceptance test pass, docs updated.

---

## Tổng kết tasks

| Phase | Tasks | Ước (ngày) |
|---|---|---|
| 1 — Foundation | 16 | 15 |
| 2 — Kinematics | 30 | 25 |
| 3 — Trajectory | 12 | 10 |
| 4 — Safety Shield | 35 | 30 |
| 5 — Data Plane | 25 | 15 |
| 6 — Integration | 20 | 12 |
| 7 — CI + Docs | 20 | 13 |
| **Tổng** | **158** | **~120 ngày** |

**6 tháng × 1 người + AI** (buffer ~20% cho unexpected)

---

## Cập nhật trạng thái

Khi bắt đầu, copy checklist này sang GitHub issue hoặc dùng Linear/Notion.
Update `[x]` sau mỗi task hoàn thành (code + test pass + verify).

**Không claim "xong" khi chưa chạy test.** (Nguyên tắc verification-before-completion)
