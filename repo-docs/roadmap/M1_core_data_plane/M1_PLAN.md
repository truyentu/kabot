# M1 — Core Foundation + Data Plane

**Milestone:** M1 / 7
**Thời gian:** 2027-01 → 2027-06 (6 tháng)
**Status:** `Proposed` — chờ review
**Owner:** Chủ dự án (CEO/Architect)
**Detail tasks:** [M1_TASKS.md](M1_TASKS.md)
**Acceptance:** [M1_ACCEPTANCE.md](M1_ACCEPTANCE.md)

---

## 1. Mục tiêu kinh doanh

**Trả lời câu hỏi: "Có nền tảng kỹ thuật để bắt đầu xây robot thật chưa?"**

M1 KHÔNG phải milestone bán hàng. M1 tạo **nền tảng** để M2 (robot chuyển động)
và M3 (bán máy) xảy ra.

**Giá trị kinh doanh của M1:**
- Salvage được 65k lines code cũ + 100 tests (không mất investment cũ)
- Core kernel sẵn sàng để hire firmware/RT engineer (M2)
- Data Plane chạy từ đầu → tích lũy data ngay cả khi robot chưa chạy
- Contract ổn định → HMI team (sẽ hire ở M3) bắt đầu song song

---

## 2. Scope — IN

### 2.1 Core Kernel (repo-core-kernel)

| # | Component | Nguồn | Effort |
|---|---|---|---|
| C1 | Salvage kinematics: `IRobotKinematics`, `KinematicsFactory`, `MathTypes` | Project cũ | 3 ngày |
| C2 | Salvage Analytical IK + refactor (config-driven, bỏ hard-code MA2010) | Project cũ + [ADR-005](../../decisions/ADR-005-ik-generic-from-start.md) | 5 ngày |
| C3 | Salvage Numerical IK (KDL) | Project cũ | 2 ngày |
| C4 | Salvage URDF FK + verify FK khớp analytical vs URDF | Project cũ | 3 ngày |
| C5 | Salvage trajectory: `DoubleSCurveProfile`, `CoordinatedMotion`, `BlendZone` | Project cũ (đã test, chưa wire) | 5 ngày |
| C6 | Salvage golden test harness (20 CSV) → verify port đúng | Project cũ | 3 ngày |
| C7 | **Safety Shield v1** — implementation mới | [ADR-004](../../decisions/ADR-004-safety-shield.md) | 15 ngày |
| C8 | Public API headers (cho binary delivery) | Mới | 3 ngày |
| C9 | Config parsing: `RobotPackage` với `dh_convention` + `ik_solver` + `wrist_type` | Project cũ + mới | 4 ngày |
| C10 | **RT-safe primitives** (malloc-guard, static pool, lock-free queue) | Mới | 5 ngày |

**Tổng core-kernel:** ~48 ngày ≈ 2.5 tháng (1 người + AI)

### 2.2 Data Plane (trong repo-controller-app)

| # | Component | Nguồn | Effort |
|---|---|---|---|
| D1 | Multi-modal time-synced logger (CLOCK_MONOTONIC) | Mới | 7 ngày |
| D2 | Parquet writer cho time-series | Mới (dùng `parquet-cpp` hoặc Arrow) | 5 ngày |
| D3 | JSONL writer cho events | Mới | 2 ngày |
| D4 | Ring buffer lock-free cho RT log | Mới | 5 ngày |
| D5 | Query tooling: DuckDB integration + example queries | Mới | 3 ngày |
| D6 | Disk management: rotate, compress, retention policy | Mới | 3 ngày |
| D7 | Data schema versioning + migration | Mới | 2 ngày |

**Tổng Data Plane:** ~27 ngày ≈ 1.5 tháng

### 2.3 Contract + IPC (trong repo-controller-app)

| # | Component | Nguồn | Effort |
|---|---|---|---|
| I1 | ZeroMQ server skeleton + envelope versioning | Project cũ (MessageTypes 115+ types) | 5 ngày |
| I2 | FlatBuffers schema `rt_contract.fbs` | Mới (theo [IPC_CONTRACTS §3](../../architecture/IPC_CONTRACTS.md)) | 3 ngày |
| I3 | Shared memory library `robotcore::shm` (POSIX + futex) | Mới (reference: Intrinsic icon-shared-memory) | 10 ngày |
| I4 | Contract test: C++ ↔ C# validate | Mới | 3 ngày |
| I5 | Contract fixture + fuzz test | Mới | 3 ngày |

**Tổng IPC:** ~24 ngày ≈ 1.2 tháng

### 2.4 CI/CD + tooling

| # | Component | Nguồn | Effort |
|---|---|---|---|
| CI1 | CI platform setup (GitHub Actions hoặc GitLab CI — [ADR-006 backlog](../../decisions/README.md)) | Mới | 2 ngày |
| CI2 | Core-kernel CI: build + test + coverage + contract test | Mới | 3 ngày |
| CI3 | Controller-app CI | Mới | 2 ngày |
| CI4 | Perception-ai CI (pytest + mypy) | Mới | 1 ngày |
| CI5 | Docs CI (markdown lint + link check) | Mới | 1 ngày |
| CI6 | Cross-repo integration test (nightly: clone cả 5, build, run) | Mới | 3 ngày |

**Tổng CI:** ~12 ngày ≈ 0.6 tháng

---

## 3. Scope — OUT (rõ ràng KHÔNG làm trong M1)

| # | Item | Lý do | Milestone nào |
|---|---|---|---|
| 1 | RT core (PREEMPT_RT, SCHED_FIFO, isolcpus) | M1 target = non-RT, verify logic trước | M2 |
| 2 | EtherCAT (IgH, Delta B3-E) | Hardware chưa mua | M2 |
| 3 | IK in-RT boundary | M1 IK chạy non-RT để test, M2 mới move vào RT | M2 |
| 4 | Safety Shield integration trong RT loop | M1 viết + test Safety Shield, M2 wire vào RT | M2 |
| 5 | HMI (C# WPF) | Project cũ đang Codex sửa, không đụng | M3 (hoặc tách repo khi cần) |
| 6 | Perception (camera, FoundationPose) | Chưa có camera, chưa có model | M5 |
| 7 | Kinesthetic teaching | Salvage code cũ nhưng chưa wire | M3 |
| 8 | CypWeld integration | Cần seam trước, chưa có | M3 |
| 9 | Welding state machine trong production | Header-only, chưa build — M1 chỉ port + test | M3 |
| 10 | Collision check (OMPL, FCL) | Planning chưa cần trong M1 | M3 |
| 11 | UMI handheld rig | Hardware, chưa có | M4 |

---

## 4. Thứ tự thực hiện (5 phases)

### Phase 1: Foundation (Tuần 1-4)

**Mục tiêu:** Repo structure + contract + build system chạy.

- [ ] Tạo repo thật trên GitHub/GitLab (private, theo [ADR-003](../../decisions/ADR-003-repo-split.md))
- [ ] Setup CI skeleton cho 5 repo
- [ ] Port `MathTypes.hpp`, `IRobotKinematics.hpp` → core-kernel
- [ ] Public API headers skeleton (`include/robotcore/`)
- [ ] CMake: build + test + install target
- [ ] Contract test skeleton: validate JSON envelope
- [ ] Golden test fixture setup (20 CSV từ project cũ)

**Exit:** `cmake --build build && ctest` pass với skeleton test.

### Phase 2: Kinematics Salvage (Tuần 5-10)

**Mục tiêu:** IK generic chạy, FK khớp analytical vs URDF.

- [ ] Port `AnalyticalKinematics` + refactor: DH nhận từ constructor
- [ ] Port `KDLKinematics` (numerical fallback)
- [ ] Gộp `AnalyticalIKAdapter` → `KinematicsService` (hết type duplication)
- [ ] Port `UrdfForwardKinematics`
- [ ] Config parsing: `dh_convention`, `ik_solver`, `wrist_type`
- [ ] Port 7 robot packages (config/robots/*.yaml)
- [ ] FK verification test: analytical vs URDF, tol < 0.01mm
- [ ] Golden IK tests: known pose → expected joint angles

**Exit:** Load 7 robots, FK khớp, IK mode = continuous + rigid_6dof + multi_branch chạy.

### Phase 3: Trajectory Salvage (Tuần 11-14)

**Mục tiêu:** Double-S curve + blend chạy trong production-like test.

- [ ] Port `DoubleSCurveProfile` (đã test, chưa wire)
- [ ] Port `CoordinatedMotion` + `BlendZone` + APO
- [ ] Wire Double-S vào production-like interpolation (không hard-code)
- [ ] Golden trajectory test (20 CSV) — verify port đúng
- [ ] Benchmark: interpolation < 200 μs per cycle

**Exit:** Golden test pass, benchmark OK.

### Phase 4: Safety Shield (Tuần 15-22) ⭐ QUAN TRỌNG NHẤT

**Mục tiêu:** Safety Shield v1 với test 100% coverage.

- [ ] Design `SafetyShield` API (theo [SAFETY_MODEL](../../architecture/SAFETY_MODEL.md))
- [ ] Implement 6 check bắt buộc (stale, joint pos/vel/acc, singular, process)
- [ ] Implement 2 optional check (Cartesian, collision)
- [ ] 3 chế độ strictness: SOFT_CLAMP, HARD_REJECT, MIXED
- [ ] Unit tests: 100% line coverage
- [ ] Property tests: invariants (clamped always in bounds, NaN → REJECT)
- [ ] Fuzz tests: 10k random input, không crash
- [ ] Timing tests: p99 < 50 μs
- [ ] Integration test: verify mọi servo write qua Shield (grep test)
- [ ] Documentation: API + safety analysis document

**Exit:** 100% test pass, timing OK, audit trail sẵn.

### Phase 5: Data Plane (Tuần 23-26)

**Mục tiêu:** Logger ghi được multi-modal data, query được.

- [ ] Ring buffer lock-free cho RT
- [ ] Multi-modal time-synced logger (CLOCK_MONOTONIC)
- [ ] Parquet writer (time-series: joint, weld, IMU)
- [ ] JSONL writer (events: operator, safety)
- [ ] Disk management: rotate, compress, retention
- [ ] DuckDB integration + example queries
- [ ] Data schema versioning
- [ ] Test: write 1M rows, query < 100 ms
- [ ] Test: time-sync accuracy < 1 ms giữa 2 topic

**Exit:** Ghi data simulated 1 giờ, query được, disk management chạy.

### Phase 6: Integration + Contract (Tuần 27-30)

**Mục tiêu:** 2 process nói chuyện được, contract tested.

- [ ] Shared memory library `robotcore::shm` (POSIX + futex + FlatBuffers)
- [ ] `rt_contract.fbs` schema
- [ ] Codegen: C++ + Python (hoặc C#) từ schema
- [ ] Contract test: 2 process round-trip
- [ ] Contract version negotiation (reject major không hỗ trợ)
- [ ] Fuzz test: invalid payload → reject, không crash
- [ ] Timeout + recovery test: stale command → hold
- [ ] Integration: controller-app (mới) ↔ core-kernel (mới)

**Exit:** 2 process giao tiếp qua shared memory, contract tested, timeout handling OK.

### Phase 7: CI Hardening + Documentation (Tuần 31-36)

**Mục tiêu:** CI gate mạnh, docs verified.

- [ ] Core-kernel CI: build Linux + Windows + test + coverage + safety test
- [ ] Controller-app CI: build + test + contract test
- [ ] Perception-ai CI: pytest + mypy + lint
- [ ] Docs CI: markdown lint + link check
- [ ] Cross-repo integration test nightly
- [ ] Contract test = merge gate (fail = không merge)
- [ ] Safety test = merge gate
- [ ] Coverage target: core-kernel > 85%, SafetyShield = 100%
- [ ] Update `ARCHITECTURE.md`: đổi tag `[TARGET]` → `[CURRENT]` cho phần đã verify
- [ ] ADR review: có ADR mới không? ADR cũ có cần supersede không?
- [ ] M1 acceptance test (xem [M1_ACCEPTANCE.md](M1_ACCEPTANCE.md))

**Exit:** Mọi CI pass, coverage target đạt, acceptance test pass.

---

## 5. Dependencies & blockers

### External dependencies

| Dependency | Cần cho | Nếu thiếu |
|---|---|---|
| GitHub/GitLab account (private) | Phase 1 | Delay, dùng local git trước |
| CI minutes (GitHub Actions free, GitLab free tier) | Phase 1, 7 | Local CI ( slower) |
| **Project cũ `Robot_controller` доступ** | Phase 2, 3 (salvage) | Port lại từ đầu (thêm 2 tháng) |
| **Golden test CSV** (20 files) | Phase 2, 3 | Không verify được port đúng (rủi ro) |
| Linux test environment (WSL2 hoặc VM) | Phase 7 | Chỉ test Windows (mất Linux coverage) |
| Hardware: IPC + servos | Không cần M1 (M1 target = non-RT) | OK — M1 là software only |

### Internal dependencies (M1 → M2)

- M1 xong → M2 bắt đầu (RT core cần IK + Safety Shield + Trajectory)
- M1 phase 4 (Safety Shield) có thể kéo dài nếu review kỹ hơn → M2 delay
- M1 phase 2 (kinematics salvage) khó hơn dự kiến (DH convention bug cũ) → phase sau shift

---

## 6. Team & effort

### Nhân sự

| Vai trò | Người | Effort M1 |
|---|---|---|
| Architect/Implementer | Chủ dự án (CEO) + AI (Claude Code) | 100% |
| Reviewer | (chưa hire — M3) | — |

**Tổng effort:** 6 tháng × 1 người + AI ≈ **~120 ngày công**

**Nếu hire sớm hơn (M1 phase 2-3):**
- 1× C++ engineer (junior/mid) → AI review + mentor
- Effort giảm 30-40% nhưng risk tăng (IP + quality control)

### AI assistance plan (per phase)

| Phase | AI assist level | Việc AI làm |
|---|---|---|
| Phase 1 | Heavy | Setup CI, CMake, contract skeleton |
| Phase 2 | Heavy | Salvage code, refactor, test generation |
| Phase 3 | Heavy | Similar — pattern đã có |
| Phase 4 | **Medium** ⚠️ | **Safety Shield: AI viết, nhưng PHẢI human review từng dòng** |
| Phase 5 | Heavy | Data Plane: implementation + test |
| Phase 6 | Heavy | Shared memory + contract |
| Phase 7 | Medium | CI setup, docs update, acceptance test |

**⚠️ Lưu ý an toàn:** Safety Shield là safety-critical → AI-written code PHẢI qua human review chi tiết + property test + fuzz test trước khi accept.

---

## 7. Risks (chi tiết cho M1)

| # | Risk | Impact | Probability | Mitigation |
|---|---|---|---|---|
| 1 | Salvage code cũ khó hơn dự (type duplication, DH bug cũ) | Trung bình | Cao | Phase 2 có buffer 2 tuần; dùng golden test làm verify |
| 2 | Safety Shield viết sai (miss violation) | **Cao** | Trung bình | Property test + fuzz + human review từng dòng; Phase 4 có 8 tuần buffer |
| 3 | Safety Shield chậm hơn 50 μs | Trung bình | Thấp | Benchmark từ tuần đầu Phase 4; nếu chậm → optimize O(1) checks |
| 4 | Shared memory race condition | Trung bình | Trung bình | Tham chiếu Intrinsic; fuzz + soak test |
| 5 | Data Plane disk overflow | Thấp | Cao | Retention policy test; disk monitoring alert |
| 6 | CI platform setup chậm | Thấp | Thấp | Local fallback (ctest) |
| 7 | Contract drift giữa 2 repo | Trung bình | Trung bình | Codegen từ schema; version pin |

---

## 8. Exit criteria (tóm tắt)

Xem [M1_ACCEPTANCE.md](M1_ACCEPTANCE.md) cho checklist đầy đủ.

**Tóm tắt:**
- [ ] Core-kernel build Linux + Windows, 100% test pass
- [ ] 7 robot packages load, FK khớp analytical vs URDF < 0.01mm
- [ ] IK 3 modes chạy (continuous, rigid_6dof, multi_branch)
- [ ] Safety Shield: 100% test pass (unit + property + fuzz + timing)
- [ ] Data Plane: ghi + query + retention OK
- [ ] Shared memory: 2 process round-trip tested
- [ ] CI: mọi repo có pipeline, safety test = merge gate
- [ ] Docs: `ARCHITECTURE.md` phần `[TARGET]` → `[CURRENT]` (đã verify)
- [ ] ADR review: 5 ADR accepted, có ADR mới cần không?

---

## 9. Câu hỏi cần trả lời trước khi start

- [ ] **GitHub hay GitLab?** → [ADR-006 backlog](../../decisions/README.md)
- [ ] **Có cần hire C++ engineer trong M1 không?** → Nếu không → M1 = 1 người + AI
- [ ] **Linux test environment:** WSL2, Docker, hay VM thật? → Recommend: WSL2 (nhanh) + Docker (cho CI)
- [ ] **Priority giữa Safety Shield vs Data Plane:** Nếu schedule tight → Safety trước (an toàn > data)

---

## 10. Liên kết

- Tasks: [M1_TASKS.md](M1_TASKS.md)
- Acceptance: [M1_ACCEPTANCE.md](M1_ACCEPTANCE.md)
- Architecture: [../../architecture/](../../architecture/)
- ADR: [../../decisions/](../../decisions/)
- Roadmap: [../ROADMAP.md](../ROADMAP.md)
