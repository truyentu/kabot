# M1 — Acceptance Criteria

**Milestone:** M1 / 7
**Created:** 2026-11-20
**Owner:** Chủ dự án (CEO) — người accept cuối cùng

---

> **Nguyên tắc nghiệm thu** (từ [tài liệu nội bộ]):
>
> *"Tôi không cần quan tâm họ viết vòng lặp kiểu gì, nhưng không vượt qua
> giàn test tự động thì chưa đóng task."*
>
> Mọi criteria phải **đo được**, **tái lập được**, **evidence được**.
> Không có "có vẻ OK".

---

## A. Build & test (hard gate)

- [ ] **A1.** `cmake -B build && cmake --build build` pass trên **Ubuntu 22.04** (evidence: CI log)
- [ ] **A2.** `cmake -B build && cmake --build build` pass trên **Windows MSVC** (evidence: CI log)
- [ ] **A3.** `ctest` pass **100%** — 0 fail, 0 skip (evidence: ctest output)
- [ ] **A4.** Coverage: `gcovr` report cho core-kernel **≥ 85% line** (evidence: coverage.html)
- [ ] **A5.** Coverage: SafetyShield **= 100% line + 100% branch** (evidence: coverage report)

---

## B. Kinematics (functional)

- [ ] **B1.** Load 7 robot packages (ma2010, gp110, kr10r1420, kuka_kr6_r900, generic_6axis, +2) — 0 fail (evidence: test log)
- [ ] **B2.** FK khớp analytical vs URDF: position error **< 0.01mm** cho 15 test configs (evidence: test output)
- [ ] **B3.** FK khớp analytical vs URDF: orientation error **< 0.001 rad** (RPY) (evidence: test output)
- [ ] **B4.** IK `mode=CONTINUOUS_PROCESS`: solve 1 solution, allow tool-Z rotation, verify psi optimization hoạt động (evidence: test)
- [ ] **B5.** IK `mode=RIGID_6DOF`: collect up to **8 solutions** cho wrist-spherical robot (evidence: test count)
- [ ] **B6.** IK `mode=RIGID_6DOF` cho wrist-offset robot: **fallback numerical**, không crash (evidence: test)
- [ ] **B7.** `dh_convention: "modified_dh"` → analytical detect incompatible → throw (evidence: negative test)
- [ ] **B8.** Golden IK test: 25 test cases pass (từ project cũ) (evidence: test output)
- [ ] **B9.** Benchmark: analytical IK **< 100 μs** p99 (evidence: benchmark log)

---

## C. Trajectory (functional)

- [ ] **C1.** Golden trajectory test: 20 CSV files pass (tolerance 1e-6) (evidence: test output)
- [ ] **C2.** Double-S curve: jerk-limited, boundary acceleration = 0 — 20 unit tests pass (evidence: test)
- [ ] **C3.** Coordinated motion + APO blend: 15 + 8 tests pass (evidence: test)
- [ ] **C4.** Benchmark: interpolation per cycle **< 200 μs** (evidence: benchmark)
- [ ] **C5.** External axes sync: joint + positioner đồng bộ (evidence: golden test case `ptp_with_external`)

---

## D. Safety Shield (hard gate — QUAN TRỌNG NHẤT)

- [ ] **D1.** Unit tests: **100% line coverage**, mọi ViolationCode test (evidence: coverage)
- [ ] **D2.** Property tests: 4 invariants (clamped in bounds, NaN → REJECT, ...) pass 10k random (evidence: test log)
- [ ] **D3.** Fuzz tests: 10k random input → **0 crash, 0 throw** (evidence: test log)
- [ ] **D4.** Timing: p50 **< 10 μs**, p99 **< 50 μs** (evidence: benchmark)
- [ ] **D5.** Integration test: mọi servo write PHẢI qua Safety Shield — **grep test pass** (evidence: test log)
- [ ] **D6.** 3 strictness modes: SOFT_CLAMP, HARD_REJECT, MIXED behave đúng (evidence: test)
- [ ] **D7.** Safety analysis document hoàn thành (threat model, failure modes) (evidence: docs/SAFETY_ANALYSIS.md)
- [ ] **D8.** Human review: Safety Shield code review bởi ít nhất **1 người khác AI** (evidence: review comment)
- [ ] **D9.** AI peer review: Claude Code review với chuyên gia an toàn (nếu có) (evidence: review log)

> ⚠️ **D8 là bắt buộc.** AI-written safety code KHÔNG accept được khi chưa có human review.

---

## E. Data Plane (functional)

- [ ] **E1.** Ghi simulated data 1 giờ (joint @1kHz, weld @100Hz, operator events) — 0 fail (evidence: log files)
- [ ] **E2.** Parquet: query DuckDB < **100 ms** cho 10k rows (evidence: query timing)
- [ ] **E3.** Time-sync: accuracy **< 1 ms** giữa joint topic và weld topic (evidence: test)
- [ ] **E4.** JSONL events: append + parse round-trip pass (evidence: test)
- [ ] **E5.** Retention policy: rotate + compress chạy đúng schedule (evidence: test với fake clock)
- [ ] **E6.** **Safety events KHÔNG BAO GIỜ bị xoá** bởi retention policy (evidence: negative test)
- [ ] **E7.** Disk monitoring: alert khi > 80% (evidence: test)
- [ ] **E8.** Schema versioning: filename + migration script skeleton (evidence: docs + test)

---

## F. Contract & IPC (functional)

- [ ] **F1.** Shared memory: 2 process round-trip **1000 iterations** — 0 fail (evidence: test log)
- [ ] **F2.** FlatBuffers codegen: C++ + Python/C# generate OK (evidence: build log)
- [ ] **F3.** Version negotiation: major mismatch → **reject có diagnostic** (evidence: test)
- [ ] **F4.** Forward compat: thêm field → old reader **không crash** (evidence: test)
- [ ] **F5.** Fuzz: 10k invalid payload → reject, 0 crash (evidence: test log)
- [ ] **F6.** Timeout: controller-app chậm 2 ms → core-kernel detect `STALE_COMMAND` → hold (evidence: test)
- [ ] **F7.** Timeout: core-kernel chậm → controller-app detect `SAFETY_HOLD` → pause (evidence: test)
- [ ] **F8.** ZeroMQ envelope: request/response round-trip, 115+ message types parse (evidence: test)
- [ ] **F9.** Contract test = merge gate: fail PR không merge được (evidence: CI config + test fail demo)

---

## G. CI/CD (hard gate)

- [ ] **G1.** GitHub Actions (hoặc GitLab CI) chạy cho **mỗi repo** (evidence: CI badges)
- [ ] **G2.** Core-kernel CI: build Linux + Windows + test + coverage (evidence: CI log)
- [ ] **G3.** Safety test = **merge gate** — demo: fail test → PR không merge được (evidence: demo)
- [ ] **G4.** Contract test = merge gate (evidence: demo)
- [ ] **G5.** Coverage threshold enforced: < 85% → fail (evidence: demo)
- [ ] **G6.** Cross-repo integration test nightly (evidence: scheduled workflow)
- [ ] **G7.** Docs CI: markdown lint + link check (evidence: CI log)

---

## H. Documentation (verify vs [TARGET])

- [ ] **H1.** `ARCHITECTURE.md`: phần kinematics + trajectory + safety + data plane đổi tag `[TARGET]` → `[CURRENT]` với ngày verify (evidence: diff)
- [ ] **H2.** `PROCESS_MODEL.md`: confirm implementation khớp design, update nếu lệch (evidence: diff)
- [ ] **H3.** `IPC_CONTRACTS.md`: confirm schema match implementation (evidence: diff)
- [ ] **H4.** `SAFETY_MODEL.md`: confirm test coverage + timing match (evidence: diff)
- [ ] **H5.** `DATA_MODEL.md`: confirm format + query examples chạy được (evidence: diff + query script)
- [ ] **H6.** ADR 001-005 review: còn đúng? có supersede không? (evidence: ADR review log)
- [ ] **H7.** ADR mới (nếu có): đã viết + accepted (evidence: new ADR files)
- [ ] **H8.** Public API headers doc (Doxygen hoặc equivalent) (evidence: docs/api/)

---

## I. Deliverables cho M2

M1 phải cung cấp đủ thứ để M2 (RT core) bắt đầu:

- [ ] **I1.** IK service API ready → M2 wire vào RT (evidence: API doc)
- [ ] **I2.** Safety Shield ready → M2 wire vào RT loop (evidence: API doc + test)
- [ ] **I3.** Trajectory ready → M2 dùng trong interpolation (evidence: API doc)
- [ ] **I4.** RT-safe primitives ready: malloc-guard, static pool, lock-free queue (evidence: code + test)
- [ ] **I5.** Shared memory library ready → M2 dùng làm IPC (evidence: library + test)
- [ ] **I6.** Data Plane ready → M2 ghi RT log (evidence: library + test)

---

## J. Evidence package

Cuối M1, tạo `M1_ACCEPTANCE_REPORT.md`:

```markdown
# M1 Acceptance Report
Date: YYYY-MM-DD
Accepted by: [CEO]

## Summary
X/Y criteria pass (Z hard-gate items)

## Hard-gate failures (nếu có)
- [ ] D8 (human safety review) — BLOCKING

## Evidence per criterion
| ID | Pass | Evidence link |
|----|------|---------------|
| A1 | ✅ | CI log: <url> |
| ... | | |

## Deviations
(Nếu criterion thay đổi so với plan — ghi rõ tại sao)

## Sign-off
- [ ] CEO: ______________________ Date: ______
```

---

## Thang điểm

| Điểm | Ý nghĩa | Hành động |
|---|---|---|
| **100% pass** | M1 done | Bắt đầu M2 |
| **Hard-gate (A, D, G) fail** | **KHÔNG ĐƯỢC ACCEPT** | Fix trước, review lại |
| **Soft-gate fail (B, C, E, F, H, I) < 5%** | Accept với điều kiện | Fix trong 2 tuần, track qua issue |
| **Soft-gate fail ≥ 5%** | Chưa xong | Xác định root cause, plan fix |

**Hard-gate items:** A1-A5, D1-D9, G1-G7 — fail bất kỳ = không accept M1.

---

## Checklist cuối (self-review trước khi present)

- [ ] Mọi evidence có link/timestamp (không phải "tôi đã test")
- [ ] Hard-gate items pass 100%
- [ ] Coverage report có thật (không phải ước tính)
- [ ] Safety Shield human review đã xong (D8)
- [ ] Documentation updated, tags đúng
- [ ] ADR review xong
- [ ] M2 dependencies ready (I1-I6)
