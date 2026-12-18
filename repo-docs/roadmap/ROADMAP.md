# ROADMAP — 3 năm: 2027 → 2030

**Trạng thái:** `Proposed` — chờ review của chủ dự án
**Created:** 2026-11-20
**Last updated:** 2026-11-21 — ROADMAP-01 documentation alignment
**Scope:** Toàn bộ platform, 7 milestones

---

> **Đây là TẦNG 1 — bức tranh lớn.** Không có task list, không có chi tiết
> kỹ thuật. Chi tiết nằm trong `M{N}_PLAN.md` của từng milestone.
>
> **Update cadence:** Quarterly. Milestone hoàn thành khi exit criteria pass
> **và** được record bằng evidence.

**Entry point thực thi:** [Controller execution roadmap](../../docs/roadmap/controller-execution-roadmap.md) nối [feature/provenance](../../docs/roadmap/controller-feature-map.md) và [module/IP boundaries](../../docs/roadmap/controller-module-map.md) với outcome E0..E7. ROADMAP-01 chỉ duyệt phạm vi lập tài liệu; product targets/timeline trong file này vẫn Proposed, không tự cấp quyền triển khai hoặc nghiệm thu.
Tiến độ chuẩn: [CURRENT_STATE](../../CURRENT_STATE.md); các task cục bộ M2-01..03 không đồng nghĩa milestone M2 hardware đã xong. Giữ lịch2027..2030 bên dưới như giả định chiến lược lịch sử; dùng outcome/evidence để chọn việc, không dùng ngày hoặc checklist cũ làm trạng thái thực tế.

---

## Định hướng chiến lược

**Sản phẩm:** AI-Native Welding Workcell cho xưởng high-mix low-volume.
**Khách hàng:** Xưởng gia công cơ khí vừa (Vietnam trước, mở rộng sau).
**Bán:** Kết quả ("mét hàn đạt chuẩn/giờ"), không bán thông số robot.
**Moat:** Data flywheel (dữ liệu hàn thực tế không tải được từ Internet) +
process know-how + Safety Shield.

Ba nguyên tắc (xem [tài liệu nội bộ]):
1. Tách "não AI" khỏi "tủy sống RT"
2. Data Flywheel từ ngày 1
3. Bán kết quả, không bán thông số

Controller hàn là ứng dụng đầu tiên trên các capability modular: config/kinematics/motion/hardware/safety/data. Giữ hướng mở rộng Intrinsic-style HAL, skill lifecycle, world model/digital twin và ecosystem adapters theo NOW/NEXT/LATER trong module map; không tuyên bố native compatibility hoặc xây toàn bộ framework trước use-case. Onboarding/IP boundary được kiểm chứng từ E0 bằng SDK/consumer độc lập; dữ liệu/safety/intervention capture bắt đầu sớm ở E2/E4, không chờ đến M4.

---

## Timeline tổng quan

```
2026 Q4        2027                  2028                  2029       2030
    │            │                     │                     │          │
    ▼            ▼                     ▼                     ▼          ▼
[Skeleton]──►[M1]──►[M2]──►[M3]──►[M4]──►[M5]──►[M6]──►[M7 MVP]
  docs +       nền   RT +    workcell data    AI      scale
  contract     tảng  EtherCAT v1 bán  fly-   native  multi-
  + ADR        +data được       wheel  work-  robot
               plane            chạy    cell
```

| Milestone | Thời gian | Tên | Mục tiêu kinh doanh |
|---|---|---|---|
| **Skeleton** | 2026-11 → 2026-12 | Foundation | Có kiến trúc + contract + ADR |
| **M1** | 2027-01 → 2027-06 | Core Foundation + Data Plane | Có core kernel chạy, data được ghi |
| **M2** | 2027-07 → 2027-12 | RT Core + EtherCAT + Safety | Robot chuyển động được trên IPC Linux |
| **M3** | 2028-01 → 2028-06 | Workcell v1.0 | **Bán được máy đầu tiên** |
| **M4** | 2028-07 → 2028-12 | Data Flywheel chạy | Thu thập + train + deploy đầu tiên |
| **M5** | 2029-01 → 2029-06 | AI-Native Perception | Robot tự nhìn + tự path |
| **M6** | 2029-07 → 2029-12 | Scale + multi-robot | Mở rộng khách hàng, robot thứ 2 |
| **M7** | 2030 | Platform MVP | Sản phẩm hoàn chỉnh cho market |

---

## M1 — Core Foundation + Data Plane (2027 H1)

**Mục tiêu kinh doanh:** Nền tảng kỹ thuật sẵn sàng để bắt đầu xây robot thật.

**Scope chính:**
- Salvage core từ project cũ (kinematics, trajectory, golden tests)
- Generic IK theo [ADR-005](../decisions/ADR-005-ik-generic-from-start.md)
- Safety Shield v1 theo [ADR-004](../decisions/ADR-004-safety-shield.md)
- Data Plane: multi-modal time-synced logger
- CI/CD pipeline cho 5 repo

**Exit criteria:**
- [ ] Core-kernel build pass trên Linux + Windows, 100% test pass
- [ ] IK load được 7 robot packages, FK khớp analytical vs URDF < 0.01mm
- [ ] Safety Shield: 100% unit + fuzz + timing test pass
- [ ] Data Plane ghi được joint + weld process (simulated), query được bằng DuckDB
- [ ] CI chạy tự động cho mọi PR, contract test gate

**Risk lớn nhất:** Port code cũ + viết Safety Shield đúng (4-6 tháng)

**Detail:** [M1_core_data_plane/M1_PLAN.md](M1_core_data_plane/M1_PLAN.md)

---

## M2 — RT Core + EtherCAT + Safety (2027 H2)

**Mục tiêu kinh doanh:** Robot chuyển động được trên hardware thật (IPC Linux + Delta servos).

**Scope chính:**
- Linux PREEMPT_RT setup (isolcpus, SCHED_FIFO, mlockall)
- EtherCAT master (IgH EtherLab) + Delta B3-E CSP 1kHz
- IK in-RT boundary (theo [PROCESS_MODEL](../architecture/PROCESS_MODEL.md))
- Interpolation (Double-S curve — salvage + wire vào production)
- Safety Shield integration trong RT loop
- Shared memory IPC (theo [ADR-001](../decisions/ADR-001-transport-cho-rt-loop.md))

**Exit criteria:**
- [ ] RT loop chạy 1 kHz ổn định 72h, jitter < 50 μs
- [ ] Robot jog được qua HMI (ZeroMQ contract), an toàn
- [ ] Safety Shield reject được mọi violation test case
- [ ] E-stop hardware hoạt động, recovery procedure có document
- [ ] Benchmark: IK < 100 μs, Interpolation < 200 μs, Safety < 50 μs (mỗi cycle)

**Risk lớn nhất:** EtherCAT + RT tuning trên hardware thật (chưa verify)

**Hardware dependency:** Đã chốt Delta B3-E + Intel I350-T4 (chưa mua — cần mua trước M2)

**Detail:** `M2_rt_core/M2_PLAN.md` (sẽ viết khi M1 xong 50%)

---

## M3 — Workcell v1.0 (2028 H1) — MILESTONE BÁN HÀNG

**Mục tiêu kinh doanh:** **Bán được máy đầu tiên** cho xưởng khách.

**Scope chính:**
- Teaching pendant hoàn chỉnh (drag-drop, KUKA-inspired UI)
- Weld workflow: load job → teach → preflight → run
- Kinesthetic teaching (kéo tay — salvage `teach/` từ project cũ, build lần đầu)
- CypWeld integration: import WeldJob từ scan
- Vision bridge: laser profile 2D + seam tracking
- Offline planning: OMPL + collision check
- Welding state machine (salvage từ header-only → build)
- Weave pattern generator (đã có ở project cũ)

**Exit criteria:**
- [ ] **1 máy bán cho xưởng khách**, chạy production 30 ngày
- [ ] Khách hàng accept: "met hàn đạt chuẩn" > target
- [ ] Safety certification bước đầu (nếu cần cho khách)
- [ ] Data Plane thu thập được toàn bộ session (joint + weld + operator events)
- [ ] UI pass 500+ tests, KUKA-inspired fidelity

**Risk lớn nhất:** Chưa bán bao giờ → sales, support, deployment process

**Team dependency:** Cần 1 kỹ sư UI/软件 (tuyển trong M2)

**Detail:** `M3_workcell_v1/M3_PLAN.md` (sẽ viết khi M2 xong 50%)

---

## M4 — Data Flywheel chạy (2028 H2)

**Mục tiêu kinh doanh:** Biến data thành moat — train model từ dữ liệu thực địa.

**Scope chính:**
- Data pipeline: extract → clean → annotate → train
- UMI handheld rig (gắn camera + IMU + load cell lên mỏ hàn — [ops/DATA_COLLECTION_PLAYBOOK.md](../ops/DATA_COLLECTION_PLAYBOOK.md))
- Human-in-the-loop: capture intervention → train → deploy
- Model registry (MLflow hoặc DVC)
- Residual learning: AI chỉ cho 20% output (xem [ADR-004 Safety](../decisions/ADR-004-safety-shield.md))
- GPU workstation setup (1-2× RTX 4090/5090)

**Exit criteria:**
- [ ] 1 model trained từ data thật (không phải synthetic), deploy được
- [ ] Intervention rate giảm sau 1 tháng train → deploy → monitor
- [ ] Data flywheel loop chạy tự động (collect → train → deploy)
- [ ] Safety Shield vẫn reject mọi invalid AI output (property test)

**Risk lớn nhất:** Data quality (cần 1-2 thợ chuẩn, không phải random)

**Hardware dependency:** GPU workstation (mua trước M4)

**Detail:** `M4_data_flywheel/M4_PLAN.md` (sẽ viết khi M3 xong 50%)

---

## M5 — AI-Native Perception (2029 H1)

**Mục tiêu kinh doanh:** Robot tự nhìn → tự path (kiểu Intrinsic, nhưng cho hàn).

**Scope chính:**
- RGB-D camera integration (chưa chọn model — ADR-007)
- FoundationPose / SAM3 inference (perception-ai repo)
- Scene graph (ObjectWorld-inspired): track objects, dynamic obstacles
- Multi-branch IK + collision check cho camera (đã có API từ M1, wire vào)
- Auto path generation: seam candidates → torch path → joint waypoints
- Scan-to-weld: CypWeld integration đầy đủ (import seam → auto preflight)

**Exit criteria:**
- [ ] Robot tự detect phôi đặt ngẫu nhiên → tự plan path → hàn
- [ ] Perception latency < 500 ms (30 Hz camera)
- [ ] AI output qua Safety Shield → 0 safety violation trong 1000 runs
- [ ] Cross-robot: đổi robot = đổi config, không sửa perception code

**Risk lớn nhất:** Perception accuracy trên metal reflective surface (khó)

**GPU dependency:** Inference trên GPU — cần perception-ai service riêng

**Detail:** `M5_ai_perception/M5_PLAN.md` (sẽ viết khi M4 xong 50%)

---

## M6 — Scale + Multi-robot (2029 H2)

**Mục tiêu kinh doanh:** Mở rộng khách hàng + robot thứ 2 trong cùng cell.

**Scope chính:**
- Multi-robot coordination (theo [tài liệu nội bộ]):
  - 1 EtherCAT network, Distributed Clocks
  - Leader-Follower control (position + impedance)
  - Shared workspace (ObjectWorld-inspired)
- Fleet management: OTA update, remote monitoring
- Team scale: 3-5 kỹ sư (UI + AI + field)
- International expansion (nếu có)
- Documentation hoàn chỉnh cho onboard team mới

**Exit criteria:**
- [ ] 2 robots coordination trong 1 cell, không va chạm
- [ ] OTA update an toàn (canary → fleet-wide)
- [ ] Onboard 1 kỹ sư mới trong 1 tuần (có docs + ADR + tests)
- [ ] 10+ máy đã bán, recurring revenue

**Risk lớn nhất:** Scale team (management overhead, IP protection thực sự)

**Detail:** `M6_scale/M6_PLAN.md` (sẽ viết khi M5 xong 50%)

---

## M7 — Platform MVP (2030)

**Mục tiêu kinh doanh:** Sản phẩm hoàn chỉnh, sẵn sàng market expansion.

**Scope chính (draft — sẽ refine khi M6 xong):**
- Full AI-native workcell (perception + planning + execution + safety)
- Multi-robot ready
- Open SDK cho integrator (bán core binary + API)
- Data flywheel đã chạy 1+ năm → 100+ models trained
- Team 5-10 người

**Exit criteria (draft):**
- [ ] Sản phẩm tự chạy 90%+ thời gian, intervention < 10%
- [ ] Khách hàng ROI < 18 tháng
- [ ] Có 5+ reference customer

---

## Milestone cross-cutting concerns

### Team hiring plan

| Milestone | Vị trí cần | Lý do |
|---|---|---|
| M1-M2 | (chỉ CEO + AI) | Core + RT là crown jewels |
| **M3** | **1× UI engineer** | Workcell UI quá lớn cho 1 người |
| M4 | 1× Data/ML engineer | Data flywheel cần chuyên trách |
| M5 | 1× Perception engineer | Camera + AI riêng |
| M6 | 1× Field support | Deployment + support khách hàng |

**Quy tắc bảo vệ IP:** Mỗi người chỉ thấy repo họ cần (xem [ADR-003](../decisions/ADR-003-repo-split.md)).

### Hardware procurement

| Hardware | Mua trước | Chi phí (ước tính) |
|---|---|---|
| Intel I350-T4 NIC | M2 | $150 |
| Delta B3-E servo drives (6+2 axes) | M2 | $5,000-10,000 |
| IPC Linux (x86, PREEMPT_RT capable) | M2 | $500-1,000 |
| Teach pendant mini PC | M3 | $300-500 |
| RGB-D camera | M5 | $500-2,000 |
| Force/torque sensor | M3 | $2,000-5,000 |
| GPU workstation (2× 4090/5090) | M4 | $5,000-8,000 |
| UMI handheld rig (mua/ tự làm) | M4 | $500 |

**Tổng hardware cho M1-M5:** ~$15,000-30,000

### Documentation deliverables per milestone

| Milestone | Docs phải có |
|---|---|
| M1 | Architecture verified, ADR 1-5 accepted, M1 acceptance report |
| M2 | RT safety model verified, E-stop procedure, hardware commissioning report |
| M3 | Deployment guide, operator training, field issues log |
| M4 | Data collection playbook, training pipeline doc, model card |
| M5 | Perception calibration guide, AI model card, safety validation |
| M6 | Fleet management runbook, onboarding guide cho team mới |

---

## Assumptions & risks toàn cục

### Assumptions (nếu sai → roadmap thay đổi)

1. **Hardware có sẵn đúng chủng loại** (Delta B3-E, I350-T4) — nếu khác → M2 delay
2. **Linux PREEMPT_RT stable trên IPC target** — nếu kernel issues → M2 delay
3. **Có 1 khách hàng reference trong M3** — nếu không có → không validate được product
4. **Data thu thập được từ xưởng khách** — nếu khách từ chối camera/monitoring → M4 fail
5. **Team hire được trong M3** — nếu không → M3 delay (UI quá lớn cho 1 người)

### Top risks

| # | Risk | Impact | Probability | Mitigation |
|---|---|---|---|---|
| 1 | Safety certification khó / lâu | Cao | Trung bình | Bắt đầu cert ở M2, tham gia community |
| 2 | EtherCAT + RT không ổn trên hardware | Cao | Trung bình | Benchmark sớm M2, fallback = vendor controller |
| 3 | Khách hàng không trả tiền cho "AI-native" | Cao | Trung bình | Validate pricing trong M3 pilot |
| 4 | Data quality không đủ train | Trung bình | Trung bình | Playbook + thợ chuẩn từ M4 |
| 5 | Team không hire được | Trung bình | Thấp | Remote + contract, hoặc AI-assist dev |
| 6 | Competitor ra mắt trước (CypWeld, etc.) | Trung bình | Trung bình | Moat = data + process know-how, không phải feature |

### Kill criteria (nếu xảy ra → dừng hoặc pivot)

- **M3 end**: không bán được máy nào → review pricing/product, pivot nếu cần
- **M4 end**: model trained không cải thiện → data quality fail, cần rethink
- **M5 end**: perception accuracy < 70% trên metal → chưa bán được AI-native, giữ manual mode
- **M6 end**: team scale fail (conflict, IP leak) → dừng hiring, review process

---

## Liên kết

- Chi tiết từng milestone: `M{N}_PLAN.md` (trong thư mục này)
- Architecture: [../architecture/ARCHITECTURE.md](../architecture/ARCHITECTURE.md)
- ADR: [../decisions/README.md](../decisions/README.md)
- background source: [tài liệu nội bộ]
