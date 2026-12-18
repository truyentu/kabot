# Safety Model — Lá chắn an toàn cho toàn hệ thống

**Trạng thái:** `[TARGET]` — chưa implement
**Last updated:** 2026-11-21
**Milestone:** [M2](../roadmap/)

---

> **Nguyên tắc bất di bất dịch:**
> Mọi lệnh xuống servo — bất kể từ HMI, planning, hay AI — **PHẢI** qua
> Safety Shield. Không có đường tắt. Safety Shield là **deterministic**,
> không bao giờ "bỏ sót", không bao giờ "hiểu nhầm", không bao giờ crash.

---

## 1. Tại sao Safety Shield là cột sống của sản phẩm

Trích [tài liệu nội bộ]:

> *"Luôn có một tầng kiểm soát viết bằng code cổ điển (deterministic) nằm
> chắn trước khi lệnh xuống động cơ. Nếu AI bất ngờ xuất ra tọa độ vượt
> giới hạn, gia tốc quá lớn hay lực ép vượt ngưỡng gãy dụng cụ, lá chắn này
> lập tức kẹp giá trị hoặc dừng khẩn cấp. Điều này cho phép bạn mạnh dạn
> thử nghiệm các mô hình AI mới trên máy thật mà không sợ phá hủy cơ khí."*

**Đây là câu trả lời cho câu hỏi của khách hàng: "AI có an toàn không?"**
→ Câu trả lời: *"AI đề xuất. Lá chắn cổ điển quyết định. Lá chắn không bao giờ hỏng."*

---

## 2. Ba lớp bảo vệ

```
┌─────────────────────────────────────────────────────────────────┐
│ LỚP 1: SAFETY SHIELD (software, deterministic)                  │
│   • Verify trước MỌI lệnh xuống servo                           │
│   • ACCEPT / CLAMP / REJECT                                      │
│   • Chạy trong core-kernel RT loop (1 kHz)                      │
│   • Không bao giờ crash (no throw, no malloc)                    │
├─────────────────────────────────────────────────────────────────┤
│ LỚP 2: LIMIT HARDWARE (firmware + driver)                        │
│   • Joint position limits (software guard trên drive)            │
│   • Over-current protection                                      │
│   • Over-temperature protection                                  │
│   • Watchdog timer                                               │
├─────────────────────────────────────────────────────────────────┤
│ LỚP 3: E-STOP HARDWARE (không qua software)                      │
│   • Hardware E-stop button → kill relay → cut servo power        │
│   • Emergency stop: middleware, deterministic, không fail        │
│   • Safety circuit: ISO 13849 PLd / IEC 62061 SIL2               │
└─────────────────────────────────────────────────────────────────┘
```

**Quy tắc phân tầng:**
- Lớp 3 (hardware) → **bắt buộc** theo safety standard, không thay thế được
- Lớp 2 (limit hardware) → **bắt buộc**, có sẵn trong servo drives
- Lớp 1 (Safety Shield software) → **của chúng ta**, là điểm khác biệt

---

## 3. Chi tiết Safety Shield

### 3.1 Implemented simulation API (2026-11-21)

Public declarations: repo-core-kernel/include/robotcore/safety/SafetyShield.hpp.
Implementation: src/safety/SafetyShield.cpp. There is no bypass method or test macro.

SafetyInput explicitly carries target/current q and qd, current/feedback/command timestamps, estop_active (defaults true), servo_fault, collision_detected and wire_feed_mm_min. E-stop/fault/collision are trusted hardware/process adapter inputs; command senders cannot clear them. Verify is const/noexcept, fixed storage only. UpdateConfig is permitted only with the cycle stopped; it is not safe concurrently with Verify.

SafetyConfig is provided by the non-RT config loader. Missing/invalid configuration fails closed. The demo uses synthetic YAML joint limits, with geometry checks disabled because no physical robot is configured. This is not a production commissioning profile.

### 3.2 Implemented checks and constraints

1. E-stop, servo fault and detected collision always REJECT, independent of strictness.
2. Validate finite input/configuration, counts, periods and bounds.
3. Reject stale/future feedback or command timestamps.
4. Reject actual joint position outside limits.
5. Intersect position, velocity and acceleration feasible intervals for every active joint. SOFT_CLAMP/MIXED clamp joint-limit violations; HARD_REJECT rejects them. Empty feasible intervals reject. Output qd is clamped to the same interval after floating-point position reconstruction.
6. Evaluate geometry on the final clamped candidate, never on the original unsafe target. Standard DH supports six revolute axes plus configured TCP xyz and ZYX roll/pitch/yaw rotation. Enabled geometry with missing config or external axes rejects. Modified DH, prismatic axes, base transforms and articulated positioner geometry are not implemented.
7. Workspace bounds use FK TCP coordinates in the configured base frame (mm).
8. Singularity uses minimum singular value of the 6x6 geometric Jacobian. Linear rows divide by configured jacobian_linear_scale_mm before SVD, giving a dimensionless threshold. Invalid scale rejects.
9. Process limits check TCP-Z angle to a configured unit work normal, finite-difference TCP speed, and requested wire feed. Invalid data or violations reject.
10. Collision input is checked; mesh collision detection is not implemented and is not claimed.

A rejected result contains no usable movement target. RtCycle publishes HOLD only with fresh finite feedback; otherwise it publishes no command and the simulator watchdog holds. This model freezes simulated position; it does not implement safety-rated deceleration or drive STO.

### 3.3 Bắt buộc cho RT safety

| Requirement | Reason |
|---|---|
| `noexcept` (không throw) | Crash trong RT thread = mất control |
| No heap alloc (dùng static pool) | `malloc` có thể block → jitter |
| Pre-allocated buffer cho detail strings | Không `std::string::append` trong RT |
| O(1) hoặc O(N) với N nhỏ (max 11 joints) | Không làm chậm 1 kHz loop |
| Time bound: < 10 μs typical, < 50 μs worst case | Reserve budget cho phần còn lại |

---

## 4. Safety modes

| Mode | Behavior | Khi nào |
|---|---|---|
| **NORMAL** | Safety Shield active với MIXED strictness | Manual, jog, auto |
| **MANUAL** | Strictness = SOFT_CLAMP (cho phép clamp để user học) | Operator learning |
| **AUTO** | Strictness = HARD_REJECT (không cho phép drift) | Production run |
| **MAINTENANCE** | Reduced limits (cho phép sửa chữa an toàn) | Service |
| **EMERGENCY** | Mọi servo disabled, position held by brake | E-stop triggered |
| **TEST** | Cùng luật reject; test thay đổi dữ liệu input | Simulation |

---

## 5. E-stop và recovery

### 5.1 Hardware E-stop (không qua software)

```
E-stop button (mushroom, twist-release)
  → Safety relay (e.g., Pilz PNOZ)
  → Kill servo power (Category 0 hoặc 1 theo IEC 60204-1)
  → Robot động cơ mất nguồn, brake tự kẹp (spring-applied brake)
  
Recovery:
  1. Twisting release E-stop button
  2. Software E-stop reset qua HMI
  3. Core-kernel verify: mọi joint ở vị trí an toàn
  4. Core-kernel re-enable servo power (qua safety relay)
  5. Robot trở lại IDLE — cần manual command để move
```

**Hardware E-stop không được bypass bằng software.**

### 5.2 Software simulation response

E-stop feedback immediately causes REJECT and simulated HOLD. No software action clears a hardware E-stop. This implementation is not a certified stop function and does not command safety relay power or claim IEC 61800 STO. Real drive braking, manual reset and safe re-enable require separate hardware-specific implementation and review.

### 5.3 Recovery từ Safety Violation

| Violation | Recovery |
|---|---|
| Joint limit | Clamp, warn, không auto recover |
| Singularity | Warn, planner phải chọn config khác |
| Stale feedback | Hold, wait for feedback, auto recover nếu ổn |
| Servo fault | Hard fault, cần manual reset từ drive |
| E-stop | Manual reset (xoắn nút, xác nhận trên HMI) |
| Collision | Hold, warn, planner phải plan lại |

---

## 6. Safety tests — bắt buộc trong CI

### 6.1 Unit tests (GTest)

```cpp
// tests/safety/test_safety_shield.cpp
TEST(SafetyShield, RejectJointLimitViolation) {
    SafetyConfig cfg = MakeDefaultConfig();
    cfg.q_max[2] = 2.5;  // limit thấp
    
    SafetyShield shield(cfg);
    auto target = MakePose();
    target.q[2] = 3.0;   // vượt limit
    
    auto verdict = shield.Verify(target, ...);
    EXPECT_EQ(verdict.verdict, Verdict::CLAMP);  // soft mode
    EXPECT_EQ(verdict.primary_violation, ViolationCode::JOINT_POS_LIMIT);
    EXPECT_NEAR(verdict.clamped_q[2], 2.5, 1e-9);
}

TEST(SafetyShield, RejectStaleFeedback) { ... }
TEST(SafetyShield, RejectSingularity) { ... }
TEST(SafetyShield, ClampVelocity) { ... }
TEST(SafetyShield, AcceptNormalCommand) { ... }
```

### 6.2 Fuzzing test

```cpp
// tests/safety/test_safety_fuzz.cpp
TEST(SafetyShieldFuzz, NoCrashOnRandomInput) {
    SafetyConfig cfg = MakeDefaultConfig();
    SafetyShield shield(cfg);
    
    for (int i = 0; i < 10000; i++) {
        auto target = MakeRandomPose();  // có thể NaN, Inf, vô hạn
        auto current = MakeRandomPose();
        
        // Bắt buộc: không crash, không throw
        auto verdict = shield.Verify(target, current, ...);
        
        // Mọi verdict phải hợp lệ
        EXPECT_TRUE(verdict.verdict == Verdict::ACCEPT ||
                    verdict.verdict == Verdict::CLAMP ||
                    verdict.verdict == Verdict::REJECT);
    }
}
```

### 6.3 Property test

```cpp
// Invariant: Nếu target_q trong limits → verdict = ACCEPT
// Invariant: Nếu target_q vượt limits → verdict != ACCEPT
// Invariant: clamped_q luôn nằm trong limits
// Invariant: NaN/Inf input → REJECT (không bao giờ ACCEPT)
TEST(SafetyShieldProperty, ClampedAlwaysInBounds) {
    for (int i = 0; i < 10000; i++) {
        auto target = MakeRandomPose();
        auto verdict = shield.Verify(target, ...);
        
        if (verdict.verdict == Verdict::CLAMP) {
            for (int j = 0; j < num_joints; j++) {
                EXPECT_GE(verdict.clamped_q[j], cfg.q_min[j]);
                EXPECT_LE(verdict.clamped_q[j], cfg.q_max[j]);
            }
        }
    }
}
```

### 6.4 Timing test (RT performance)

```cpp
// tests/bench/test_safety_timing.cpp
TEST(SafetyShieldTiming, Under50usWorstCase) {
    SafetyConfig cfg = MakeDefaultConfig();
    SafetyShield shield(cfg);
    
    std::vector<uint64_t> latencies;
    for (int i = 0; i < 1000000; i++) {
        auto target = MakeRandomPose();
        auto start = std::chrono::steady_clock::now();
        auto verdict = shield.Verify(target, ...);
        auto end = std::chrono::steady_clock::now();
        latencies.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
    }
    
    std::sort(latencies.begin(), latencies.end());
    EXPECT_LT(latencies.back(), 50'000);  // < 50 μs worst case
    EXPECT_LT(latencies[500'000], 10'000);  // < 10 μs median
}
```

---

## 7. Compliance với safety standard

| Standard | Yêu cầu | Cách chúng ta đáp ứng |
|---|---|---|
| **ISO 13849-1** | Performance Level (PL) cho safety function | Safety Shield = 1 thành phần trong safety-related part; hardware E-stop đạt PLd |
| **IEC 62061** | Safety Integrity Level (SIL) | Hardware E-stop đạt SIL2 |
| **IEC 60204-1** | Electrical equipment của machines | Category 0/1 stop, E-stop requirements |
| **IEC 61800-5-2** | Adjustable speed electrical power drive — STO/SLS/SLS | Safety Shield = software SLS (Safely-Limited Speed) layer |
| **ISO 10218-1/2** | Industrial robot safety | Manual mode reduced speed, E-stop, workspace limits |

**Quan trọng:** Safety Shield chỉ là **1 thành phần** trong safety chain.
**Không claim** đạt PLd/SIL2 — chỉ có thể claim khi toàn bộ chain
(E-stop relay, servo safety functions, Safety Shield software) được verify.

---

## 8. Không được làm

- ❌ **Không bypass Safety Shield** cho bất kỳ lý do gì (kể cả "test nhanh")
- ❌ **Không cho AI override** Safety Shield verdict
- ❌ **Không dùng Safety Shield thay thế hardware E-stop**
- ❌ **Không skip test safety** trong CI — fail safety test = không merge
- ❌ **Không hardcode limit** trong code — đọc từ config (đổi robot = đổi config)

---

## 9. Liên kết

- ADR: [../decisions/ADR-004-safety-shield.md](../decisions/ADR-004-safety-shield.md)
- Process model: [PROCESS_MODEL.md](PROCESS_MODEL.md)
- Roadmap M2: [../roadmap/](../roadmap/)
- Standards: Xem [../reference/](../reference/) (ISO/IEC)
