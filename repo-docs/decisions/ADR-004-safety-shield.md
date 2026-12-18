# ADR-004: Safety Shield — lớp software deterministic trước servo

**Status:** `Accepted`
**Date:** 2026-11-20
**Deciders:** Chủ dự án (CEO/Architect)
**Supersedes:** —
**Superseded by:** —

---

## Context

Sản phẩm bán cho xưởng sản xuất, robot hàn vật lý thật, có người thợ đứng
gần. Sự cố = mất máy, mất khách, mất thương hiệu.

**Câu hỏi cần trả lời:**
> Khi AI hoặc planning sinh ra lệnh sai/lệch, làm sao đảm bảo robot
> KHÔNG BAO GIỜ đâm máy hay gây tai nạn?

**Ràng buộc:**
- Phải chạy trong RT loop 1 kHz → không được chậm
- Phải deterministic → không được "để ý" (bỏ sót), không được crash
- Phải là lớp cuối trước khi servo nhận lệnh → bypass được = vô nghĩa
- Phải test được (unit, fuzz, timing) trong CI

Trích [tài liệu nội bộ]:
> *"Luôn có một tầng kiểm soát viết bằng code cổ điển (deterministic) nằm
> chắn trước khi lệnh xuống động cơ... Điều này cho phép bạn mạnh dạn
> thử nghiệm các mô hình AI mới trên máy thật mà không sợ phá hủy cơ khí."*

---

## Options

### Option A — Không cần Safety Shield, rely vào hardware limit

- ✅ Servo drives đã có software limit, over-current, over-temp
- ❌ Limit hard-coded theo joint, không check workspace/collision/singularity
- ❌ Không block AI output sai (AI có thể trong joint limit nhưng Cartesian sai)
- ❌ Không deterministic — limit checking ở drive, không sync với cycle

**→ Không đủ. Hardware limit là LỚP 2, không phải lớp duy nhất.**

### Option B — Safety check分散 (mỗi module tự check)

- ✅ Đơn giản hơn (mỗi nơi tự lo)
- ❌ Inconsistent: mỗi module check different criteria
- ❌ Dễ bypass (quên check ở chỗ nào đó)
- ❌ Không có single source of truth cho safety verdict
- ❌ AI planner check ≠ RT check ≠ jog check

**→ Không deterministic, dễ bypass.**

### Option C — Safety Shield tập trung, chạy trước servo write ⭐

```
Input (từ planning, jog, AI)
  → IK solve (nếu Cartesian)
  → Interpolation
  → ★ SAFETY SHIELD ★
  → Servo write (chỉ nếu ACCEPT hoặc CLAMP)
```

- ✅ **1 điểm check duy nhất** — mọi lệnh đi qua đây
- ✅ **Deterministic** — cùng input → cùng verdict, không depend external state
- ✅ **Test được** — pure function, dễ unit test + fuzz
- ✅ **Audit trail** — log mọi violation → phục vụ safety investigation
- ✅ **AI-safe** — AI output không thể bypass
- ❌ Thêm latency (target < 50 μs)
- ❌ Phải viết đúng (nếu Shield bug = mất an toàn)

**→ Đạt cả 4 yêu cầu.**

### Option D — Dùng ROS2 safety wrapper (e.g., ros2_control safety)

- ✅ Có sẵn safety_controller package
- ❌ Thêm ROS2 dependency vào RT core
- ❌ ROS2 safety thiết kế cho position control, không hard real-time
- ❌ Vẫn phải tự viết check cho weld process, singularity

**→ Partial solution, không cover hết.**

---

## Decision

**Chọn Option C: Safety Shield tập trung, deterministic, chạy trước servo write.**

### Kiến trúc

```cpp
// include/robotcore/safety/SafetyShield.hpp

namespace robotcore::safety {

enum class Verdict : uint8_t { ACCEPT, CLAMP, REJECT };
enum class ViolationCode : uint16_t {
    JOINT_POS_LIMIT, JOINT_VEL_LIMIT, JOINT_ACC_LIMIT,
    CARTESIAN_LIMIT, SINGULARITY, STALE_FEEDBACK,
    SERVO_FAULT, E_STOP, PROCESS_LIMIT, COLLISION
};

class SafetyShield {
public:
    // BẮT BUỘC: noexcept, không alloc, deterministic
    // Chạy trong RT loop, budget < 50 μs
    SafetyVerdict Verify(
        const TargetQ& target_q,
        const CurrentQ& current_q,
        uint64_t timestamp_ns,
        uint64_t last_feedback_ns
    ) const noexcept;
};

}  // namespace robotcore::safety
```

### 6 check bắt buộc (thứ tự ưu tiên)

1. **STALE_FEEDBACK** — nếu feedback quá cũ → REJECT (hold)
2. **JOINT_POS_LIMIT** — clamp về limit (soft mode) hoặc reject (hard mode)
3. **JOINT_VEL_LIMIT** — clamp velocity, tính lại target
4. **JOINT_ACC_LIMIT** — clamp acceleration
5. **SINGULARITY** — σ_min < threshold → reject hoặc warning
6. **PROCESS_LIMIT** (nếu weld mode) — torch angle, travel speed

**Optional checks** (nếu có model):
- **CARTESIAN_LIMIT** — FK → check workspace
- **COLLISION** — check self-collision (cần collision mesh)

### 3 chế độ strictness

| Mode | Behavior | Use case |
|---|---|---|
| `SOFT_CLAMP` | Clamp mọi violation | Manual jog, learning |
| `HARD_REJECT` | Reject mọi violation | Auto production |
| `MIXED` (default) | Clamp limit, reject nguy hiểm | Cả 2 |

### Integration trong RT loop

```cpp
// src/rt/rt_loop.cpp (pseudocode)

void rt_cycle() {
    // 1. EtherCAT sync
    ecrt_sync();
    
    // 2. Read feedback
    auto current = read_joint_feedback();
    auto last_fb_ns = read_timestamp();
    
    // 3. Get target (từ command buffer hoặc interpolation)
    auto target = interpolate_next_target();
    
    // 4. ★ SAFETY SHIELD ★
    auto verdict = safety_shield_.Verify(
        target, current, now_ns, last_fb_ns);
    
    // 5. Apply verdict
    switch (verdict.verdict) {
        case Verdict::ACCEPT:
            write_servo(target);
            break;
        case Verdict::CLAMP:
            write_servo(verdict.clamped_q);
            log_violation(verdict.primary_violation, CLAMP);
            break;
        case Verdict::REJECT:
            hold_position(current);  // KHÔNG write target mới
            log_violation(verdict.primary_violation, REJECT);
            publish_safety_event(verdict);
            break;
    }
    
    // 6. Log to ring buffer (cho Data Plane)
    log_ring_buffer_.push(target, verdict, current, now_ns);
}
```

### Test strategy

- **Unit test** (GTest): mọi violation case + happy path
- **Property test**: invariant (clamped luôn trong bounds, NaN → REJECT)
- **Fuzz test**: 10k random input → không crash, không throw
- **Timing test**: p99 < 50 μs, không spike
- **Integration test**: end-to-end với mock servo → verify safety semantics
- **CI gate**: fail safety test = không merge

### Không được làm

- ❌ Không bypass Safety Shield (kể cả trong test mode — khác: test mode vẫn phải qua Shield, chỉ config khác)
- ❌ Không cho AI override verdict
- ❌ Không dùng Safety Shield thay thế hardware E-stop (xem [SAFETY_MODEL §2](../architecture/SAFETY_MODEL.md))
- ❌ Không hardcode limit — đọc từ config (đổi robot = đổi config)

---

## Consequences

### Tích cực
- ✅ Single point of safety — dễ audit, dễ test, dễ maintain
- ✅ AI-safe: mọi output đều qua Shield, không có bypass
- ✅ Deterministic: có thể formal reasoning (ít nhất về design)
- ✅ Test được trong CI: unit + fuzz + timing + property
- ✅ Audit trail: mọi violation logged → phục vụ investigation
- ✅ Data: violation events = dữ liệu cho improve safety rules

### Tiêu cực
- ❌ Thêm latency (target < 50 μs, phải test)
- ❌ Shield bug = mất an toàn → cần rigorous test
- ❌ Phải maintain theo robot config (đổi robot = update limits)
- ❌ Chi phí dev cao (khoảng 2-4 tuần cho implementation + test)

### Rủi ro & mitigation

| Rủi ro | Mitigation |
|---|---|
| Safety Shield bug → miss violation | Multi-layer test (unit + fuzz + property + integration) |
| Safety Shield bug → false positive → downtime | Monitoring: log false positive rate, tune threshold |
| Performance > 50 μs → jitter | Benchmark test trong CI, fail nếu exceed |
| Bypass qua code path khác | Code review: mọi servo write PHẢI đi qua Shield (grep test) |
| Config sai (limits) | Config validation test: load RobotPackage, verify limits hợp lý |
| E-stop hardware fail | Safety Shield không thay thế E-stop hardware — cần cert |

### Không thể đảm bảo

- ❌ Không đảm bảo đạt PLd/SIL2 (cần full safety chain + cert)
- ❌ Không thay thế hardware E-stop
- ❌ Không cover mọi failure mode (software có bug)
- ❌ Cần third-party safety cert nếu bán cho EU/US

---

## References

- [SAFETY_MODEL.md](../architecture/SAFETY_MODEL.md) — chi tiết implementation
- [PROCESS_MODEL §7](../architecture/PROCESS_MODEL.md) — RT loop structure
- [tài liệu nội bộ] — tại sao Safety Shield là cột sống
- [tài liệu nội bộ]
- Standards: ISO 13849, IEC 62061, IEC 60204-1, IEC 61800-5-2, ISO 10218
