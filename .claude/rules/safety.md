---
paths:
  - "repo-core-kernel/src/safety/**"
  - "**/SafetyShield*"
  - "**/safety/**"
---

# Safety-critical zone

File trong vùng này quyết định robot KHÔNG đâm máy / không gây tai nạn.

## Bắt buộc

1. **`noexcept` toàn bộ public API** — throw trong RT thread = mất control.
2. **Không heap alloc** — detail strings dùng static string / static pool,
   không `std::string` append, không `new`.
3. **Deterministic** — cùng input → cùng verdict, không depend thời gian hệ
   thống (trừ `timestamp_ns` là input tường minh).
4. **Test 100% coverage** (line + branch) — enforced bởi CI gate.
5. **4 nhóm test** cho mọi thay đổi:
   - Unit (mỗi ViolationCode)
   - Property (invariants: clamped ∈ bounds, NaN → không bao giờ ACCEPT)
   - Fuzz (10k random input, 0 crash / 0 throw)
   - Timing (p50 < 10 μs, p99 < 50 μs)
6. **Human review trước merge** — AI-written safety code KHÔNG accept được
   khi chưa có người review (M1_ACCEPTANCE D8).
7. **Không hardcode limits** — đọc từ `SafetyConfig` (do RobotPackage cung cấp).

## Cấm

- Bypass Safety Shield hoặc E-stop ở bất kỳ code path nào, kể cả macro test.
  Test truyền trạng thái E-stop qua input, không tạo phương thức bypass.
- Gọi `malloc`/`new`/`std::vector::push_back` (có thể realloc) trong `Verify()`.
- Sửa test cho pass thay vì sửa code (test là contract).

## Tham chiếu

- Spec: `repo-docs/architecture/SAFETY_MODEL.md`
- Quyết định: `repo-docs/decisions/ADR-004-safety-shield.md`
- Acceptance: `repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md` (mục D)
