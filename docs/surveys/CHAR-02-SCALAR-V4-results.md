# CHAR-02-SCALAR-V4 — Kết quả thực nghiệm & Quyết định tái sử dụng (`DoubleSCurveProfile`)

Trạng thái: EXECUTABLE_CHARACTERIZATION_COMPLETE; DECISION_ADAPT_CONDITIONAL; PENDING_LINUX_HW
Last updated: 2026-11-22

> Bản ghi lịch sử V3 (`REVIEW_PENDING` do CLI timeout 180s, chưa thực thi) được bảo toàn nguyên vẹn chỉ đọc tại [CHAR-02-SCALAR-results.md](CHAR-02-SCALAR-results.md) và [CHAR-02-SCALAR-checkpoint.md](../plans/CHAR-02-SCALAR-checkpoint.md). Báo cáo này ghi nhận kết quả thực thi thực tế dưới quy trình **Antigravity V4 (`AGENTS.md` sau `ORCH-11`)**.

## 1. Nguồn cũ kiểm chứng (bất biến, xác minh SHA-256 trước/trong/sau)
- `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/trajectory/DoubleSCurveProfile.hpp`: `26be061b7ffe0c95d07194e82c82f3026f0ba15ad270eb5249c547b5d1d04487`
- `E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/trajectory/DoubleSCurveProfile.cpp`: `0cf80ac2167806deb45d259b6ba56650006ef320801e755527b81e67c465572f`
- **Build độc lập:** Visual Studio 17 2022 (`x64`), MSVC `19.40.33813.0`, C++17, Release `/W4 /WX /fp:precise`, 0 cảnh báo biên dịch, 0 phụ thuộc `GTest`/controller cũ khác, không sao chép hay sửa nguồn cũ.

## 2. Kết quả toán học & miền xác định (Independent Analytic Oracle — Frozen Budgets)
- **Tổng hợp thực thi (`debug_output/E0-SDK-PKG-V4/char02_ctest.log`, `char02_direct_run.log`, `char02_checks.json`):**
  - `math_checks = 23,751` (gồm 15 kiểm chứng pre-flight self-check cho chính 3 analytic oracle fixtures trước khi chạy SUT + 23,736 kiểm chứng SUT gồm `T-minus` unclamped `q/v/a/j`), **`math_failures = 0`**
  - `domain_checks = 54`, **`domain_failures = 0`**
  - `observations = 11` (tách biệt hoàn toàn khỏi tiêu chí pass/fail toán học)
  - CTest `char_double_s_scalar` (`--no-tests=error`): **`1/1 PASS`** (`exit_code = 0`)
  - Production strict gate (`debug_output/E0-SDK-PKG-V4/char02_gate_strict.log`): **`PASS`** (`Protected checksums: 9/9 PASS`, `repo-contracts` 2/2, `repo-core-kernel` 11/11, `repo-hardware` 4/4)
- **Phạm vi đã chứng minh đạt dưới ngân sách sai số cố định (`eps_q = 1e-9*max(1,|D|) + 8*ULP`, `eps_v/a/j = 1e-9*max(1,V/A/J)`, `eps_t = 1e-12*max(1,T)`):**
  - Đủ 3 chế độ rest-to-rest (`TRI`, `ACC`, `CRUISE`) × 4 biến thể (`base_rad`, `translated_q0_10`, `reflected`, `unit_deg` theo `180/acos(-1)`).
  - Toàn bộ 7 phase durations, tổng `T`, `peakVelocity`, tích phân kết thúc không clamp (`O-A`), trạng thái tại `T-minus`, nội điểm `{0.125, 0.5, 0.875}` mọi phase dương, liên tục hai phía (`nextafter`) tại 8 mốc phase, timeline 201 điểm (finiteness, monotonicity, bounds `[q0,q1]` / `V` / `A` / `J`), và cực trị giải tích (`a` tại biên phase, `v` tại điểm cắt `a=0`).
  - Đủ 54 kiểm tra miền xác định: zero rest move (`T=0`), equal `q` với `v0/v1 > 0` reject, 21 trường hợp `NaN/±Inf` trên từng tham số, 6 giới hạn `<= 0`, 4 tốc độ biên ngoài `[0, V]`, displacement overflow (`-DBL_MAX` → `DBL_MAX`), và chuỗi replan `long → zero → reverse → invalid` xóa sạch `isValid()` & phase durations.

## 3. Quan sát thực nghiệm về Sampling Policy (`[OBS]` — bằng chứng trực tiếp cho `CHAR-DEBT-01`)

| Kịch bản quan sát | Phân loại | Giá trị thực đo `(q, v, a, j)` | Hệ quả an toàn / tích hợp |
|---|---|---|---|
| `before_plan(t=0)` | `FINITE` | `(0, 0, 0, 0)` | Không phân biệt được với trạng thái nghỉ hợp lệ tại `q=0` nếu caller quên kiểm `isValid()` |
| `valid_TRI(t=-1)` / `valid_TRI(t=-Inf)` | `FINITE` | `(0, 0, 0, 0)` | Clamp âm thầm về `qStart` kể cả với `-Inf` |
| `valid_TRI(t=T+1)` / `valid_TRI(t=+Inf)` | `FINITE` | `(1, 0, 0, 0)` | Clamp âm thầm về `qEnd` kể cả với `+Inf` |
| `valid_TRI(t=T_minus)` | `FINITE` | `(1, 0, -2.22044604925e-15, 8)` | Đóng khớp analytic trước điểm clamp `t=T` |
| **`valid_TRI(t=NaN)`** | **`NONFINITE`** | **`(nan, nan, nan, 8)`** | **Xác nhận thực nghiệm lỗ hổng `CHAR-DEBT-01`: không có guard `std::isfinite(t)`, rơi xuống nhánh phase cuối và phát `q/v/a = NaN` với `j = 8`!** |
| **`after_failed_replan(t=0 / 0.5)`** *(sau `plan(2,3,0,0,-1,4,8)` thất bại)* | `FINITE` | **`(0, 0, 0, 0)`** | **Trả `qStart_=0` cũ của plan trước đó (không phải `2.0`), không báo lỗi tại `evaluate()`, tuyệt đối không được coi là safe HOLD!** |

## 4. Quyết định kiến trúc cho Batch B2 (`E1` — `src/trajectory/`): **`ADAPT_CONDITIONAL`**
- **Nên kế thừa (ADAPT) lõi toán học 7-segment scalar:** Thuật toán tính duration và đánh giá đa thức 7 pha rest-to-rest của `DoubleSCurveProfile` đạt **23,751/23,751** kiểm chứng độc lập (gồm 15 oracle self-checks + 23,736 SUT checks) và **54/54** kiểm chứng miền đầu vào, không cấp phát động, biên dịch sạch `/W4 /WX /fp:precise`.
- **KHÔNG ĐƯỢC port nguyên trạng — bắt buộc giải quyết 4 điều kiện trước/trong Batch B2 (`E1-TRJ-SCALAR`):**
  1. **Sửa hợp đồng `evaluate()` (đóng `CHAR-DEBT-01`):** Trả về trạng thái tường minh (`bool` / `SampleStatus`) và từ chối fail-closed mọi `!isValid()` hoặc `!std::isfinite(t)` (tuyệt đối không trả `NaN` hay silent fallback `0`).
  2. **Snapshot bất biến (Non-RT plan → RT read-only sample):** Tách rõ bước lập kế hoạch Non-RT với snapshot bất biến cho RT sampler `noexcept`; failed replan không được làm hỏng hoặc để lộ trạng thái cũ tới RT thread.
  3. **Chốt authority cho `jerk_max` và `override`/stop (`CHAR-DEBT-03`):** Không hardcode `jerk_max`, không gộp nhầm `RtCycle::override_pct` (feedback-relative scaling) với time dilation của Double-S.
  4. **Làm rõ provenance/license & primary reference:** `DoubleSCurveProfile` gốc vẫn ở trạng thái `license/provenance: UNVERIFIED` và bài test này chỉ bao phủ bounded rest-to-rest (`v0=v1=0`); nếu mở rộng sang blended nonzero `(v0, v1)` cần đối chiếu tài liệu gốc Biagiotti & Melchiorri / độc lập thêm fixtures.

## 5. Giới hạn bảo toàn
- Không chứng minh optimality tổng quát cho mọi `(v0, v1)`, không chứng minh RT timing/Linux `PREEMPT_RT` (`PENDING_LINUX_HW`), không sửa hay phân phối code controller cũ, và không tự đóng `CHAR-DEBT-01..03`.
