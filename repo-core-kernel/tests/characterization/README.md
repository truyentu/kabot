# `CHAR-02-SCALAR` — Independent Characterization Harness (`DoubleSCurveProfile`)

Trạng thái: STANDALONE_CHARACTERIZATION_HARNESS (R2 — không phải production port; `PENDING_LINUX_HW`)
Last updated: 2026-11-22

## Mục đích
Project CMake độc lập dùng để kiểm chứng thực nghiệm (Windows/MSVC Release `/W4 /WX /fp:precise`) 2 file nguồn gốc bất biến của controller cũ bằng independent analytic oracle (không dùng solver hay `evaluate()` của nguồn cũ để dựng expected), nhằm hỗ trợ quyết định `ADAPT` có điều kiện hay `DEFER` cho giai đoạn `E1` (`src/trajectory/`).

## Nguồn cũ chỉ đọc (SHA-256 bắt buộc khớp khi configure)
- `DoubleSCurveProfile.hpp`: `26be061b7ffe0c95d07194e82c82f3026f0ba15ad270eb5249c547b5d1d04487`
- `DoubleSCurveProfile.cpp`: `0cf80ac2167806deb45d259b6ba56650006ef320801e755527b81e67c465572f`

Harness không sao chép mã nguồn cũ vào `repo-core-kernel`, không sửa nguồn cũ, không phụ thuộc `GTest` hay production `repo-core-kernel/CMakeLists.txt`.

## Cách chạy (build ngoài repo)
```powershell
cmake -S tests/characterization -B <external-build-dir> -G "Visual Studio 17 2022" -A x64 `
  -DLEGACY_TRAJECTORY_DIR="E:/DEV_CONTEXT_PROJECTs/Robot_controller/src/core/src/trajectory"
cmake --build <external-build-dir> --config Release --parallel 4
ctest --test-dir <external-build-dir> -C Release -V --output-on-failure --no-tests=error
```

## Phạm vi kiểm chứng & Ngân sách sai số cố định
- **3 analytic rest-to-rest fixtures (`v0=v1=0`):** `TRI` (`D=1, V=2, A=4, J=8`), `ACC` (`D=1.5, V=3, A=2, J=8`), `CRUISE` (`D=3, V=1.5, A=2, J=8`), mỗi fixture kiểm 4 biến thể (`base_rad`, `translated_q0_10`, `reflected`, `unit_deg` quy đổi bằng `180/acos(-1)`).
- **Kiểm chứng toán học độc lập:** 7 phase durations, tổng `T`, `peakVelocity`, integrated unclamped terminal state, `T-minus`, các điểm nội bộ `{0.125, 0.5, 0.875}` của mọi phase dương, one-sided limits tại 8 mốc phase, timeline 201 điểm (finiteness, monotonicity, bounds), và analytic extrema (`a` tại biên phase, `v` tại điểm cắt `a=0`).
- **Ngân sách sai số chuẩn hóa về rad (không nới trên lỗi):**
  - `eps_q = 1e-9 * max(1, |D|) + 8 * ULP(max(|q0|, |q1|))`
  - `eps_v/a/j = 1e-9 * max(1, V/A/J)`, `eps_t = 1e-12 * max(1, T)` s
- **Domain checks:** zero rest move (`T=0`), equal `q` với `v0/v1 > 0`, 21 trường hợp `NaN/±Inf`, limits `<= 0`, `v0/v1` ngoài `[0, V]`, displacement overflow (`-DBL_MAX` → `DBL_MAX`), và chuỗi replan `long → zero → reverse → invalid`.
- **Policy observations (`[OBS]`):** in tách biệt hành vi `evaluate()` trước `plan()`, ngoài `[0, T]`, tại `NaN/±Inf` và sau failed replan; các quan sát này không che lỗi toán học/domain và **không** được coi là chính sách an toàn được chấp nhận (`CHAR-DEBT-01`).

## Giới hạn
- Chỉ chứng minh bounded rest-to-rest synthetic fixtures trên Windows/MSVC Release; không chứng minh full-family optimality/feasibility cho mọi `(v0, v1)`, không chứng minh RT timing/Linux `PREEMPT_RT`, và giữ nguyên `license/provenance: UNVERIFIED` cùng `CHAR-DEBT-01..03`.
