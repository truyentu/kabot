# Checkpoint: B22-U2-APP-SKILL-TEMPLATE-GATE

- **Trạng thái:** `MERGED_LOCAL_CONSOLIDATED_MAIN_PENDING_ROUND3_REVIEW_AND_R3_SIGNOFF` (đã qua vòng vá Round-1 `fix2` + hậu kiểm `fix3` + Round-2 `fix4` + hậu kiểm `b22/app-autonomy-r3-fix5` và hợp nhất `--no-ff` vào `repo-controller-app main @ 1ca1671e`)
- **Last updated:** `2026-12-03`
- **Risk Tier:** `R3`
- **Repo / Branches / Commits:**
  - `b22/app-skill-template-gate` @ `2b3e78f47bd22b7127b6ccc9225c209c19baa436` (parent `3918a27cd35cc6d8fe7a75d2b6262c3a655c2c62`)
  - `b22/app-autonomy-r3-fix` @ `47866217f29cd2a2c6063a0a2218ed0fbbc7a6e0` → `--no-ff` `cc7578d3`
  - `b22/app-autonomy-r3-fix2` @ `ca4fe58d7285379b9010ba25655fec1d259836c8` (`PROD_DIFF = 378 <= 800`) → `--no-ff` `a517342a`
  - `b22/app-autonomy-r3-fix3` @ `183c36765f8e43867256ee59caff97cbdd4b5900` (`PROD_DIFF = 192 <= 800`) → `--no-ff` `1585faa1`
  - `b22/app-autonomy-r3-fix4` @ `f7c8ba73e591d758fefac705e3e4b7742d071d82` (`PROD_DIFF = 147 <= 800`, siết `approved_ts_ms == 0` cho `DRAFT_PROPOSAL`/`VERIFIED_OFFLINE` trong `LoadFromDisk` khớp C# codec — `Spec MINOR-4`) → `--no-ff` `30dba691`
  - `b22/app-autonomy-r3-fix5` @ **`349b498f9d6259d1a1828e3632f2e728769f7f46`** (`PROD_DIFF = 49 <= 800`, không sửa `ApprovedSkillTemplateRegistry`) → `--no-ff` `main` @ **`1ca1671eb8c56e5120df80ffb6b851dbb9858539`** (`dirty=0`)
- **Worktrees preserved:** `u2-app-skill-template-gate-wt`, `u234-app-autonomy-r3-fix-wt`, `u234-app-autonomy-r3-fix2-wt`, `u234-app-autonomy-r3-fix3-wt`, `u234-app-autonomy-r3-fix4-wt`, `u234-app-autonomy-r3-fix5-wt` under `debug_output/B22-VISION-VLA-TWO-TIER-AUTONOMY-V4/`.

## 1. Files & Ceilings (on consolidated `main @ 1ca1671e`)
- `include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp`: `90` lines (`< 100`)
- `src/planning/ApprovedSkillTemplateRegistry.cpp`: `499` lines (`<= 500`)
- `tests/test_skill_template_gate_r3.cpp`: `399` lines (R3 4-group safety test suite + Round-1/Round-2 regression tests)
- `U2 orig PROD_DIFF = 578 <= 800`, `FIX2 PROD_DIFF = 378 <= 800`, `FIX3 PROD_DIFF = 192 <= 800`, `FIX4 PROD_DIFF = 147 <= 800`, `FIX5 PROD_DIFF = 49 <= 800`, `0` edits to `CMakeLists.txt`, `0` edits to pre-B22 tests, `0` bypass of `SafetyShield`/E-stop.
- **Round-1 Dual-Review Fix2 (`ca4fe58d`) & Round-2 Fix4 (`f7c8ba73`):** `ConfigurePath` xóa sạch `records_` cũ khi đổi đường dẫn; `LoadFromDisk` kiểm `saved_revision >= 1`, `approved_ts_ms <= INT64_MAX`, `APPROVED_FROZEN => approved_ts_ms >= 1` (`Code MAJOR-9`), và `DRAFT_PROPOSAL`/`VERIFIED_OFFLINE => approved_ts_ms == 0` (`Spec MINOR-4`).

## 2. Verification Evidence (on consolidated `main @ 1ca1671e`)
- **Build:** MSVC Release `/W4 /WX` `0W/0E`.
- **R3 4-Group Suite (`test_skill_template_gate_r3`):** **`PASS` (`2.08 s` batch & solo, `65pt_envelope_ms=295.036`, `verify p50=80.2 µs, p99=191.7 µs`)** — NIST SHA-256 vectors, `DRAFT_PROPOSAL` mode fence, `payload_verified` & 2-step approval gates, nominal + `2^6=64` corner + ISR envelope sweep, atomic persistence, 1-byte tamper & revision drift `TEMPLATE_CONTEXT_DRIFT`, `ConfigurePath` clear & `LoadFromDisk` timestamp/revision tamper rejection (gồm `DRAFT_PROPOSAL`/`VERIFIED_OFFLINE` `approved_ts_ms != 0`), `10,500` fuzz samples, Timing checks.
- **Review Status:** Round-1 (`ca4fe58d`), Round-2 `Spec MINOR-4` (`f7c8ba73`), and skeptical `fix5` (`349b498f`) closed & verified on `1ca1671e`; awaiting parent Round-3 dual read-only verification (`READY`) & Human Safety Review (`R3`) sign-off.
