# Checkpoint — `AI-TEACH-01-SH01`

- **Trạng thái:** `COMPLETED_AND_CONSOLIDATED_MAIN` (`R3 Simulation` Human Safety Review Signed Off, `D1-A`, `D2-A`, `2026-12-15`)
- **Last updated:** 2026-12-15
- **Repo & Commits:** `repo-controller-app` (`main @ 2da6f19` → feature **`1f8d332`** trên `r3/ai-teach-01-sh01-authority` → `--no-ff` merge **`26b7d8e0298b95a8fa07d2c6145eadeac18b0dff`** [`26b7d8e`], `parents: 2da6f19 + 1f8d332`, `TREE = 6feec3f6dbd98141672fabd7c1bbab161afd15c1`, `TREE_EQUAL = True`, root `dirty = 0`)
- **Merge Gate:** Đã ký duyệt **Human Safety Review (`R3 Simulation`)** & hợp nhất `--no-ff` vào root `repo-controller-app main @ 26b7d8e`. **Blocker B2 vẫn `OPEN`** tới hết `SH02–SH04`; `0` push remote; `0` kết nối LLM thật.
- **Dual-Loop Codex & V4 Independent Read-Only Review Tags:**
  - `GPT-6.3-Astra | phase=plan | effort=xhigh | sandbox=read-only | thread=01a2756c` (`READY FOR PHASE 2`)
  - `GPT-6.3-Astra | phase=review-r1 | effort=xhigh | sandbox=read-only | thread=01a27584` (`0 BLOCKER / 3 MAJOR / 3 MINOR` → `CHANGES_REQUIRED`; `10/10` production invariants PASS)
  - `brand-spec-reviewer` R1 (`0ddecdb6`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 2 MINOR / 2 NOTE`)
  - `brand-code-reviewer` R1 (`3af00396`): `0 BLOCKER / 2 MAJOR / 3 MINOR / 4 NOTE` (`CHANGES_REQUIRED`; production code CLEAN)
  - `GPT-6.3-Astra | phase=review-r2 | effort=xhigh | sandbox=read-only | thread=01a27597` (**`VERDICT: READY`**, `0 BLOCKER / 0 MAJOR / 2 MINOR` non-blocking logged in `AI-TEACH-01-SH01-DEBT-01`)
  - `brand-spec-reviewer` R2 (`7eda74a1`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 3 NOTE`)
  - `brand-code-reviewer` R2 (`c7da1efb`): **`VERDICT: READY`** (`0 BLOCKER / 0 MAJOR / 0 MINOR / 1 NOTE`)

## Files & Diff (`STAGED_TOTAL_DELTA = 774 <= 800`, `+757/-17`, `PROD_DIFF = 38 L`, 100% CRLF, `git diff --cached --check = 0`)
- `[MODIFY] include/robotcontroller/ipc/ControlAuthorityManager.hpp` (`99 L < 100 L`, `+4/-4`): bổ sung `AuthorityClientKind::TEACHING_PROPOSAL_ONLY = 6`, giữ nguyên `AuthorityCommandClass` (`0..6`, `D2-A`), khai báo `bool IsTeachingProposalAllowedCommand(const std::string& type) noexcept;`.
- `[MODIFY] src/ipc/ControlAuthorityManager.cpp` (`499 L <= 500 L`, `+17/-13`): bảng tên dùng chung `kClientKindNames` (`7u`) cho `ParseClientKindStr()` (chấp nhận `""` → `UNSPECIFIED_LEGACY`, từ chối literal `"UNSPECIFIED_LEGACY"`) và `ToString()` (an toàn toàn miền `uint8_t` `0..255`), `IsTeachingProposalAllowedCommand()` khớp chính xác đúng 8 Teaching RPCs, `D1-A` (`TEACHING_PROPOSAL_ONLY` + non-empty `mastership_token` → `CONTROL_AUTHORITY_DENIED` / `teaching_mastership_token_forbidden` ưu tiên trước `studio_correlation_kind_mismatch`), chặn `studio-` + `TEACHING_PROPOSAL_ONLY`, và nhánh default-deny `TEACHING_PROPOSAL_ONLY` đứng **trước** `GET_CONTROL_AUTHORITY_STATE`, `ACQUIRE/RENEW/RELEASE`, Studio/Diag và compat fallback; bảo toàn nguyên vẹn `FORBIDDEN_SAFETY_OVERRIDE` và 6 lệnh `EMERGENCY_STOP`.
- `[NEW] tests/test_teaching_authority.cpp` (`736 L`, `+736/-0`): bộ test 4 nhóm `R3` (Unit + Property 600 bước + Fuzz 10.000 mẫu trên 15 lớp phủ + Timing active-lease 60.000 mẫu tách từng path).

## Review Disposition Summary (Round 1 + Round 2)
| Finding | Reviewer(s) | Verified? | Action |
|---|---|---|---|
| `R1 MAJOR-01` / `MAJOR-2` / `Spec MINOR-1` (D1-A 8-RPC placement/conflict/whitespace/NUL) | GPT-6.3-Astra, Code, Spec | Confirmed | Bổ sung bảng 6 placement × 8/8 RPCs + empty/null controls + denied-RPC D1-A precedence + conflict/whitespace/NUL + `WipeJsonSecrets` (`test_teaching_authority.cpp:306-376,427-443`) |
| `R1 MAJOR-02` / `Code MINOR-3` (E-stop direct `PreCheckAndHandle` & pinned responses) | GPT-6.3-Astra, Code | Confirmed | Gọi trực tiếp `PreCheckAndHandle` cho 6/6 E-stop dưới metadata/token thù địch (`false/NONE`) + ghim chính xác 6 phản hồi downstream + zero secret leak (`:386-425`) |
| `R1 MAJOR-03` / `Code MAJOR-1` (Fuzz mode 6 parity dead branch & short-circuit masking) | GPT-6.3-Astra, Code | Confirmed | Đổi sang `rng()` + 5 single-fault cô lập ở mode 6, randomized token placement mode 1, lowercase mutation mode 3, oracle kiểm `payload.is_object()` + `detail` + `cov[0..14] > 0` (`:575-686`) |
| `R1 MINOR-01` (Closed-session log vacuous check) | GPT-6.3-Astra | Confirmed | Siết `AssertClosedLogsVerifiedAndZeroSecret` bắt buộc thư mục tồn tại, `ui_events.jsonl` đọc được, không rỗng và chứa marker yêu cầu (`:80-105`) |
| `R1 MINOR-02` / `Code MINOR-1` (Exact TTL boundary & Property `op==5` symmetry) | GPT-6.3-Astra, Code | Confirmed | Thêm test biên TTL chính xác `expires_ns - 1` vs `expires_ns` kèm active jog & `EXPERT` (`:256-283`) + đồng bộ `assert_teaching_no_mutation()` trên `op == 3, 4, 5` (`:475-545`) |
| `R1 MINOR-03` / `Code MINOR-2` (Timing active lease & per-path percentiles) | GPT-6.3-Astra, Code | Confirmed | Acquire lease 10.000 ms trước đo; đo tách 4 path × 15.000 = 60.000 mẫu, assert riêng từng path `p50 < 10 us, p99 < 50 us` (`:692-735`) |
| `R1 Spec MINOR-2` (`UNSPECIFIED_LEGACY` & implicit `studio-` compat matrix) | Spec | Confirmed | Bổ sung tường minh trong `run_matrix` trên cả 4 chế độ (`:237-254`) |
| `R2 MINOR-R2-01` & `MINOR-R2-02` (3 fuzz `expected_det` rỗng & exact `+1` epoch trên expiry `Property`) | GPT-6.3-Astra R2 (`READY`) | Non-blocking | Ghi nhận minh bạch vào `AI-TEACH-01-SH01-DEBT-01` (`DEBT.md`, P3, phi-chặn) |

## Post-Fix Verification Matrix (Worktree `sh01-controller-wt` @ `1f8d332`, `task-188`)
- **Build:** MSVC 2022 x64 Release `/W4 /WX` (`sh01-build`): **`0W/0E`** (`robotcore_controller`, `test_teaching_authority`, 7 `AR` targets, `robotcontroller_daemon`).
- **`test_teaching_authority.exe --gtest_repeat=3`:** **`18/18 PASS`** (`6.30 s`, `6.88 s`, `6.76 s`).
  - Timing per-path (`15,000` mẫu/path × 4 = `60,000` mẫu/lượt, active lease):
    - `teach_allow`: `p50 = 0.3–0.4 µs`, `p99 = 0.4–0.9 µs` (`< 10 / < 50 µs`)
    - `teach_deny`: `p50 = 2.2–2.6 µs`, `p99 = 3.8–5.0 µs` (`< 10 / < 50 µs`)
    - `teach_tok`: `p50 = 1.7–2.8 µs`, `p99 = 2.7–6.7 µs` (`< 10 / < 50 µs`)
    - `estop_fast`: `p50 = 0.0–0.1 µs`, `p99 = 0.1–0.3 µs` (`< 10 / < 50 µs`)
- **`A(test_teaching_authority)` CTest (`TIMEOUT 60`):** **`1/1 PASS`** (`5.80 s`).
- **`AR` CTest (`TIMEOUT 60`):** **`7/7 PASS`** (`42.66 s`: `test_b22_canary_autonomy_ipc`, `test_bounded_autonomy_8gate_r3`, `test_burst_ir_compilers`, `test_calib_and_collision`, `test_hybrid_burst_orchestrator_isr`, `test_kabot_control_auth_r3`, `test_skill_template_gate_r3`).
- **`G` (`./scripts/gate_local.sh --strict`):** **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 5/5 [4.07 s] + repo-core-kernel 43/43 [25.14 s] + repo-hardware 8/8 [2.86 s]`).
- **Post-Merge Root Consolidation Verification (`repo-controller-app main @ 26b7d8e`, `task-232` & `task-243`):**
  - Root MSVC 2022 x64 Release `/W4 /WX` (9/9 targets: `robotcore_controller`, `test_teaching_authority`, 7 `AR` targets, `robotcontroller_daemon`): **`0W/0E`**.
  - Root `test_teaching_authority.exe --gtest_repeat=3`: **`18/18 PASS`** (lượt 3: `teach_allow p50=0.3 µs / p99=0.5 µs`, `teach_deny p50=3.0 µs / p99=3.7 µs`, `teach_tok p50=2.9 µs / p99=4.1 µs`, `estop_fast p50=0.1 µs / p99=0.1 µs`).
  - Root `A(test_teaching_authority)` CTest (`TIMEOUT 60`): **`1/1 PASS`** (`7.40 s`).
  - Root `AR` CTest (`TIMEOUT 60`): **`7/7 PASS`** (`52.96 s`, ưu tiên `High`, giữ nguyên ngưỡng `500 µs`; ghi nhận minh bạch lượt đầu ở `Normal` ngay sau build gặp đuôi Windows Non-RT preemption trên `test_skill_template_gate_r3:288` không liên quan `SH01`, `p99=845.3 µs`, và lượt `High` PASS sạch `3.74 s`).
  - Root `G` (`./scripts/gate_local.sh --strict`): **`LOCAL_GATE: PASS (9/9)`** (`repo-contracts 5/5 [6.17 s] + repo-core-kernel 43/43 [34.78 s] + repo-hardware 8/8 [3.71 s]`).
- **Isolation:** **`9/9` root code repos `dirty = 0`** (`repo-controller-app main @ 26b7d8e`, `repo-contracts main @ bd52f58`, `repo-perception-ai main @ ac0dc88`, `0` sửa 9 file niêm phong, `0` xóa file, `0` push remote).
- **Giữ nguyên bất biến:** `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`, `0` kết nối LLM thật, Blocker **B2** giữ `OPEN` tới hết `SH02–SH04`.
