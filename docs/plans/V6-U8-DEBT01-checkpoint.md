# Checkpoint: Unit `V6-U8-DEBT01-SMOLVLA-GPU-HARDENING` (`R2`)

- **Trạng thái:** `CONSOLIDATED_ON_MAIN` *(Đã hợp nhất `--no-ff` `v6/u8-debt01-smolvla-gpu-hardening @ ded2ee369a492210c4f691aabd11876a76d20f6b` -> **`repo-perception-ai main @ ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`** [parents `9b538cac` + `ded2ee36`, `dirty = 0`, `disk_cr=False blob_cr=False`, `BASH_N_ROOT_OK`]; xác minh hậu hợp nhất trực tiếp trên root **`56/56` pytest PASS [`353.67 s`, `0` skip, `LEAKED_DAEMONS=0`]** + `./scripts/gate_local.sh --strict` **`LOCAL_GATE: PASS`** [`9/9` checksums, `4/4 [0.31 s] + 42/42 [25.25 s] + 8/8 [5.30 s]`]; đóng trọn vẹn `V6-U8-DEBT-01` `#1/#2/#4/#5`; `9/9` root code repos `dirty = 0`; `0` xóa file, `0` push remote; sẵn sàng chạy thực nghiệm Wave 3 Cloud Linux GPU theo [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md); giữ nguyên **`PENDING_LINUX_HW`**)*
- **Ngày hoàn tất:** 2026-12-09
- **Risk Tier:** `R2` (Antigravity V4 `AGENTS.md` #11–#14 — non-RT Python adapter & Cloud GPU preflight hardening; `0` thay đổi luật RTC / SafetyShield / contact physics)
- **Tài liệu liên quan:** [V6-U8-DEBT01.md](V6-U8-DEBT01.md), [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md), [V6-U8-checkpoint.md](V6-U8-checkpoint.md), [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [DEBT.md](../../DEBT.md)

---

## 1. Commit & Ngân Sách Diff (`PROD_DIFF = 123 <= 150` dòng)

- **Worktree:** `debug_output/HYBRID-AI-V6-RND/v6-u8-debt01-wt` (`dirty = 0`)
- **Nhánh:** `v6/u8-debt01-smolvla-gpu-hardening`
- **Local Commit:** **`ded2ee369a492210c4f691aabd11876a76d20f6b`**
- **Parent:** `9b538cacf4e4aab64533d4c95678050738eb7a0e` (`repo-perception-ai main`)
- **Files thay đổi (`3` files, `git diff --cached --check` `RC=0`, `0` sửa `requirements-gpu.txt` / `sim/*` / `flywheel/*` / 8 sibling repos / 9 file niêm phong / `ADR-001..011`):**
  1. `training/smolvla_force_adapter.py` (`+99/-16 = 115` dòng):
     - **Đóng `#1` (`bfloat16` `.float()`):** thêm `_tensor_to_np(x)` chỉ ép `.float()` cho dtype thực chính xác thấp (`""`, `"torch.bfloat16"`, `"torch.float16"`, `torch.float8*`) đồng thời bảo toàn nguyên vẹn `torch.float64`, `torch.float32`, `torch.int64`, `torch.bool`, `torch.complex*`; áp dụng tại đủ **6/6** vị trí tensor→NumPy (`_smolvla_base_predict:188`, `predict_hybrid_chunks:226`, `_fv_ng:232`, `_torch_vjp:240`, `train_smolvla_force_policy:284`, `load_smolvla_force_policy:323`). Bổ sung `_is_finite_real_arr(v)` tại `load_smolvla_force_policy:323` để mọi giá trị hỏng (`str`/`None`/`bool`/`complex(1, inf)`) trong `force_head_state_dict` fail-closed `ValueError("corrupt_smolvla_checkpoint_tensors")` (`0` rò `TypeError`).
     - **Đóng `#2` (`ood_calib` fail-closed):** siết `if not isinstance(cm := m.get("ood_calib"), dict): raise ValueError("corrupt_smolvla_checkpoint_tensors")` tại `load_smolvla_force_policy:325` (chặn non-dict, `None`, thiếu khóa, và dict hỏng `sd <= 0` / `p95 <= 0` / `bool` / `NaN` / sai shape).
     - **Đóng `#4` (`num2words` `LGPL-2.1` & processor handling + env license audit):** thêm `_is_num2words_err` (duyệt chuỗi `__cause__`/`__context__` chống vòng lặp, bắt cả `RuntimeError` của `transformers._LazyModule`), `_load_smolvla_base_model`, `_build_autotokenizer_preproc` (ưu tiên `transformers.AutoTokenizer` sạch `Apache-2.0`, `0` `num2words`, kiểm `_FORBIDDEN_MODEL_TOKENS`, tách import `transformers` khỏi `from_pretrained`, xử lý `pad_token=None -> eos_token`, `tokenizer_max_length=None`, `task=[]`), bỏ hoàn toàn `except Exception: return None, None` ở `_load_smolvla_processors` (khóa nhánh fallback chỉ cho lỗi thiếu chính module `lerobot.policies.factory`, truyền ra nguyên vẹn mọi `ImportError` chuyển tiếp và `RuntimeError` khác, và báo tường minh `ImportError("smolvla_num2words_lgpl21_required:...")` khi thiếu `num2words` mà không có `AutoTokenizer`). Bổ sung `_collect_installed_licenses()` (khử trùng lặp, đọc `License-Expression` + `License[:512]` + `License ::` classifiers), `audit_smolvla_runtime_env(...)` (chặn tuyệt đối `AGPL`/`AGPLv3`/`Affero`/`CC-BY-NC`/`GPL` mạnh kể cả khi bật `allow_lgpl_rd=True`; gắn cờ tường minh `num2words` & mọi biến thể `LGPL`/`GNU Lesser GPL`/`GNU Library General Public License`; miễn trừ cụm permissive `"commercial and/or non-commercial"`; fail-closed khi live scan trả rỗng), và CLI `audit-env [--allow-lgpl-rd]` (exit `0`/`2`).
  2. `training/run_v6_u8_gpu.sh` (`+7/-1 = 8` dòng, thuần LF `disk_cr=False blob_cr=False`, `bash -n` PASS): thêm `GRC_ALLOW_LGPL_RD` (`0|1`, fail-closed nếu sai) và gọi bước preflight `python -m training.smolvla_force_adapter audit-env` ngay sau kích hoạt venv (trước Step 1 ở cả `BRIDGE_ONLY=0` & `BRIDGE_ONLY=1`, tương thích `set -euo pipefail` không dùng mảng rỗng).
  3. *(Ngoài trần `PROD_DIFF`)* `tests/test_v6_u8_smolvla_force_rtc_r3.py` (`+335/-2` dòng): Red-Green regression suite `test_v6_u8_debt01_bfloat16_ood_calib_processors_and_env_audit` cùng mở rộng `test_r3_bash_syntax_lf_and_preflight_negative_positive_v6_u8` (`0` xóa/nới assertion cũ).

---

## 2. Dual Independent Read-Only Review (`R2`, `AGENTS.md` #12)

- **Round 1:**
  - `brand-spec-reviewer` (`d829a493`): `VERDICT: READY` (`0 BLOCKER / 0 MAJOR / 3 MINOR`).
  - `brand-code-reviewer` (`7b9ec5bf`): `VERDICT: NOT_READY` (`0 BLOCKER / 3 MAJOR / 3 MINOR` — `MAJOR-1` `_tensor_to_np` & `force_head_state_dict` type guard; `MAJOR-2` transitive `ImportError` & `LazyModule` `RuntimeError` wrapping `num2words`; `MAJOR-3` regex `GNU Library General Public License` / `GNU Lesser GPL` / `\b` / `v.` / permissive `"commercial and non-commercial"`).
- **Round 2 (sau khi đóng dứt điểm 100% `MAJOR-1..3` & toàn bộ `MINOR` từ cả 2 reviewer, giữ `PROD_DIFF = 123 <= 150`):**
  - `brand-spec-reviewer` (`d829a493`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 0 MINOR`**).
  - `brand-code-reviewer` (`7b9ec5bf`): **`VERDICT: READY`** (**`0 BLOCKER / 0 MAJOR / 0 MINOR`**).

---

## 3. Bằng Chứng Kiểm Chứng Sau Lần Sửa Cuối

- **Full Worktree Pytest (`pytest -q ... v6-u8-debt01-wt/tests`):** **`56 passed, 0 skipped, 0 failed` (`353.40 s`, `WT_R2_FULL_PYTEST_RC=0`, `LEAKED_DAEMONS=0`)**.
- **Strict Local Gate (`./scripts/gate_local.sh --strict`, Git Bash Windows/MSVC Release):** **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.15 s]`, `repo-core-kernel: 42/42 [22.64 s]`, `repo-hardware: 8/8 [3.37 s]`, `GATE_LOCAL_R2_RC=0`). *(Ghi nhận trung thực: 2 lần chạy sớm hơn gặp nhiễu tải CPU non-RT từ tiến trình `cl.exe` ngoài workspace trên Windows; lần chạy trên host yên tĩnh PASS 100% không nới bất kỳ ngưỡng nào.)*
- **LF & Bash Hygiene (`ded2ee36`):** `bash -n training/run_v6_u8_gpu.sh` **`BASH_N_POSTCOMMIT_OK`**; `training/run_v6_u8_gpu.sh` & `training/requirements-gpu.txt` đều `disk_cr=False blob_cr=False`; `training/smolvla_force_adapter.py` `blob_cr=False`.
- **Trạng thái repo:** Worktree `v6-u8-debt01-wt` `dirty = 0` (`HEAD = ded2ee36`); `9/9` root code repos `dirty = 0` (`repo-perception-ai main` giữ nguyên `9b538cac`); `0` merge `main`; `0` push remote; giữ nguyên **`PENDING_LINUX_HW`**.

---

## 4. Hợp Nhất `--no-ff` Root & Bước Tiếp Theo (2026-12-09)

- **Merge `--no-ff` tại root:** `repo-perception-ai main` @ **`ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`** (parents `9b538cacf4e4aab64533d4c95678050738eb7a0e` + `ded2ee369a492210c4f691aabd11876a76d20f6b`, `3 files changed, 441 insertions(+), 19 deletions(-)`, `dirty = 0`, `disk_cr=False blob_cr=False` trên `run_v6_u8_gpu.sh`/`run_v6_u7b_gpu.sh`/`requirements-gpu.txt`, `BASH_N_ROOT_OK`, `0` xóa file, `0` push remote).
- **Xác minh hậu hợp nhất trực tiếp trên root (`ac0dc88b`):**
  - `pytest -q --basetemp=%TEMP%\grc_v6_u8_debt01_root_pytest_20261209_170958 repo-perception-ai/tests`: **`56 passed, 0 skipped, 0 failed` (`353.67 s`, `ROOT_56_PYTEST_RC=0`, `LEAKED_DAEMONS=0`)**.
  - `./scripts/gate_local.sh --strict` (Git Bash Windows/MSVC Release, mức ưu tiên `High` sau 1 lần đột biến tải nền Windows): **`LOCAL_GATE: PASS (Windows results do not certify Linux RT/coverage)`** (`Protected checksums: 9/9 PASS`, `repo-contracts: 4/4 [0.31 s]`, `repo-core-kernel: 42/42 [25.25 s]`, `repo-hardware: 8/8 [5.30 s]`, `GATE_LOCAL_ROOT_HIGH_RC=0`).
- **Bước tiếp theo:**
  1. **Chạy thực nghiệm Wave 3 Cloud Linux GPU (`V6-U7B` DP3 MIT + `V6-U8` SmolVLA 450M Force + RTC)** theo [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md) trên Máy 2 (`1× RTX 4090 / A10G`) ↔ Máy 1 Windows (`repo-perception-ai main @ ac0dc88b`) và thu đủ bộ artifact gate JSON (kèm đo trực tiếp `SMOLVLA_PROBE` / `audit-env`) để chốt Wave 3 Stop/Go Gate.
  2. **Wave 4 (`V6-U9` `R3` — `BLOCKED_HW` / `PENDING_LINUX_HW`):** Mở khi có máy Linux `PREEMPT_RT` + phần cứng thật.
