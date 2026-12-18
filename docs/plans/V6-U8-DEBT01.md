# Kế Hoạch Triển Khai Unit `V6-U8-DEBT01-SMOLVLA-GPU-HARDENING` (`R2`)

- **Trạng thái:** `CONSOLIDATED_ON_MAIN` *(Đã hợp nhất `--no-ff` `ded2ee36` -> **`repo-perception-ai main @ ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`**; xác minh trực tiếp trên root **`56/56` pytest PASS [`353.67 s`, `0` skip, `LEAKED_DAEMONS=0`]** + `./scripts/gate_local.sh --strict` PASS [`9/9` checksums, `4/4 + 42/42 + 8/8` CTest]; `9/9` root code repos `dirty = 0`; `0` xóa file, `0` push remote; giữ nguyên `PENDING_LINUX_HW`. Xem [V6-U8-DEBT01-checkpoint.md](V6-U8-DEBT01-checkpoint.md).)*
- **Last updated:** 2026-12-09
- **Risk Tier:** `R2` (`AGENTS.md` #11–#14 — non-RT Python adapter & Cloud GPU preflight hardening; `0` thay đổi luật RTC / SafetyShield / contact physics; bắt buộc Red-Green TDD, `>= 55/55` worktree pytest `0` skip `LEAKED_DAEMONS=0`, `bash -n` & thuần LF, `./scripts/gate_local.sh --strict` PASS `9/9`, và Dual Independent Read-Only Review `2/2 READY` trước local commit)
- **Tài liệu nền:** [V6-W3-CLOUD-GPU-RUNBOOK.md](V6-W3-CLOUD-GPU-RUNBOOK.md), [V6-U8-checkpoint.md](V6-U8-checkpoint.md), [DEBT.md](../../DEBT.md), [AGENTS.md](../../AGENTS.md)

---

## 1. Phạm Vi & Ngân Sách Diff (`PROD_DIFF <= 150` dòng chỉ trong `repo-perception-ai`)

- **Worktree / Nhánh:** `debug_output/HYBRID-AI-V6-RND/v6-u8-debt01-wt`, nhánh `v6/u8-debt01-smolvla-gpu-hardening` từ `9b538cacf4e4aab64533d4c95678050738eb7a0e`.
- **Files Allowed:**
  1. `training/smolvla_force_adapter.py`:
     - Thêm helper `_tensor_to_np(x)` gọi `.detach().float().cpu().numpy()` (bảo toàn `torch.float64`, xử lý an toàn `bfloat16`/`float16`/`float32`) và áp dụng tại đủ **6 vị trí** tensor→NumPy (`_smolvla_base_predict`, `predict_hybrid_chunks`, `_fv_ng`, `_torch_vjp`, `train_smolvla_force_policy`, `load_smolvla_force_policy`).
     - Siết fail-closed `ood_calib` tại `load_smolvla_force_policy`: nếu `m.get("ood_calib")` không phải `dict` (kể cả `None`, `str`, `int`, `list`, `bool`, hoặc bị xóa khỏi `meta`), ném `ValueError("corrupt_smolvla_checkpoint_tensors")`.
     - Loại bỏ `except Exception: return None, None` nuốt im lỗi ở `_load_smolvla_processors`:
       - Nếu `lerobot.policies.factory.make_pre_post_processors` sẵn có mà lỗi `ImportError` do `num2words`, thử chuyển rõ sang `transformers.AutoTokenizer.from_pretrained(cfg.vlm_model_name)` (`Apache-2.0`, `0` `num2words`); nếu vẫn thất bại -> ném rõ `ImportError("smolvla_num2words_lgpl21_required:...")`.
       - Mọi lỗi runtime khác từ `make_pre_post_processors` được truyền ra (không nuốt im).
       - Khi `SmolVLAPolicy.from_pretrained` gặp `ImportError` do `num2words`, ném rõ `ImportError("smolvla_num2words_lgpl21_required:...")`.
       - Khi `lerobot.policies.factory` chưa tồn tại (ví dụ mock đơn giản không khai báo `vlm_model_name`), giữ tương thích `(None, None)`; nếu có `vlm_model_name` thì dùng `AutoTokenizer` sạch `Apache-2.0`.
     - Thêm `audit_smolvla_runtime_env(installed_packages=None, *, allow_lgpl_rd=False)` và lệnh CLI `audit-env [--allow-lgpl-rd]`: quét `License-Expression`, `License` và `Classifier` (cộng quy tắc tên gói `num2words`), luôn chặn tuyệt đối `AGPL`/`GPL` mạnh/`CC-BY-NC`/`non-commercial`, gắn cờ tường minh mọi gói `LGPL` (`num2words`, `commercial_clean=False`) và fail-closed trừ khi người dùng bật tường minh `--allow-lgpl-rd`.
  2. `training/run_v6_u8_gpu.sh`: thêm cờ `GRC_ALLOW_LGPL_RD` (`0|1`, fail-closed nếu sai) và gọi bước preflight `python -m training.smolvla_force_adapter audit-env` ngay sau kích hoạt venv (cả `BRIDGE_ONLY=0` lẫn `BRIDGE_ONLY=1`); giữ thuần LF (`0` CRLF).
  3. `training/requirements-gpu.txt`: giữ sạch `0` `num2words` (`LGPL-2.1`), chỉ chỉnh nếu cần chú thích rõ ràng (`0` thêm dependency copyleft).
  4. `tests/test_v6_u8_smolvla_force_rtc_r3.py` *(ngoài trần `PROD_DIFF`)*: bổ sung regression tests Red-Green TDD cho cả 3 mục tiêu.
  5. Checkpoint & state docs sau commit: `docs/plans/V6-U8-DEBT01-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`, `docs/plans/V6-W3-CLOUD-GPU-RUNBOOK.md`.
- **Scope OUT:** Giữ tách `V6-U8-DEBT-01 #3` (refactor trải dòng) sang unit riêng; `0` sửa `sim/*`, `flywheel/*`, 8 sibling repos, 9 file niêm phong, `ADR-001..011`; `0` xóa file; `0` merge `main`; `0` push remote; giữ **`PENDING_LINUX_HW`**.

---

## 2. Quy Trình Thực Thi & Done Criteria

1. **Red-Green TDD:** Viết regression tests thất bại trước trên worktree sạch (`bfloat16` giả lập văng `TypeError`, `ood_calib` non-dict/`None`/thiếu không báo lỗi, `_load_smolvla_processors` nuốt lỗi / thiếu `AutoTokenizer` / thiếu `audit-env`), xác nhận RED đúng lý do.
2. **Triển khai gọn (`PROD_DIFF <= 150` dòng):** Sửa `training/smolvla_force_adapter.py` và `training/run_v6_u8_gpu.sh`, xác nhận GREEN toàn bộ test mới & cũ.
3. **Kiểm chứng bắt buộc:** Full worktree `pytest` (`>= 55/55`, `0` skip, `LEAKED_DAEMONS=0`), `bash -n` & thuần LF (đĩa + blob), `PROD_DIFF <= 150`, `./scripts/gate_local.sh --strict` PASS (`9/9` checksums).
4. **Dual Independent Read-Only Review (`R2`):** Gọi `brand-spec-reviewer` và `brand-code-reviewer` đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`); nếu có sửa phải re-verify 100%.
5. **Local Commit & Checkpoint:** Tạo 1 local commit sạch trên nhánh `v6/u8-debt01-smolvla-gpu-hardening` (stage đích danh, `git diff --cached --check` sạch, `9/9` root code repos `dirty = 0`) và xuất bản checkpoint.
