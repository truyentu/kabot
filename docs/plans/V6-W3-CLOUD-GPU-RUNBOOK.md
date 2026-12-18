# Gói Chạy Thực Nghiệm Wave 3 Cloud Linux GPU (`V6-U7B` + `V6-U8`) & Đề Xuất Scope Fence `V6-U8-DEBT-01`

- **Trạng thái:** `READY_FOR_FULL_WAVE3_CLOUD_GPU_RUN` *(Toàn bộ Wave 1 + Wave 2 + Wave 3 [`V6-U1..V6-U8` `R3 Simulation Signed Off` + **`V6-U8-DEBT01` `R2` đóng `#1/#2/#4/#5`**] ĐÃ hợp nhất `--no-ff` sạch trọn vẹn tại root: **`repo-perception-ai main @ ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`**, xác minh `56/56` root pytest PASS `353.67 s` `0` skip `LEAKED_DAEMONS=0` & `gate_local.sh --strict` PASS `9/9`; **cả `V6-U7B` (`DP3 MIT`) lẫn `V6-U8` (`SmolVLA 450M Force + RTC`) ĐỀU SẴN SÀNG CHẠY NGAY trên Cloud Linux GPU**; giữ nguyên **`PENDING_LINUX_HW`**)*
- **Last updated:** 2026-12-09
- **Baseline Root đã hợp nhất (`9/9` root code repos `dirty = 0`):**
  - `repo-contracts` (`main` @ `6be4158c`, SDK `0.1.1`)
  - `repo-hardware` (`m1/simulator` @ `fb76110e`, SDK `0.1.1`)
  - `repo-core-kernel` (`m2/m2-03-geometric-jacobian` @ `23fb54ba`, SDK `0.13.0`)
  - `repo-controller-app` (`main` @ `a32aff36`)
  - `repo-perception-ai` (`main` @ **`ac0dc88b23df005ea6fbcb7d8e690e8b630b227a`** — gồm `V6-U7A` + `V6-U7B` + `V6-U8` `R3` + `V6-U8-DEBT01` `R2`)
- **Tài liệu nền:** [HYBRID-AI-V6-RND-MASTER-PLAN.md](HYBRID-AI-V6-RND-MASTER-PLAN.md), [V6-U7B.md](V6-U7B.md), [V6-U8.md](V6-U8.md), [V6-U8-checkpoint.md](V6-U8-checkpoint.md), [DEBT.md](../../DEBT.md), [ADR-011](../../repo-docs/decisions/ADR-011-hybrid-vla-rnd-bridge-and-flywheel-v3.md)

---

## 1. Kết Quả Rà Soát Sẵn Sàng Thực Nghiệm Wave 3 Cloud Linux GPU

| Hạng mục | Thành phần kiểm tra | Trạng thái sẵn sàng Cloud GPU | Phát hiện kỹ thuật quan trọng |
|---|---|---|---|
| **Bậc 1 (`V6-U7B`)** | [run_v6_u7b_gpu.sh](../../repo-perception-ai/training/run_v6_u7b_gpu.sh), [dp3_grc_adapter.py](../../repo-perception-ai/training/dp3_grc_adapter.py), [maniskill3_grc_pickplace.py](../../repo-perception-ai/sim/maniskill3_grc_pickplace.py) | **SẴN SÀNG CHẠY NGAY** | Ghim cứng `YanjieZe/3D-Diffusion-Policy` SHA `47385d9d6f5bde3f2ebdf2400ecb8261cc9e6b97` + kiểm `MIT License` + `0`-color XYZ (`use_pc_color=False`, `float32`) + stub `pytorch3d` khi không cài + Vulkan/PhysX `get_contacts()`. Cần kiểm tra NVIDIA Vulkan ICD trong container Cloud Linux trước khi chạy `--backend maniskill3`. |
| **Bậc 2 (`V6-U8`)** | [run_v6_u8_gpu.sh](../../repo-perception-ai/training/run_v6_u8_gpu.sh), [smolvla_force_adapter.py](../../repo-perception-ai/training/smolvla_force_adapter.py), [maniskill3_grc_contact_tasks.py](../../repo-perception-ai/sim/maniskill3_grc_contact_tasks.py), [vla_rtc_controller.py](../../repo-perception-ai/sim/vla_rtc_controller.py) | **SẴN SÀNG CHẠY NGAY** *(đã hợp nhất `V6-U8-DEBT01` @ `ac0dc88b`)* | Đã đóng trọn vẹn `V6-U8-DEBT-01` `#1/#2/#4/#5`: (1) `_tensor_to_np` ép `.float()` có chọn lọc (`bfloat16`/`float16`/`float8*`) tại đủ 6/6 điểm + `_is_finite_real_arr` fail-closed cho `force_head_state_dict`; (2) `ood_calib` non-dict/`None`/thiếu/hỏng fail-closed `ValueError`; (3) `_load_smolvla_processors` bỏ nuốt im exception, ưu tiên `AutoTokenizer` sạch `Apache-2.0` (`0` `num2words`), bắt cả `LazyModule` `RuntimeError`, và gắn sẵn bước `audit-env` ngay đầu `run_v6_u8_gpu.sh` (`GRC_ALLOW_LGPL_RD`). |
| **Cầu 2-Máy (`M1 ↔ M2`)** | [vla_lan_bridge.py](../../repo-perception-ai/sim/vla_lan_bridge.py), [robotcontroller_daemon_main.cpp](../../repo-controller-app/apps/robotcontroller_daemon_main.cpp), [robotperception_daemon_main.cpp](../../repo-perception-ai/apps/robotperception_daemon_main.cpp) | **SẴN SÀNG (CẦN LƯU Ý DISK PROBE > 90%)** | Cả `C:` (`96.5%` đã dùng) và `E:` (`97.7%` đã dùng) trên Máy 1 hiện đều `> 90%` -> `DefaultDiskSpaceProbe` sẽ kích hoạt **disk-shedding `D1`/`D2`** nếu chạy mô phỏng trực tiếp không có `--sim-pin-dir` (chứa `sim_disk_probe` = `1000000000000 500000000000`). Ngoài ra cần đặt `--max-runtime-ms 0` (hoặc `3600000`) thay vì `60000` của unit test và bật `START_HOMING` + `SET_OPERATION_MODE(AUTO)` trước khi Máy 2 gọi `ARM_VLA_STREAM`. |
| **Kỷ luật bản quyền (`Q7`)** | [requirements-gpu.txt](../../repo-perception-ai/training/requirements-gpu.txt), [model_evaluator.py#L425](../../repo-perception-ai/flywheel/model_evaluator.py#L425) | **SẠCH 100% (`0` `AGPL`/`CC BY-NC`/`LGPL` hiện tại)** | `_COMMERCIAL_CLEAN_LICENSES` chỉ cho phép `{MIT, Apache-2.0, BSD-2-Clause, BSD-3-Clause, GRC-Clean-Room}`. Upstream `lerobot[smolvla]` kéo `num2words>=0.5.14,<0.6.0` (`LGPL-2.1-only`) vì `transformers` `SmolVLMProcessor` dùng `num2words` cho timestamp video; ngược lại `lerobot>=0.4.0` `processor_smolvla.py` dùng `TokenizerProcessorStep` (`AutoTokenizer`) chỉ xử lý văn bản. Phải đo trực tiếp trên Cloud GPU xem `SmolVLAPolicy` + `AutoTokenizer` có chạy hoàn toàn **không cần `num2words`** hay không trước khi đưa ra bất kỳ quyết định cấp phép nào. |

---

## 2. Gói Vận Hành Thực Nghiệm Wave 3 Cloud Linux GPU (2 Máy: M1 Windows ↔ M2 Linux GPU)

> **Rào chắn an toàn bắt buộc:** Chỉ chạy với `robotcontroller_daemon.exe` mô phỏng trên Máy 1 (giữ nguyên **`PENDING_LINUX_HW`**, cấm nối phần cứng/servo thật trước Wave 4 `V6-U9`). Luôn chạy `SHADOW_CANARY` (`0` PUSH, D9-only) PASS trước khi bật `ACTIVE_LEAF_SKILL` (`GRC_ENABLE_ACTIVE_EVAL=1 GRC_OPERATOR_CONFIRMED=1`).

### Bước 1 — Chuẩn Bị Máy 1 (Windows/MSVC Release, root consolidated)

1. Xác nhận 2 binary root tồn tại (không cần rebuild nếu đã có từ `V6-U6C`/`W2`):
   - `repo-controller-app/build/Release/robotcontroller_daemon.exe`
   - `repo-perception-ai/build/Release/robotperception_daemon.exe`
2. Chuẩn bị thư mục phiên mô phỏng trên Máy 1 (ví dụ `C:\grc_w3_live_m1`, lưu ý tạo `sim_disk_probe` để tránh disk-shedding `> 90%` của ổ host trong chế độ mô phỏng):
   ```powershell
   $base = "C:\grc_w3_live_m1"
   New-Item -ItemType Directory -Force "$base\pkgs","$base\jobs","$base\tools","$base\ctrl_data","$base\perc_data","$base\pins" | Out-Null
   Copy-Item "e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\tests\fixtures\robot_package_e2_valid.yaml" "$base\pkgs\r6.yaml" -Force
   Set-Content -Path "$base\pins\sim_disk_probe" -Value "1000000000000 500000000000" -NoNewline
   ```
3. Mở **Terminal 1 (Perception Daemon — REP `5556`, `--max-runtime-ms 0`):**
   ```powershell
   e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-perception-ai\build\Release\robotperception_daemon.exe `
     --rep tcp://127.0.0.1:5556 `
     --data-dir C:\grc_w3_live_m1\perc_data `
     --ready-file C:\grc_w3_live_m1\perc_ready.json `
     --stop-file C:\grc_w3_live_m1\perc_stop `
     --max-runtime-ms 0
   ```
4. Mở **Terminal 2 (Controller Daemon — REP `5555`, PUB `5557`, `ROBOTCONTROLLER_PERCEPTION_REP=tcp://127.0.0.1:5556`):**
   *(Nếu dùng Tailscale trực tiếp thay SSH tunnel, đổi `127.0.0.1` thành `<M1_TAILSCALE_IP>` ở cả 2 daemon.)*
   ```powershell
   $env:ROBOTCONTROLLER_PERCEPTION_REP = "tcp://127.0.0.1:5556"
   e:\DEV_CONTEXT_PROJECTs\generic_robot_control\repo-controller-app\build\Release\robotcontroller_daemon.exe `
     --rep tcp://127.0.0.1:5555 `
     --pub tcp://127.0.0.1:5557 `
     --packages-dir C:\grc_w3_live_m1\pkgs `
     --jobs-dir C:\grc_w3_live_m1\jobs `
     --tools-dir C:\grc_w3_live_m1\tools `
     --data-root C:\grc_w3_live_m1\ctrl_data `
     --session-id cloud_w3_m1_session_01 `
     --operator-id op_w3_cloud `
     --initial-model r6 `
     --ready-file C:\grc_w3_live_m1\ctrl_ready.json `
     --stop-file C:\grc_w3_live_m1\ctrl_stop `
     --sim-pin-dir C:\grc_w3_live_m1\pins `
     --d1-decimation-stride 1 `
     --cycle-sleep-us 1000 `
     --max-runtime-ms 0
   ```
5. Mở **Terminal 3 — Home robot & chuyển sang `AUTO` (bắt buộc trước khi Máy 2 `ARM_VLA_STREAM`):**
   ```powershell
   python -c "import json,time,zmq; ctx=zmq.Context(); s=ctx.socket(zmq.REQ); s.setsockopt(zmq.RCVTIMEO,5000); s.connect('tcp://127.0.0.1:5555'); call=lambda t,p={}: (s.send_string(json.dumps({'schema_version':'ipc/1.0','type':t,'correlation_id':f'm1-{t}','ts_ms':int(time.monotonic()*1000),'payload':p})), json.loads(s.recv_string()))[1]; print(call('START_HOMING')); time.sleep(0.5); [time.sleep(0.05) for _ in range(100) if not call('GET_STATUS')['payload'].get('is_homed')]; print(call('SET_OPERATION_MODE',{'mode':'AUTO'})); print(call('GET_STATUS')['payload'])"
   ```

### Bước 2 — Chuẩn Bị Máy 2 (Cloud Linux GPU: `1× RTX 4090 / A10G`, Ubuntu 22.04/24.04)

1. **Đồng bộ mã sạch từ root consolidated (chỉ cần 2 thư mục tối thiểu, không mang weight/vendor):**
   - `repo-perception-ai/` (`main` @ `9b538cac` — hoặc bản sau khi đóng `V6-U8-DEBT-01`)
   - `repo-controller-app/tests/fixtures/robot_package_e2_valid.yaml` (và `robot_package_7r_valid.yaml` nếu thử 7R)
2. **Preflight OS / GPU / Vulkan Headless (chạy 1 lần khi tạo instance Cloud GPU):**
   ```bash
   nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
   # SAPIEN 3 / ManiSkill3 headless cần libvulkan1 + NVIDIA Vulkan ICD
   which vulkaninfo >/dev/null && vulkaninfo --summary | head -n 30 || echo "WARN: install libvulkan1 vulkan-tools & verify /usr/share/vulkan/icd.d/nvidia_icd.json"
   ls -la /usr/share/vulkan/icd.d/ /etc/vulkan/icd.d/ 2>/dev/null || true
   ```
   *(Nếu container Docker thiếu Vulkan ICD, cài `apt-get update && apt-get install -y libvulkan1 vulkan-tools libgl1 libegl1` và kiểm tra file `nvidia_icd.json` trỏ đúng `libGLX_nvidia.so.0`.)*
3. **Preflight License & `SmolVLA` Probe (chạy sau khi tạo venv từ `requirements-gpu.txt`, KHÔNG cài `num2words` trước):**
   ```bash
   python - <<'PY'
   import importlib.metadata as md, torch, sapien, mani_skill
   print("CUDA:", torch.cuda.is_available(), torch.cuda.get_device_name(0) if torch.cuda.is_available() else "NONE")
   sc = sapien.Scene(); sc.add_camera("c", 64, 64, 1.0, 0.05, 4.0); sc.update_render(); print("SAPIEN_VULKAN_OK")
   bad = []
   for dist in md.distributions():
       lic = (dist.metadata.get("License-Expression") or dist.metadata.get("License") or "").lower()
       if any(k in lic for k in ("agpl", "non-commercial", "cc-by-nc", "gpl")):
           bad.append((dist.metadata["Name"], lic[:80]))
   print("LICENSE_FLAGS:", bad)
   try:
       from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
       from lerobot.policies.factory import make_pre_post_processors
       m = SmolVLAPolicy.from_pretrained("lerobot/smolvla_base")
       pre, post = make_pre_post_processors(m.config, pretrained_path="lerobot/smolvla_base")
       print("SMOLVLA_NO_NUM2WORDS_OK dtype=", next(m.parameters()).dtype, "pre=", type(pre).__name__)
   except Exception as exc:
       print("SMOLVLA_PROBE_ERR:", type(exc).__name__, exc)
   PY
   ```
   - **Quy tắc đọc kết quả probe `num2words`:**
     - Nếu in `SMOLVLA_NO_NUM2WORDS_OK` -> `0` phụ thuộc `LGPL-2.1`, giữ nguyên `100%` Commercial-Clean.
     - Nếu lỗi `ImportError: Package num2words is required to run SmolVLM processor` -> ghi log nguyên văn, KHÔNG tự thêm `LGPL-2.1` vào `_COMMERCIAL_CLEAN_LICENSES`, dùng kết quả này làm đầu vào chốt nhánh (A: `AutoTokenizer` clean-room vs B: tách rõ `num2words` ở môi trường R&D ngoài gói release) trong `V6-U8-DEBT-01`.

### Bước 3 — Mở Kênh Mạng Máy 2 ↔ Máy 1 (Chọn 1 trong 2)

- **Phương án 1 — SSH Local Port Forwarding (từ Máy 2 về Máy 1):**
  ```bash
  ssh -N -L 15555:127.0.0.1:5555 -L 15556:127.0.0.1:5556 \
         -L 15560:127.0.0.1:5560 -L 15561:127.0.0.1:5561 <user>@<MACHINE1_IP>
  ```
- **Phương án 2 — Tailscale LAN trực tiếp:** mở daemon Máy 1 trên `<M1_TAILSCALE_IP>` (`5555`/`5556`) và đặt `GRC_TUNNEL_HOST="<M1_TAILSCALE_IP>"`.

### Bước 4 — Chạy Thực Nghiệm Bậc 1 (`V6-U7B` — `DP3 MIT` trên `ManiSkill3`)

```bash
export GRC_V6_U7B_WORK_DIR="$HOME/grc_v6_u7b_run"
export GRC_SIM_BACKEND="maniskill3"
export GRC_ORACLE_DEMOS="30"
export GRC_DP3_BACKEND="dp3-mit-torch"
export GRC_DP3_EPOCHS="120"
export GRC_EVAL_EPISODES="10"
export GRC_RUN_TAG="rtx4090_u7b_run01"

# 4.1 Offline: Clean-room URDF -> 30 demos ManiSkill3 -> LeRobot v3.0 -> DP3 MIT @ 47385d9d -> Digital Twin Gate (holdout seed=1042)
bash repo-perception-ai/training/run_v6_u7b_gpu.sh

# 4.2 Live SHADOW_CANARY (0 PUSH, chỉ D9 Energy Score; ví dụ SSH tunnel):
export GRC_EVAL_BRIDGE_ONLY="1"
export GRC_CTRL_REP="tcp://127.0.0.1:15555"
export GRC_PERC_REP="tcp://127.0.0.1:15556"
export GRC_VLA_PUB_BIND="tcp://127.0.0.1:5560"
export GRC_VLA_PULL_BIND="tcp://127.0.0.1:5561"
export GRC_VLA_PUB_OVERRIDE="tcp://127.0.0.1:15560"
export GRC_VLA_PULL_OVERRIDE="tcp://127.0.0.1:15561"
export GRC_SESSION_ID="cloud_u7b_shadow_01"
bash repo-perception-ai/training/run_v6_u7b_gpu.sh

# 4.3 Live ACTIVE_LEAF_SKILL (chỉ sau khi 4.2 SHADOW_CANARY PASS & operator xác nhận):
export GRC_ENABLE_ACTIVE_EVAL="1"
export GRC_OPERATOR_CONFIRMED="1"
export GRC_SESSION_ID="cloud_u7b_active_01"
bash repo-perception-ai/training/run_v6_u7b_gpu.sh
```

### Bước 5 — Chạy Thực Nghiệm Bậc 2 (`V6-U8` — `SmolVLA 450M + Force Clean-Room + RTC`)

*(Khuyến nghị chạy **sau khi** đóng Unit `V6-U8-DEBT01-SMOLVLA-GPU-HARDENING` ở §3 bên dưới để tránh lỗi `bfloat16` `.numpy()` và có kiểm toán `num2words`/processor minh bạch.)*

```bash
export GRC_V6_U8_WORK_DIR="$HOME/grc_v6_u8_run"
export GRC_CONTACT_TASK="surface_wiping"      # chạy tiếp lượt 2 với "peg_in_hole"
export GRC_SIM_BACKEND="maniskill3"
export GRC_ORACLE_DEMOS="20"
export GRC_SMOLVLA_BACKEND="smolvla-lerobot-torch"
export GRC_SMOLVLA_EPOCHS="40"
export GRC_EVAL_EPISODES="10"
export GRC_RUN_TAG="rtx4090_u8_run01"

# 5.1 Offline: 20 Contact demos (100 Hz F/T) -> LeRobot v3.0 -> SmolVLA 450M + Post-VLM Force-VIB -> RTC 40-150 ms Gate (seed=1042)
bash repo-perception-ai/training/run_v6_u8_gpu.sh

# 5.2 Live SHADOW_CANARY (0 PUSH, D9 Energy Score 0-ULP):
export GRC_EVAL_BRIDGE_ONLY="1"
export GRC_CTRL_REP="tcp://127.0.0.1:15555"
export GRC_PERC_REP="tcp://127.0.0.1:15556"
export GRC_VLA_PUB_BIND="tcp://127.0.0.1:5560"
export GRC_VLA_PULL_BIND="tcp://127.0.0.1:5561"
export GRC_VLA_PUB_OVERRIDE="tcp://127.0.0.1:15560"
export GRC_VLA_PULL_OVERRIDE="tcp://127.0.0.1:15561"
export GRC_SESSION_ID="cloud_u8_shadow_01"
bash repo-perception-ai/training/run_v6_u8_gpu.sh

# 5.3 Live ACTIVE_LEAF_SKILL VLA_COORD_HYBRID_COMPLIANCE (BRANCH_5A & BRANCH_5B + HARD_STEEL):
export GRC_VLA_BRANCH="BRANCH_5A"             # thử tiếp "BRANCH_5B"
export GRC_ENABLE_ACTIVE_EVAL="1"
export GRC_OPERATOR_CONFIRMED="1"
export GRC_SESSION_ID="cloud_u8_active_01"
bash repo-perception-ai/training/run_v6_u8_gpu.sh
```

### Bước 6 — Bộ Artifact Bằng Chứng Cần Thu Về Từ Cloud Linux GPU (Đóng Wave 3 Stop/Go Gate)

1. `lerobot_dataset_gate.json` (`dataset_gate_passed: true`) cho cả `PickPlace` (`V6-U7B`), `SurfaceWiping` & `PegInHole` (`V6-U8`).
2. `digital_twin_policy_gate.json` (`digital_twin_gate_passed: true`, `success_rate >= 0.80`, `total_safety_rejects == 0`, `fk_parity_max_err_m <= 1e-4`, `commercial_license_clean: true`) trên holdout `seed=1042` với `--backend maniskill3` thật.
3. Log JSON từ `eval-bridge` cho cả `SHADOW_CANARY` (`pushed_chunks_ctrl == 0`, `blocked_shadow_writes == 0`, `q_delta_max_rad == 0.0`, `shadow_d9_submitted == cycles`) lẫn `ACTIVE_LEAF_SKILL` (`reject_ticks == 0`, `contact_overload_latched == false`, `runner_state == "IDLE"`, và test tiêm `--drop-after-cycle 3` xác nhận `LEASE_EXPIRED` -> `STOP 2 + HOLD`).
4. Kết quả `SMOLVLA_PROBE` + `pip freeze` + bản quét SPDX license của venv Máy 2 (`0` `AGPL`/`CC BY-NC`, ghi rõ kết quả kiểm toán `num2words` `LGPL-2.1`).

---

## 3. Đề Xuất Scope Fence Xử Lý `V6-U8-DEBT-01` (`AGENTS.md` #10 — Chờ Phê Duyệt Ở New Thread)

| Mục (`AGENTS.md` #10) | Nội dung đề xuất cho Unit hardening `V6-U8-DEBT-01` *(CHƯA sửa code trong phiên này)* |
|---|---|
| **Task ID** | **`V6-U8-DEBT01-SMOLVLA-GPU-HARDENING`** |
| **Risk Tier** | **`R2`** *(khuyến nghị — chỉ harden chuyển đổi dtype `bfloat16`, fail-closed giải mã `ood_calib`, và kiểm toán processor/license trên non-RT Python adapter + script GPU; **0** đổi luật RTC 6 bản vá, **0** đổi SafetyShield/RT C++, **0** đổi contact physics; vẫn bắt buộc full `55/55` `R3` pytest + `./scripts/gate_local.sh --strict` + Dual Read-Only Review `2/2 READY` trước local commit; nếu chủ dự án muốn xếp `R3` để ký duyệt lại sau commit cũng hoàn toàn khả thi)* |
| **Goal** | Đóng dứt điểm các hạng mục kỹ thuật & bản quyền chặn chạy thực nghiệm `SmolVLA 450M` thật trên Cloud Linux GPU trong `V6-U8-DEBT-01`: <br>(1) **Vá `bfloat16` `.float()` (`#1`):** tạo helper `_tensor_to_np(x)` gọi `x.detach().float().cpu().numpy()` và áp dụng thống nhất tại đủ 6 điểm tensor->NumPy trong `training/smolvla_force_adapter.py` (`_smolvla_base_predict`, `predict_hybrid_chunks`, `_fv_ng`, `_torch_vjp`, `train_smolvla_force_policy`, `load_smolvla_force_policy`), kèm kiểm chứng dtype tương thích khi `SmolVLAPolicy` có trọng số `bfloat16`; <br>(2) **Vá `ood_calib` non-dict fail-closed (`#2`):** khi `"ood_calib" in m` mà không phải `dict` (kể cả `None`, `str`, `int`, `list`), ném `ValueError("corrupt_smolvla_checkpoint_tensors")` thay vì lặng lẽ hạ `cal = None`; <br>(3) **Kiểm toán `num2words` (`LGPL-2.1`) & `_load_smolvla_processors` (`#4`):** bỏ hành vi nuốt im `except Exception: return None, None` ở `_load_smolvla_processors` — tách rõ nhánh `AutoTokenizer.from_pretrained(cfg.vlm_model_name)` sạch `Apache-2.0` (`0` `num2words`) hoặc báo lỗi minh bạch khi `SmolVLMProcessor` đòi `num2words`, bổ sung lệnh kiểm toán môi trường/SPDX fail-closed (chặn `AGPL`/`CC BY-NC`, cảnh báo/kiểm soát tường minh mọi gói `LGPL-2.1` như `num2words`) vào `training/smolvla_force_adapter.py` & preflight `training/run_v6_u8_gpu.sh`. |
| **Nhánh / Worktree đích** | Worktree mới `debug_output/HYBRID-AI-V6-RND/v6-u8-debt01-wt`, nhánh `v6/u8-debt01-smolvla-gpu-hardening` tách từ `repo-perception-ai main @ 9b538cac` (`0` sửa trực tiếp `main`). |
| **Files Allowed** | Chỉ trong `repo-perception-ai` (mục tiêu `PROD_DIFF <= 150` dòng `<< 800`): <br>- `training/smolvla_force_adapter.py` <br>- `training/run_v6_u8_gpu.sh` <br>- `training/requirements-gpu.txt` *(chỉ nếu cần ghi chú/ghim phụ thuộc sạch `Apache-2.0`/`MIT`/`BSD`; **KHÔNG** tự thêm `num2words` `LGPL-2.1` khi chưa có quyết định tường minh)* <br>- `tests/test_v6_u8_smolvla_force_rtc_r3.py` *(bổ sung regression tests cho `bfloat16` mock tensor, `ood_calib` non-dict/`None` fail-closed, `_load_smolvla_processors` `AutoTokenizer` fallback & `num2words` `ImportError` handling, và license env auditor)* <br>- Checkpoint & state docs: `docs/plans/V6-U8-DEBT01-checkpoint.md`, `CURRENT_STATE.md`, `DEBT.md`, `docs/plans/V6-W3-CLOUD-GPU-RUNBOOK.md`. |
| **Scope OUT** | - **Giữ tách `V6-U8-DEBT-01 #3` (refactor trải dòng `smolvla_force_adapter.py` & `maniskill3_grc_contact_tasks.py`)** sang unit refactor thuần riêng theo `AGENTS.md` #4 (`Feature/Hardening` tách biệt `Refactor`). <br>- `0` sửa `sim/vla_rtc_controller.py`, `sim/maniskill3_grc_contact_tasks.py`, `sim/vla_lan_bridge.py`, `flywheel/lerobot_converter.py`, `flywheel/model_evaluator.py` (không nới `_COMMERCIAL_CLEAN_LICENSES`). <br>- `0` sửa 8 sibling code repo còn lại (`repo-contracts`, `repo-hardware`, `repo-core-kernel`, `repo-controller-app`, 4 repo HMI), `0` sửa 9 file niêm phong / `ADR-001..011`. <br>- `0` xóa file/worktree, `0` merge `main`, `0` push remote, giữ **`PENDING_LINUX_HW`**. |
| **Risks** | (1) Mock `_FT` trong `test_v6_u8_smolvla_force_rtc_r3.py` cần giả lập đúng `bfloat16` (ném `TypeError` nếu gọi `.numpy()` trước `.float()`) để test hồi quy thật sự bắt được lỗi `bfloat16` (Red-Green TDD); (2) Nếu `SmolVLAPolicy.from_pretrained("lerobot/smolvla_base")` trên `lerobot>=0.4.0` nội bộ tự gọi `AutoProcessor` đòi `num2words`, giải pháp thuần `AutoTokenizer` ở `_load_smolvla_processors` chỉ giải quyết phần preprocessor -> bắt buộc chạy bước probe §2 Bước 2 trên Cloud GPU để chốt dứt điểm; (3) Tuyệt đối không phá vỡ test mock cũ khi `lerobot.policies.factory` không có trong `sys.modules`. |
| **Done Criteria** | 1. `PROD_DIFF <= 150` dòng (`<< 800`) chỉ trong `repo-perception-ai`; `0` CRLF đĩa & blob; `bash -n` PASS. <br>2. Regression tests mới chứng minh: (a) tensor `bfloat16` giả lập thất bại nếu thiếu `.float()` và PASS ở đủ 6 điểm sau vá; (b) `ood_calib` là `"bad"`/`None`/`123`/`[]` đều fail-closed `ValueError("corrupt_smolvla_checkpoint_tensors")`; (c) `_load_smolvla_processors` xử lý rõ ràng `AutoTokenizer` & báo lỗi tường minh thay vì nuốt im `ImportError` `num2words`; (d) license env auditor chặn `AGPL`/`CC BY-NC` và gắn cờ `LGPL-2.1` (`num2words`). <br>3. Toàn bộ worktree `pytest` đạt **100% PASS (`>= 55/55`, `0` skip, `LEAKED_DAEMONS=0`)**. <br>4. `./scripts/gate_local.sh --strict` PASS (`9/9` checksums, `4/4 + 42/42 + 8/8` CTest); `9/9` root code repos `dirty = 0`. <br>5. Dual Read-Only Subagent Review (`brand-spec-reviewer` & `brand-code-reviewer`) đạt **`2/2 VERDICT: READY`** (`0 BLOCKER / 0 MAJOR`) sau lần sửa cuối. |
| **Quyền Local Commit** | **CHƯA CẤP** — đề xuất xin cấp quyền tạo **1 local commit sạch trên nhánh worktree `v6/u8-debt01-smolvla-gpu-hardening`** sau khi đạt đủ Done Criteria (`0` merge `main`, `0` push remote). |
