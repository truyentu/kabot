# Checkpoint: E6-U2-PER-MODEL-REGISTRY

- **Trạng thái:** COMPLETED_ON_BRANCH (`R2` — giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-perception-ai` tại `debug_output/E6-DATA-FLYWHEEL-B10-V4/u2-per-registry-wt/repo-perception-ai`
- **Branch / Commit:** `e6/per-model-registry` @ `363d97ac6b4613a950891e19cb36fa5f0587ad8c` (parent `f42a32f0d7ed98f4956cedd37505ea6388d5fd8f`, `dirty = 0`)

## Phạm vi & Diff (`6` files theo ngoại lệ hẹp đã duyệt, `+660 / -6 = 666 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotperception/contracts/PerceptionContracts.hpp` (`85 < 100` dòng): thêm schema `model-registry/0.1` cùng trường `model_sha256` & `rollout_lane` trên `SeamProposal` (giữ nguyên tương thích ngược `seam-proposal/0.1` và khóa `"model"` trong `ai-d9/0.1` `DATA_MODEL.md §4.6`).
2. `include/robotperception/policy/ModelRegistry.hpp` (`73 < 100` dòng): khai báo `RegistryStatus`, `ModelCard`, `ComputeSha256Hex`, `ComputeModelManifestSha256`, `ValidateModelCardBounds`, và lớp `ModelRegistry` (`M-PER` / `F068`, `F075`).
3. `src/policy/ModelRegistry.cpp` (`320` dòng): cài đặt SHA-256 chuẩn FIPS 180-4 thuần C++17 (`0` thư viện crypto ngoài), định dạng băm độc lập locale (`std::locale::classic()`), lưu staged append-only `model_registry_rev_NNNNNN.json` (`*.tmp -> rename`, bỏ qua `.tmp` mồ côi, `0` xóa file) kèm mã toàn vẹn cấp revision `"registry_sha256"`, khóa fail-closed `HASH_MISMATCH` & `UNVALIDATED_MODEL` trên `RegisterCanary`/`PromoteCanary`/`LoadOrInitDefault`/`RollbackToPrevious`, xử lý lỗi `is_regular_file(ec)` fail-closed `IO_ERROR`, và dọn canary trùng khi rollback.
4. `include/robotperception/policy/PerceptionDaemonHost.hpp` (`54 < 100` dòng) & `src/policy/PerceptionDaemonHost.cpp` (`293` dòng): bổ sung `registry_dir` cuối `PerceptionDaemonConfig` (giữ tương thích aggregate init), mở 4 RPC `perception-ipc/0.1` (`GET_MODEL_REGISTRY`, `REGISTER_CANARY_MODEL`, `PROMOTE_CANARY_MODEL`, `ROLLBACK_MODEL`), truyền `card.params` vào `ExtractPlanarFilletSeam`, giữ bất biến `review_status == "proposal"`, đóng dấu `model_sha256` & `rollout_lane` vào `SeamProposal` JSON reply và `D9` `ai_predictions.jsonl`, và fail-closed `LOG_ERROR` khi khởi động gặp registry bị tamper.
5. `tests/test_model_registry_rollout.cpp` (`185` dòng): kiểm thử NIST SHA-256 1-block & 2-block (56 B), bỏ qua `.tmp` mồ côi, biên vật lý (`0.01`, `NaN`), sai `validation_report_sha256`, vượt ngưỡng RMS/intervention, `ALREADY_EXISTS`, tamper `params` & metadata trên đĩa, khởi động daemon fail-closed `LOG_ERROR`, `use_canary` `NOT_FOUND`, và trọn luồng canary -> promote -> rollback + `SCAN_EXTRACT_SEAM` + D9 audit trên cả in-process lẫn subprocess thật `robotperception_daemon.exe`.

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E6-DATA-FLYWHEEL-B10-V4/u2_tdd_red.log`), clean rebuild `/W4 /WX` (`u2_clean_build.log`), `3/3` CTest PASS (`u2_ctest.log`, `0.81 s`), `0` core/hardware leaks (`u2_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u2_gate_strict.log`).
- Dual Read-Only Review (Round 2 sau khi đóng toàn bộ góp ý Round 1 và re-verify): `brand-spec-reviewer` (`93633ebc-377f-4ce6-8c88-8f5f8230d717`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`) & `brand-code-reviewer` (`b86be662-bd45-430e-bced-f8a1bb60ee0e`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`).
