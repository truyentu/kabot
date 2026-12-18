# Checkpoint: E6-U1-APP-D1-DISK-GUARD

- **Trạng thái:** COMPLETED_ON_BRANCH (`R2` — đóng `E5-DEBT-01` trên nhánh, giữ `PENDING_LINUX_HW`)
- **Date:** 2026-11-24
- **Repo / Worktree:** `repo-controller-app` tại `debug_output/E6-DATA-FLYWHEEL-B10-V4/u1-app-d1-wt/repo-controller-app`
- **Branch / Commit:** `e6/app-d1-disk-guard` @ `b1d1b731b1c32869fa980e60d002b81c5b3f19c3` (parent `31cc9f78d937e7a7f0e14c29a1b6c092baece083`, `dirty = 0`)

## Phạm vi & Diff (`5 <= 6` files, `+641 / -1 = 642 <= 800`, `0` sửa `CMakeLists.txt`, `0` xóa file)
1. `include/robotcontroller/dataplane/JointStateLogger.hpp` (`95 < 100` dòng): khai báo `JointStateRecord` (`joint-state-d1/0.1`), `DiskSpaceProbeFn` (`DefaultDiskSpaceProbe`), `DiskGuardConfig`, `DataPlaneHealthSnapshot` (`dropped_d1_records`, `disk_alert`), lớp `DiskHealthMonitor` và `JointStateLogger` (`M-DATA` / `F069`, `F070`, `F073`).
2. `src/dataplane/JointStateLogger.cpp` (`313` dòng): ghi D1 JSONL theo nền `CLOCK_MONOTONIC` (chuẩn hóa `-0.0 -> +0.0`, kiểm hữu hạn & đơn điệu), `DefaultDiskSpaceProbe` lùi đa cấp thư mục cha, `DiskHealthMonitor` phát `"DISK_WARNING"` khi `> 80%`, xả D1 (`dropped_d1_records`) khi `> 90%` hoặc fail-closed khi probe lỗi/bất khả thi (`available > capacity`) mà tuyệt đối bảo toàn `D10`, ghi `dataplane_health.json` staged `*.tmp -> rename` (`dataplane-health/0.1`, ghi rõ `missing_streams: ["force_d2","camera_d4","imu_d5","audio_d6"]`), và `ReadRecordsJsonl` giới hạn cứng `16384 B`/dòng bảo toàn `out`.
3. `src/dataplane/SessionEventLogger.cpp` (`+1/-1` dòng): mở rộng `ApplyRetention` lưu trữ thêm `joint_states.jsonl` và `weld_process.jsonl` qua `rename` (`0` xóa file), bảo toàn tuyệt đối `safety_events.jsonl` & `critical_safety.jsonl`.
4. `tests/test_dataplane_d1_disk_guard.cpp` (`230` dòng): kiểm thử D1 roundtrip + `-0.0` + đồng bộ `< 1 ms` đủ 3 luồng `D1/D3/D7`, `DefaultDiskSpaceProbe` đa cấp & rỗng, ngưỡng biên `80%`/`81%`/`91%`, fail-closed probe lỗi, va chạm `.tmp`, dòng quá cỡ `20000 B`, và retention bảo toàn D10.
5. `tests/test_scan_to_weld_ipc.cpp` (`+2/-0` dòng): đóng **`E5-DEBT-01`** bằng recipe hợp lệ tốc độ nhanh hơn (`220 mm/s <= 250 mm/s` T1 cap) cho chặng `AUTO` cuối, giữ nguyên 100% assertion và tolerance an toàn (`55.55 s -> 9.88 s < 15 s`).

## Bằng chứng kiểm chứng & Subagent Review
- TDD RED (`debug_output/E6-DATA-FLYWHEEL-B10-V4/u1_tdd_red.log`), clean rebuild `/W4 /WX` (`u1_clean_build.log`), `15/15` CTest PASS (`u1_ctest.log`, `test_scan_to_weld_ipc = 9.88 s`), `0` core src leaks (`u1_checks.json`), `./scripts/gate_local.sh --strict` PASS (`u1_gate_strict.log`).
- Dual Read-Only Review (Round 2 sau khi đóng toàn bộ góp ý Round 1 và re-verify): `brand-spec-reviewer` (`ac051a60-05f9-4483-8b08-65debaaa406a`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 0 MINOR`) & `brand-code-reviewer` (`837f5672-2af6-47de-9af9-b2dc6ff5160b`) **VERDICT: PASS** (`0 BLOCKER / 0 MAJOR / 2 MINOR`).
