# Plan: `B13-U4-PER-LASER-SEAM-TRACKER` (`R2` + Root Consolidation)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-perception-ai` / `b13/per-laser-seam-tracker-r2` (`643ccc25654f64966ba1f26594e2c236499fc3ad`, from `68cd663c`) → `merge --no-ff` into `main` (`dccb45353359beb188cf1c50efb50600d0b2cd6a`)
- **Files Allowed (`4` files, `0` `CMakeLists.txt` edits, diff `793 <= 800`):**
  1. `include/robotperception/laser/LaserSeamTracker.hpp` (`88 < 95` lines)
  2. `src/laser/LaserSeamTracker.cpp` (`385 <= 430` lines: ROI/Hampel median spike filter/$k\sigma$/metric Steger, deterministic `rng_seed` RANSAC for V-Groove/Lap/Fillet + `AUTO` classification, Gram–Schmidt orthonormal `surface_normal_wp`, physical 4-state `[x,z,vx,vz]` Kalman with `CLOCK_MONOTONIC` `dt_s` + latency lookahead + $SE(3)$ `T_flange_sensor` + bounded offset/rate clamps + `tracking_lost` fail-closed)
  3. `src/policy/PerceptionDaemonHost.cpp` (`358 <= 360 <= 500` lines: `LASER_PROFILE_TRACK` & laser profile scan presets on `SCAN_EXTRACT_SEAM`, `review_status == "proposal"`, monotonic `D9` logging)
  4. `tests/test_laser_seam_tracker.cpp` (`215` lines: spatter robustness, `AUTO` 3-joint detection, physical Kalman, bounded clamps, `ParseSeamProposalJson`, monotonic `D9` + `LOG_ERROR`, subprocess daemon IPC, 8-file legacy `vision/` SHA-256 check)
