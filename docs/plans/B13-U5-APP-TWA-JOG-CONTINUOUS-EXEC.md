# Plan: `B13-U5-APP-TWA-JOG-CONTINUOUS-EXEC` (`R3`)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-controller-app` / `b13/app-twa-jog-continuous-r2` (from `a0caadb8`)
- **Files Allowed (`8` files per approved narrow exception, all headers `< 100`, all `.cpp <= 500`, diff `<= 800`):**
  1. `CMakeLists.txt` (1-line `find_package(robotcore_kernel 0.4 CONFIG REQUIRED)`)
  2. `include/robotcontroller/jobs/ContinuousMotionExecutor.hpp` (`< 85` lines)
  3. `src/jobs/ContinuousMotionExecutor.cpp` (`<= 300` lines: virtual-time $\tau(t)$ Hermite sampler over `(q_steps, qd_steps)` with bounded override ramp `[0..1]` + TWA 5-DOF / DLS smooth `MoveL` Cartesian jog planner)
  4. `include/robotcontroller/jobs/MotionSimRunner.hpp` (`< 100` lines)
  5. `src/jobs/MotionSimRunner.cpp` (`<= 500` lines)
  6. `include/robotcontroller/jobs/JobManager.hpp` (`< 100` lines)
  7. `src/jobs/JobManager.cpp` (`<= 500` lines)
  8. `tests/test_twa_jog_and_continuous_exec.cpp` (4-group `R3`: TWA Cartesian Jog across $J_5 \approx 0.5^\circ$, continuous `MoveL/CornerBlend/MoveC` execution + `0%` feed-hold & resume, `T1 <= 250 mm/s`, 5k Fuzz, Timing)
