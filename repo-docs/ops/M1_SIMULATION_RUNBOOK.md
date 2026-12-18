# M1 simulation and target benchmark

Trạng thái: Windows unit/contract tests verified; Linux target execution pending.
Last updated: 2026-11-21

One script is the Linux entrypoint:

    bash repo-core-kernel/scripts/run_m1_benchmark_linux.sh

Prerequisites: Linux x86-64 PREEMPT_RT, CMake >=3.21, C11/C++17 compiler, Eigen >=3.4, spdlog, yaml-cpp, GTest, Python 3 and stress-ng already installed. No install or system reconfiguration is performed by the script. The invoking account needs SCHED_FIFO permission (rtprio >=80) and sufficient locked-memory allowance. Choose isolated CPUs with M1_CORE_CPU and M1_HARDWARE_CPU as needed; no CPU isolation settings are changed by the script.

The script builds/tests both repos, then runs 60,000 absolute-schedule 1 ms cycles twice: idle and with stress-ng CPU/memory load. Output goes to a new debug_output directory. M1_CYCLES can increase the sample count; values below 60,000 reject. Set M1_OUTPUT to an empty/new evidence directory to control the output location.

For non-certifying Linux smoke only, M1_ALLOW_NON_RT=1 skips the kernel/FIFO/mlock requirement. Reports label timing NOT_TARGET. Windows/WSL timing cannot certify target jitter. The current Windows machine has an Ubuntu WSL2 registration but cannot start its VM; no Linux result was fabricated.

Each run exports idle.json / loaded.json, environment and build/test logs, GTest XML, M1_ACCEPTANCE_REPORT.md and acceptance.json. Every original A–I criterion gets a row. Unimplemented/unmeasured items stay NOT_RUN; D8 is PENDING_HUMAN. FlatBuffers F2/F4 stay pending under ADR-006 rather than passing from a C ABI test.

Jitter means absolute wake lateness against the scheduled release. Deadline miss means cycle completion later than the next 1 ms deadline. Per-mode JSON includes p50, p99, p99.9 and max for jitter, execution, safety path and observed round-trip latency, plus dropped publications, rejects and acknowledged sequences. M1_ACCEPTANCE has no explicit jitter/miss threshold, so these are reported as measurements.

Both processes connect only to simulation memory. Unique per-run names avoid colliding with existing channels. Creators refuse existing objects and only unlink the regions they created. Default program channel prefix is supplied by the script; the fixed interface names correspond to /robotcore_cmd and /robotcore_fb.

The model holds simulated position on reject/watchdog and latches FAULT after three timeout cycles. It is not a physical drive stop function. Standard-DH geometry support is six revolute axes; external-axis geometry, mesh collision, production reset, actual EtherCAT, controller-app integration and Data Plane Parquet/JSONL persistence remain separate work. Full M1 cannot be accepted from this simulation alone.
