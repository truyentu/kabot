# repo-hmi-studio — DEPRECATED / ARCHIVED (NOT IN ACTIVE PRODUCT LINE)

**Status:** `DEPRECATED / ARCHIVED` per `ADR-013` (2026-12-13)
**Last updated:** 2026-12-13
**Frozen SDK Baseline:** HMI SDK `v0.1.3` (read-only historical reference)

---

## Notice

Per **ADR-013 (`Single PC Studio + 1 Controller + 1 HMI/Machine`)**:

- This repository (`RobotHmi.Studio.exe` — `CAD OLP`, `AI Composer Gate`, `Replay D1..D10`, `Flywheel Canary`) is **NOT used in the active product line** and is retained strictly as a **read-only archive** (zero files deleted per repository governance).
- The single official PC OLP / Welding Studio application is **`RobotController.Studio.exe`** (`RobotController.Studio.App` + `RobotController.Studio.Contracts`), which connects directly to `robotcontroller_daemon` over ZeroMQ `ipc/1.1` (`weld-job/0.1` + `weldstudio.cad_display_mesh/1`).
- The two official shop-floor HMI repositories (deployed **1 HMI per machine** according to robot class, never concurrently controlling the same robot) are:
  1. **`repo-hmi-kuka`** — Industrial Welding Robot HMI (KUKA SmartHMI 16:10, WPF, 0 Avalonia per `ADR-012`).
  2. **`repo-hmi-cobot`** — Cobot / Linux Touchscreen HMI (PolyScope X, Avalonia + `RobotHmi.Scene3D.Avalonia`).
- Starting from HMI SDK `v0.1.4`, cross-UI SDK parity is governed by **`CROSS_REPO_2UI`** (`repo-hmi-kuka` + `repo-hmi-cobot`). This repository remains frozen at `v0.1.3`.
