# Vendor Provenance — Ruckig Community Edition v0.15.3 (MIT)

- **Trạng thái:** VENDORED_PRIVATE_OBJECT_LIB (`V6-U4A`, `ADR-011`)
- **Last updated:** 2026-12-07
- **Upstream Repository:** `https://github.com/pantor/ruckig`
- **Upstream Tag / Version:** `v0.15.3`
- **Source Archive URL:** `https://github.com/pantor/ruckig/archive/refs/tags/v0.15.3.tar.gz`
- **Verified Archive SHA-512:** `5399e1f0c61c1c4d96a8a910e4b934b629c6302fd18fd609c7a8bc76156bf0f3f5197ff9e83ac0fc443083e40cc7208d9a2f09070f4f8ab4511f4a6566981b5d`
- **License:** MIT License (verbatim copy preserved at `third_party/ruckig/LICENSE`)
- **Scope in `repo-core-kernel`:** Private `OBJECT` library `ruckig_mit_vendor` (`CXX_VISIBILITY_PRESET hidden`, `VISIBILITY_INLINES_HIDDEN YES`), embedded into `robotcore_kernel` STATIC library. Zero Ruckig headers are installed or exposed via public `include/robotcore/`.

## Excluded Upstream Components
- Cloud client / Ruckig Pro waypoint cloud integration (`include/ruckig/calculator_cloud.hpp`, `src/ruckig/cloud_client.cpp`, `WITH_CLOUD_CLIENT` disabled).
- Python bindings (`src/ruckig/python.cpp`, `setup.py`, `pyproject.toml`).
- WebAssembly / JS bindings, examples, benchmarks, upstream CMake build scripts, and upstream tests.

## Vendored File Inventory (15 Headers + 11 Sources + LICENSE + Provenance)
- **Headers (`include/ruckig/` — 15 files):**
  `block.hpp`, `brake.hpp`, `calculator.hpp`, `calculator_target.hpp`, `error.hpp`, `input_parameter.hpp`, `output_parameter.hpp`, `position.hpp`, `profile.hpp`, `result.hpp`, `roots.hpp`, `ruckig.hpp`, `trajectory.hpp`, `utils.hpp`, `velocity.hpp`
- **Sources (`src/ruckig/` — 11 files):**
  `brake.cpp`, `position_first_step1.cpp`, `position_first_step2.cpp`, `position_second_step1.cpp`, `position_second_step2.cpp`, `position_third_step1.cpp`, `position_third_step2.cpp`, `velocity_second_step1.cpp`, `velocity_second_step2.cpp`, `velocity_third_step1.cpp`, `velocity_third_step2.cpp`

## Local Patches for Hard-RT `-fno-exceptions` Compatibility
1. `include/ruckig/error.hpp`: Added `RUCKIG_THROW(msg_expr)` macro expanding to `std::abort()` when `RUCKIG_NO_EXCEPTIONS` is defined or C++ exceptions are disabled (`!defined(__cpp_exceptions) && !defined(_CPPUNWIND)`), and `throw ::ruckig::RuckigError(msg_expr)` otherwise; guarded `<exception>`, `<stdexcept>`, and `struct RuckigError` accordingly.
2. Wrapped all 37 `throw RuckigError(...)` sites with `RUCKIG_THROW(...)`:
   - `include/ruckig/calculator_target.hpp` (5 sites) + added `#include <numeric>` for standalone inclusion without `ruckig.hpp` (`<chrono>`).
   - `include/ruckig/input_parameter.hpp` (26 sites).
   - `include/ruckig/ruckig.hpp` (3 sites).
   - `include/ruckig/trajectory.hpp` (3 sites).
3. Runtime policy in `VlaRuckigAdapter`: always invokes `InputParameter<11>::validate<false>(...)` and `TargetCalculator<11>::calculate<false>(...)`, eliminating all exception and string-formatting paths at compile time (`0`-heap, `0`-throw, `0`-`<chrono>`).
