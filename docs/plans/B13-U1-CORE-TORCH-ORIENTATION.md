# Plan: `B13-U1-CORE-TORCH-ORIENTATION` (`R3`)
Trạng thái: DONE
Last updated: 2026-11-25

- **Repo / Branch:** `repo-core-kernel` / `b13/core-torch-orientation` (from `c13b394fcb24175628679cf7c5280d0309ed1362`)
- **Worktree:** `debug_output/B13-WAVE2-ALGO-WELD-IPC-V4/u1-core-torch-wt/repo-core-kernel`
- **Files Allowed (`5` files, `0` root `CMakeLists.txt` edits, diff `<= 800`):**
  1. `include/robotcore/kinematics/WeldTorchOrientation.hpp` (`< 95` lines POD, `noexcept`, `static_assert` trivial/standard-layout)
  2. `src/kinematics/WeldTorchOrientation.cpp` (`<= 320` lines, `0` heap, `0` RT forbidden tokens)
  3. `tests/characterization_kinematics/CMakeLists.txt` (SHA-256 lock on legacy `SeamFrameBuilder.{hpp,cpp}` & `TorchOrientationComputer.{hpp,cpp}` & `CadTypes.hpp`)
  4. `tests/characterization_kinematics/test_kinematics_char.cpp` (1-1 differential parity + explicit CTWD outward sign verification)
  5. `tests/test_weld_torch_orientation.cpp` (4-group `R3`: Unit, Property $SO(3)$ & outward stickout, 10k Fuzz, Timing `p99 < 10 µs`)

## Mathematical & Safety Invariants
1. Seam Darboux frame (`BuildSeamFrame`, `BuildSeamFramesFromPath`): `X = tangent` (central/endpoint difference Gram–Schmidt orthogonalized against `normal`), `Z = normal` (unit outward from weld root), `Y = Z x X` ($\det(R)=+1$). Rejects nonfinite/zero-norm normals or `< 2` path points fail-closed without mutating outputs.
2. Two-face bisector (`ComputeSeamBisector`): unit `nA + nB`, deterministic perpendicular fallback perpendicular to `nA` (and `tangent_hint` when provided) for butt joints (`nA ≈ -nB`).
3. Torch pose (`ComputeWeldTorchPose`, `ComputeWeldTorchPathWithOverride`):
   - Convention unified across Ghariblu (2019) seam-frame Euler (`Rx(work)*Ry(travel)*Rz(spin)` with `Z_torch = -Z_seam`, `Y_torch = -Y_seam`) and Tran et al. (2023) Rodrigues bisector (`travel_angle_rad` about `tangent`, `work_angle_rad` about `tangent x dir_out`, `tcp_rot_z_rad` about local `+Z_torch`).
   - Tool $+Z_{\text{TCP}}$ ALWAYS points **into** the weld joint (`approach = -dir_outward`), while TCP origin with `stickout_mm >= 0` ALWAYS retreats **outward** from the seam (`p_tcp = p_seam + stickout_mm * dir_outward = p_seam - stickout_mm * z_torch`), eliminating legacy `SeamFrameBuilder::computeTCPPosition`'s inward `-15 mm` collision bug.
