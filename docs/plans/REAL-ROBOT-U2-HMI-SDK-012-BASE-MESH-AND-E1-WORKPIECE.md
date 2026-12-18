# Plan: REAL-ROBOT-U2-HMI-SDK-012-BASE-MESH-AND-E1-WORKPIECE (R2)

Trạng thái: CONSOLIDATED_MAIN — đã hợp nhất `--no-ff` `feat/real-robot-u2-hmi-sdk-012 @ 111d6edd` vào `repo-hmi main @ 0bead549` (Round-2 Dual Review `2/2 READY`, 4/4 `nupkg_012_main` khớp SHA `0bead549`, `gate_local.sh --strict` PASS `9/9`, `0` xóa file, `0` push remote, giữ `PENDING_LINUX_HW`)
Last updated: 2026-12-11

## Goal & Frozen Decisions
- **D1 = A:** Keep U2 focused on `RobotHmi.Scene3D.Core` + HMI SDK version `0.1.2` (`<= 180 L` product diff, 100% IL Binary ABI backward-compatible with `0.1.0`/`0.1.1`); defer unrelated `HMI-SDK-011-DEBT-01` items to a separate hygiene pass.
- **D2 = A:** Producer-only on `repo-hmi` (pack 4 `.0.1.2.nupkg` packages into `debug_output/REAL-ROBOT/nupkg_012/`); UI consumer upgrades (`repo-hmi-studio`, `repo-hmi-kuka`, `repo-hmi-cobot`) happen in `REAL-ROBOT-U3` and `REAL-ROBOT-U4`.

## Scope Fence
- **Worktree & Branch:** `debug_output/REAL-ROBOT/hmi-u2-wt`, branch `feat/real-robot-u2-hmi-sdk-012` from `repo-hmi main @ 0df849c1`.
- **Files Allowed (5 product files `<= 180 L` total + 2 test files):**
  1. `Directory.Build.props`: bump `<Version>` & `<PackageVersion>` `0.1.1 -> 0.1.2`.
  2. `scripts/pack_hmi_sdk.ps1`: bump default `[string]$Version = "0.1.2"`.
  3. `src/RobotHmi.Scene3D.Core/Scene3DModels.cs`:
     - Preserve exact 11-parameter primary constructor of `RobotKinematicsModel3D` (zero IL ABI break); add init-only property `public string? BaseMeshPath { get; init; }` inside record body.
     - Add `public enum WorkpieceAttachmentFrame { WorldBase, PositionerFaceplate }`.
  4. `src/RobotHmi.Scene3D.Core/RobotPackageAndMeshLoader.cs`:
     - `ParseRobotYaml`: parse top-level `base_mesh` / `base_visual_mesh` (reject control chars; empty -> `null`) into `BaseMeshPath`.
     - `ParseRosUrdf`: populate `BaseMeshPath` from root `<link>`'s `<visual><geometry><mesh filename="..."/>` (reject control chars; empty -> `null`).
     - Add fail-closed additive helper `LoadRobotVisualMeshes(string rootDir, RobotKinematicsModel3D model)` loading `BaseMeshPath` + every non-empty `JointSpec3D.VisualMeshPath` via `LoadStl` (deduplicating identical keys, enforcing `ResolveSafePath`, reparse/junction check, `<= 65,536` tris / `<= 16 MiB`).
  5. `src/RobotHmi.Scene3D.Core/SceneGraphAndOverlayBuilder.cs`:
     - `SetRobotState(RobotKinematicsModel3D model, FkResult3D fk)`:
       * When `!string.IsNullOrWhiteSpace(model.BaseMeshPath)`, emit node `"robot:base"` (`SceneNodeKind.RobotLink`, at `RigidTransform3d.Identity` if `model.ExtTrackCount == 0` else last track frame `fk.JointFrames[model.ExtTrackCount - 1].WorldPose`, `HalfExtentsMm = (120, 120, 120)`, `MeshKey = model.BaseMeshPath`, `Tag = "base_link"`). When `BaseMeshPath` is null/empty, emit zero extra node (100% backward-compatible).
       * Validate `fk.WorldWorkpiece.IsFinite && fk.WorldWorkpiece.R.IsOrthonormal(1e-4)` before updating `_lastWorkpieceFramePose` and recomputing all `WorkpieceAttachmentFrame.PositionerFaceplate` attached workpieces (`fk.WorldWorkpiece.Multiply(localPose)`).
     - Add `SetAttachedWorkpiece(string nodeId, string meshKey, RigidTransform3d localPose, Vec3d halfExtentsMm, WorkpieceAttachmentFrame attachmentFrame = WorkpieceAttachmentFrame.WorldBase, string? tag = null)` & `ClearAttachedWorkpiece(string nodeId = "cad:workpiece")` with fail-closed validation, preserved across `ClearOverlays()`, and cleaned on `RemoveNode(nodeId)`.
  6. `tests/RobotHmi.SdkTests/{Program.cs,RealRobotSdk012Tests.cs}`:
     - Reflection IL ABI compatibility check for `0.1.0`/`0.1.1` (exact 11-param `RobotKinematicsModel3D` `.ctor` preserved).
     - Direct load of all 3 real robot YAMLs + 21 Binary STLs from root `repo-controller-app/config/robots/` (`7/7` meshes/robot, `"robot:base"` + 6 links).
     - Track-mounted robot (`ExtTrackCount > 0`) verifying `"robot:base"` tracks carriage frame.
     - Rotating positioner (`E1` & `E1+E2`) verifying `cad:workpiece` attached to `PositionerFaceplate` matches `fk.WorldWorkpiece * T_faceplate_workpiece` `< 1e-9 mm` across 360° sweep, survives `ClearOverlays()`, clears on `ClearAttachedWorkpiece`/`RemoveNode`, and rejects invalid inputs fail-closed.
     - `generic_6axis_e2` non-regression (`BaseMeshPath == null`, zero `"robot:base"` node).

## Verification & Governance Gates (V4 R2)
- Non-incremental Release build (`TreatWarningsAsErrors=true`) `0W/0E`.
- `RobotHmi.SdkTests` PASS (including `RealRobotSdk012Tests`) & `RobotHmi.Tests --b22-only` PASS.
- `scripts/pack_hmi_sdk.ps1 -OutputDir debug_output/REAL-ROBOT/nupkg_012 -Version 0.1.2 -RunIsolationGate` PASS (`4/4` `.0.1.2.nupkg`, Gate 1/2/4, 0 path/source/PE leaks).
- `./scripts/gate_local.sh --strict` (Git Bash, High priority) PASS `9/9`.
- Dual Independent Read-Only Review (`brand-spec-reviewer` + `brand-code-reviewer`) `2/2 VERDICT: READY`, full re-verify after final edit, clean local commit on `feat/real-robot-u2-hmi-sdk-012` (no merge `main`, no push, `9/9` root repos `dirty = 0`).
