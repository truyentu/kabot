# robotcore-perception
Trạng thái: STRUCT-01 — README_SKELETON; chưa có perception/model implementation
Last updated: 2026-11-22

AI/perception isolated from hard RT; team AI chỉ nhận approved module/data/model assets. Thư viện/model ở hướng cũ (Python/PyTorch/ONNX/OpenCV, RealSense, FoundationPose/SAM family) là candidates; STRUCT-01 không lựa chọn/cài hoặc xác nhận tương thích.

| Location | Responsibility |
|---|---|
| [camera_drivers](src/camera_drivers/README.md) | Acquisition/calibration/time provenance |
| [pose_est](src/pose_est/README.md) | Pose/seam observations, confidence/version |
| [scene_graph](src/scene_graph/README.md) | World snapshot reservation; canonical frame authority OPEN |
| [policy](src/policy/README.md) | Isolated inference/update/validation lifecycle |
| [tests](tests/README.md) | Replay/ground-truth/failure mocks reservation |

Non-RT perception outputs may be pose/seam/world proposals to planning; they need not be joint waypoints at every upstream boundary. Only the reviewed RT boundary C01 accepts fixed joint command payload, never images/pointcloud/JSON/Cartesian proposals. Planning resolves observations into validated motion through public capabilities and Shield route; AI cannot override safety or own trusted servo feedback. No future IK multi-branch API is claimed to exist today.

Dependencies target contracts/world interfaces and approved sensor/model runtime, never core implementation. HAL/skills/world extensions follow [structure](../repo-docs/structure/README.md) and [roadmap](../docs/roadmap/controller-execution-roadmap.md), without building a generic framework now. Handoff requires replay/failure fixtures and access/artifact checks; placeholders do not prove process isolation or outsource readiness. Scope OUT in STRUCT-01: models, training, APIs/builds, runtime behavior and hardware.
