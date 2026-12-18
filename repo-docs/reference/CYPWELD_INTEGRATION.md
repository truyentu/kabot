# CypWeld ↔ PowerMill Robot — Integration Overview

**Ngày:** 2026-11-13  
**Trạng thái:** `PROPOSED` handoff để đánh giá khả năng tích hợp  
**Đối tượng:** Nhóm phát triển PowerMill Robot / IK / postprocessor / Mach3  
**Phạm vi:** Trao đổi kiến trúc và hợp đồng dữ liệu; chưa phải implementation approval,
hardware acceptance hay cam kết tương thích Mach3.

## 1. Mục đích của tài liệu

Project CypWeld đang xây dựng một ứng dụng **scan-to-weld lấy cảm hứng từ CypWeld**.
Project PowerMill Robot hiện có luồng:

```text
PowerMill/toolpath
  → robot IK/post
  → xuất vị trí hoặc chương trình
  → Mach3 thực thi
```

Tài liệu này cung cấp cho nhóm PowerMill một bức tranh đủ rộng để trả lời ba câu hỏi:

1. CypWeld có thể cung cấp dữ liệu nào cho PowerMill?
2. Phần nào nên tiếp tục thuộc PowerMill và Mach3?
3. Cần chốt những frame, TCP, units, pose convention và execution assumptions nào trước
   khi viết adapter?

Đây là tài liệu **để đánh giá feasibility**, không tuyên bố rằng hai project đã tích hợp,
CypWeld đã thay thế PowerMill, hoặc Mach3 đã được xác nhận tương thích.

## 2. Các mức độ bằng chứng

| Nhãn | Ý nghĩa trong tài liệu này |
| --- | --- |
| `MANUAL` | Thông tin từ manual/vendor source đã được survey; không suy ra proprietary algorithm. |
| `OBSERVED` | Hành vi được quan sát trực tiếp trên runtime. Hiện handoff này không thêm live CypWeld observation. |
| `MEASURED` | Kết quả đo/test có fixture và điều kiện tái lập. Chưa có phép đo tích hợp với Mach3. |
| `PROPOSED` | Hợp đồng hoặc kiến trúc do project đề xuất để hai bên thảo luận. |
| `APPROVED` | Định hướng đã được project CypWeld chấp thuận nội bộ; không đồng nghĩa PowerMill đã chấp thuận. |
| `OPEN` | Cần nhóm PowerMill, fixture hoặc thiết bị xác nhận. |
| `DEFERRED` | Cố ý để giai đoạn sau vì chưa phải prerequisite của vertical slice đầu tiên. |

Các thông tin hiện có về CypWeld được ràng buộc bởi manual survey, dossier và spec trong
repository. Algorithm proprietary, schema scanner raw, accuracy công nghiệp và runtime
cancel/save/error của OEM vẫn là `OPEN`.

## 3. CypWeld đang xây dựng là gì?

North star của project là **full CypWeld-inspired scan-to-weld application**. CAD là khả
năng tùy chọn; workflow mục tiêu là scan-first:

```text
scan/replay
  → reconstruction / registration
  → seam perception
  → candidate review / edit
  → recipe / torch pose
  → offline robot planning / simulation
  → robot-independent WeldJob
  → controller adapter
```

### 3.1 Những gì CypWeld application dự kiến sở hữu

- import hoặc replay point cloud, kèm units, source provenance và frame metadata;
- ROI/filter và reconstruction/registration có version;
- đề xuất seam candidates từ dữ liệu scan;
- review, accept/reject/defer, trim/reverse và lineage của seam revision;
- process recipe, travel direction, weld side và torch pose proposal;
- offline preflight khi đã chọn một `RobotPackage` (FK/IK/reachability/collision ở giai đoạn
  phù hợp);
- xuất job trung lập với robot (`WeldJob`) và artifacts để adapter/controller sử dụng.

Các mục trên là product direction hoặc project contract; chúng không phải tuyên bố về
implementation bên trong CypWeld OEM.

### 3.2 Trạng thái hiện tại của CypWeld project

Milestone hiện tại là **SW00/SW01 — scan session, replay và candidate/review foundation**.
Đã có một offline planar-fillet vertical slice dùng XYZ/CSV hoặc synthetic fixture. Slice này
giúp khóa data contract và review semantics, không phải sản phẩm cuối.

Chưa có trong phạm vi đã xác nhận:

- live scanner SDK/acquisition;
- recovery đầy đủ của proprietary scan-to-seam algorithm;
- benchmark accuracy trên scan kim loại thật với ground truth độc lập;
- full industrial robot IK/collision acceptance cho nhiều robot;
- Mach3 adapter hoặc real-machine execution;
- Linux `rt_core`, 1 kHz commissioning và EtherCAT hardware acceptance.

Manual survey của CypWeld/BOCHU đã bao phủ 6 PDF, 388/388 trang text và hình ảnh, 460
evidence records. Survey xác nhận workflow và vocabulary ở mức tài liệu; không xác nhận
implementation nội bộ hay khả năng tương thích với PowerMill/Mach3.

## 4. Ranh giới với PowerMill Robot

Giả định để bàn integration:

```text
PowerMill / toolpath source
  → PowerMill robot model + IK
  → PowerMill postprocessor
  → Mach3 command/program
  → machine execution
```

PowerMill project cần xác nhận các chi tiết sau (`OPEN`):

- PowerMill nhận seam dưới dạng CAD curve, polyline, CSV, JSON hay format khác;
- IK nhận Cartesian pose hay joint waypoints;
- frame của input là workpiece, fixture, robot base, flange hay TCP;
- TCP/tool convention và chiều dương của tool axis;
- quaternion là `xyzw` hay `wxyz`, hay dùng Euler/rotvec;
- units của position, angle, feed và external axis;
- thứ tự trục và sign convention;
- output cho Mach3 là G-code, joint coordinates, Cartesian coordinates hay một protocol
  streaming khác;
- có external axes/positioner hay không và chúng đi cùng path như thế nào;
- PowerMill có thể xử lý scan-derived seam không cần native CAD topology hay cần bước
  registration/CAD reference;
- Mach3 có hỗ trợ buffering, pause/resume, watchdog, streaming và process I/O ở mức cần
  thiết hay không.

## 5. Ba phương án tích hợp

### Option A — Seam geometry handoff (khuyến nghị giai đoạn đầu)

```text
scan/replay
  → CypWeld reconstruction + seam perception
  → operator review/accept
  → export accepted seam geometry
  → PowerMill import/visualize
  → PowerMill IK + post
  → Mach3 execute
```

**CypWeld xuất:** seam centerline/segments, start/end, tangent hoặc direction, weld side,
frame, units, review status, confidence và source provenance.

**PowerMill giữ:** robot model, TCP, frame resolution, IK, joint-limit handling, collision
checking, orientation strategy, postprocessor và Mach3 output.

**Ưu điểm:** coupling thấp, ít thay đổi PowerMill hiện tại, phù hợp SW00/SW01, dễ dry-run
trên simulator và dễ phát hiện lỗi frame/units trước khi động tới robot.

**Giới hạn:** CypWeld chưa chịu trách nhiệm tạo orientation hoàn chỉnh cho mọi robot; PowerMill
cần quy tắc tạo/kiểm torch orientation từ seam geometry hoặc nhận thêm pose hints tùy trường
hợp.

### Option B — CypWeld cung cấp seam + torch pose proposal

```text
CypWeld scan/reconstruction/seam review
  → CypWeld recipe + torch pose proposal
  → PowerMill validate IK/reachability/collision và post
  → Mach3 execute
```

Phương án này cho phép CypWeld giữ welding semantics như approach/retract, travel angle,
work angle và process events. PowerMill vẫn là authority cuối cho robot-specific IK/post.

Phải chốt thêm:

- pose được biểu diễn ở frame nào;
- orientation là desired tool axis hay full TCP orientation;
- PowerMill được phép sửa orientation ở mức nào;
- cách báo `needs_review` khi pose không reachable;
- tolerance và quy tắc làm mượt/resampling.

### Option C — CypWeld full offline robot planning (để sau)

```text
CypWeld scan → seam → torch path → robot planning
  → RobotPackage/WeldJob adapter
  → PowerMill hoặc controller bridge
  → Mach3 / controller backend
```

Phương án này chỉ nên mở sau khi đã có `RobotPackage`, IK, collision, reachability,
external-axis và post contract được kiểm chứng độc lập. Nó không phải prerequisite để
đánh giá Option A.

## 6. Boundary đề xuất giữa hai project

Nguyên tắc `PROPOSED`:

1. CypWeld core không chứa hằng số DH, PDO EtherCAT, tên I/O Mach3 hoặc handler JSON riêng
   của PowerMill.
2. PowerMill không cần biết point-cloud representation nội bộ của CypWeld; chỉ đọc
   export contract đã version.
3. CypWeld xuất robot-independent `WeldJob`/`SeamJob`; PowerMill dùng một
   anti-corruption adapter để chuyển sang model nội bộ.
4. Cùng một seam phải giữ được provenance, revision và validation status khi đi qua adapter.
5. Không gửi dữ liệu point cloud hoặc UI JSON vào servo/real-time loop.
6. Mach3 chỉ nhận output sau khi PowerMill đã thực hiện preflight và dry-run cần thiết.

### 6.1 Data flow

```mermaid
flowchart LR
    A[Scan / XYZ / scanner replay] --> B[CypWeld perception]
    B --> C[Candidate review and seam revision]
    C --> D[Accepted SeamJob / WeldJob]
    D --> E[Integration adapter]
    E --> F[PowerMill robot model + IK]
    F --> G[PowerMill postprocessor]
    G --> H[Mach3 program or stream]
    H --> I[Machine execution]
```

This diagram is a project proposal, not an observed CypWeld internal topology.

### 6.2 Responsibility matrix

| Capability | CypWeld | PowerMill Robot | Mach3 / machine boundary |
| --- | --- | --- | --- |
| Scan import/replay and provenance | Owner | Consumer only if needed | — |
| Reconstruction/registration | Owner of application artifact | Optional validation/import step | — |
| Seam candidate generation | Owner | Optional visualization | — |
| Human review and seam revision | Owner | May show imported result | — |
| Recipe/travel/weld-side semantics | Initial proposal owner | Validate mapping | Process/device limits |
| Torch pose proposal | Optional, versioned | Validate/resolve robot pose | — |
| Robot model, TCP, frames | Provide neutral references | Authority | Machine coordinate setup |
| IK/reachability/collision | Optional offline preflight | Primary owner in first integration | — |
| Postprocessor | — | Primary owner | Consumes output |
| Mach3 command format | — | Primary owner/adapter | Execution target |
| Realtime servo/EtherCAT | — | Outside first handoff | Future controller boundary |
| Safety and machine acceptance | Provide evidence/status | Dry-run and limits | Final authority with integrator |

## 7. Proposed exchange contract

Nội dung dưới đây là `PROPOSED`, chưa phải schema hiện có của CypWeld hay PowerMill.
Nên bắt đầu bằng JSON canonical dễ inspect, sau đó mới thêm binary/streaming format nếu
có yêu cầu hiệu năng.

```json
{
  "job_id": "uuid",
  "schema_version": "weld-job/0.1",
  "source_provenance": {
    "project_id": "uuid",
    "scan_asset_id": "uuid",
    "scan_revision": 3,
    "producer": "cypweld",
    "producer_version": "...",
    "content_hash": "sha256:..."
  },
  "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
  "workpiece_frame": {
    "frame_id": "workpiece",
    "parent": "fixture",
    "transform_parent_to_frame": "..."
  },
  "seams": [
    {
      "seam_id": "uuid",
      "revision": 2,
      "geometry": {
        "type": "polyline3d",
        "points": [[0, 0, 0], [10, 0, 0]],
        "frame_id": "workpiece"
      },
      "start_end": { "start": 0, "end": 1 },
      "tangent_convention": "start_to_end",
      "weld_side": "...",
      "review_status": "accepted",
      "confidence": 0.0,
      "source_cloud_revision": 3,
      "diagnostics": []
    }
  ],
  "torch_path": {
    "status": "proposal|not_provided|validated",
    "frame_id": "workpiece",
    "samples": [
      {
        "position_mm": [0, 0, 0],
        "orientation": { "format": "xyzw", "value": [0, 0, 0, 1] },
        "approach": false,
        "retract": false,
        "process": { "travel_speed_mm_s": 0.0 }
      }
    ]
  },
  "robot_requirements": {
    "tcp_id": "...",
    "robot_package_id": "optional",
    "external_axes": [],
    "orientation_policy": "powerMill_resolves|fixed_pose|..."
  },
  "validation": {
    "geometry_checked": true,
    "ik_checked": false,
    "collision_checked": false,
    "mach3_dry_run": false,
    "hardware_validated": false
  }
}
```

### 7.1 Contract rules

- Không dùng giá trị mặc định ngầm cho units, frame hoặc quaternion order.
- `accepted` chỉ có nghĩa operator đã chấp thuận seam revision trong CypWeld; nó không
  có nghĩa seam reachable hoặc an toàn để chạy robot.
- `ik_checked`, `collision_checked`, `mach3_dry_run` và `hardware_validated` phải phản ánh
  đúng evidence, không được tự chuyển sang `true` khi export.
- Mọi transform phải ghi rõ chiều (ví dụ `parent_to_frame`) và có test inverse.
- Adapter phải từ chối schema/version/frame/TCP không hỗ trợ với diagnostic có cấu trúc.
- Nếu PowerMill tạo orientation hoặc resample path, phải lưu lại provenance của bước đó.

## 8. Những điểm cần PowerMill xác nhận trước khi viết adapter

| ID | Câu hỏi | Owner đề nghị | Trạng thái |
| --- | --- | --- | --- |
| PM-01 | Input tối thiểu là seam polyline, CAD curve hay pose list? | PowerMill | `OPEN` |
| PM-02 | PowerMill nhận frame nào và transform direction ra sao? | PowerMill | `OPEN` |
| PM-03 | Position units, angle units, feed units? | Hai bên | `OPEN` |
| PM-04 | TCP/flange/tool-axis convention và tool offset? | Hai bên | `OPEN` |
| PM-05 | Quaternion/Euler/rotvec format và thứ tự quaternion? | PowerMill | `OPEN` |
| PM-06 | PowerMill tạo orientation từ seam tangent hay yêu cầu full pose? | Hai bên | `OPEN` |
| PM-07 | Robot model, external axes, joint limits và collision model nằm ở đâu? | PowerMill | `OPEN` |
| PM-08 | Post output cho Mach3 là G-code, joint list hay stream? | PowerMill | `OPEN` |
| PM-09 | Mach3 pause/resume/stop/buffering/watchdog/process I/O? | PowerMill/Mach3 | `OPEN` |
| PM-10 | Có cần registration với CAD trước khi import seam không? | Hai bên | `OPEN` |
| PM-11 | Tolerance chấp nhận cho geometry, IK và machine dry-run? | Hai bên | `OPEN` |
| PM-12 | Cần online seam correction hay chỉ offline path? | Hai bên | `OPEN` |

## 9. Integration roadmap đề xuất

### I0 — Chốt neutral contract và frame test

Tạo một fixture nhỏ gồm một seam thẳng, transform đã biết, TCP đã biết và expected output.
Chạy forward/inverse transform và kiểm tra units/quaternion ở cả hai project. Chưa kết nối
robot hoặc Mach3.

**Exit:** hai bên ký cùng schema version, frame diagram, TCP convention, units và golden
fixture.

### I1 — CypWeld export accepted seam

CypWeld xuất một seam đã review với provenance, revision, frame, units và diagnostics.
Export có thể là JSON/CSV trung tính; chưa cần torch pose đầy đủ.

**Exit:** export/re-import roundtrip giữ geometry và revision hash.

### I2 — PowerMill importer và visualization

PowerMill import seam fixture, đặt đúng workpiece/fixture frame, hiển thị direction và
đo sai số so với expected geometry. Chưa phát lệnh Mach3.

**Exit:** importer từ chối malformed/stale/unsupported inputs và hiển thị diagnostic.

### I3 — PowerMill IK/post conversion

PowerMill tạo orientation strategy, chạy IK/reachability/collision theo robot package,
resample/retime nếu cần, rồi tạo output theo post contract.

**Exit:** có report cho từng sample: reachable, joint limits, collision, singularity và
transform provenance.

### I4 — Mach3 simulator/dry-run

Chạy post output trên simulator hoặc dry-run không tải hàn. Kiểm tra axis order, sign,
units, feed, pause/stop và boundary conditions.

**Exit:** không có command mơ hồ hoặc vượt giới hạn trong fixture; vẫn giữ manual override
và emergency-stop procedure của machine integrator.

### I5 — So sánh với path PowerMill đã biết

Dùng một path chuẩn đã được PowerMill xác nhận để so sánh seam geometry, pose, joint path,
resampling và output Mach3. Ghi rõ tolerance và phiên bản toolchain.

**Exit:** report sai số và các khác biệt được giải thích, không chỉ kiểm tra rằng file mở được.

### I6 — Real-machine acceptance

Chỉ thực hiện sau khi I0–I5 pass, có fixture an toàn, tốc độ thấp, dry-run, emergency stop,
manual override và người chịu trách nhiệm machine safety. Đây là gate của project
PowerMill/controller/machine, không phải mặc định của CypWeld.

## 10. Rủi ro kỹ thuật chính

1. **Frame mismatch:** seam đúng trong CypWeld nhưng sai vị trí khi PowerMill/Mach3 dùng
   frame khác hoặc đảo chiều transform.
2. **TCP/orientation mismatch:** cùng một XYZ nhưng tool axis, flange offset hoặc quaternion
   order khác nhau dẫn tới hướng mỏ hàn sai.
3. **CAD dependency:** PowerMill có thể yêu cầu CAD topology trong khi CypWeld tạo seam từ
   point cloud; cần quyết định registration/temporary reference.
4. **Unsupported geometry:** seam candidates có thể chưa đủ finite support hoặc còn
   `needs_review`; không được coi mọi polyline export là weld-ready.
5. **IK/singularity/external-axis:** seam hình học hợp lệ vẫn có thể unreachable hoặc
   collision; PowerMill phải là gate robot-specific trong Option A/B.
6. **Path semantics:** reverse, approach/retract, weld side, process events và resampling
   có thể làm thay đổi ý nghĩa đường hàn nếu không lưu lineage.
7. **Mach3 execution semantics:** file tạo được không chứng minh buffering, pause/resume,
   feed override hay process I/O hoạt động đúng trên machine cụ thể.
8. **Version drift:** schema, CypWeld producer, PowerMill post và robot package phải có
   version/hash để phát hiện stale artifacts.

## 11. Những điều tài liệu này chưa khẳng định

- CypWeld không được xem là replacement của PowerMill.
- Chưa có bằng chứng CypWeld OEM dùng đúng process boundary đề xuất trong tài liệu này.
- Chưa khôi phục được proprietary algorithm hay raw scanner schema của CypWeld.
- Chưa có accuracy certificate hoặc industrial benchmark cho scan-to-seam.
- Chưa có xác nhận Mach3 compatibility, command timing hoặc machine safety.
- Chưa có real robot execution, EtherCAT execution hay Linux `rt_core` acceptance.
- `WeldJob`, `SeamJob` và JSON example ở trên là project proposal, không phải format OEM.

## 12. Kết luận để nhóm PowerMill phản hồi

Đề nghị nhóm PowerMill đánh giá **Option A** trước: nhận accepted seam geometry từ CypWeld,
giữ nguyên robot model/IK/post/Mach3 flow hiện tại, và chỉ thêm một importer/adapter có
version. Đây là điểm ghép nhỏ nhất nhưng vẫn mở đường cho Option B (torch pose proposal)
và Option C (full offline planning) sau này.

Phản hồi đầu tiên nên tập trung vào các câu hỏi PM-01…PM-12, đặc biệt là frame/TCP/units,
orientation convention, input format và Mach3 output semantics. Khi các mục này được chốt,
hai project có thể tạo I0 golden fixture mà không cần thay đổi controller realtime hay chạy
trên máy thật.

## 13. Tài liệu liên quan trong CypWeld repository

- [Project snapshot](../../CURRENT.md)
- [Project guide](../../PROJECT_GUIDE.md)
- [Scan/replay/review spec](../../specs/spec-sw00-replay-review.md)
- [Universal controller integration addendum](../../../spec_design_docs/06_UNIVERSAL_CONTROLLER_INTEGRATION.md)
- [Controller architecture foundation](../../../CONTROLLER_ARCHITECTURE_FOUNDATION.md)
- [SW00 workflow dossier](../oem/scan-review-2026-11-13/README.md)
- [background source index and evidence rules](../README.md)

