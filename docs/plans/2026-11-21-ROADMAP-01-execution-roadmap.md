# ROADMAP-01 — Roadmap thực thi controller modular, mở rộng theo hướng Intrinsic
Trạng thái: APPROVED_REGISTERED — user “Tôi duyệt Scope Fence ROADMAP-01.”; grant đã đăng ký qua wrapper, R1 documentation only.
Last updated: 2026-11-21

## Task ID
ROADMAP-01; approved/registered V3 documentation batch, R1, tối đa4h từ registration. Ba unit cố định: FEATURES, BOUNDARIES, SEQUENCE. Local commit=false; R1 local commit=false. Không kế thừa quyền hoặc thời hạn SURVEY-01.

## Goal
Tạo bản điều hướng duy nhất nối nhu cầu sản phẩm → tài sản/debt controller cũ → module/contract/IP boundary → milestone → đợt triển khai có evidence. Hàn là ứng dụng đầu tiên; giữ đường mở rộng sang robotics capabilities theo hướng Intrinsic, không tuyên bố compatibility hoặc tự mở dự án framework tổng quát.

## Files Allowed
Chỉ các file sau được tạo/sửa nếu scope này được duyệt:
- docs/plans/2026-11-21-ROADMAP-01-execution-roadmap.md (plan này).
- docs/plans/2026-11-21-ROADMAP-01.json (grant chính xác theo scope này, chỉ tạo/đăng ký sau approval).
- docs/plans/ROADMAP-01-checkpoint.md.
- docs/roadmap/controller-feature-map.md.
- docs/roadmap/controller-module-map.md.
- docs/roadmap/controller-execution-roadmap.md.
- repo-docs/roadmap/ROADMAP.md (đồng bộ định hướng và link roadmap thực thi, giữ mốc cũ/provenance; không tự chuyển toàn bộ target thành approved commitment).
- CURRENT_STATE.md (checkpoint/progress/evidence và next action).
- debug_output/ROADMAP-01/ (source provenance, hashes, kết quả kiểm chứng; không credential hoặc source dumps).

## Scope OUT
Không source/build/dependency/API/ABI/schema changes, không triển khai SDK/motion/AI/HAL/skill runtime. Không sửa accepted ADR, M1 acceptance, governance/rules/prompts/scripts hoặc baseline niêm phong. Không thay safety authority, thresholds hoặc workflow V3. Không tạo JSON grant sản phẩm kế tiếp hoặc bắt đầu thực thi nó. Không commit/push/merge/deploy/hardware/controller launch/install. Không secrets/private/profile/vendor/generated/log reads. Không tái viết lịch sử audit hoặc reset budget. Không dựng full specification cho mọi subsystem tương lai.

## Risks
- Roadmap/architecture cũ có status và timeline chưa phản ánh tiến độ hiện tại; giữ phân biệt old-controller evidence, new-product evidence và target.
- Không biến danh sách source cũ thành feature được human duyệt; các candidate chưa có nguồn thảo luận rõ gắn CANDIDATE/OPEN.
- Không hứa universal IK hoặc thêm robot bất kỳ chỉ bằng YAML; capability/geometry constraints phải rõ.
- Intrinsic là reference kiến trúc, không phải claim đã tích hợp. Phân biệt học pattern, reuse thư viện, adapter và native compatibility; ghi version/commit nếu xác minh được.
- Tách folder/binary không chứng minh IP isolation; consumer CI và access/artifact policy là acceptance tương lai.
- R1 chỉ lập bản đồ/đề xuất. Nếu phát sinh quyết định thay contract/safety/RT/security controls, ghi OPEN cho review unit R2/R3 riêng, không thực thi trong batch này.

## Done Criteria
1. FEATURES: mỗi feature có stable ID, mô tả hành vi, nguồn/provenance, maturity (documented target/candidate/open), old/new evidence và gaps, keep/adapt/rewrite/defer rationale. Bao phủ16 nhóm đã tổng hợp trong hội thoại; không gọi đó là exhaustive audit toàn bộ controller cũ. Việc chưa khảo sát đủ có follow-up rõ.
2. BOUNDARIES (depends FEATURES): mỗi module có trách nhiệm/ngoài trách nhiệm, dependency direction, contract hiện có hoặc đề xuất, owner/source access, mocks và acceptance cho bàn giao. Map các hướng HAL, skills/execution, world model/digital twin, perception/planning, ROS2/Intrinsic adapter theo NOW/NEXT/LATER; không tự cố định API mới.
3. SEQUENCE (depends FEATURES+BOUNDARIES): milestones theo năng lực vận hành và exit evidence; trace mọi feature về milestone hoặc explicit DEFERRED/OPEN. Chọn một vertical slice nhỏ và một đề xuất outcome batch sản phẩm kế tiếp, với dependencies/OUT/Done Criteria. Nêu RF-01..04 phục vụ slice ở đâu; không mặc định SDK là critical path trước khi đối chiếu.
4. Có một entry point roadmap thực thi, feature/module IDs liên kết nhất quán; liên kết từ strategic ROADMAP; không dựng sổ trạng thái song song với CURRENT_STATE.
5. Relevant checks + Codex self-review: links/IDs/dependency cycles/provenance/status consistency, grant bytes/start/deadline/counters, protected checksum9/9, audit artifacts cũ và ba product HEAD/branches/clean status không đổi. Không product build/runtime/coverage/ABI/IP certification claim.
6. M2-DEBT-01..03, SURVEY-DEBT-01..03 và PENDING_LINUX_HW không tự đóng. Bàn giao cả phần OPEN và giới hạn evidence.

## Context
User đã xác nhận định hướng đọc hiểu controller cũ để tránh debt, lean/modular để scale/outsource, bảo vệ source core và giữ hướng mở rộng Intrinsic. Scope Fence sau đó được user duyệt tường minh bằng “Tôi duyệt Scope Fence ROADMAP-01.”; approval chỉ bao phủ batch tài liệu này. SURVEY-01 đã hoàn tất3 unit R1; docs/surveys/ là input, không thay đổi trong đợt đề xuất này.

Sources read-only: CLAUDE.md, AGENTS.md, CURRENT_STATE.md, DEBT.md, safety/RT rules; docs/milestone_workflow.md; docs/surveys/controller-*.md và evidence SURVEY-01; repo-docs/roadmap/, architecture/, decisions/, reference/CYPWELD_INTEGRATION.md; repo-contracts public ABI/schema. Khi cần, chỉ lấy mẫu ordinary source/CMake/tests core/UI tại E:/DEV_CONTEXT_PROJECTs/Robot_controller và workspace hiện tại, không vượt exclusions. Intrinsic official README/docs là reference; không thực thi downloaded code. Lịch sử chưa được lưu phải ghi unknown, không tự dựng lại.

### Execution and review
Một approval cho toàn bộ3 unit; sau approval tạo grant đúng scope/IDs/dependencies/bases trên và đăng ký qua wrapper trước khi sửa deliverables. max_invocations=1 là reservation schema, dự kiến0 reviewer launches cho R1; không gọi Claude chỉ để lấy PASS. Codex tự hoàn tất các bước kiểm tra/sửa tài liệu trong phạm vi, không hỏi mỗi microstep. Dừng khi deadline/quota hết, scope/authorization integrity sai hoặc cần quyết định thật sự ngoài grant; checkpoint không reset budget. Approval scope không tự nghiệm thu nội dung chưa viết hoặc cấp product/commit rights.

### Proposed branch/base — verified at preparation
Workspace root không phải Git repo. Tài liệu repo-docs giữ branch main, không commit trong batch; product repos không đổi branch.

| Repo | Branch | Full base HEAD |
|---|---|---|
| repo-core-kernel | m2/m2-03-geometric-jacobian | 7f35b9d47619e22b0bc8a05e011f262b2dde1ee5 |
| repo-contracts | main | 053982fdd9bed66688ea129036ee38969e3c1048 |
| repo-hardware | m1/simulator | c2957cecd2168d9f16f528cdcf676d977219c37a |
| repo-docs | main | 1005ff1a93f028f3aa54991de684306cf9770582 |

Ba product repos và repo-docs sạch khi chuẩn bị. Kiểm tra lại trước registration; nếu drift thì đối chiếu quyền/scope, không đổi base âm thầm.

### Alternatives considered
- Recommended: feature/module/roadmap alignment trong một đợt tài liệu hữu hạn, sau đó chuyển sang một slice sản phẩm có evidence. Chi phí là một đợt planning; giảm rủi ro chọn sai critical path.
- SDK-first: phù hợp nếu onboarding là blocker ngay; chưa đủ nối toàn bộ feature cũ và hướng Intrinsic với thứ tự sản phẩm.
- Full framework-first: mở HAL/runtime/skill/world model đồng loạt; scope và abstraction quá lớn so với bằng chứng/use-case hiện tại, defer.

### Preparation self-review
Plan đủ7 required sections; approval/status rõ, exact files và unit IDs hữu hạn, API/source/commit OUT. Tại lúc đề xuất chưa tạo/đăng ký grant; sau approval đã đăng ký đúng scope. Không sửa sản phẩm. Việc duyệt lần này xuất phát từ AGENTS §11–14 cho một batch mới; không thêm vòng duyệt theo từng section/microstep của skill khi V3 đã quy định approval theo outcome.
