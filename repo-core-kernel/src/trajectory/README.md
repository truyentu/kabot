# M-TRJ — trajectory reservation
Trạng thái: STRUCT-01 — PLACEHOLDER_NOT_IMPLEMENTED
Last updated: 2026-11-22

## Responsibility / IN
Giữ chỗ profiles/interpolation/coordinated motion (F013..F017,F019; F039/F076 khi có use-case). F018 hold/override/stop thuộc M-RT và là boundary cần phối hợp, không đổi owner feature. PTP/LIN/CIRC/blend và external axes là các future review units riêng.

## Scope OUT
Không implement algorithms/classes/API/schema/build target; không recipe/job/UI/inference/driver ownership. Không copy executor mutex/sleep/log/throw vào RT hoặc gọi servo trực tiếp. ABI11 slots không chứng minh loader/solver hỗ trợ hơn6R hiện tại.

## Dependencies / handoff
Non-RT construction/preflight tách khỏi future RT sampling. Inputs cần immutable validated robot/config/limits, units/frame/time và supported geometry rõ ràng. Math qua M-KIN/public declarations; fixed samples theo M-CON khi boundary được duyệt. Không import app/hardware source. Future RT sampling dùng fixed storage và không heap/mutex/throw/I/O; mọi publication giữ Shield/E-stop/freshness route, fail-closed. C05 app/core loading chưa có contract implementation.

## Evidence / tests / OPEN
[PTP walkthrough](../../../repo-docs/structure/boundary-walkthroughs.md) và source hashes trong debug_output/STRUCT-01/source-evidence.json ở workspace root: old KRL PTP có local opt-in Double-S simulation; không suy ra LIN/G-code/home dùng cùng profile. Khảo sát không chứng minh runtime/safety correctness.
Trước port: bounded characterization và expected oracle độc lập cho endpoint/v/a/j/phase continuity, short/reverse/zero/coupled-axis cases; kiểm tra config/sign/units/overflow. Future fixtures/characterization đặt trong core/tests theo grant riêng, chưa tạo tests giả. Sampling allocation/call graph và Linux timing cần evidence riêng. Giữ PENDING_LINUX_HW; chưa hứa motion end-to-end từ task khảo sát đầu tiên.
