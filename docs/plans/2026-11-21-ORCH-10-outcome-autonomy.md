# ORCH-10 — Outcome-based autonomy V3
Trạng thái: AUTHORIZED_POLICY_MIGRATION — phê duyệt trực tiếp phương án V3; không product grant/Claude PASS.
Last updated: 2026-11-21
## Task ID
ORCH-10. Người dùng đồng ý Codex chủ động theo roadmap, giao quyền theo kết quả, review theo rủi ro và giảm can thiệp. Đây là quyền chuyển chính sách; không dùng V2 budget2/2 làm vòng xin duyệt mới, không sửa lịch sử cũ.
## Goal
Một grant hữu hạn theo kết quả cho phép Codex tự chia bước, kiểm chứng, commit có điều kiện và tiếp tục; giữ safety/evidence. V3 namespace độc lập V2, bounded task membership và deadline không reset theo HEAD/hash/resume.
## Files Allowed
AGENTS.md(<60 dòng); scripts/audit_claude.sh(grant/namespace/budget/pending/receipt); scripts/test_plan_review.py(giữ50 tests và thêm regression); docs/milestone_workflow.md(schema/risk/flow/recovery); CURRENT_STATE.md(evidence/trạng thái). Plan này là ngoại lệ tài liệu. Target governance450–750, cap800 gồm plan; product/public header diff0.
## Scope OUT
Không code sản phẩm, commit/push/merge/reset/clean/hardware, runner mới, model/provider/prompt/tools/gate/lock script, manifest list9, secrets/private hoặc controller ngoài workspace. Không sửa roadmap/index/accepted ADR; không tự đăng ký product grant, xóa ledger hoặc giả PASS.
## Risks
Grant JSON/approval reference chỉ consistency metadata, không tự chứng minh quyền; registration chỉ được dùng khi có phê duyệt thật đúng scope. Task/grant mới không được tự sinh để né budget. R1/R2/R3 theo tác động thực tế, protected-path floor chỉ mức tối thiểu.
Count là reserved wrapper launches kể cả lỗi, không physical API calls/dollar cap. CLI phụ vẫn là hạn chế; không khẳng định sửa hết protocol. REVIEW_PENDING chặn unit/dependents/commit; chỉ R1 độc lập có isolation mới tiếp tục. Scope/safety/authorization integrity dừng đợt.
## Done Criteria
1. JSON registration: đủ version/id/approval/goal/roadmap/scope/OUT/bases/tasks/API/DoneCriteria/commitflags,1–12 unit,<=4h,<=25 launches. Freeze bytes/start, bind approval registry; resume không reset; clean matching baseHEADs; changed grant/path/task/schema chặn.
2. CLI --register-batch <json> và --batch <json> --task <id> trước operations cũ; artifacts .audit/batches/<id>/tasks/<unit>/, lock chung .audit/audit.lock. Legacy paths/verdict/budget giữ nguyên. Mỗi approvedunit2plan/2code/1arbitration attempted launches; head/hash không tạo lượt, reserve trước model.
3. Grant/task supplieddata có trong request và evidence/receipt binding; staging-independent snapshot/check-code giữ nguyên bảo vệ. Paid21 lưu REVIEW_PENDING, cấm retry live/check-plan/check-code PASS cũ; check-only không model/gate/state writes. Deadline/quota fail-closed; executor kiểm tra dependency completion/branch/approval riêng.
4. AGENTS/workflow mô tả R1 relevantchecks+selfreview và explicit R1commitgrant; R2 mandatory meaningful-unit plan/code review; R3Shield/RT/hardware/governance nhạy cảm giữ strict và human trước merge/hardware. Characterization/controller evidence→module/debt→SDK/binary consumer build không checkout core source; scope/ABI không mở ngầm.
5. RED/GREEN regression grant immutability/resume/membership/dependency/schema/quota/failurecount/legacypreservation/pending/requestdata/read-only; actual Git batch PASS→stage/check→commit→stale và outside-scope/pending chặn. Full regression, Bash/Python syntax, scope<=800, oldaudit hash preservation/productclean HEAD unchanged.
6. Sau checks archive manifest cũ nguyên byte tên riêng, gọi lock_rules.sh theo quyền có sẵn, verify9/9. Governance migration được human duyệt trực tiếp, kiểm chứng offline + independent read-only review; không gán Claude codePASS. Kết thúc chưa có product grant.
## Context
ROADMAP.md còn Proposed/index cũ; CURRENT_STATE ghi M2-03 core7f35b9d47619e22b0bc8a05e011f262b2dde1ee5/contracts053982fdd9bed66688ea129036ee38969e3c1048/hardwarec2957cecd2168d9f16f528cdcf676d977219c37a sạch; giữ M2-DEBT01..03/PENDING_LINUX_HW. Root không Git repo. Root owns wrapper/tests/status; docs agent owns AGENTS/workflow, sau đó independent spec/quality review. Trình tự: baseline→tests RED→wrapper/docs GREEN→review/fix→fullchecks→reseal→báo actual evidence; không bắt đầu milestone sản phẩm.
