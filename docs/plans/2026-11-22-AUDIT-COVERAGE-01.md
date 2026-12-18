# AUDIT-COVERAGE-01 — Scope Fence cho review coverage repo-docs
Trạng thái: HUMAN_SCOPE_APPROVED; PLAN_REVIEW_PENDING; CANDIDATE_ONLY; NOT_A_SDK_RETRY_GRANT
Last updated: 2026-11-22

## Task ID
AUDIT-COVERAGE-01, một governance/security tooling review unit, độ nhạy R3. Không phụ thuộc kết quả PASS của SDK; không mang nội dung SDK pending sang unit mới để review.

## Goal
Thiết kế và chuẩn bị bản vá có regression evidence để future grants có thể audit consumer code trong repo-docs: diff thực tế, HEAD/branch/base, scope, index và receipt đều được kiểm chứng. Không tự mở lại SDK-SLICE-01.

## Context
Nguồn: SDK-SLICE-01-evidence-disposition.md; SDK-SLICE-01-review-assessment.md; audit_claude.sh load_grant/collect/validate_batch_scope/plan_snapshot/code_snapshot/check_code; test_plan_review.py; milestone_workflow.md; AGENTS13/19/20/22/25/27.

Workspace root không có Git. Ba repo lõi và repo-docs là Git repos độc lập. Wrapper hiện thu diff ba repo lõi; path repo-docs có thể vào grant scope nhưng không vào code packet. Governance files ở root cũng chưa có code-diff collector. Đây là hai giới hạn khác nhau; task này xử lý repo-docs, không tuyên bố đã xử lý root-governance audit.

## Files Allowed
Ba file governance đề nghị cho phép sửa đích danh sau khi người dùng duyệt:

1. `scripts/audit_claude.sh`: schema mới có opt-in repo-docs và repo inventory dùng nhất quán cho review/receipts; giữ nguyên semantics legacy.
2. `scripts/test_plan_review.py`: regression offline và integration bằng Git thật trong workspace tạm, CLI/gate fixtures.
3. `docs/milestone_workflow.md`: giải thích schema/coverage, human scope approval khác plan PASS, quy tắc pending không đổi.

Tài liệu/evidence được đề nghị: plan này; docs/plans/AUDIT-COVERAGE-01-checkpoint.md; docs/surveys/AUDIT-COVERAGE-01-results.md; debug_output/AUDIT-COVERAGE-01/; CURRENT_STATE.md và DEBT.md chỉ cho finding có evidence. Không tạo grant JSON/đăng ký ở bước proposal.

## Scope OUT
Không sửa AGENTS.md, CLAUDE.md, prompts, safety/RT rules, gate_local.sh, lock_rules.sh, M1_ACCEPTANCE; không product edits hoặc sửa fixture SDK. Không đổi model/parser/provider/no-tools, timeout, budgets, pending/recovery/arbitration rules, scope authority hoặc quyền commit. Không sửa registered grant/history/report/receipt/ledger, không retry SDK/CHAR/META, không commit/push/merge/hardware/network/install. Không tự deploy hoặc reseal trong giai đoạn chuẩn bị candidate.

## Thiết kế và phương án
Các phương án đã cân nhắc:

- Chỉ từ chối repo-docs: nhỏ và fail-closed, nhưng chưa tạo khả năng review consumer; không đạt mục tiêu dài hạn.
- Opt-in riêng repo-docs: chọn phương án này; giới hạn thay đổi và kiểm chứng được boundary cần dùng.
- Tổng quát hóa mọi repo/root files: mở rộng lớn, nhiều đường đọc dữ liệu và cấp quyền; để task riêng.

Schema mới version2 giữ các field của version1 và thêm duy nhất `additional_bases`: object chỉ cho phép key repo-docs với head40hex/branch không rỗng; không cho repo tùy ý, path traversal, symlink/junction escape hoặc thư mục mật. Ba core bases vẫn bắt buộc. Version1 không được tự nâng schema, không sửa grant bytes hoặc ledger cũ. Không bật repo-docs bằng scope suy diễn.

Inventory active = ba repo lõi cộng repo-docs đã khai báo ở version2. Dùng inventory đó xuyên suốt registration clean/base checks, plan/code packet, scope validation, diff ceiling, HEAD key/context signature, content/index snapshots và check-code. Một review unit chỉ có một repo chứa code thay đổi; evidence root paths không được giả làm repo diff. Với v2, code-bearing scope repo-docs thiếu additional base phải bị từ chối trước launch. Grant v1 chưa chạy có code-bearing scope repo-docs cũng phải bị chặn trước launch, không silently audit ba repo rồi báo PASS. Check receipt v1 cũ giữ semantics cũ; không tạo receipt mới chứng nhận repo-docs qua v1. Pending/deadline gate phải chạy trước mọi nhánh thay đổi coverage.

Receipt schema mới chỉ áp dụng opt-in inventory mới; bind exact grant, tất cả active HEADs và diff/header/index tương ứng. Receipt mới không làm receipt cũ thành chứng nhận repo-docs. Sibling thay đổi, repo thiếu/base sai/dirty ngoài unit, untracked code, diff nhị phân, overflow hoặc path escape phải fail-closed trước paid launch hoặc check-code. Repo-docs baseline/branch sạch phải được executor xác minh; không chỉ tin metadata.

Giữ strict gate ba repo lõi, không gọi đó là consumer acceptance. Future consumer unit vẫn phải chạy configure/build/CTest Release riêng và thu evidence tương ứng. Không tự thêm consumer vào SDK hiện tại.

## Các bước sau khi được duyệt đúng file
- [ ] Chụp hashes governance và audit history trước task; chọn clean isolated workspace ở HEAD đã xác minh, giữ nguyên các workspace đang pending.
- [ ] Hoàn thiện implementation plan R3 và grant của governance task riêng; xin wrapper plan PASS/check-plan theo quy tắc hiện hành trước sửa protected code. Không dùng task SDK làm review context để lấy lại lượt.
- [ ] Viết regression bằng Git thật chứng minh hiện tại repo-docs diff bị bỏ sót; thêm negative cases cho schema/path/base/scope/dirty/index/receipt. Xác nhận RED trước implementation.
- [ ] Sửa candidate ba file trong phạm vi được duyệt; không áp lên bản niêm phong đang vận hành. Không chèn diff sản phẩm giả để code audit thấy thay đổi.
- [ ] GREEN regression: repo-docs change xuất hiện nguyên văn trong packet; sửa file/HEAD/index/scope sau review làm receipt/check-code fail; extra base thiếu/sai/escape bị chặn; old valid three-repo flows còn đúng; pending nguyên trạng chặn review/check/commit; counters và deadline không reset.
- [ ] Chạy syntax, full existing offline suite và Git integration cases. Ghi đúng lỗi cleanup WinError32 nếu tái hiện, không báo full-suite PASS khi chưa đạt; không skip assertion.
- [ ] Tạo exact candidate patch/hash và báo code-review/deploy limitations. Dừng để người dùng xem evidence; không tự deploy/reseal.

## Review và triển khai candidate
R3 yêu cầu review đầy đủ; approval ba file không phải waiver plan PASS/code audit. Wrapper hiện không thu root-governance diff, nên không thể dùng code audit hiện có để chứng nhận candidate này. Nếu chưa có đường review hợp lệ, ghi BLOCKED trước deploy; chỉ một ngoại lệ bootstrap exact patch do người dùng duyệt riêng sau xem patch/evidence mới cho phép deploy. Proposal này không cấp ngoại lệ đó. Không tự đổi reviewer hoặc nới parser để khắc phục giới hạn.

Nếu về sau người dùng duyệt deploy exact patch, phải sao lưu manifest bằng tên riêng không ghi đè, chạy lock_rules.sh qua Git Bash và kiểm 9/9 checksum; không sửa danh sách9. Reseal không cấp quyền SDK hoặc mở pending. Strict Windows/MSVC Release gate phải được ghi đúng evidence/limitations, giữ PENDING_LINUX_HW.

## Risks
Chỉ thêm repo vào packet mà bỏ sót index/signature/check-code sẽ tạo false PASS. Thay inventory có thể làm receipt legacy sai; phải version và kiểm regression. Root-only code audit limitation vẫn tồn tại. Task này không hứa khắc phục độ tin cậy output reviewer hoặc mở lại SDK. Nếu diff candidate quá lớn để review rõ, báo split trước triển khai; không mở scope ngầm.

## Done Criteria
Candidate có coverage repo-docs đầy đủ, RED/GREEN và regressions có evidence, schema/receipt compatibility rõ ràng, không đọc secrets hoặc thay protected files vận hành. Deploy chỉ có thể được báo khi có đúng quyền và verification riêng; nếu chưa deploy phải ghi CANDIDATE_VERIFIED_NOT_DEPLOYED hoặc BLOCKED_REVIEW. SDK-SLICE-01/CONTRACT-PKG, CHAR-02 và META giữ nguyên grant/report/counters/pending/deadline. Không local commit.

## Approval boundary
User ngày 2026-11-22 trả lời “tiếp tục” ngay sau danh sách đích danh ba file ở Files Allowed và giới hạn candidate. Quyền này cho phép chuẩn bị candidate sau plan PASS/check-plan; không bao gồm deploy/reseal, waive review hoặc chạy lại SDK. Đây là task governance độc lập, không phải grant thay thế nội dung SDK pending.

## Execution details — concretization within the approved fence

Execution inline because schema/collector/receipt changes are one coupled unit; not parallel implementation. Apply executing-plans, test-driven-development and verification-before-completion. No commits despite generic skill defaults.

Review workspace: debug_output/AUDIT-COVERAGE-01/review-workspace/. Candidate workspace: debug_output/AUDIT-COVERAGE-01/candidate/. Each of the three candidate relative paths is the exact Files Allowed path mirrored under candidate; do not overwrite the operational root or the sealed review copy. Git test repos and mock CLI/gate fixtures live under task-owned temporary directories only, never original audit namespaces. Test commits, where needed to build fixture history, are confined to those disposable fixture repos; no commit in any actual project repo.

Review uses the unchanged operational v1 wrapper copied byte-for-byte to the isolated workspace. The candidate adds v2 support for future grants; registering this governance review uses v1 and scopes only the three root governance paths plus task evidence, not repo-docs product paths. New grant ID AUDIT-COVERAGE-01 / unit COVERAGE, R3, 4h / max5 launches; plan2/code2/conditional arbitration1 remain the wrapper limits. local_commit=false, r1_local_commit=false. Grant JSON is recorded once under isolated docs/plans/AUDIT-COVERAGE-01.json. Approval reference is metadata, not authentication. On exit21 no further live model, product edits, candidate edits, recovery or new grant for the same content. On exit20 report rationale/verdict and stop. No automatic recovery is part of this task.

Isolated branches and bases:
- core: audit/coverage-01-core at 7f35b9d47619e22b0bc8a05e011f262b2dde1ee5;
- contracts: audit/coverage-01-contracts at 053982fdd9bed66688ea129036ee38969e3c1048;
- hardware: audit/coverage-01-hardware at c2957cecd2168d9f16f528cdcf676d977219c37a;
- repo-docs context only, no scope to edit its real worktree: audit/coverage-01-docs at 1005ff1a93f028f3aa54991de684306cf9770582.

Offline regression matrix, implemented in the existing candidate test file:
1. Real Git v2 four-repo fixture: register clean matching bases, edit an allowlisted repo-docs CMake/C++ fixture, collect packet and diff count, generate a mocked valid code review/receipt, stage exact diff, check-code succeeds. Then change repo-docs working tree, index or HEAD individually: check-code rejects each stale evidence case.
2. Mismatched branch/base, missing additional repo, symlink/junction escape, out-of-scope diff, dirty sibling, untracked file, binary diff, gitlink and multi-repo unit must reject without a reviewer launch. Pending unit must block before paid launch; deadline/calls/history remain unchanged.
3. v2 schema additional_bases is mandatory object (empty allowed for three-repo-only v2); only repo-docs key allowed. Reject unknown field/version, forbidden repo key and malformed base. v1 bytes and existing registered grants stay immutable. New v1 code-bearing repo-docs review refuses before launch; legacy check-only receipt behavior is not broadened to cover repo-docs.
4. Tamper new receipt inventory/version, additional repo HEAD/diff/index, grant bytes or copied history: check-code rejects. Three-repo v1 normal receipt/check flow still works. No receipt format is accepted by guessing an inventory from its length.
5. Mocked reviewer/gate never calls a live model. Assertions count actual Git evidence, not mocked collect output. Existing regression suite remains intact; full suite errors are reported, not suppressed. Configure test temp roots under debug_output/AUDIT-COVERAGE-01/temp to avoid unrelated host paths; preserve logs on failure.

RED: python candidate/scripts/test_plan_review.py <new test class selector> against the unchanged wrapper copy must expose the omitted repo-docs diff and unsupported v2 behavior. GREEN: same selected tests after candidate wrapper change. Full regression: python candidate/scripts/test_plan_review.py; Bash syntax: Git Bash -n candidate/scripts/audit_claude.sh; compile embedded Python with compile(), without writing operational scripts. Produce candidate.patch (three paths only), SHA256 manifest, exact test logs/counts and baseline comparison.

This task ends CANDIDATE_VERIFIED_NOT_DEPLOYED only if evidence supports all assertions; otherwise BLOCKED_REVIEW or TEST_FAILURE. Code audit of these root-only governance changes is not supported by the existing collector and will not be faked using a product diff. No strict product gate or code audit PASS is claimed for merely passing offline tooling tests. Further deploy/bootstrap authorization is a later explicit exact-patch decision, absent here. No code-audit launch is made on a zero product diff. Preserve PENDING_LINUX_HW and all historical pending units.
