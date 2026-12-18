# ORCH-06 — Milestone autonomy with conditional local commits
Trạng thái: PROPOSED_FOR_REVIEW — chỉ tài liệu; chờ Claude phản biện và người dùng duyệt Scope Fence cuối.
Last updated: 2026-11-21

## Task ID
ORCH-06. Task điều phối riêng, chưa phải quyền triển khai milestone M2. Workspace gốc không phải Git repo; không tạo branch giả cho tài liệu gốc. Ba repo sản phẩm giữ nguyên HEAD và branch trong task này.

## Goal
Người dùng duyệt một Milestone Fence hữu hạn; Codex tự lập/review plan từng task, triển khai, chạy gate/audit, commit cục bộ có điều kiện và tiếp tục task kế tiếp trong cùng phiên. Người dùng chỉ quyết định ngoại lệ và nghiệm thu cuối đợt. Không buộc New Thread hoặc duyệt commit lại sau mỗi task nằm trong grant đã duyệt.

ORCH-06 cung cấp quy định, mẫu fence/checkpoint và bằng chứng máy kiểm tra trước commit. Agent hiện tại thực hiện vòng điều phối; không xây daemon, scheduler hoặc bộ chạy tự khởi động lại. Không hứa chạy vô hạn hay tự sống lại khi app/phiên bị ngắt.

## Files Allowed
Sau khi người dùng duyệt đúng plan cuối, chỉ sửa/tạo 5 file sau:

1. `AGENTS.md`: thay các điểm dừng mâu thuẫn bằng ngoại lệ milestone được duyệt; vẫn dưới 60 dòng.
2. `scripts/audit_claude.sh`: ghi code receipt mới và thêm `--check-code` chỉ đọc, không gọi model/gate và không ghi audit history/budget.
3. `scripts/test_plan_review.py`: giữ các regression hiện có; thêm test code receipt, index matching, provenance và invalidation bằng workspace tạm.
4. `docs/milestone_workflow.md`: mô tả luồng, mẫu Milestone Fence, checkpoint, exception report và hướng dẫn phục hồi. Đây là hướng dẫn/mẫu; quyền thực thi nằm trong AGENTS.md đã niêm phong và fence cụ thể được người dùng duyệt, không phát sinh quyền từ nội dung tự sửa.
5. `CURRENT_STATE.md`: ghi tiến độ ORCH-06, kết quả kiểm thử và trạng thái chờ duyệt milestone cụ thể; giữ nguyên lịch sử M2-03 và PENDING_LINUX_HW.

Plan hiện tại là ngoại lệ tài liệu `docs/plans/*.md`. Mục tiêu diff điều phối 300–650 dòng thêm+xóa, không padding; nếu vượt 800 thì dừng và trình người dùng duyệt tách phần việc trước triển khai tiếp, không tự thêm file vào scope. Public header thay đổi 0 dòng; product diff 0 dòng. Không thay manifest 9 file thành tập file khác. Gọi lock_rules.sh chỉ sau duyệt thay đổi điều phối theo quyền reseal hiện có, giữ manifest cũ nguyên byte tên riêng.

## Scope OUT
Không sửa core/contracts/hardware, không triển khai M2-04 hoặc chọn mặc nhiên 3–5 task sản phẩm, không commit/push/merge trong ORCH-06. Không sửa safety/RT rules, prompt/model/tools, gate, lock_rules.sh hoặc acceptance. Không bỏ kiểm tra, nới tolerance, thay đổi MAX_ROUNDS=2, tạo vòng review mới bằng Task ID/HEAD/commit rỗng hoặc sửa lịch sử audit. Không chạy máy thật, thay đổi ABI ngoài fence, đọc secrets, auto reset/clean/amend/force. Không tích hợp bộ runner bên ngoài trong task này.

## Risks
- Grant milestone phải hữu hạn và có bằng chứng người dùng duyệt; file do agent tự viết không chứng minh người dùng đã đồng ý. Mất hoặc mơ hồ bằng chứng ủy quyền thì dừng phần phụ thuộc quyền; không coi thời gian trôi qua là đồng ý.
- Code receipt là bằng chứng nhất quán trong workspace, không phải chữ ký mật mã chống người có quyền ghi. Không tự viết/chỉnh receipt để mở quyền; chỉ wrapper sinh receipt sau gate strict và audit code hợp lệ exit0. PASS cũ không có receipt mới không tự được nâng cấp.
- Git staging đổi porcelain status nhưng không đổi nội dung. Receipt dùng snapshot nội dung chuẩn hóa độc lập staging, đồng thời vẫn dùng cơ chế phát hiện thay đổi trong lúc review hiện có. Không tái dùng signature phụ thuộc porcelain làm check sau staging.
- Phê duyệt milestone không bỏ trách nhiệm safety: Shield/E-stop/fail-closed, RT rules, public API boundary và human safety review trước merge/nghiệm thu vẫn giữ. Chỉ local commit được cấp có điều kiện; không cấp deploy/hardware/push/merge.
- Dừng giữa nhiều repo có thể chỉ commit được một phần. Không rollback/amend/reset hoặc tiếp tục task mới. Ghi nhận phần đã commit, đối chiếu receipt và index còn lại để báo ngoại lệ; pilot ban đầu chỉ cho mỗi task sửa một repo để tránh giao dịch Git đa repo.
- Checkpoint có thể lệch so với Git/artifact sau crash; Git HEAD/tree và artifact wrapper là bằng chứng đối chiếu, checkpoint không được dùng để ghi đè lỗi hoặc reset budget.
- Lượt plan/code vẫn gắn bộ HEAD ba repo. Chỉ commit nội dung thật đã PASS theo grant mới tạo HEAD tiếp theo; không commit khi code/plan chưa PASS để thoát hết lượt. ORCH-06 không khởi chạy milestone sau khi tự đổi luật.

## Done Criteria
### 1. Quy định ủy quyền và ranh giới
AGENTS.md phải nêu ngoại lệ ưu tiên rõ ràng cho mọi chỗ hiện có mâu thuẫn: một phiên/một task; cấm commit; dừng sau audit PASS; duyệt từng Scope Fence trong phiên; chỉ human đổi HEAD mới có chu kỳ mới; bắt New Thread sau mỗi commit. Chế độ task đơn hiện tại vẫn dùng nếu không có Milestone Fence được duyệt. Ngoại lệ không áp dụng khi audit lỗi hoặc NEEDS_FIX chưa giải quyết.

Một Milestone Fence cụ thể do Codex chuẩn bị, Claude review bằng wrapper, rồi người dùng duyệt một lần trước khi chạy. Fence có ID, mục tiêu quan sát được, repo/branch/base HEAD, danh sách 3–5 Task ID và phụ thuộc, loại feature/refactor riêng, task scope/phạm vi file hoặc thư mục hẹp, public API được phép, Scope OUT, tiêu chí nghiệm thu và evidence yêu cầu, quyền commit cục bộ, giới hạn dừng. Không tự thêm task hoặc tăng quyền sau duyệt.

Ngân sách đợt pilot: tối đa 5 task đã liệt kê, tối đa 4 giờ wall-clock từ lần bắt đầu đầu tiên (resume không reset), tối đa 2 vòng plan + 1 phân xử theo điều kiện hiện có và 2 vòng code mỗi bộ HEAD; tổng tối đa 25 lời gọi model nếu tất cả 5 task dùng đủ. Review fence ban đầu dùng ngân sách plan hiện có theo bộ HEAD và được tính chung, không có budget ngầm mới. Trước lời gọi hoặc bắt đầu task mới kiểm tra ngân sách; hết thì checkpoint và dừng. Không thể cưỡng bức kill lời gọi đang chạy chỉ bằng quy định này; khi lấy lại điều khiển phải dừng trước bước mới.

Giữ trần 800 dòng product diff/task trên ba repo; mục tiêu 150–400, task nhỏ không padding, 2–5 file/task và public header mới/sửa dưới 100 dòng trừ ngoại lệ cụ thể đã duyệt. Giữ feature/refactor tách task; ngoài scope ghi DEBT, không xử lý tiện tay. Pilot mỗi task chỉ sửa một repo; nếu cần task đa repo phải xin sửa fence trước.

### 2. Luồng chạy không cần duyệt lặp lại
Điều kiện tiên quyết trước khi grant milestone pilot có hiệu lực: hoàn tất chẩn đoán ORCH-07/ORCH-08 với ít nhất một lần gọi thật qua wrapper sinh báo cáo có Findings/Rationale/verdict hợp lệ, không phải fixture offline, không có tool-call hoặc lỗi CLI/protocol. Biên bản phải phân biệt protocol hợp lệ với verdict ngữ nghĩa: NEEDS_FIX hợp lệ vẫn yêu cầu sửa plan, không đủ quyền triển khai; một lần trả đúng không chứng minh lỗi gián đoạn đã hết. Evidence ORCH-08 đã ghi request model claude-fable-5-2/tools0 và response text/end_turn không markup, HTTP200, wrapper exit10; artifact tại debug_output/ORCH-08/metadata.d72c6883359c4ac380ab0552252b73fd.json và .audit/plan/history/20261121T141256-ea6a662267a24f2f8550409f9d12823d/review.md vòng1. Đây là điều kiện kiểm chứng reviewer hoạt động, không phải kết luận đã chữa dứt điểm đường proxy/model.

Trước khi kích hoạt pilot còn phải có plan ORCH-06 cuối PASS và được người dùng duyệt triển khai, offline checks/reseal ORCH-06 đạt, fence pilot cụ thể được Claude review PASS rồi người dùng duyệt, và --check-plan của fence còn khớp đúng ngữ cảnh ngay trước thực thi. Nếu có lỗi CLI/protocol mới hơn evidence hợp lệ thì không kích hoạt grant; dừng để xử lý lỗi. Khi đang chạy mà gặp exit1/2/3/20/21 thì dừng ngay, không tự retry tiêu hao ngân sách để săn PASS; người dùng quyết định lần tiếp tục. Rủi ro lỗi gián đoạn và mọi lời gọi thực đã phát sinh đều được tính trong giới hạn ngân sách đợt, không cấp lượt ngầm để thử kết nối.

Sau grant, Codex lập subtask plan có đủ 7 mục wrapper yêu cầu, tự review qua `./scripts/audit_claude.sh --plan <file>`, xử lý NEEDS_FIX và phân xử đúng budget hiện có. Nếu PASS và plan nằm trọn fence, không cần human duyệt lại; chạy `--check-plan <file>` ngay trước sửa code. Không đổi plan/context giữa check và bước bắt đầu triển khai. Đổi mục tiêu/phạm vi/quyền hoặc ABI ngoài fence thì dừng xin sửa fence.

Sau TDD/regression có ý nghĩa, chạy gate strict và audit code qua wrapper. Exit10 tự sửa trong scope và review tiếp nếu còn lượt; exit20/2/1/3/21 dừng theo luật hiện có, không retry ngầm hoặc tự coi PASS. Không mở task mới khi task hiện tại chưa hoàn tất. Sau PASS, đóng băng code và context dùng trong receipt đến khi check/commit xong.

Chỉ stage các file đã audit; chạy `git diff --cached --check` và `./scripts/audit_claude.sh --check-code`. Chỉ khi check exit0 và còn grant/ngân sách mới commit cục bộ với Task ID. Không có thao tác stage/commit trong wrapper. Ngay trước commit đối chiếu lại HEAD, scope và staged diff; nếu có thay đổi ngoài dự kiến thì dừng. Sau commit xác nhận parent/tree, repo sạch, sibling HEAD không đổi; cập nhật checkpoint/CURRENT_STATE và tiếp tục task kế tiếp mà không kết thúc lượt trò chuyện. Báo tiến độ ngắn thay vì xin người dùng nhắn tiếp.

Kết thúc đợt là `LOCAL_BATCH_COMPLETE_PENDING_ACCEPTANCE`, không tự gọi là milestone đã nghiệm thu khi còn PENDING_LINUX_HW hoặc tiêu chí khác thiếu evidence. Người dùng nhận bảng task/commit, gate/audit, nợ và phần chưa kiểm chứng. Chỉ nhắc New Thread khi thật sự bàn giao hoặc kết thúc đợt, không sau từng commit trong đợt.

### 3. Code receipt và --check-code
Code audit hiện chưa có receipt máy kiểm tra. Thêm receipt version1 tại `.audit/history/<run>/code_receipt.json` và bản latest tại `.audit/latest_code_receipt.json`, ghi atomic bằng file tạm tên riêng rồi os.replace. Chỉ ghi receipt PASS sau gate strict exit0, CLI thành công, report đúng verdict PASS, budget hợp lệ và kiểm tra snapshot sau review không đổi. NEEDS_FIX/lỗi không phát hành receipt PASS mới; check phải chặn latest PASS cũ nếu ledger/report mới hơn đã thay thế nó.

Receipt chứa `version`, `head_key`, danh sách ba HEAD theo thứ tự cố định, `rounds`, `exit_code=0`, `gate_exit_code=0`, `tool_mode=strict`, model thực dùng, run path nội bộ, SHA-256 request/report và `content_signature`. `content_signature` dùng SHA-256 với trường được length-prefix hoặc JSON canonical có tên trường rõ: ba HEAD, diff `git diff --no-ext-diff --no-textconv HEAD --` từng repo, nội dung public headers mà collect đọc, toàn bộ các file context hiện có trong evidence_signature. Không dùng porcelain/staged status hoặc timestamp trong signature này. Chụp snapshot này trước và sau gate/review; khác nhau thì không tạo receipt. HEAD/config/context/public header/diff thay đổi sau PASS đều làm receipt hết hiệu lực.

`--check-code` là nhánh CLI riêng, không gọi model/gate, không tạo/sửa ledger/report/receipt hoặc latest pointers. Nó giữ khóa audit chung trong lúc đọc/kiểm tra để không đụng review song song, chỉ tạo và giải phóng audit.lock như các nhánh khác; stale lock dừng, không tự xóa. Kiểm tra baseline đủ9, receipt strict PASS hợp lệ, provenance paths resolve nằm trong `.audit/history/<run>` (chặn symlink/path traversal), latest receipt khớp bản run, hashes request/report khớp, report `VERDICT: PASS` hợp lệ và khớp `.audit/latest_review.md`, ledger hiện tại đúng head_key/rounds. Snapshot hiện tại khớp content_signature.

Check index từng repo: staged diff `git diff --cached --no-ext-diff --no-textconv HEAD --` phải byte-for-byte bằng reviewed working-tree diff HEAD đã bind trong snapshot/receipt; không có unstaged tracked edits, untracked, binary, gitlink/submodule changes hoặc staged files ngoài audited diff. Trường hợp status staged khác lúc audit nhưng nội dung giống phải PASS. Empty total diff và receipt M2-03 legacy thiếu schema mới phải từ chối. Check không suy ra human grant từ receipt: người thực thi còn phải đối chiếu fence/user approval và giới hạn, không coi code PASS là quyền thay đổi scope.

Exit của --check-code: 0 khi mọi kiểm tra đạt; 20 khi evidence từng hợp lệ nay stale/khác nội dung; 21 khi thiếu/hỏng/schema/provenance/report không hợp lệ; Git/tool/untracked/binary giữ mã lỗi hiện có khi phù hợp. Mọi nonzero dừng, không tạo HEAD mới. Sau commit receipt cũ tự stale theo HEAD, giữ artifact nguyên vẹn.

### 4. Checkpoint và resume
Mẫu checkpoint tại `docs/plans/<milestone-id>-checkpoint.md` ghi grant/fence path+SHA-256 và tham chiếu phê duyệt, start UTC/deadline cố định, task hiện tại/trạng thái, ba HEAD và branch, base HEAD từng task, plan path/hash/receipt lịch sử, code receipt/run/hash, commit/tree/parent nếu có, tổng lời gọi model từ artifact, bước tiếp theo, nợ, PENDING_LINUX_HW và lý do dừng. Bản này là bộ nhớ vận hành, không thay audit ledger hoặc chứng cứ phê duyệt.

Khi context compact, tiếp tục từ checkpoint trong cùng lượt nếu runtime cho phép. Khi phiên bị ngắt và được resume, đọc checkpoint/fence, xác nhận grant vẫn có trong ngữ cảnh/bằng chứng phê duyệt, đối chiếu HEAD/index/artifact và deadline gốc; không reset budget hoặc gọi lại model để tìm lại trạng thái. Commit đã tồn tại thì xác nhận parent/tree rồi phục hồi checkpoint; không commit lần hai. Phát hiện dirty work không thuộc task hoặc không xác định được phase thì dừng báo đúng phần cần quyết định. Tự khởi chạy lại tiến trình là ngoài scope.

### 5. Kiểm thử và niêm phong
Regression mới phải RED trước sửa wrapper, GREEN sau sửa. Giữ 33 test hiện có (gồm hai test isolation từ ORCH-07) và mục đích bảo vệ; fixtures cập nhật chỉ khi schema mới cần thêm bằng chứng, không xóa assertion/skip. Thêm test: PASS receipt sinh sau gate/review thật trong fixture; không sinh khi gate fail/NEEDS_FIX/protocol error; stage-only không invalid; thiếu/legacy/corrupt receipt chặn; đổi HEAD/diff/header/context/checksum chặn; staged thiếu/thừa/unstaged/untracked/binary/gitlink chặn; sửa report/request/path traversal/symlink/ledger/newer review chặn; check không gọi model/gate hoặc đổi artifact/budget; post-commit stale. Dùng mock offline và Git repo tạm cho index/HEAD behavior, không sửa repo sản phẩm để thử.

Kiểm thử chạy `python scripts/test_plan_review.py`; Bash syntax bằng `bash -n scripts/audit_claude.sh`; compile Python payload bằng `compile(..., 'audit_claude.sh:python', 'exec')` như fixture hiện có. Tabletop chạy hai task giả nối tiếp trên Git repo tạm: gate/audit PASS → stage/check → commit → task sau, và nhánh NEEDS_FIX hết lượt phải dừng không commit. Mô phỏng crash sau commit trước checkpoint để kiểm chứng resume không commit trùng. Không gọi trực tiếp Claude; fake reviewer nằm trong fixture subprocess mock.

Sau user duyệt triển khai ORCH-06 và hoàn tất mọi sửa đổi/kiểm thử offline: sao lưu manifest cũ tên UTC+UUID không ghi đè, gọi `./scripts/lock_rules.sh`, xác minh9/9. Nếu sau đó cần sửa lại file niêm phong trong scope đã duyệt thì kiểm thử lại, lưu baseline tiếp theo nguyên byte và reseal đúng quyền trước review tiếp; không reset review. Xác nhận product diff0 và HEAD không đổi. Chưa chạy product gate/build trong review plan này; lúc triển khai điều phối dùng offline tests và checksum phù hợp, không dùng product gate để chứng minh policy.

Kết thúc ORCH-06 báo các file/diff/checks thực tế và trạng thái CHƯA CÓ MILESTONE GRANT, trình đợt sản phẩm cụ thể cho người dùng duyệt ở bước kế tiếp; không lồng quyền tự chạy sản phẩm vào phê duyệt ORCH-06.

## Context
Người dùng phản hồi luồng hiện tại quá thủ công và đồng ý đề xuất lập ORCH-06, Claude phản biện trước khi trình duyệt phương án cuối. Phê duyệt hiện tại là chuẩn bị/review phương án; không tự diễn giải thành quyền sửa bộ điều phối hoặc bắt đầu M2.

M2-03 đã commit cục bộ `7f35b9d47619e22b0bc8a05e011f262b2dde1ee5`, branch `m2/m2-03-geometric-jacobian`; contracts `053982fdd9bed66688ea129036ee38969e3c1048`; hardware `c2957cecd2168d9f16f528cdcf676d977219c37a`. Ba repo sạch khi lập plan. Windows/MSVC evidence trước đó PASS; PENDING_LINUX_HW và M2-DEBT-01..03 vẫn OPEN. Không dùng receipt code mới để chứng nhận ngược M2-03.

AGENTS.md hiện 56 dòng; baseline9/9 mới nhất được reseal trong ORCH-07 sau khi cô lập ambient settings/memory riêng cho plan/phân xử. `audit_claude.sh` có plan/code budget riêng theo bộ HEAD, code audit tự gọi strict gate; code chưa ghi receipt. Plan signature hiện có gồm CURRENT_STATE, protected context, public headers và porcelain; sửa staging sẽ đổi signature đó. Vì vậy receipt code mới cần snapshot nội dung riêng, giữ cơ chế plan/check-plan và budget/arbitration hiện tại.

### Steps sau phê duyệt cuối
1. Ghi Task ORCH-06 vào CURRENT_STATE; viết tests receipt/index/invalidation và xác nhận RED, chưa sửa luật để né test.
2. Thêm snapshot nội dung/receipt/check-code ở wrapper; giữ code verdict/budget, model và review isolation như cũ; chạy regression GREEN.
3. Viết mẫu fence/checkpoint và cập nhật mọi chỗ AGENTS mâu thuẫn; tự kiểm tra <60 dòng, 5 file scope, diff và product HEAD.
4. Chạy toàn bộ offline checks/tabletop; reseal theo quyền đã duyệt, xác minh9/9; đọc lại trạng thái sạch của ba repo.
5. Báo hoàn tất thay đổi điều phối; trình milestone pilot cụ thể cần duyệt một lần. Không commit/push/merge hoặc bắt đầu pilot trong ORCH-06.
