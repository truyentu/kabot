# M2-03 — Evidence for independent plan arbitration
Trạng thái: SUBMITTED_FOR_ARBITRATION — không phải quyền tự bỏ qua verdict.
Last updated: 2026-11-21

## Source and scope
Plan: docs/plans/2026-11-21-M2-03-geometric-jacobian.md, giữ nguyên bytes/hash từ vòng primary thứ hai. Primary report/receipt: .audit/plan/latest_review.md và .audit/plan/latest_receipt.json, không sửa. Đây là một lượt phân xử riêng do người dùng duyệt trong ORCH-05; không tạo lại hai vòng primary. Không đề nghị triển khai/commit hay chứng nhận safety.

## Disputed finding F1 — sign on axis
Primary nói phần định nghĩa chỉ ghi z thuần, thiếu sign. Trong phần Goal của đúng plan đã review, nguyên văn có:

```text
Với `theta_i = sign_i*q_i + theta_offset_i`, cột i là:
o_i = origin của frame trước khớp i, biểu diễn trong base
a_i = sign_i * z của frame trước khớp i, biểu diễn trong base
Jv_i = a_i cross (p_base_tcp - o_i)
Jw_i = a_i
J[6*r+i] = thành phần hàng r, cột i
```

Do a_i đã chứa sign_i, cả Jv_i và Jw_i cùng nhận sign. Risks và test đổi sign đảo cột phù hợp công thức này. Việc nhận xét rằng a_i chỉ là z không khớp source hiện có; không cần thay toán học hoặc tolerance để xử lý nhận xét đó.

## Finding F2 — administrative status
Đúng là header còn PROPOSED/chờ phản biện mặc dù đã có hai lượt. Đây là thông tin trạng thái, không đổi API, toán, fail-closed hoặc phạm vi. Giữ nguyên plan hiện tại để phân xử đúng nguồn thay vì sửa sau audit rồi tái sử dụng receipt cũ. Góp ý status là MINOR; trạng thái review có artifact/receipt riêng và có thể bàn giao rõ cho người dùng mà không chặn thiết kế.

## Independent arithmetic evidence for the earlier golden dispute
Đã kiểm tra bằng Python thuần với phép trừ vector và cross product số nguyên, không import FK/Jacobian production:

| Case | Origins trước khớp | Tip | Jv cột0 | Jv cột1 | Jv cột2..5 |
|---|---|---|---|---|---|
| Phẳng q=0 | o0=(0,0,0), o1=(100,0,0), o2..5=(300,0,0) | (300,0,0) | (0,300,0) | (0,200,0) | (0,0,0) |
| Phẳng q0=PI/2 | o0=(0,0,0), o1=(0,100,0), o2..5=(0,300,0) | (0,300,0) | (-300,0,0) | (-200,0,0) | (0,0,0) |
| Phẳng TCP local x=10 | như case phẳng q=0 | (310,0,0) | (0,310,0) | (0,210,0) | (0,10,0) |
| Không đồng trục | o0=(0,0,0), o1=(10,0,20), o2..5=(50,-30,20) | (50,-30,20) | (30,50,0) | (0,0,40) | (0,0,0) |

Case phẳng mọi axis=(0,0,1). Case không đồng trục axis0=(0,0,1), axis1..5=(0,-1,0). T0 có translation (10,0,20) và Rx(PI/2). Translation local link1=(40,0,30) qua rotation thành (40,-30,0); do đó p=(50,-30,20), p-o1=(40,-30,0), cross((0,-1,0),(40,-30,0))=(0,0,40). Primary vòng2 đã đồng ý toàn bộ các số golden này.

## Remaining boundaries
Không có product implementation trong task điều phối này. Các tiêu chí regression, MSVC Release, strict gate và code audit vẫn bắt buộc khi M2-03 được duyệt triển khai. Giữ PENDING_LINUX_HW và human safety review trước hardware/merge. Hai vòng primary và mọi report cũ giữ nguyên; phân xử có thể từ chối nếu tìm thấy MAJOR/BLOCKER khác hoặc bằng chứng chưa đủ.
