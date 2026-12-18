# M2-03 — Standard-DH geometric Jacobian Scope Fence
Trạng thái: PROPOSED — chờ Claude phản biện và người dùng duyệt; chưa được triển khai.
Last updated: 2026-11-21

**Goal:** Bổ sung Jacobian hình học base-frame tại TCP cho cấu hình Standard-DH sáu khớp quay, làm nền cho IK.
**Architecture:** Một C++ API fixed-size mới; thuật toán trong src, dùng FK hiện có để kiểm tra input và lấy TCP. Không tích hợp vào Shield hoặc RT loop trong task này.
**Tech Stack:** C++17, std::array, GTest; Windows/MSVC x64 Release với build hiện có.
**Execution:** Sau khi người dùng duyệt, thực hiện tuần tự theo executing-plans; không chia sub-agent, không commit/push.

## Task ID

- M2-03, loại Feature; không gộp refactor.
- Nhánh đề xuất: `m2/m2-03-geometric-jacobian`, tạo từ core HEAD `36bf7c73d9fd6f811bf2d66a9d07bf4998fa7d80` sau khi scope được duyệt.
- Hiện tại core ở `m2/m2-02-standard-dh-fk`; chưa tạo/chuyển nhánh trong lượt lập plan.
- Diff mục tiêu ba repo lõi: 300–450 dòng thêm+xóa; tối đa 500 cho scope này, trần chung 800. Không padding; nếu vượt scope thì dừng để tách task.
- Public header mới dự kiến 25–40 dòng, bắt buộc <100 dòng; không thuật toán inline.

## Goal

Thêm `ComputeGeometricJacobian` cho đúng sáu khớp quay Standard-DH. Kết quả 6x6 row-major, ba hàng đầu là đạo hàm vị trí TCP theo q (mm/rad), ba hàng cuối là angular velocity base-frame theo qdot (rad/s trên rad/s). Đây là geometric Jacobian, không phải đạo hàm Euler RPY và không phải safety verdict.

Với `theta_i = sign_i*q_i + theta_offset_i`, cột i là:

```text
o_i = origin của frame trước khớp i, biểu diễn trong base
a_i = sign_i * z của frame trước khớp i, biểu diễn trong base
Jv_i = a_i cross (p_base_tcp - o_i)
Jw_i = a_i
J[6*r+i] = thành phần hàng r, cột i
```

Không chuẩn hóa hàng tuyến tính theo `jacobian_linear_scale_mm`: trường đó chỉ phục vụ kiểm tra singularity trong Shield hiện có. `J * qdot` trả linear velocity mm/s và angular velocity base-frame rad/s. TCP translation nằm trong flange frame; TCP rotation dùng ZYX như FK. Khi chỉ đổi TCP rotation, Jacobian này không đổi; input rotation vẫn phải hữu hạn.

## Files Allowed

Chỉ bốn file triển khai/bàn giao được phép thay đổi sau duyệt:

| File | Vai trò | Diff dự kiến |
|---|---|---|
| `repo-core-kernel/include/robotcore/kinematics/GeometricJacobian.hpp` (mới) | API declaration + units/frame/failure contract; forward-declare RobotKinConfig | 25–40 |
| `repo-core-kernel/src/kinematics/GeometricJacobian.cpp` (mới) | Validation qua FK, lưu axes/origins, tính Jacobian kiểm tra số hữu hạn | 100–140 |
| `repo-core-kernel/tests/test_geometric_jacobian.cpp` (mới) | Goldens độc lập, finite differences, invalid/overflow/determinism | 170–250 |
| `CURRENT_STATE.md` | Task/scope khi bắt đầu triển khai, evidence và handoff khi kết thúc | 5–15 |

Tài liệu plan này được lưu theo ngoại lệ `docs/plans/*.md`; không thuộc diff sản phẩm. Chỉ wrapper được ghi `.audit/plan/`. Không sửa CURRENT_STATE.md ở giai đoạn chờ duyệt vì receipt ràng buộc context đó. DEBT.md hiện tại chỉ đọc; phát hiện ngoài scope được báo để mở task riêng, không tự mở rộng Files Allowed.

## Scope OUT

- IK solver/DLS/SVD, singularity threshold, wrist branch selection, trajectory và motion commands.
- Sửa/refactor FK hiện có, trích helper dùng chung, sửa SafetyShield hoặc RT loop; không bypass E-stop/Shield.
- Loader/YAML schema/home_position/workspace reachability; giữ M2-DEBT-01..03 OPEN.
- Prismatic, Modified-DH, external axes hoặc số trục khác sáu; không hardcode hình học/limits production.
- ABI C `v0.1.0`/RT ABI 1, repo-contracts, repo-hardware, controller và dependencies/build generator.
- CMakeLists.txt: GLOB hiện tại tự nhận source/test mới. Test mới tự tạo synthetic RobotKinConfig, không cần fixture-path macro hoặc chỉnh fixture hiện có.
- Toàn bộ chín file niêm phong, manifest/checksum, scripts, prompts, rules, audit history/counters; không chạy lock_rules.sh.
- Không commit/push/merge, không đọc nguồn cũ hoặc thư mục mật ngoài workspace. Không chứng nhận hardware safety/Linux RT qua Windows.

## Risks

1. Sai dấu hoặc lấy axis sau link gây sai đạo hàm: lấy origin/axis trước mỗi nhân Standard-DH; nhân sign cho cả Jv và Jw; test riêng từng cột, alpha/offset/sign không tầm thường.
2. Nhầm Euler-rate/body-frame/linear scaling: public contract ghi rõ base-frame geometric Jacobian không scale; oracle angular dùng dR/dq * transpose(R), không trừ Euler angles.
3. Overflow dù mọi input và FK endpoint hữu hạn: kiểm tra từng product, partial sum, tip-origin, từng tích và hiệu của cross product. Tính vào candidate cục bộ, chỉ gán out sau khi hoàn toàn hợp lệ.
4. RobotKinConfig chứa vector/string Non-RT: truyền const reference, không copy, không resize; chủ sở hữu giữ config bất biến suốt lời gọi. Không heap/mutex/throw/I/O trong hàm; không tuyên bố bounded latency trên máy thật.
5. Lặp lại vài phép nhân DH trong implementation mới thay vì refactor FK: chấp nhận trong task nhỏ; golden và finite differences bảo vệ convention. Refactor helper chung cần task riêng.
6. M2 chưa có task list chi tiết trong roadmap: M2-03 là đề xuất lát cắt tiếp nối loader/FK hiện có, không coi việc hoàn tất nó là hoàn tất M2 hay nghiệm thu M1.

## Done Criteria

- [ ] Có duyệt đúng Scope Fence cuối trong phiên hiện tại; ngay trước sửa source chạy `./scripts/audit_claude.sh --check-plan docs/plans/2026-11-21-M2-03-geometric-jacobian.md` và chỉ tiếp tục khi exit 0. Nếu receipt lệch do plan/code/context/HEAD thay đổi thì dừng để xử lý theo AGENTS.md, không bỏ kiểm tra.
- [ ] Ba repo lõi ban đầu sạch, HEAD khớp Context; tạo đúng nhánh đề xuất và ghi M2-03/scope vào CURRENT_STATE.md sau bước receipt.
- [ ] API mới chỉ khai báo `using GeometricJacobian = std::array<double,36>` và hàm dưới đây, cùng comments/#includes/forward declaration; không thay API hiện có:

```cpp
bool ComputeGeometricJacobian(const RobotKinConfig& config,
    const std::array<double,6>& q, const std::array<double,3>& tcp_xyz_mm,
    const std::array<double,3>& tcp_rpy_rad, GeometricJacobian& out) noexcept;
```

- [ ] Input policy khớp FK: đúng count=6 ở config/dh_table/joints; Standard-DH; revolute; DH a/alpha/d/theta_offset/sign/q_min/q_max hữu hạn, sign +/-1, q_min<q_max; q và hai vector TCP hữu hạn. Không clamp hoặc từ chối q chỉ vì ngoài joint limits: Shield chịu trách nhiệm giới hạn chuyển động. Không truy cập phần tử trước khi FK xác nhận shape hợp lệ.
- [ ] Mọi lỗi trả false, giữ out nguyên vẹn. Rank-deficient/singular geometry hợp lệ vẫn trả true: hàm trả derivative, không quyết định an toàn.
- [ ] Regression test mới bắt được sáu nhóm lỗi: indexing/sign/axis, TCP/frame/units, NaN/Inf và shape, overflow, thay đổi output khi fail, và singularity bị từ chối sai. Goldens có origin/axis lệch và TCP offset; finite differences kiểm tra cả sáu cột.
- [ ] GTest mới và toàn bộ CTest hiện có PASS trên Windows/MSVC Release với build Visual Studio 17 2022 x64 hiện có; không đổi generator hoặc nới tolerance/skip test.
- [ ] Chạy `git -c safe.directory=<repo-absolute> -C <repo> add -N -- <file>` cho từng file mới trước gate/audit; diff core <=500 và header <100 dòng, contracts/hardware không diff.
- [ ] `./scripts/gate_local.sh --strict` exit 0; audit code chỉ qua `./scripts/audit_claude.sh`, strict/no-tools, tối đa hai vòng theo bộ HEAD; phản ứng đúng mọi exit theo AGENTS.md. Audit chưa PASS thì không tuyên bố hoàn tất.
- [ ] Giữ `PENDING_LINUX_HW` cho PREEMPT_RT timing và GCC coverage; bàn giao file/diff/tests/verdict/giới hạn, dừng chờ duyệt commit riêng. Không chạy build/gate trong lượt chỉ review plan.

## Implementation Steps

1. Sau receipt/approval, tạo nhánh và cập nhật trạng thái trong scope. Thêm header declaration cùng regression test trước implementation; build target test mới để xác nhận RED vì thiếu định nghĩa hàm, không đổi test cũ.
2. Thêm implementation tối thiểu trong .cpp. Gọi ComputeForwardKinematics(config,q,tcp_xyz_mm,tcp_rpy_rad,local_tip); false thì trả false. Hàm đó hiện xác nhận toàn bộ shape/config/input. Dùng std::array fixed-size lưu sáu origin và signed axis từ transform hiện tại, rồi nhân link Standard-DH bằng vòng lặp kiểm tra từng product/partial sum. Mỗi khớp dùng dh_table.params làm nguồn chuẩn, không dùng bản sao JointConfig.dh.
3. Lấy p từ local_tip[3,7,11]. Kiểm tra từng phép trừ p-o và mọi phép toán cross product; ghi đủ 36 phần tử của candidate. Chỉ khi tất cả hữu hạn mới gán out=candidate và trả true; không alloc/copy config hay log.
4. Chạy GTest mới và cả CTest, kiểm tra diff/header/file fence rồi strict gate và audit code theo wrapper. Nếu audit trả 10, sửa trong scope, thêm regression có ý nghĩa và chạy lại gate/audit trong giới hạn; các exit dừng thực hiện đúng AGENTS.md.
5. Cập nhật CURRENT_STATE.md với kết quả thực, giữ nợ Linux và nợ M2 hiện có; dừng báo người dùng, không commit.

## Verification Design

Tất cả hình học sau là synthetic test data nằm trong test, không phải robot/limits production. Tạo config count=6, joints.resize(6) ở setup Non-RT; defaults DH có bounds [-PI,PI].

- **Golden phẳng:** a0=100,a1=200, mọi DH còn lại bằng 0, sign=+1. q=0, TCP=0: hàng y của Jv là {300,200,0,0,0,0}; hàng x và z đều bằng 0; Jw_z mọi cột bằng 1. Cột1 của Jv là vector (0,200,0), không phải (200,0,0). Khi q0=PI/2: hàng x của Jv là {-300,-200,0,0,0,0}, hàng y và z bằng 0. Tolerance linear 1e-9, angular 1e-12. Bắt nhầm row/column và post-link axis.
- **TCP/sign/offset:** tại q=0 thêm TCP local x=10: hàng y của Jv là {310,210,10,10,10,10}; hàng x và z đều bằng 0. Cột1 là (0,210,0), cột2..5 là (0,10,0). Đổi sign từng khớp tại q=0 phải đảo cả cột đó; theta_offset0=PI/2 phải xoay golden như q0=PI/2. Dùng RPY không zero xác nhận chỉ rotation TCP không đổi kết quả.
- **Golden không đồng trục:** a0=10,d0=20,alpha0=PI/2,d1=30,a1=40,q=0,TCP=0: p=(50,-30,20); origin trước khớp1 là (10,0,20), giữ cả d0=20. Jv cột0=(30,50,0), cột1=(0,0,40); Jw cột0=(0,0,1), các cột sau=(0,-1,0). Các cột2..5 có Jv=(0,0,0). Bắt nhầm frame/trục.
- **Finite difference:** synthetic DH với a,d <=1000 mm, alpha/offset/q khác zero, sign xen kẽ +/-1 và TCP xyz/RPY khác zero. Dùng q±h, h=1e-6 rad; vị trí `(p_plus-p_minus)/(2*h)`. Orientation: D=(R_plus-R_minus)/(2*h), W=D*transpose(R_center); lấy omega=(W[2,1],W[0,2],W[1,0]). So với từng cột J, tolerance tuyệt đối 1e-5 mm/rad và 1e-8 angular; không tự nới khi fail. Dùng seed/danh sách q cố định, không random phụ thuộc thời gian.
- **Invalid/unchanged output:** sentinel đủ 36 phần tử; NaN,+Inf,-Inf ở từng q/TCP/DH field, sign khác +/-1, bounds đảo/bằng nhau, count không khớp, joints thiếu/thừa, Modified-DH/enum lạ, prismatic. Tất cả trả false và giữ sentinel chính xác; không trông chờ test crash.
- **Overflow mới ở Jacobian:** a0=DBL_MAX,a1=-DBL_MAX,a2=-DBL_MAX, q=0: FK chain/endpoint hữu hạn nhưng tip-origin khớp1 tràn; Jacobian phải false và giữ sentinel. Thêm ca overflow angle/DH-chain/TCP vốn bị FK từ chối để bảo vệ delegation.
- **Singular + determinism:** sáu trục trùng, mọi a,d,TCP=0 hợp lệ phải true, Jv=0,Jw_z=1; q hữu hạn ngoài bounds vẫn cho derivative. Gọi lặp với input bất biến phải cho cùng output; kiểm tra `noexcept` ở compile-time. Không đo/claim Linux RT.

Các origin/axis dưới đây là frame **trước** khớp, chỉ số cột 0..5. Chúng giải thích độc lập ba golden, không đổi đáp án để theo nhận xét review khi phép tính không khớp:

| Case (q=0) | o0 | o1 | o2..o5 | axis0 | axis1..axis5 | p_TCP |
|---|---|---|---|---|---|---|
| Phẳng, TCP=0 | (0,0,0) | (100,0,0) | (300,0,0) | (0,0,1) | (0,0,1) | (300,0,0) |
| Phẳng, TCP local x=10 | (0,0,0) | (100,0,0) | (300,0,0) | (0,0,1) | (0,0,1) | (310,0,0) |
| Không đồng trục | (0,0,0) | (10,0,20) | (50,-30,20) | (0,0,1) | (0,-1,0) | (50,-30,20) |

Ở case không đồng trục, T0=Tx(10)Tz(20)Rx(PI/2), có translation (10,0,20). Translation local của link1 là (40,0,30), qua Rx(PI/2) thành (40,-30,0), nên p=(50,-30,20). Do đó p-o1=(40,-30,0), và (0,-1,0) cross (40,-30,0)=(0,0,40). Bỏ d0 ở o1 sẽ tạo lever arm sai. Ở case phẳng, o2..o5 có x=a0+a1=300, không phải 100. Hàng y liệt kê một scalar cho mỗi cột, không phải liệt kê vector cột. Kiểm tra độc lập bằng phép trừ/cross product số nguyên cho cả ba case và q0=PI/2 đã khớp chính xác các giá trị trên; không nới tolerance, không sửa test sản phẩm.

Lệnh sau duyệt (PowerShell dùng Git Bash cho wrapper, không dùng WSL):

```text
cmake --build repo-core-kernel/build-audit-baseline --config Release --target test_geometric_jacobian
ctest --test-dir repo-core-kernel/build-audit-baseline -C Release -R ^test_geometric_jacobian$ --output-on-failure
cmake --build repo-core-kernel/build-audit-baseline --config Release
ctest --test-dir repo-core-kernel/build-audit-baseline -C Release --output-on-failure
./scripts/gate_local.sh --strict
./scripts/audit_claude.sh
```

## Context

- Đã đọc CLAUDE.md, CURRENT_STATE.md, AGENTS.md, safety.md, rt-path.md, DEBT.md, repo-docs/00_INDEX.md, ROADMAP M2 và ADR-005 DH convention; inspected FK/types/loader/test/CMake và Shield FK để đối chiếu frame. Chỉ nguồn trong workspace, không salvage nguồn cũ.
- HEADs tại lập plan: core `36bf7c73d9fd6f811bf2d66a9d07bf4998fa7d80`; contracts `053982fdd9bed66688ea129036ee38969e3c1048`; hardware `c2957cecd2168d9f16f528cdcf676d977219c37a`. Ba repo có status sạch.
- Contract package v0.1.0, RT ABI 1, MAX_JOINTS=11; API mới chỉ hỗ trợ subset sáu revolute đã có, không thay serialized ABI.
- FK hiện có row-major base→TCP, Standard-DH Rz(sign*q+offset) Tz(d) Tx(a) Rx(alpha), tool ZYX; trả false/unchanged output trên input hoặc intermediate nonfinite. Hàm .cpp kiểm tra từng product/partial sum, rồi chỉ publish candidate sau cùng.
- Shield hiện lấy `origins[i]=T.translation`, `axes[i]=T.z*sign` trước nhân link; Jv=axes cross(tip-origin)/jacobian_linear_scale_mm và Jw=axes. Đề xuất mới dùng cùng geometric convention nhưng Jv không scale; không sửa/call private Shield implementation.
- CMake dùng CONFIGURE_DEPENDS GLOB_RECURSE src/*.cpp và GLOB tests/test_*.cpp; mỗi file test tự có executable/CTest. Macro ROBOT_PACKAGE_FIXTURE_DIR chỉ có cho hai test cũ, vì vậy test mới không phụ thuộc macro/loader fixture.
- CURRENT_STATE ghi M2-02 code audit vòng1 PASS và local strict gate PASS contracts2/core9/hardware4; đây là evidence task trước, không phải verification M2-03.
- Lựa chọn cân nhắc: (a) Jacobian độc lập (đề xuất): nối FK thành primitive dùng cho IK, scope nhỏ; (b) workspace/home validation: cần khóa semantics home đang chưa được loader parse, task riêng M2-DEBT-01; (c) tách SafetyConfig: refactor riêng M2-DEBT-03. Không làm cả ba trong một task.
- Chỉ plan review trong lượt hiện tại: wrapper `./scripts/audit_claude.sh --plan docs/plans/2026-11-21-M2-03-geometric-jacobian.md`, model claude-fable-5-2, strict/no-tools, dùng cấu hình Gatecheap hiện có. Không sửa baseline, không chạy product build/gate, không tự sửa artifact audit. PASS chỉ đủ để trình Scope Fence cho người dùng duyệt.
