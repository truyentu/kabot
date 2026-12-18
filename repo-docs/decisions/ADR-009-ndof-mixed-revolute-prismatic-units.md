# ADR-009: Hình Thái Cơ Khí Nối Tiếp `3..11` Trục & Quy Ước Đơn Vị Hỗn Hợp (`Revolute rad` + `Prismatic SI m`)

**Trạng thái:** Accepted (by owner `/grill-me` decision, 2026-11-29)
**Last updated:** 2026-11-29
**Date:** 2026-11-29
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-005](ADR-005-ik-generic-from-start.md), [ADR-006](ADR-006-hard-rt-pod-v1.md) *(không sửa bất kỳ ADR cũ nào)*
**Supersedes:** —

---

## Context

[ADR-005](ADR-005-ik-generic-from-start.md) đã đặt nền móng động học hướng cấu hình cho tay máy `6R` kết hợp `0..5` trục ngoài xoay (`6..11` khớp, toàn bộ dùng đơn vị `rad`). Để nền tảng điều khiển mở rộng sang toàn dải thiết bị tự động hóa xưởng mà không phải đập đi xây lại lõi RT, hệ thống cần bao phủ thêm:
- Tay máy cộng tác dư dẫn động **Cobot 7-DOF (`7R`)**,
- Robot lắp ráp phẳng **SCARA 4-DOF (`RRRP` / `PRRR`)**,
- Hệ cổng tuyến tính & cổng hàn dầm thép **Gantry 3–5 trục (`PPP`, `PPPR`, `PPPRR`)**,
- Trục trượt tuyến tính ngoài (**Linear Track `PRISMATIC`**) phối hợp cùng bàn xoay 2 trục.

**Ba rủi ro kỹ thuật nghiêm trọng nếu mở rộng thiếu chuẩn hóa:**
1. **Hỗn loạn đơn vị `mm` vs `m` (`1000x` scaling bug):** Nếu đưa `mm` trực tiếp vào mảng khớp `q[11]` của `abi_rt_v1.h`, trị số khớp tịnh tiến (`0..3000 mm`) chênh lệch 3 bậc độ lớn so với khớp quay (`±3.14 rad`), làm suy biến ma trận Hessian QP và lệch chuẩn URDF/KDL; ngược lại nếu dùng `m` nhưng quên sửa các hằng số kẹp chung như `RtSeamCorrector` (`0.35`), độ bù đường hàn cho phép trên khớp trượt sẽ vọt lên **`350 mm`**!
2. **Kỳ dị giả `100%` trên cổng hàn 5 trục `PPPRR`:** Cổng hàn `PPPRR` hoạt động trên đa tạp 5 bậc tự do $\mathbb{R}^3 \times S^2$ (không có khớp spin quanh dây hàn $\hat{\mathbf{z}}_{\text{tcp}}$). Nếu kiểm kỳ dị bằng Jacobian $6\times N$ đầy đủ, giá trị kỳ dị nhỏ nhất luôn bằng $\sigma_6 \equiv 0 \Rightarrow$ `SafetyShield` từ chối mọi chuyển động.
3. **Rủi ro vỡ ABI nhị phân:** Sửa trực tiếp `RtCommandV1` (`256B`) hoặc `SafetyConfig` (`792B`, `25` kiểm tra `offsetof`) sẽ làm gãy toàn bộ hợp đồng SDK và test tương thích ngược.

---

## Options

### Option A — Dùng `mm` cho khớp `PRISMATIC` bên trong `q[11]` để trùng với `tcp_xyz_mm`
- **Ưu điểm:** Trùng đơn vị độ dài với tọa độ Cartesian `mm` hiện có.
- **Nhược điểm:** Phá chuẩn SI của URDF/KDL/Pinocchio; làm xấu hệ số điều kiện của bài toán QP hỗn hợp xoay-trượt `10^6` lần; yêu cầu nhân hệ số rải rác trong mọi bộ nội suy vận tốc/gia tốc/jerk.

### Option B — Đổi toàn bộ hệ thống (cả TCP, OBB, `.stl`, `seam_offset`) từ `mm` sang `m`, đồng thời tạo `abi_rt_v2.h` ngay bây giờ
- **Ưu điểm:** Thuần SI `100%` ở mọi nơi.
- **Nhược điểm:** Phá vỡ toàn bộ `abi_rt_v1.h`, `SafetyConfig`, hàng trăm bài test golden Wave 1–8 và toàn bộ gói YAML/giao thức HMI hiện hữu — rủi ro hồi quy cực lớn không cần thiết khi `11` slot khớp đã đủ chỗ.

### Option C — Chuẩn hóa `Revolute (rad)` + `Prismatic (SI m)` nội bộ trên `11` slot `abi_rt_v1.h`, giữ Cartesian `mm`, bổ sung `SafetyKinematicsModelPod` & 4 mặt nạ `TaskSpaceMask` ⭐
- **Ưu điểm:**
  - Bảo toàn tuyệt đối từng byte của `abi_rt_v1.h` (`256B`/`320B`), `SafetyConfig` (`792B`, `25 offsetof`) và `repo-hardware` (`0` dòng sửa).
  - Ma trận Jacobian đồng nhất vô thứ nguyên có $\sigma_k = \mathcal{O}(1)$ tự nhiên (Gantry trực giao `PPP` đạt chính xác $\sigma_1=\sigma_2=\sigma_3 \equiv 1.0$).
  - Hỗ trợ trọn vẹn Gantry hàn 5 trục `PPPRR` nhờ mặt nạ `XYZ_TOOL_AXIS_5DOF` ($m=5$) tính bằng Gramian tĩnh `0`-heap.
- **Nhược điểm:** Bắt buộc kỷ luật chuyển đổi đơn vị nghiêm ngặt tại đúng hai biên (`RobotPackageLoader` và `RobotHmi.Protocol.HmiUnits`) và nhân hệ số `1000.0 mm/m` chính xác trong hàm dịch khâu FK.

---

## Decision

**Chọn Option C: Chuẩn hóa hình thái chuỗi nối tiếp hỗn hợp `3..11` trục trên nền `abi_rt_v1.h`.**

1. **Luật đơn vị bất biến:**
   - Trong toàn bộ nhân tính toán, `abi_rt_v1.h` (`q[11]`, `qd[11]`), `SafetyConfig`, `ipc/1.x` và log `D1`: khớp **`REVOLUTE`** dùng **`rad, rad/s, rad/s², rad/s³`**; khớp **`PRISMATIC`** dùng **SI mét (`m, m/s, m/s², m/s³`)**. Tọa độ Cartesian (`TCP`, `Base`, `OBB`, `.stl`) giữ nguyên **`mm`**.
   - Tập tin YAML `robot.yaml` và màn hình HMI hiển thị thân thiện cho kỹ thuật viên bằng **`deg`** (xoay) và **`mm`** (trượt); việc quy đổi thực hiện duy nhất tại `RobotPackageLoader` và `RobotHmi.Protocol.HmiUnits` (`F059 = 0`). Sửa chú thích cũ gây hiểu nhầm tại `KinematicsTypes.hpp:171`.
2. **Ràng buộc số bậc tự do & `SafetyKinematicsModelPod`:**
   - Khóa `arm_dof ∈ [3, 7]`, `ext_dof ∈ [0, 5]`, `num_joints = arm_dof + ext_dof ∈ [3, 11]` (slot `num_joints..10` khóa cứng `0.0`); giữ nguyên `sizeof(SafetyConfig) == 792`.
3. **Bốn chế độ không gian tác vụ (`TaskSpaceMask`) & kiểm kỳ dị tĩnh `0`-heap:**
   - Hỗ trợ `XYZ_3DOF` ($m=3$), `XYZ_YAW_4DOF` ($m=4$), **`XYZ_TOOL_AXIS_5DOF` ($m=5$, chiếu bỏ spin quanh $\hat{\mathbf{z}}_{\text{tcp}}$)** và `SE3_6DOF` ($m=6$).
   - Cột Jacobian chuẩn hóa vô thứ nguyên $[\hat{\mathbf{w}}_k \times \mathbf{r}_{k,\text{mm}} / L_{\text{char,mm}};\, \hat{\mathbf{w}}_k]$ (`REVOLUTE`) và $[\hat{\mathbf{w}}_k;\, \mathbf{0}]$ (`PRISMATIC`); tính $\sigma_{\min}$ qua trị riêng nhỏ nhất của ma trận Gramian tĩnh $G_m = J_{\text{task}} J_{\text{task}}^T \in \mathbb{R}^{m\times m}$ (`0` cấp phát heap dưới `#define EIGEN_NO_MALLOC`, `< 50 µs`).
4. **Tách trần bù đường hàn & nâng log 11 trục:** `RtSeamCorrector` áp trần riêng **`0.35 rad`** (`REVOLUTE`) và **`0.010 m` (`10 mm`, `PRISMATIC`)**; hạ `MIN_JOINTS = 3` cho `WorkspaceZoneMonitor`/`JointPtpN`/`JointSplinePlannerN`; nâng `JointStateLogger` (`D1`) lên đủ `11` slot.
5. **Phân ranh cột mốc `M6`:** Cơ cấu song song chuỗi đóng (**Delta**) và hệ **Dual-Arm `> 11` trục** được hoãn sang Milestone `M6` (sẽ đi kèm `abi_rt_v2.h`).

---

## Consequences

### Tích cực
- Mở khóa ngay 6 họ cơ khí thương mại phổ biến nhất (6R, Cobot 7R, SCARA 4-DOF, Gantry 3–5 trục, Ray trượt ngoài, Bàn xoay) mà không phá vỡ ABI v1 hay bất kỳ bài test `6R` hiện có nào.
- Chặn đứng từ gốc lỗi nổ biên `350 mm` trên `RtSeamCorrector` và lỗi kỳ dị giả trên cổng hàn 5 trục `PPPRR`.

### Tiêu cực
- Mọi hàm đọc trực tiếp `q[k]` ở tầng ứng dụng/logger bắt buộc tra `joint_kinds[k]` khi xuất thông báo có đơn vị cho con người.

---

## References
- [ADR-005: IK Generic From Start](ADR-005-ik-generic-from-start.md) · [ADR-006: Hard-RT POD v1](ADR-006-hard-rt-pod-v1.md)
- [abi_rt_v1.h](../../repo-contracts/include/robotcontracts/abi_rt_v1.h)
- [03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md](../../docs/architecture/03_NDOF_ROBOT_MORPHOLOGY_3_TO_11.md)
