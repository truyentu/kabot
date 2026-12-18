# 03 — MỞ RỘNG HÌNH THÁI CƠ KHÍ NỐI TIẾP `3..11` TRỤC (`REVOLUTE` + `PRISMATIC`)

**Trạng thái:** TARGET_SPEC — Quyết định 3 (`Extends: ADR-005, ADR-006`, chi tiết hóa bởi [ADR-009](../../repo-docs/decisions/ADR-009-ndof-mixed-revolute-prismatic-units.md))
**Last updated:** 2026-11-29
**Modules liên quan:** `M-KIN`, `M-CFG`, `M-TRJ`, `M-SAFE`, `M-RT`, `M-DATA` | **Boundaries:** `C01`, `C03`

---

## 1. `[CURRENT]` Hiện Trạng & 5 Điểm Nghẽn Khóa Cứng `6R` Trên Baseline `B19`

Khảo sát trực tiếp mã nguồn `B19` (`repo-contracts` @ `80cc42a`, `repo-core-kernel` @ `3b9c03e`, `repo-controller-app` @ `8b00529`, `repo-hardware` @ `00080f7`) xác định:
1. **Phần đã sẵn sàng (`0` sửa đổi cần thiết):**
   - [abi_rt_v1.h](../../repo-contracts/include/robotcontracts/abi_rt_v1.h) đã có sẵn `double q[11]`, `double qd[11]` (`sizeof(RtCommandV1) == 256`, `sizeof(RtFeedbackV1) == 320`).
   - `repo-hardware` (`SimulatedDrive.cpp`) nội suy `1..11` khớp hoàn toàn trung lập về thứ nguyên vật lý — **cần `0` dòng sửa ở `repo-hardware`**.
2. **5 điểm nghẽn đang khóa cứng `6R` hoặc lệch quy ước đơn vị cần nâng cấp đồng bộ ở Batch `B20`:**
   - **Điểm nghẽn 1 — Chú thích bẫy ngược đơn vị `1000x`:** Tại [KinematicsTypes.hpp](../../repo-core-kernel/include/robotcore/kinematics/KinematicsTypes.hpp) dòng `171`, `JointConfig::min_limit` đang ghi chú `///< rad (or mm for prismatic)` — mâu thuẫn trực tiếp với chuẩn SI `m` nội bộ.
   - **Điểm nghẽn 2 — `RobotPackageLoader`, `SafetyShield` & `UrdfForwardKinematics`:** Đang ép đúng `6` khớp tay máy quay (`MAX_ROBOT_JOINTS == 6`) + `0..5` trục ngoài chỉ có `ExternalAxisKind::ROTARY` ([RobotPackageLoader.hpp](../../repo-core-kernel/include/robotcore/config/RobotPackageLoader.hpp)).
   - **Điểm nghẽn 3 — `RtSeamCorrector` khóa `6R` & kẹp sai đơn vị cho khớp trượt:** `RtSeamCorrection.cpp` đang dùng hằng số chung `kMaxSeamJointOffsetRad = 0.35`. Nếu áp nguyên con số `0.35` cho khớp `PRISMATIC` mang đơn vị `m`, độ bù cho phép sẽ biến thành **`350 mm`** (nguy hiểm nghiêm trọng khi biên bù đường hàn chỉ là `±5 mm`)!
   - **Điểm nghẽn 4 — `WorkspaceZoneMonitor`, `JointPtpN` & `JointSplinePlannerN`:** Đang chặn `num_joints < 6` (loại bỏ SCARA `4-DOF` và Gantry `3..5` trục).
   - **Điểm nghẽn 5 — Data Plane `D1` & Collision Preflight:** `JointStateLogger.hpp` và `CollisionPreflightChecker.hpp` trong `repo-controller-app` vẫn cố định `std::array<double, 6>`, làm mất log của các trục `7..11` trong `joint_states.jsonl`.

---

## 2. `[TARGET]` Phạm Vi Hình Thái Cơ Khí Hỗ Trợ (`B20`) & Phân Ranh `M6`

| Họ Hình Thái Cơ Khí (`KinematicFamily`) | Tổ hợp khớp tiêu biểu | `arm_dof` + `ext_dof` | Mặt nạ Không gian Tác vụ (`TaskSpaceMask`) | Phương pháp Giải IK / Điều khiển |
|---|---|---|---|---|
| **`SERIAL_6R`** (Tay máy CN & Cobot 6 trục) | `RRRRRR` (cổ tay cầu hoặc lệch UR) | `6 + (0..5) <= 11` | `SE3_6DOF` ($m=6$) hoặc `XYZ_TOOL_AXIS_5DOF` (hàn tự do góc spin $\psi$) | Pieper đóng (`SPHERICAL`) hoặc Damped-LM đa nhánh (`OFFSET`/`NON_SPHERICAL`). |
| **`COBOT_7R`** (Tay máy dư dẫn động 7 trục) | `RRRRRRR` | `7 + (0..4) <= 11` | `SE3_6DOF` ($m=6$) | QP vận tốc/vị trí có hộp giới hạn + tối ưu góc khuỷu không gian rỗng (null-space). |
| **`SCARA_4DOF`** (Lắp ráp / gắp đặt phẳng) | `RRRP` hoặc `PRRR` | `4 + (0..5) <= 9` | `XYZ_YAW_4DOF` ($m=4$: $x, y, z, \theta_z$) | Nghiệm giải tích đóng 2 nhánh (trái/phải khuỷu) + khớp trượt $Z$ trực tiếp. |
| **`GANTRY_CARTESIAN_3_TO_5`** (Cổng tuyến tính & Cổng hàn dầm thép) | `PPP` (`3D`), `PPPR` (`4D`), **`PPPRR` (`5D`)** | `(3..5) + (0..5) <= 10` | `XYZ_3DOF` ($m=3$), `XYZ_YAW_4DOF` ($m=4$), hoặc **`XYZ_TOOL_AXIS_5DOF` ($m=5$)** | Giải tích trực tiếp 3 trục `PPP` (`m <-> mm`) + giải tích 1–2 trục cổ tay nghiêng/xoay. |
| **`EXT_TRACK_AND_POSITIONER`** (Ray trượt + Bàn xoay) | Tay máy `4..7` trục gắn trên `1..3` trục `PRISMATIC` + `1..2` trục `ROTARY` | `arm + ext ∈ [4, 11]` | Theo tay máy; phối hợp toàn buồng qua QP hộp `N` trục (`RedundantWorkcellQpN`) | Mở rộng `RedundantWorkcellQp8` lên kích thước tĩnh tổng quát `N <= 11`. |
| *Cơ cấu song song chuỗi đóng (Delta) & Dual-Arm `> 11` trục* | *Chuỗi vòng kín / `12..16` khớp* | *Ngoài phạm vi ABI v1* | **HOÃN SANG MILESTONE `M6` (`abi_rt_v2.h`)** | `LoadRobotPackage` từ chối tường minh `LoadError::UNSUPPORTED`. |

---

## 3. `[TARGET]` Quy Ước Đơn Vị Chuẩn Hóa (`Revolute rad` + `Prismatic SI m`)

Để giữ điều kiện số học tối ưu $\mathcal{O}(1)$ cho ma trận Jacobian/QP và tương thích chuẩn URDF/KDL mà không sửa `abi_rt_v1.h`:

| Lớp Hệ Thống | Khớp Quay (`REVOLUTE`) | Khớp Tịnh Tiến (`PRISMATIC`) | Tọa độ Cartesian (`TCP`, `Base`, `OBB`, `.stl`) |
|---|---|---|---|
| **Biên Cấu Hình YAML (`robot.yaml`) & Màn Hình HMI** | `deg`, `deg/s`, `deg/s²`, `deg/s³` | **`mm`, `mm/s`, `mm/s²`, `mm/s³`** | `mm` (vị trí) & `deg` (góc RPY / ABC) |
| **Toàn Bộ Nội Bộ (`SafetyConfig`, `UrdfChain11Pod`, `abi_rt_v1.h` `q[11]`/`qd[11]`, `JointPtpN`, `Spline`, `ipc/1.x`, `D1` JSONL)** | **`rad`, `rad/s`, `rad/s²`, `rad/s³`** | **`m`, `m/s`, `m/s²`, `m/s³` (SI mét)** | Vị trí `mm` (`tcp_xyz_mm`, `seam_offset[0..2]`), góc `rad` (`tcp_rpy_rad`, `seam_offset[3..5]`) |

- **Chuyển đổi tại đúng 2 biên duy nhất:**
  1. `RobotPackageLoader` đọc YAML theo kiểu khớp từng trục: nhân $\pi/180$ cho trục `revolute` và nhân **`1e-3` (`mm -> m`)** cho trục `prismatic` trước khi điền vào `SafetyConfig` / `JointConfig` (đồng thời sửa chú thích dòng `171` của `KinematicsTypes.hpp` thành `///< rad (revolute) or m (prismatic, SI)`).
  2. `RobotHmi.Protocol.HmiUnits` quy đổi hai chiều tại biên UI dựa trên mảng `joint_types[num_joints]` (`F059 = 0`).

---

## 4. `[TARGET]` Đồng Nhất Thứ Nguyên Toán Học, `TaskSpaceMask` 4 Chế Độ & Bảo Toàn ABI `792B`

### 4.1. Bảo Toàn `sizeof(SafetyConfig) == 792` Qua `SafetyKinematicsModelPod`
Không thêm bất kỳ byte nào vào `struct SafetyConfig` hiện hữu (giữ nguyên 100% **`25` kiểm tra `offsetof`** tại `test_safety_config_api.cpp` và **`30` kiểm tra `!IsComplete`** tại `sdk_consumer/main.cpp`). Thay vào đó, `SafetyShield` bổ sung phương thức `noexcept` nạp mô hình hình học tĩnh:

```cpp
namespace robotcore::safety {

enum class JointKind : uint8_t { REVOLUTE = 0, PRISMATIC = 1 };
enum class TaskSpaceMask : uint8_t {
    XYZ_3DOF = 3,            // Gantry 3 trục PPP: hàng [vx, vy, vz]
    XYZ_YAW_4DOF = 4,        // SCARA RRRP / Gantry PPPR: hàng [vx, vy, vz, wz]
    XYZ_TOOL_AXIS_5DOF = 5,  // Gantry hàn 5 trục PPPRR / 5D weld: [vx, vy, vz, w_perp1, w_perp2]
    SE3_6DOF = 6             // Tay máy 6R / 7R đầy đủ 6 bậc tự do
};

struct SafetyKinematicsModelPod { // 100% POD tĩnh, 0 con trỏ, 0 cấp phát heap
    uint8_t arm_dof = 6;          // [3..7]
    uint8_t ext_dof = 0;          // [0..5], bắt buộc arm_dof + ext_dof == SafetyConfig::num_joints ∈ [3, 11]
    TaskSpaceMask task_mask = TaskSpaceMask::SE3_6DOF;
    uint8_t enabled = 0;          // 0 = fallback về đường DH 6R legacy tương thích ngược 100%
    std::array<JointKind, MAX_JOINTS> joint_kinds{}; // 0 = REVOLUTE (rad), 1 = PRISMATIC (m)
    kinematics::UrdfChain11Pod chain11{};            // Origin (mm), RPY (rad), trục đơn vị a_hat[3], sign (±1)
};

} // namespace robotcore::safety
```

### 4.2. Công Thức FK & Jacobian Hỗn Hợp Vô Thứ Nguyên (`0`-Heap `< 50 µs`)
Với khung tọa độ cơ sở và độ dài khâu lưu bằng `mm`, tại khớp thứ $k \in [0, \text{arm\_dof}-1]$ có trục đơn vị địa phương $\hat{\mathbf{a}}_k$ và dấu $s_k \in \{-1, +1\}$:
1. **Phép biến đổi khâu FK:**
   - Nếu `joint_kinds[k] == REVOLUTE` ($q_k$ tính bằng `rad`): quay $\operatorname{Rot}(\hat{\mathbf{a}}_k, s_k q_k)$ tại `origin_xyz_mm`.
   - Nếu `joint_kinds[k] == PRISMATIC` ($q_k$ tính bằng `m`): dịch tịnh tiến `origin_xyz_mm` $+ \mathbf{1000.0} \cdot (s_k q_k)\hat{\mathbf{a}}_k$ (`mm`).
2. **Cột Jacobian Hình học Chuẩn hóa Vô Thứ Nguyên $J_{\text{homog}}(:, k) \in \mathbb{R}^6$:**
   Gọi $\hat{\mathbf{w}}_k \in \mathbb{R}^3$ là trục khớp trong hệ quy chiếu gốc, $\mathbf{p}_{\text{tip,mm}}, \mathbf{p}_{k,\text{mm}}$ là tâm TCP và gốc khớp $k$, và $L_{\text{char,mm}} = \text{jacobian\_linear\_scale\_mm} > 0$:
   $$J_{\text{homog}}(:, k) = \begin{cases} \begin{bmatrix} \dfrac{\hat{\mathbf{w}}_k \times (\mathbf{p}_{\text{tip,mm}} - \mathbf{p}_{k,\text{mm}})}{L_{\text{char,mm}}} \\[6pt] \hat{\mathbf{w}}_k \end{bmatrix} & (\text{REVOLUTE — đơn vị } \text{rad}^{-1}) \\[14pt] \begin{bmatrix} \hat{\mathbf{w}}_k \\[4pt] \mathbf{0}_{3\times 1} \end{bmatrix} & (\text{PRISMATIC — đơn vị } \text{m}/\text{m} = 1) \end{cases}$$
   *Kiểm chứng vật lý:* Với cổng Gantry trực giao 3 trục `PPP` ($\hat{\mathbf{w}}_0=\hat{\mathbf{x}}, \hat{\mathbf{w}}_1=\hat{\mathbf{y}}, \hat{\mathbf{w}}_2=\hat{\mathbf{z}}$), khối $3\times 3$ là ma trận đơn vị $I_3 \Rightarrow \sigma_1 = \sigma_2 = \sigma_3 \equiv 1.0$ bất chấp kích thước cổng lớn hay nhỏ!
3. **Chiếu Không Gian Tác Vụ `XYZ_TOOL_AXIS_5DOF` ($m=5$) & Tính $\sigma_{\min}$ Tĩnh `0`-Heap:**
   - Với `PPPRR` ($m=5$), không có khớp quay quanh trục dây hàn $\hat{\mathbf{z}}_{\text{tcp}}$. Dựng hai vector trực chuẩn $(\hat{\mathbf{u}}_1, \hat{\mathbf{u}}_2)$ vuông góc với $\hat{\mathbf{z}}_{\text{tcp}}$ (tái sử dụng thuật toán không suy biến của `TwistDecomposition`), chiếu 3 hàng vận tốc góc xuống 2 hàng $[\hat{\mathbf{u}}_1^T \boldsymbol{\omega};\, \hat{\mathbf{u}}_2^T \boldsymbol{\omega}]$ thu được $J_{\text{task}} \in \mathbb{R}^{5 \times N_{\text{arm}}}$.
   - Để tuân thủ tuyệt đối `#define EIGEN_NO_MALLOC` (tránh `Eigen::JacobiSVD` động cấp phát heap), `SafetyShield` lập ma trận đối xứng xác định không âm kích thước tĩnh lúc biên dịch $G_m = J_{\text{task}} J_{\text{task}}^T \in \mathbb{R}^{m\times m}$ ($m \in \{3, 4, 5, 6\}$) và lấy $\sigma_{\min} = \sqrt{\max(0, \lambda_{\min}(G_m))}$ bằng `Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, M, M>>` (`0` heap, thời gian chạy `< 8 µs << 50 µs`).

### 4.3. Đồng Bộ Toàn Diện Các Module Phụ Thuộc Trong `B20`
- **`RtSeamCorrector`:** Dùng `J_task` tổng quát (DLS $\lambda^2 I_m$) và áp trần kẹp tích lũy theo đúng từng loại khớp: **`0.35 rad`** cho `REVOLUTE` và **`0.010 m` (`10 mm`)** cho `PRISMATIC`.
- **`WorkspaceZoneMonitor`, `JointPtpN`, `JointSplinePlannerN`:** Hạ ngưỡng tối thiểu xuống `MIN_JOINTS = 3`, giữ nguyên khóa fail-closed mọi slot không hoạt động `num_joints..10 == 0.0`.
- **`JointStateLogger` (`D1`) & `CollisionPreflightChecker`:** Mở rộng bản ghi `joint_states.jsonl` lên đủ `num_joints` (`3..11`) kèm trường `joint_kinds` để tua lại chính xác trên Digital Twin 3D.
