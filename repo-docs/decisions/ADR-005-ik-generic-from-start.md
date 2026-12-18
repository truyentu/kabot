# ADR-005: IK generic ngay từ đầu — config-driven DH + multi-mode solver

**Status:** `Accepted`
**Date:** 2026-11-20
**Deciders:** Chủ dự án
**Supersedes:** —
**Superseded by:** —

---

## Context

### Bài toán

Project cũ (`Robot_controller`) có `AnalyticalKinematics.cpp` hard-code DH
cho **Yaskawa MA2010**:

```cpp
// AnalyticalKinematics.cpp:49-54 (project cũ)
dh_[0] = { 150.0, -90°, 505.0, 0.0, +1.0, ... };  // MA2010 J1
dh_[1] = { 760.0,   0°,   0.0, -90°, +1.0, ... }; // MA2010 J2
...
```

Closed-form IK viết cho **cấu trúc MA2010** (spherical wrist, specific alpha pattern).
Đổi robot khác → phải viết solver mới.

### Yêu cầu mới

1. **Mục tiêu "config-driven"**: thêm robot = thêm config (YAML/URDF), KHÔNG sửa code
2. **Mục tiêu Intrinsic-path**: robot tự thao tác qua camera → cần **multi-branch IK** (8 nghiệm)
3. **Mục tiêu 2 chế độ IK** (từ [tài liệu nội bộ]):
   - `ContinuousProcessIK` (welding): free tool-Z, DLS singularity
   - `Rigid6DoFIK` (manipulation): lock 6-DoF, multi-branch

### Phát hiện quan trọng (từ khảo sát 2026-11-20)

**Schema ĐÃ CÓ DH trong `RobotPackageSchema.hpp` (project cũ):**
```cpp
struct JointDefinition {
    double dh_a, dh_alpha, dh_d, dh_theta_offset;
};
std::string dh_convention = "modified_dh";  // ← có, nhưng không ai đọc!
```

**`config/robots/*.yaml` ĐÃ populate đầy đủ** (7 robots: ma2010, gp110, kr10r1420...):
```yaml
kinematics:
  convention: "modified_dh"
  joints:
    - dh: { a: 50, alpha: -90, d: 330, theta_offset: 0 }
```

**NHƯNG:**
- `AnalyticalKinematics.cpp` hard-code, không đọc config
- `RobotKinConfig` (struct cho solver) **không có field DH** (chỉ có URDF origin)
- `dh_convention` không ai parse → không quyết định solver nào dùng

→ **Config-driven ở hình thức, code-driven ở thực tế.** Cần gỡ.

---

## Options

### Option A — Giữ hard-code MA2010, generic sau

- ✅ Nhanh (port 1-1)
- ❌ Technical debt ngay từ đầu
- ❌ Phải refactor sau → break API
- ❌ Chưa giải quyết multi-branch IK cho camera

**→ Trái với mục tiêu scale 3 năm.**

### Option B — Chỉ numerical IK (KDL), bỏ analytical

- ✅ Generic cho mọi robot (từ URDF)
- ✅ Đơn giản (1 solver)
- ❌ Mất closed-form speed (KDL LMA ~10× chậm hơn analytical)
- ❌ Mất multi-branch control (numerical chỉ trả nearest-to-seed)
- ❌ Loss of precision (iterative, có thể không converge)

**→ Mất advantage cho welding (cần precise IK + multi-branch cho AI).**

### Option C — Generic ngay từ đầu, nhưng **không genericize closed-form**

Ý tưởng: phân tách thành 2 lớp:

```
Lớp 1: Config → solver selection (generic)
  - Đọc DH từ RobotPackage
  - Detect wrist type (spherical / offset / non-spherical)
  - Chọn solver phù hợp: analytical / numerical
  - Cấu hình mode: continuous-process / rigid-6dof / hybrid

Lớp 2: Solver implementations
  - AnalyticalIK (closed-form cho spherical wrist + specific alpha)
  - NumericalIK (KDL LMA, fallback cho mọi robot)
  - MultiBranchIK (gọi analytical với nhiều seed → collect 8 nghiệm)
```

**Key insight:**
- **Closed-form KHÔNG genericize được dễ dàng** — phụ thuộc alpha pattern cụ thể
- **Solver SELECTION genericize được** — config quyết định solver nào
- **Robot có spherical wrist + pattern tương tự** → dùng analytical (nhanh)
- **Robot khác pattern** → dùng numerical (slower nhưng generic)

**Trade-off:**
- ✅ Không phải viết closed-form cho mọi pattern (rủi ro cao nhất)
- ✅ Vẫn generic ở config level (thêm robot = thêm config)
- ✅ Giữ được analytical speed cho compatible robots
- ✅ Vẫn đạt multi-branch IK (analytical + numerical multi-seed)
- ✅ Config-driven thật sự (solver được chọn từ config)
- ❌ Developer phải biết khi nào analytical, khi nào numerical

### Option D — Viết 1 closed-form solver universal

- ✅ Single solver, fast
- ❌ **Cực kỳ khó** — mỗi alpha pattern = derivation riêng
- ❌ Rủi ro math bug cao (như bug `h3/h4 sign` đã gặp trong project cũ)
- ❌ Maintenance nightmare (mỗi robot mới = re-derive)

**→ Không khả thi với team 1 người + AI.**

---

## Decision

**Chọn Option C: Generic ở config level, phân tách solver selection.**

### Kiến trúc

```
┌─────────────────────────────────────────────────────────────┐
│ RobotPackage (YAML)                                          │
│  - joints: [{dh_a, dh_alpha, dh_d, dh_theta_offset}]        │
│  - dh_convention: "standard_dh" | "modified_dh"             │
│  - model_type: "6-axis-industrial" | "gantry" | ...          │
│  - wrist_type: "spherical" | "offset" | "non-spherical"      │
│  - ik_solver: "analytical" | "numerical" | "auto"            │
│  - ik_modes: ["continuous", "rigid_6dof", "multi_branch"]    │
└────────────────────────┬────────────────────────────────────┘
                         │
                         ▼
┌─────────────────────────────────────────────────────────────┐
│ KinematicsFactory (config-driven)                            │
│                                                              │
│  if (cfg.ik_solver == "auto") {                              │
│      if (has_spherical_wrist(cfg) && alpha_compatible(cfg))  │
│          solver = AnalyticalIK(cfg);      // fast            │
│      else                                                      │
│          solver = NumericalIK(cfg);       // generic          │
│  } else {                                                     │
│      solver = select(cfg.ik_solver);                          │
│  }                                                            │
│                                                              │
│  return KinematicsService(solver, cfg.ik_modes);             │
└────────────────────────┬────────────────────────────────────┘
                         │
                         ▼
┌─────────────────────────────────────────────────────────────┐
│ IK Mode dispatch (theo use case)                             │
│                                                              │
│  ContinuousProcessIK (welding):                              │
│    - Allow tool-Z rotation (spin angle ψ)                    │
│    - DLS singularity handling                                │
│    - Local solve (nearest to previous)                       │
│    - Output: 1 solution                                      │
│                                                              │
│  Rigid6DoFIK (manipulation / camera):                        │
│    - Lock 6-DoF pose                                         │
│    - Multi-branch: collect all 8 solutions                   │
│    - Output: up to 8 solutions                               │
│    - Caller (perception-ai) chọn nhánh avoid collision      │
│                                                              │
│  Hybrid (default):                                           │
│    - Delegate to mode-specific                               │
└─────────────────────────────────────────────────────────────┘
```

### API design

```cpp
// include/robotcore/kinematics/KinematicsService.hpp

namespace robotcore::kinematics {

struct IKRequest {
    Pose6D target;
    JointVector seed;             // for local solve
    IKMode mode;                  // CONTINUOUS_PROCESS | RIGID_6DOF | AUTO
    bool allow_multi_branch;      // collect all 8 solutions
    double tool_z_rotation;       // for weld spin angle (rad)
    double timeout_ms;
};

struct IKResult {
    bool success;
    std::vector<JointVector> solutions;  // 1 or up to 8
    int configuration;                   // shoulder/elbow/wrist flags
    double residual_error;
    IKSolverType solver_used;            // ANALYTICAL | NUMERICAL
    // ... diagnostics
};

class KinematicsService {
public:
    static std::unique_ptr<KinematicsService> Create(const RobotPackage& pkg);
    
    IKResult SolveIK(const IKRequest& req) const;
    
    Pose6D ComputeFK(const JointVector& q) const;
    Eigen::MatrixXd ComputeJacobian(const JointVector& q) const;
    bool IsNearSingularity(const JointVector& q, double threshold) const;
};

}  // namespace robotcore::kinematics
```

### Config schema (RobotPackage.yaml)

```yaml
name: "Yaskawa MA2010"
model_type: "6-axis-industrial"

kinematics:
  convention: "standard_dh"        # ← QUAN TRỌNG: quyết định DH interpretation
  
  ik_solver: "auto"                # "analytical" | "numerical" | "auto"
  wrist_type: "spherical"          # ← quyết định analytical có hợp lệ không
  ik_modes:                        # ← hỗ trợ mode nào
    - continuous_process
    - rigid_6dof
    - multi_branch
  
  joints:
    - name: "J1"
      dh:
        a: 150
        alpha: -90
        d: 505
        theta_offset: 0
        sign: +1                   # joint direction
      limits:
        min: -180                  # degrees
        max: 180
      # ...
  
  # Numerical solver fallback config (nếu analytical không cover)
  numerical:
    solver: "lma"                  # or "dls", "kdl_lma"
    max_iterations: 100
    epsilon: 1e-6
    position_tolerance_mm: 0.1
    orientation_tolerance_deg: 0.5
  
  # Multi-branch config (cho camera)
  multi_branch:
    max_solutions: 8
    seeds_strategy: "all_configs"  # generate 8 seeds cho shoulder/elbow/wrist
    
  # Welding specific (nếu mode = continuous_process)
  continuous:
    allow_tool_z_rotation: true
    dls_damping: 0.01
    singular_threshold: 0.01
```

### DH Convention handling

**Vấn đề:** Project cũ có 2 convention lẫn lộn (Standard DH trong solver,
modified_dh trong schema default).

**Giải pháp:**
- `dh_convention` trong config **PHẢI** đúng (`standard_dh` hoặc `modified_dh`)
- AnalyticalIK constructor nhận `DHTable` + `DHConvention`
- Test: verify FK khớp giữa analytical (DH) và URDF FK
- Golden test: mỗi robot có fixture với expected FK/IK values

```cpp
// AnalyticalIK constructor
AnalyticalIK::AnalyticalIK(const DHTable& dh, DHConvention convention) {
    // Validate: convention phải match với actual DH values
    // (hoặc convert nếu cần)
    if (convention == DHConvention::MODIFIED_DH) {
        // Modified DH: T_i = Tx(a_{i-1}) · Rx(alpha_{i-1}) · Rz(theta_i) · Tz(d_i)
        // Standard DH:  T_i = Rz(theta_i) · Tz(d_i) · Tx(a_i) · Rx(alpha_i)
        // KHÁC NHAU — phải dùng đúng convention
        throw_if_incompatible(dh);
    }
    dh_ = dh;
}
```

### Salvage từ project cũ

| Asset | Action |
|---|---|
| `AnalyticalKinematics.cpp` | **Port nhưng refactor**: DH nhận từ constructor |
| `AnalyticalIKAdapter` | **Gộp vào** `KinematicsService` (hết type duplication) |
| `KDLKinematics.cpp` | Port nguyên vẹn (numerical fallback) |
| `IrKinematics.hpp` | Port, giữ interface `computeIK`, `computeAllIK` |
| `RobotPackageSchema.hpp` | Port + **bắt buộc parse `dh_convention`** |
| Golden test (20 CSV) | Port, verify FK khớp |

---

## Consequences

### Tích cực
- ✅ **Config-driven thật sự**: thêm robot = thêm YAML (không sửa code)
- ✅ **Giữ analytical speed** cho compatible robots (MA2010, GP110...)
- ✅ **Generic fallback** cho mọi robot (numerical)
- ✅ **Multi-branch IK sẵn sàng** cho camera/AI (collect 8 nghiệm)
- ✅ **2 mode IK sẵn sàng** (continuous + rigid_6dof)
- ✅ **Không phải derive closed-form** cho mọi pattern (giảm rủi ro math bug)
- ✅ **Test được**: golden test per-robot, verify FK khớp analytical vs URDF

### Tiêu cực
- ❌ Developer phải hiểu khi nào analytical hợp lệ (cần wrist_type + alpha check)
- ❌ Config phức tạp hơn (thêm ik_solver, wrist_type, numerical config)
- ❌ Không phải mọi robot đều có analytical (mất speed nếu phải dùng numerical)
- ❌ Phải maintain 2 solver (analytical + numerical)

### Rủi ro & mitigation

| Rủi ro | Mitigation |
|---|---|
| Config sai (dh_convention mismatch) | Validation test: FK khớp analytical vs URDF, nếu sai = throw |
| `ik_solver: auto` chọn sai solver | Test: verify auto selection đúng cho từng robot package |
| Analytical không cover robot mới → fallback numerical slow | Benchmark: nếu numerical quá chậm → optimize hoặc viết analytical mới |
| Multi-branch trả 8 nghiệm nhưng caller không xử lý hết | API bắt buộc caller handle `solutions[]` (default: nearest-to-seed) |
| DH convention bug (đã từng gặp `h3/h4 sign`) | Golden test với known pose → so khớp FK/IK |

---

## Implementation plan (M1)

**Step 1: Salvage + refactor (2-3 ngày)**
- Port `AnalyticalKinematics.cpp` → nhận `DHTable` từ constructor
- Port `KDLKinematics.cpp` → numerical fallback
- Gộp `AnalyticalIKAdapter` vào `KinematicsService` (hết type duplication)
- Golden test: verify FK khớp analytical vs URDF

**Step 2: Config parsing (1-2 ngày)**
- Parse `dh_convention` + `ik_solver` + `wrist_type`
- Validation: FK khớp analytical vs URDF → nếu sai = throw
- Test: load 7 robot packages cũ, verify FK khớp

**Step 3: Mode dispatch (2-3 ngày)**
- `ContinuousProcessIK`: allow tool-Z, DLS
- `Rigid6DoFIK`: lock 6-DoF, multi-branch
- Test: verify mode semantics

**Step 4: Multi-branch (1-2 ngày)**
- Collect 8 solutions (analytical) hoặc multi-seed (numerical)
- Test: verify count, verify all solutions valid

**Exit criteria M1:**
- [ ] Load 7 robot packages → FK khớp analytical vs URDF < 0.01mm
- [ ] SolveIK(mode=CONTINUOUS) → 1 solution, allow tool-Z
- [ ] SolveIK(mode=RIGID_6DOF) → up to 8 solutions
- [ ] Golden test pass: 20 CSV files
- [ ] Benchmark: analytical < 100 μs, numerical < 1 ms

---

## References

- [tài liệu nội bộ] — 2 chế độ IK
- [tài liệu nội bộ] — hiện trạng IK
- [tài liệu nội bộ] — bug history
- ADR-001 (transport cho RT — IK chạy trong RT)
- ADR-004 (Safety Shield — IK output qua Safety Shield)
