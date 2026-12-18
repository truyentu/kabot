---
title: "AI-TEACH-01 — Technical Specification (Phần 1: Safety Architecture & Semantic Contracts)"
date: 2026-12-14
target_repo: "E:\DEV_CONTEXT_PROJECTs\generic_robot_control"
architecture_decision: "Option C — Dual-Ready Contract (up_grade_LLM/02_redteam_architecture_decision_A_B_C.md)"
baseline_docs:
  - "up_grade_LLM/01_architecture_assessment_intrinsic_llm.md"
  - "up_grade_LLM/02_redteam_architecture_decision_A_B_C.md"
engine: "gpt-6.3-astra"
effort: "xhigh"
sandbox: "read-only"
codex_thread_id: "01a2746e-8fe7-7ed0-80b2-61a6d6caf6c1"
scope: "Phase 1 AI-TEACH-01 (Natural Language -> Verified SkillFlow, Simulation Only) — Section 1 & Section 2"
status: "PROPOSED_TECH_SPEC_PART1"
---

# AI-TEACH-01 — Technical Specification
## PHẦN 1 — Safety Architecture & Semantic Contracts

| Thuộc tính | Giá trị |
|---|---|
| Architecture | **Phương án C — Dual-Ready Contract** |
| Phase | Phase 1 — Natural Language → Verified SkillFlow |
| Execution backend | Simulation Only |
| Trạng thái | Proposed Technical Specification |
| Safety classification | R2 cho semantic contracts, R3 cho authority, verification và execution boundary |
| Hardware qualification | `PENDING_LINUX_HW` |
| Phạm vi lượt này | Mục 1 và Mục 2 |
| Thao tác trên workspace | Read-only, không tạo hoặc sửa file |

**Quy ước**

- `[EXISTING]` là file, symbol hoặc hành vi đã kiểm chứng trong mã nguồn.
- `[MODIFY]` là thay đổi đề xuất đối với thành phần hiện hữu.
- `[NEW]` là thành phần đề xuất mới. Nhãn đặt ở đầu bảng, schema hoặc code block áp dụng cho toàn bộ định nghĩa mới bên trong.
- Tất cả JSON example là fixture minh họa theo schema và quy ước thực tế của controller. Các giá trị hash minh họa chưa được tính từ artifact thực tế.

Tài liệu tham chiếu chính gồm `up_grade_LLM/01_architecture_assessment_intrinsic_llm.md`, `up_grade_LLM/02_redteam_architecture_decision_A_B_C.md`, `docs/roadmap/controller-module-map.md` và `repo-docs/decisions/ADR-010-two-tier-bounded-autonomy.md`.

Để rút gọn đường dẫn trong spec:

| Prefix | Repository |
|---|---|
| `APP/` | `repo-controller-app/` |
| `CORE/` | `repo-core-kernel/` |
| `CON/` | `repo-contracts/` |
| `PER/` | `repo-perception-ai/` |
| `HMI/` | `repo-hmi/` |
| `KUKA/` | `repo-hmi-kuka/` |
| `COBOT/` | `repo-hmi-cobot/` |

---

# 1. Bản vá kiến trúc cho bốn safety blocker

## 1.0. Kiến trúc đích và bất biến bắt buộc

Phase 1 giữ nguyên motion engine, compiler, safety kernel và phần lớn hệ thống IPC hiện có.

```text
Natural Language
       │
       ▼
PER/teaching/ [NEW]
LLM + MCP Teaching Process
       │
       │ TEACHING_PROPOSAL_ONLY
       │ Semantic JSON only
       ▼
APP — Teaching IPC Boundary [NEW]
       │
       ├── Immutable Semantic World
       ├── Approved Skill Catalog
       ├── Semantic SkillFlow Resolver
       │
       ▼
CompileSkillFlowToBurstIr [EXISTING]
       │
       ▼
Isolated Teaching Preview Worker [NEW]
       │
       ├── IK / trajectory generation
       ├── T1 velocity verification
       ├── Collision / workspace zones
       ├── SafetyShield dry-run
       └── Envelope verification
       │
       ▼
Immutable Preview Artifact [NEW]
       │
       ▼
Machine HMI — 3D Review
       │
       │ T1 + EXPERT + Mastership
       ▼
Server-side Approval Transaction [NEW]
       │
       ▼
SIM Trace Replay [NEW]
       │
       └── HMI visualization only
```

### Bốn bất biến không được vi phạm

1. **LLM chỉ được đề xuất chương trình semantic.**
2. **Controller là authoritative owner của geometry, recipe, verification và approval.**
3. **Một preview phải gắn với một immutable execution context xác định được bằng hash.**
4. **Phase 1 không tồn tại đường chuyển từ AI Teaching operation sang hardware execution.**

Đặc biệt, không sử dụng `RUN_APPROVED_SKILL_AUTONOMOUS` làm backend simulation.

---

## 1.a. Server-side Approval Transaction

### 1.a.1. Lỗ hổng hiện hữu

**[EXISTING]** `APP/src/ipc/AutonomyTemplateIpcModule.cpp:326–341`

RPC `FREEZE_SKILL_TEMPLATE` đang nhận trực tiếp:

```json
{
  "template_id": "bracket_u4",
  "preview_3d_confirmed": true,
  "operator_freeze_confirmed": true
}
```

Sau đó gọi:

```cpp
reg_.VerifyAndFreezeTemplate(
    tid, vctx, p3d, opf, ts_ms, frozen, vrep);
```

Hai boolean này chỉ chứng minh caller đã gửi `true`. Server chưa chứng minh được operator đã xem đúng preview của đúng draft.

Ngoài ra, thao tác ghi `LogOperatorEvent()` diễn ra sau `VerifyAndFreezeTemplate()`. Nếu freeze thành công nhưng audit thất bại, có thể tồn tại frozen record trong khi client nhận lỗi.

**[EXISTING]** `APP/src/planning/ApprovedSkillTemplateRegistry.cpp:73–90`

`BuildCanonicalManifestJson()` hiện hash các trường:

- `schema`
- `template_id`
- `skill_flow_canonical_sha256`
- `robot_model_id`
- TCP, workpiece frame, sensor calibration và revision tương ứng
- Workspace zones, payload và revision
- `approved_perception_model_hashes`
- `allowed_pose_envelope`
- `autonomy_limits`

Chưa có hash nội dung welding recipe, collision geometry và robot package đầy đủ.

**[EXISTING]** `APP/src/ipc/NabotWeldAndDiagIpcModule.cpp:136–143`

`ResolveBurstRecipe()` có cơ chế lookup theo slot, ID và fallback sang active recipe. Compiler cũng có default `mig_steel_default`.

Vì vậy, chỉ pin `recipe_id` chưa đủ để bảo đảm nội dung recipe lúc preview và lúc sử dụng giống nhau.

### 1.a.2. File và trách nhiệm

| File | Thay đổi |
|---|---|
| `[MODIFY] APP/include/robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp` | Mở rộng manifest version và context pin |
| `[MODIFY] APP/src/planning/ApprovedSkillTemplateRegistry.cpp` | Canonicalization, validation, persistence, runtime compatibility |
| `[NEW] APP/include/robotcontroller/planning/TeachingApprovalTransaction.hpp` | Kiểu dữ liệu và API transaction |
| `[NEW] APP/src/planning/TeachingApprovalTransaction.cpp` | Transaction state machine và commit |
| `[NEW] APP/src/planning/TeachingArtifactHasher.cpp` | Hash geometry, recipe và preview artifact |
| `[MODIFY] APP/src/ipc/AutonomyTemplateIpcModule.cpp` | Tách legacy freeze khỏi teaching approval |
| `[NEW] APP/src/ipc/TeachingApprovalIpcModule.cpp` | RPC approval dành riêng cho Machine HMI |

Đây là danh sách thành phần kiến trúc. Mỗi thay đổi sẽ được chia thành review unit riêng ở Phần 2.

### 1.a.3. Manifest `skill-template/1.1`

Giữ nguyên:

```cpp
// [EXISTING]
kSkillTemplateSchemaV10 = "skill-template/1.0";
```

Bổ sung version mới.

```cpp
// [NEW]
inline constexpr const char* kSkillTemplateSchemaV11 =
    "skill-template/1.1";

struct TeachingExecutionPins {
    std::string scene_geometry_hash;
    std::string recipe_content_hash;
    std::string robot_package_hash;
    std::string skill_catalog_hash;
    std::string verification_policy_hash;
    std::string calibration_content_hash;
    std::string execution_backend;
};
```

`[MODIFY] SkillTemplateManifest` bổ sung `TeachingExecutionPins` cho schema 1.1.

Canonical manifest 1.1 giữ toàn bộ trường 1.0 và bổ sung các trường sau.

**[NEW]**

```json
{
  "schema": "skill-template/1.1",
  "scene_geometry_hash": "<sha256>",
  "recipe_content_hash": "<sha256>",
  "robot_package_hash": "<sha256>",
  "skill_catalog_hash": "<sha256>",
  "verification_policy_hash": "<sha256>",
  "calibration_content_hash": "<sha256>",
  "execution_backend": "SIM_ONLY"
}
```

Lưu ý `schema` là tên key trong canonical manifest hiện hữu. `schema_version` là member của `SkillTemplateManifest` và được sử dụng trong các JSON contract khác.

Các method cần cập nhật đồng bộ:

- `ValidateManifestFields()`
- `BuildCanonicalManifestJson()`
- `ComputeSkillTemplateSha256()`
- `RegisterDraft()`
- `SaveAtomic()`
- `LoadFromDisk()`
- `VerifyRuntimeContext()`
- `CanExecuteTemplateInMode()`

**Quy tắc tương thích**

- Version 1.0 giữ nguyên canonical bytes và SHA-256.
- Version 1.1 bắt buộc đủ các pin mới.
- Không tự động nâng frozen template 1.0 thành approved template 1.1.
- Teaching template lưu trong namespace storage riêng.
- `CanExecuteTemplateInMode()` và `VerifyRuntimeContext()` phải từ chối dùng teaching template `SIM_ONLY` trên execution path truyền thống.

Điểm cuối rất quan trọng vì `CanExecuteTemplateInMode()` hiện cho phép `APPROVED_FROZEN` trong `MANUAL_T1`, `AUTO` và `EXT` tại `ApprovedSkillTemplateRegistry.cpp:157–162`.

### 1.a.4. Quy tắc hash

**[NEW]** Controller là nơi duy nhất tính authoritative hash.

| Hash | Dữ liệu được hash |
|---|---|
| `draft_sha256` | Semantic flow đã resolve, native SkillFlow canonical, binding và policy version |
| `recipe_content_hash` | Toàn bộ recipe đã resolve, chuẩn hóa units và sắp xếp theo ID |
| `scene_geometry_hash` | Frame topology, nominal transforms, fixture, clamp, obstacle geometry, seam và approved pose definitions |
| `robot_package_hash` | Robot model, kinematic chain, limits, safety configuration và collision radii |
| `calibration_content_hash` | TCP, base, workpiece nominal calibration, sensor transforms |
| `verification_policy_hash` | T1 policy, collision margins, zones, payload, envelope và verifier version |
| `preview_hash` | Toàn bộ input pin, exact world snapshot, start joints, trajectory digest, verification results và source map |

#### Recipe hash phải bao phủ field thật

**[EXISTING]** `APP/include/robotcontroller/welding/WeldProcessTypes.hpp:25–31`

`welding::WeldRecipe` có các field:

```text
recipe_id
wire_feed_mm_min
voltage_v
current_a
travel_speed_mm_s
crater_wire_feed_mm_min
crater_voltage_v
preflow_ns
ignition_timeout_ns
crater_fill_ns
postflow_ns
arc_loss_timeout_ns
stale_feedback_ns
```

Tất cả phải nằm trong canonical recipe content.

Phase 1 chỉ cho phép recipe được phê duyệt trước, resolve theo exact ID và immutable content.

Cấm fallback sang active recipe, slot alias hoặc default recipe nếu không có binding được duyệt.

#### Canonical serialization

- UTF-8, không BOM.
- Object key theo thứ tự deterministic.
- Reject duplicate keys, NaN, Infinity và số ngoài giới hạn.
- Chuẩn hóa `-0.0` thành `0.0`.
- Array mang thứ tự thực thi giữ nguyên thứ tự.
- Collection mang ý nghĩa tập hợp được sort và loại duplicate trước khi hash.
- Hash SHA-256 lowercase, 64 ký tự.
- Giữ nguyên `CanonicalizeSkillFlowJson()` hiện hữu cho native SkillFlow.
- Không đưa `preview_hash` vào chính dữ liệu dùng để tính `preview_hash`.

Các client C# và Python được quyền đối chiếu hash. Chúng không có quyền cung cấp hash thay thế cho kết quả tính phía server.

### 1.a.5. Approval transaction

**[NEW]**

```cpp
enum class TeachingApprovalState : uint8_t {
    PREVIEW_READY,
    REVIEW_OPEN,
    COMMITTING,
    APPROVED,
    REJECTED,
    EXPIRED,
    INVALIDATED
};

struct TeachingApprovalTransaction {
    std::string approval_id;
    std::string operation_id;
    std::string template_id;

    std::string draft_sha256;
    std::string preview_hash;
    std::string scene_geometry_hash;
    std::string recipe_content_hash;

    std::string world_id;
    uint64_t world_revision;

    uint64_t draft_revision;
    uint64_t mastership_epoch;
    uint64_t daemon_boot_epoch;
    uint64_t expires_at_monotonic_ns;

    std::string operator_session_id;
    std::string owner_client_id;
    std::string challenge_digest;

    TeachingApprovalState state;
};
```

`operator_session_id` là session đã xác thực phía server. Không lấy từ chuỗi tùy ý trong payload.

#### RPC mới

**[NEW] — Machine HMI only**

| RPC | Input bắt buộc | Kết quả |
|---|---|---|
| `GET_TEACHING_PREVIEW_ARTIFACT` | `operation_id` | Artifact immutable và visual diff |
| `BEGIN_TEACHING_APPROVAL` | `operation_id`, `preview_hash`, `draft_revision`, `idempotency_key` | `approval_id`, challenge dùng một lần, TTL |
| `COMMIT_TEACHING_APPROVAL` | `approval_id`, challenge, `preview_hash`, `idempotency_key` | Approved record và audit receipt |
| `REJECT_TEACHING_APPROVAL` | `approval_id`, `reason_code`, `idempotency_key` | `REJECTED` |

Token mastership sử dụng identity envelope hiện hữu. Không đưa token vào artifact hoặc log.

TTL đề xuất cho approval transaction là **120 giây**, độc lập với TTL của mastership.

Mastership phải được renew trong suốt thời gian review.

#### Check bắt buộc tại BEGIN và COMMIT

```text
Authenticated machine HMI
AND operation == PREVIEW_READY / REVIEW_OPEN
AND runner.Mode() == MANUAL_T1
AND UserRole() == EXPERT
AND strict mastership active
AND current owner == transaction owner
AND current mastership_epoch == pinned epoch
AND current daemon_boot_epoch == pinned epoch
AND current world revision == preview revision
AND all immutable content hashes match
AND payload verified
AND no safety fault / active motion / live arc
AND preview verification == PASS
AND audit storage available
```

`ADMIN` không được tự động coi là `EXPERT` trong Phase 1. Nếu muốn cấp quyền tương đương, phải đưa thành policy riêng.

**[EXISTING]** `NabotWeldAndDiagIpcModule.cpp:363–380` có `AUTH_SWITCH_USER_ROLE`, `RoleAuthStore::VerifyRolePasscode()` và `AuthRole::EXPERT`.

**[EXISTING]** `APP/include/robotcontroller/ipc/RoleAuthStore.hpp` có `RoleAuthSource::SIM_DEFAULT` và `CONFIGURED`.

Teaching approval phải sử dụng configured authentication. Không chấp nhận SIM default passcode làm bằng chứng operator approval.

Cơ chế role dùng chung hiện tại cũng chưa đủ để chứng minh danh tính cá nhân. Phase 1 tối thiểu phải bind authenticated HMI session, client identity và lease epoch. Nếu sản phẩm yêu cầu audit theo từng nhân viên, phải bổ sung individual operator authentication.

#### Commit atomic

```text
Lock operation record
    ↓
Revalidate all pinned inputs
    ↓
Compare-and-swap draft_revision
    ↓
Consume one-time challenge
    ↓
Persist COMMIT_INTENT + audit
    ↓
Persist frozen record + approval receipt
    ↓
Publish COMMITTED state
    ↓
Return approved result
```

Dùng một durable transaction journal cục bộ hoặc transactional store tương đương.

`SaveAtomic()` hiện hữu hữu ích cho một file riêng lẻ. Nó chưa bảo đảm atomicity giữa template, approval receipt và audit.

Nếu daemon crash hoặc disk-full giữa transaction, record chưa có commit marker hợp lệ phải bị cách ly. Recovery không được tự động chạy operation.

### 1.a.6. Phân biệt structural drift và pose drift

Theo `ADR-010-two-tier-bounded-autonomy.md:45–57`, phôi được phép thay đổi pose trong envelope đã duyệt.

Không được hash mọi measured pose vào structural template hash vì như vậy sẽ phá bounded autonomy.

| Thay đổi | Xử lý |
|---|---|
| Semantic node, thứ tự node, skill version | `INVALIDATED_DRIFT` |
| Đổi recipe content dù giữ nguyên ID | `INVALIDATED_DRIFT` |
| Đổi fixture, clamp, mesh, OBB | `INVALIDATED_DRIFT` |
| Đổi TCP, robot package, base calibration | `INVALIDATED_DRIFT` |
| Đổi payload, zones hoặc verification policy | `INVALIDATED_DRIFT` |
| World revision đổi khi đang review | Hủy transaction và preview lại |
| Pose phôi đổi sau approval, còn trong envelope | Giữ design approval, bắt buộc verification lại với pose mới |
| Pose ngoài envelope | Chặn operation và yêu cầu operator xử lý |
| Không xác định được loại thay đổi | Fail-closed |

Cần tách hai loại transform:

```text
T_base_workpiece_nominal
    Calibrated definition → structural hash

T_base_workpiece_observed
    Measurement / simulated displacement → observation revision
```

Transform observation không được ghi đè trực tiếp nominal calibration frame.

**Bẫy thực tế:** `ScanToWeldCoordinator.cpp:223` hiện có `frame_reg_.UpsertFrame()` khi tiếp nhận localized pose. Nếu tái sử dụng nguyên cơ chế này cho teaching, mỗi observation có thể làm thay đổi calibration revision.

Phase 1 phải giữ pose overlay riêng.

Sau approval, khi pose thay đổi hợp lệ:

1. Kiểm tra provenance, freshness và envelope.
2. Dùng `ApplyWorkpiecePoseShiftToIr()`.
3. Transform lại các OBB thuộc phôi.
4. Giữ nguyên fixture và clamp cố định.
5. Chạy lại toàn bộ preflight.
6. Sinh execution verification artifact mới gắn revision hiện tại.
7. Chỉ cho phép SIM replay của trajectory vừa được kiểm tra.

Không tái sử dụng trajectory đã preview tại pose cũ.

---

## 1.b. Authority & Strict Mastership

### 1.b.1. Hiện trạng

**[EXISTING]**

`APP/include/robotcontroller/ipc/ControlAuthorityManager.hpp:17–39`

```cpp
enum class ControlAuthorityPolicyMode : uint8_t {
    COMPAT_LEASE_ACTIVATED = 0,
    STRICT_MASTERSHIP_REQUIRED = 1
};
```

`AuthorityClientKind` hiện có sáu giá trị từ `0` đến `5`.

`ControlAuthorityManager.cpp:460` có đường tương thích:

```cpp
if (!lease_active_ && !strict) return false;
```

Trong chế độ này, khi chưa có lease và strict chưa bật, mutator truyền thống có thể được dispatcher xử lý tiếp.

Không được để teaching identity rơi vào nhánh compat này.

### 1.b.2. Identity mới

**[MODIFY]** `APP/include/robotcontroller/ipc/ControlAuthorityManager.hpp`

```cpp
enum class AuthorityClientKind : uint8_t {
    UNSPECIFIED_LEGACY    = 0,
    HMI_PENDANT           = 1,
    HMI_KUKA              = 2,
    HMI_COBOT             = 3,
    STUDIO_READONLY       = 4,
    DIAGNOSTIC_READONLY   = 5,

    TEACHING_PROPOSAL_ONLY = 6  // [NEW]
};
```

**[MODIFY]** `APP/src/ipc/ControlAuthorityManager.cpp`

Cập nhật đủ:

- `ParseClientKindStr()` tại dòng 49–55.
- `ToString(AuthorityClientKind)` tại dòng 196–198, bao gồm giới hạn `< 6u` hiện hữu.
- `ResolveRequestIdentity()`.
- `PreCheckAndHandle()`.
- `ClassifyAuthorityCommand()` nếu cần phân loại RPC mới.

`TEACHING_PROPOSAL_ONLY` thuộc client identity. Không thêm nó vào `ControllerUserRole` vì đây không phải role operator.

### 1.b.3. Allowlist phía server

**[NEW]**

| RPC | Teaching | Machine HMI |
|---|---:|---:|
| `GET_TEACHING_CAPABILITIES` | ✅ | ✅ |
| `GET_TEACHING_WORLD` | ✅ | ✅ |
| `GET_TEACHING_SKILL_CATALOG` | ✅ | ✅ |
| `CREATE_TEACHING_OPERATION` | ✅ | ✅ |
| `VALIDATE_TEACHING_OPERATION` | ✅ | ✅ |
| `PREVIEW_TEACHING_OPERATION` | ✅ | ✅ |
| `GET_TEACHING_OPERATION_STATE` | ✅ Giới hạn operation của session | ✅ |
| `GET_TEACHING_PREVIEW_ARTIFACT` | Chỉ diagnostic đã lọc | ✅ |
| `BEGIN_TEACHING_APPROVAL` | ❌ | ✅ Có điều kiện |
| `COMMIT_TEACHING_APPROVAL` | ❌ | ✅ Có điều kiện |
| `START_TEACHING_SIMULATION` | ❌ | ✅ Có điều kiện |
| `CANCEL_TEACHING_OPERATION` | ❌ | ✅ |

Teaching identity mặc định từ chối mọi command không thuộc allowlist.

Các RPC hiện hữu sau phải bị chặn rõ ràng:

```text
ACQUIRE_CONTROL_MASTERSHIP
AUTH_SWITCH_USER_ROLE
REGISTER_SKILL_TEMPLATE
FREEZE_SKILL_TEMPLATE
RUN_APPROVED_SKILL_AUTONOMOUS
COMPILE_BURST_PROGRAM
EXECUTE_TYPED_SKILL
START_JOB
SET_OPERATION_MODE
SET_DIGITAL_OUTPUT_SAFE
SET_WELD_RECIPE
```

Đồng thời từ chối mọi motion, resume, jog, homing, raw I/O, live arc, VLA stream activation, safety reset và thay đổi configuration.

### 1.b.4. Thứ tự kiểm tra

**[MODIFY]** `ControlAuthorityManager::PreCheckAndHandle()` tại `ControlAuthorityManager.cpp:336–367`.

```text
1. CheckAndExpireLease()
2. Giữ emergency-stop fast path hiện hữu
3. Reject invalid identity metadata
4. ResolveRequestIdentity()
5. Verify authenticated transport identity [NEW]
6. Teaching-specific allowlist [NEW]
7. Existing authority queries
8. Existing acquisition / renewal / release
9. Existing Studio / Diagnostic policies
10. Existing strict / compat mastership logic
```

Nhánh teaching phải đứng trước `GET_CONTROL_AUTHORITY_STATE`, acquisition và compat fallback.

**Giữ nguyên stop precedence.**

`IsEmergencyStopCommand()` hiện nhận diện:

- `JOG_STOP`
- `STOP_JOB`
- `STOP_HOMING`
- `WELD_ARC_STOP`
- `DISARM_VLA_STREAM`
- `JOG_KEEPALIVE` với `deadman_held=false`

Các đường dừng hiện hữu trên control channel tiếp tục được ưu tiên độc lập. MCP không expose chúng thành tool.

### 1.b.5. Chống giả mạo identity

Đây là blocker quan trọng nhất của phần authority.

**[EXISTING]** `APP/include/robotcontroller/ipc/IpcEnvelope.hpp`

Envelope có:

```text
schema_version
type
correlation_id
ts_ms
payload
client_id
client_kind
mastership_token
identity_metadata_invalid
```

Các trường `client_id` và `client_kind` do caller gửi không đủ chứng minh caller là Machine HMI.

**[NEW]** Bổ sung trusted ingress cho teaching process:

```text
LLM process
    ↓
Restricted local IPC endpoint
    ↓
Server-assigned principal
    ↓
TEACHING_PROPOSAL_ONLY
    ↓
Dedicated teaching allowlist
```

Yêu cầu triển khai:

- Windows sử dụng local named pipe có ACL hoặc cơ chế authenticated local IPC tương đương.
- Linux tương lai sử dụng Unix domain socket với peer credentials và filesystem permissions.
- Teaching process chạy dưới OS principal riêng.
- Không cấp teaching process quyền kết nối generic controller command endpoint.
- Không chuyển tiếp raw IPC command từ MCP.
- `client_kind` tự khai khác trusted principal phải bị reject.
- Không truyền mastership token hoặc HMI passcode sang teaching process.

Có thể giữ ZeroMQ cho controller và HMI hiện tại. Lớp ingress mới chỉ xử lý một tập RPC teaching nhỏ.

Nếu không chứng minh được isolation giữa teaching process và generic command endpoint, **không bật teaching capability**.

### 1.b.6. Strict mastership không phá test cũ

**[EXISTING]**

- `APP/include/robotcontroller/ipc/ControllerDaemonHost.hpp:38` có `require_mastership = false`.
- `APP/src/ipc/ControllerDaemonHost.cpp:153,175–177` cấu hình policy khi boot.
- `ControlAuthorityManager::kStrictEnvVar = "GRC_REQUIRE_MASTERSHIP"`.
- Có CLI `--require-mastership`.
- TTL mặc định 2.000 ms, hợp lệ từ 250 đến 10.000 ms.

**[NEW]** Thêm configuration flag:

```cpp
bool enable_ai_teaching_sim = false;
```

Policy boot:

```cpp
// [NEW] Proposed logic
const bool strict_required =
    cfg.require_mastership ||
    ControlAuthorityManager::IsStrictEnvEnabled() ||
    cfg.enable_ai_teaching_sim;
```

| Configuration | Kết quả |
|---|---|
| Legacy default | Giữ compat hiện tại |
| `--require-mastership` | Strict |
| AI teaching enabled | Strict bắt buộc |
| AI teaching + non-SIM backend | Reject activation |
| AI teaching + auth chưa cấu hình | Reject activation |
| AI teaching + transport isolation thiếu | Reject activation |

Trong quá trình daemon khởi tạo nội bộ, teaching ingress chưa được bind cho tới khi strict policy hoàn tất.

Giữ regression behavior của:

- `APP/tests/test_kabot_control_auth_r3.cpp`
- `APP/tests/test_b22_canary_autonomy_ipc.cpp`

Test B22 hiện có flow chuyển `AUTO` rồi freeze bằng hai boolean. Chỉ duy trì đường đó trong legacy compatibility profile đã cô lập khỏi teaching. Không cho teaching profile fallback nếu approval transaction thất bại.

---

## 1.c. Unified Mandatory World

### 1.c.1. Ba vấn đề đã xác minh

#### Vấn đề 1 — Có thể bỏ qua collision scene

**[EXISTING]** `APP/include/robotcontroller/exec/BurstPreflightPipeline.hpp:26–32`

```cpp
const planning::ValidatedSceneView* optional_scene = nullptr;
```

**[EXISTING]** `APP/src/exec/BurstPreflightPipeline.cpp:85–95`

Collision check chỉ chạy khi:

```cpp
if (ctx.optional_scene != nullptr) {
    // CheckPoseCollisionFree11(...)
}
```

#### Vấn đề 2 — Perception nhận world khác world đã verification

**[EXISTING]** `AutonomyTemplateIpcModule.cpp:405–416`

World được tạo lại với:

```cpp
{"scene_revision", ++ctx_.job_seq}
{"obstacles", nlohmann::json::array()}
```

Sau đó gửi `SET_WORLD_SNAPSHOT`.

Việc này làm mất collision geometry và tạo revision mới không còn liên hệ chặt chẽ với preview.

#### Vấn đề 3 — `LastScene()` không giữ snapshot gốc

**[EXISTING]** `APP/include/robotcontroller/ipc/ScanToWeldCoordinator.hpp:46–48`

```cpp
CaptureSceneSnapshot(
    planning::ValidatedSceneView scene,
    uint64_t cap_ns);

SceneCapturedNs();

LastScene();
```

`ValidatedSceneView` tại `CollisionPreflightChecker.hpp:23–26` chỉ giữ:

```text
ts_ns
scene_revision
obstacles_base
valid
```

Frame graph, parent relationships, local obstacle coordinates và producer provenance không còn đầy đủ sau khi flatten.

Không thể reconstruct chính xác immutable world gốc chỉ từ `LastScene()`.

### 1.c.2. Immutable snapshot bundle

**[NEW]** `APP/include/robotcontroller/planning/TeachingWorldSnapshot.hpp`

```cpp
struct TeachingWorldSnapshot {
    std::string world_id;
    uint64_t revision;

    std::string world_kind;
    std::string clock_domain;
    std::string producer;

    uint64_t captured_ns;
    uint64_t calibration_revision;

    std::string canonical_world_json;
    std::string snapshot_sha256;
    std::string scene_geometry_hash;

    ValidatedSceneView collision_view;
};
```

Tại non-RT boundary có thể sử dụng:

```cpp
// [NEW]
using TeachingWorldHandle =
    std::shared_ptr<const TeachingWorldSnapshot>;
```

Worker chỉ sở hữu immutable handle. Không giữ reference tới `ScanToWeldCoordinator` hoặc mutable registry.

**[MODIFY]** `ScanToWeldCoordinator`

Bổ sung đường capture mới:

```cpp
// [NEW]
CaptureVerifiedWorldSnapshot(...);

LastVerifiedWorldSnapshot() const;
```

Giữ `CaptureSceneSnapshot()` và `LastScene()` cho legacy consumers.

Luồng capture mới:

```text
Receive full world-snapshot/0.1
    ↓
Validate original frame graph + units + obstacles
    ↓
Retain canonical original JSON
    ↓
ParseWorldSnapshotForPlanning()
    ↓
Build ValidatedSceneView
    ↓
Compute provenance + hashes
    ↓
Publish immutable snapshot atomically
```

Nếu chỉ nhận được `ValidatedSceneView` cũ, không nâng nó thành verified teaching world.

### 1.c.3. Mandatory world policy trong preflight

**[MODIFY]** `BurstPreflightContext`

Thêm cuối struct để giảm ảnh hưởng aggregate initialization hiện hữu.

```cpp
// [NEW]
enum class SceneRequirement : uint8_t {
    LEGACY_OPTIONAL,
    REQUIRED_VERIFIED_WORLD
};

SceneRequirement scene_requirement =
    SceneRequirement::LEGACY_OPTIONAL;
```

Teaching worker bắt buộc sử dụng `REQUIRED_VERIFIED_WORLD`. Caller không được truyền policy này từ JSON.

**[MODIFY]** `RunBurstPreflightPipeline()` kiểm tra trước trajectory generation:

```cpp
// [NEW] Pseudocode
if (ctx.scene_requirement ==
    SceneRequirement::REQUIRED_VERIFIED_WORLD) {

    if (ctx.optional_scene == nullptr ||
        !ctx.optional_scene->valid ||
        ctx.optional_scene->obstacles_base.empty()) {
        return RejectRequiredScene();
    }
}
```

Bổ sung kiểm tra identity và provenance tại teaching context factory trước khi gọi pipeline. `ValidatedSceneView` đơn lẻ chưa đủ thông tin để kiểm tra các trường này.

**[NEW]** Diagnostic codes:

| Code | Điều kiện |
|---|---|
| `WORLD_REQUIRED` | Không có world |
| `WORLD_EMPTY` | Không có obstacle |
| `WORLD_STALE` | Snapshot quá hạn |
| `WORLD_REVISION_MISMATCH` | Revision không khớp |
| `WORLD_PROVENANCE_INVALID` | Producer hoặc nguồn dữ liệu không hợp lệ |
| `WORLD_CLOCK_MISMATCH` | Sai clock domain |
| `WORLD_GEOMETRY_MISMATCH` | Geometry hash thay đổi |
| `WORLD_CALIBRATION_MISMATCH` | Calibration revision thay đổi |
| `WORLD_REQUIRED_OBJECT_MISSING` | Thiếu fixture, clamp, workpiece hoặc đối tượng bắt buộc |

Không dùng `obstacles.size() > 0` làm tiêu chí duy nhất. Một world chỉ chứa mặt bàn nhưng thiếu clamp bắt buộc cũng phải bị reject.

### 1.c.4. Các đường gọi cần khóa

| File hiện hữu | Yêu cầu |
|---|---|
| `APP/src/ipc/AutonomyTemplateIpcModule.cpp` | Bỏ nhánh tự tạo world rỗng |
| `APP/src/planning/ApprovedSkillTemplateRegistry.cpp` | Propagate mandatory scene khi verify teaching |
| `APP/src/exec/BoundedAutonomyGateEngine.cpp` | Required scene cho autonomous path được harden |
| `APP/src/exec/HybridBurstOrchestrator.cpp` | Không làm rơi scene policy giữa preflight và execution |
| `APP/src/exec/BurstPreflightPipeline.cpp` | Reject null/invalid/empty scene theo policy |
| `APP/src/ipc/ScanToWeldCoordinator.cpp` | Giữ snapshot đầy đủ trước khi flatten |

`HybridBurstOrchestrator::SetSceneAndZones()` hiện lưu pointer scene. Với context mới, object sở hữu scene phải sống xuyên suốt operation.

Đối với automated path cũ cần world mandatory, fixture test phải được cấp scene hợp lệ. Không tạo obstacle giả để giữ test xanh.

### 1.c.5. World synchronization với perception

**[EXISTING]** `PER/src/policy/PerceptionDaemonHost.cpp:191–201`

`SET_WORLD_SNAPSHOT` hiện cập nhật `current_world_` và trả `WORLD_SNAPSHOT_ACK` với `scene_revision`.

**[MODIFY]** Gửi nguyên snapshot đã được kiểm tra:

```json
{
  "world_snapshot": {
    "schema_version": "world-snapshot/0.1",
    "ts_ns": 1000000000,
    "scene_revision": 42,
    "producer": "sim_fixture",
    "units": {
      "length": "mm",
      "angle": "rad"
    },
    "frames": [],
    "obstacles": [
      {
        "obstacle_id": "clamp_C",
        "frame_id": "base",
        "kind": "keepout",
        "center_mm": [420, 30, 500],
        "half_extents_mm": [10, 10, 30],
        "quat_wxyz": [1, 0, 0, 0]
      }
    ]
  }
}
```

Ví dụ trên chỉ minh họa transport của inner snapshot. Fixture đầy đủ nằm tại Mục 2.1.

**[NEW]** Khi dùng world sync cho teaching-aware perception, bổ sung acknowledgement có `world_id`, `scene_revision`, `snapshot_sha256` và `calibration_revision`. Server phải đối chiếu toàn bộ.

Không restamp `ts_ns`, không dùng `++job_seq` làm world revision và không gửi mảng obstacle rỗng.

Phase 1 ưu tiên dùng immutable SIM world cục bộ. Không gọi `SET_WORLD_SNAPSHOT` vào perception daemon đang giữ Belief World của hệ thống vận hành.

### 1.c.6. Clock và freshness

Phải tách:

| Clock | Mục đích |
|---|---|
| Monotonic controller clock | Lease, timeout, approval expiry |
| Observation clock | Data freshness |
| Simulation clock | Immutable SIM fixture và replay |

`AutonomyLimits::max_scene_age_ms` hiện mặc định `1500`.

Không dùng thời gian operator ngồi review để làm hết hạn một static SIM fixture bất biến. SIM snapshot sử dụng clock domain riêng và kiểm tra revision/hash tại mỗi boundary.

Belief snapshot tương lai vẫn phải tuân thủ freshness thực tế. Không được reset timestamp để qua gate.

---

## 1.d. Isolated Preview / Dry-run Execution Context

### 1.d.1. Vì sao không dùng trực tiếp execution path cũ

Ba bằng chứng quan trọng:

| File | Hành vi hiện hữu |
|---|---|
| `AutonomyTemplateIpcModule.cpp:282` | Có thể gọi `ctx_.runner.StepCycle()` ngay trong common readiness path |
| `ApprovedSkillTemplateRegistry.cpp:248` | Tạo `BurstPreflightContext` với `is_t1_mode=false` |
| `BoundedAutonomyGateEngine.cpp:270–272,425–435` | Reject dry-run, sau đó có đường gọi `StartProgram()` và `RunUntilBlockedOrDone()` |

Ngoài ra, `HybridBurstOrchestrator::SetDryRun(bool)` chỉ thay đổi trạng thái dry-run của orchestrator. Nó không chứng minh toàn bộ execution graph đã được cách ly khỏi hardware.

### 1.d.2. Context mới

**[NEW]**

```text
APP/include/robotcontroller/exec/TeachingPreviewContext.hpp
APP/include/robotcontroller/exec/TeachingOperationManager.hpp
APP/src/exec/TeachingPreviewWorker.cpp
APP/src/exec/TeachingOperationManager.cpp
APP/src/exec/TeachingTraceReplay.cpp
```

```cpp
// [NEW] Conceptual data contract
struct TeachingPreviewContext {
    TeachingWorldHandle world;

    robotcore::config::RobotPackage package;
    jobs::ToolFrameSnapshot tool;

    std::array<double, 11> start_q11;

    welding::WeldRecipe recipe;
    planning::CollisionCheckConfig collision_config;

    robotcore::safety::WorkspaceZoneSetPod zones;

    double payload_velocity_scale;
    double payload_accel_jerk_scale;

    bool payload_verified;
};
```

Context phải bổ sung immutable submit rules, nominal workpiece transform, envelope, verifier policy và các pin đã mô tả tại Mục 1.a trong implementation.

Không được chứa:

```text
MotionSimRunner&
JobManager&
HybridBurstOrchestrator&
CellSharedContext&
IWeldProcessPort*
Hardware port
Live digital I/O adapter
Servo / EtherCAT connection
Mutable frame registry
```

### 1.d.3. Verification pipeline

Tái sử dụng trực tiếp các thành phần hiện hữu:

```text
Semantic SkillFlow
    ↓
[NEW] Resolve approved references
    ↓
CanonicalizeSkillFlowJson()
    ↓
CompileSkillFlowToBurstIr()
    ↓
AuditIrAutonomyBudgets()
    ↓
[NEW] Restricted IR validation
    ↓
RunBurstPreflightPipeline()
    ↓
VerifyTemplateEnvelopeOffline() — hardened
    ↓
[NEW] Immutable diagnostic + trajectory artifact
```

Phase 1 chỉ chấp nhận:

- `IrBlockKind::MOTION_BURST`
- `IrBlockKind::WELD_BARRIER`
- Cartesian `LIN` từ approved path.
- Một fixed robot model và một fixed workcell.
- Không external-axis movement.
- Không weave, RTCP, spline, interrupt, loop, raw I/O hoặc arbitrary perception callback.

`WELD_BARRIER` chỉ sinh marker trên simulation timeline.

Không phát command tới welding controller.

#### Verification theo sáu stage hiện tại

**[EXISTING]** `BurstPreflightPipeline.hpp:15–24`

| Stage | Teaching requirement |
|---|---|
| `P1_IK_AND_WEAVE` | IK, reachability, continuity, start joint limits |
| `P2_VELOCITY_AND_T1` | Bắt buộc `is_t1_mode=true` |
| `P3_SUBMIT_IO_CONFLICT` | Không cho phép generated I/O hoặc trigger |
| `P4_COLLISION` | Mandatory world và đầy đủ obstacle |
| `P5_WORKSPACE_ZONES` | Zone configuration hợp lệ và khớp revision |
| `P6_SAFETY_SHIELD_DRY_RUN` | Mọi sample phải trả `Verdict::ACCEPT` |

Tại `BurstPreflightPipeline.cpp:74–76,129–131`, code có cả requested speed check và actual TCP speed check theo giới hạn T1 250 mm/s.

Teaching profile phải giữ cả hai.

#### Singularity

**[EXISTING]**

- `CORE/include/robotcore/safety/SafetyConfig.hpp:27` có `check_singularity=false` mặc định.
- `CORE/src/safety/SafetyShield.cpp:297–304,324–330` kiểm tra sigma khi cấu hình bật.

Vì vậy, không được hiển thị `Singularity PASS` chỉ vì Shield trả `ACCEPT`.

Phase 1 yêu cầu robot package đã validate có singularity verification phù hợp. Nếu không có, trả `[NEW] SINGULARITY_CHECK_UNAVAILABLE` và chặn approval.

#### Envelope

`VerifyTemplateEnvelopeOffline()` hiện kiểm tra nominal và 64 corner của `AllowedPoseEnvelope`.

Cần harden:

- Propagate T1 policy.
- Chạy mọi burst theo thứ tự với joint cuối burst trước.
- Dịch cả target và geometry thuộc phôi theo mỗi corner.
- Giữ fixture cố định.
- Kiểm tra đúng weld barrier và recipe binding.
- Kiểm tra tính liên tục tại boundary giữa các burst.
- Giữ branch-flip verification hiện tại.

64 corner là bằng chứng kiểm tra hữu hạn. Không được quảng bá rằng toàn bộ miền SE(3) liên tục đã được chứng minh an toàn.

### 1.d.4. C08 Operation Lifecycle

**[NEW]** Logical operation state:

```text
CREATED
   │ Validate
   ▼
VALIDATED
   │ Preview
   ▼
PREVIEWING
   ├──────────────► VERIFICATION_FAILED
   ▼
PREVIEW_READY
   │ Begin approval
   ▼
REVIEW_OPEN
   ├──────────────► REJECTED
   │ Commit approval
   ▼
APPROVED_SIM
   │ Start
   ▼
REPLAYING
   ▼
COMPLETED

Các nhánh bổ sung:
CANCELLING → CANCELLED
INVALIDATED
EXPIRED
RECOVERY_REQUIRED
FAULTED
```

Không đồng nhất state của operation với `SkillTemplateStatus`.

`SkillTemplateStatus` hiện hữu vẫn gồm:

```text
DRAFT_PROPOSAL
VERIFIED_OFFLINE
APPROVED_FROZEN
INVALIDATED_DRIFT
```

#### Mapping lifecycle

| C08 operation | RPC `[NEW]` | Side effect |
|---|---|---|
| Create | `CREATE_TEACHING_OPERATION` | Lưu immutable draft |
| Validate | `VALIDATE_TEACHING_OPERATION` | Resolve references và compile |
| Preview | `PREVIEW_TEACHING_OPERATION` | Chạy isolated worker |
| Approve | `BEGIN_TEACHING_APPROVAL` + `COMMIT_TEACHING_APPROVAL` | Ghi approval receipt |
| Start | `START_TEACHING_SIMULATION` | Replay verified trace |
| GetState | `GET_TEACHING_OPERATION_STATE` | Read-only |
| Cancel | `CANCEL_TEACHING_OPERATION` | Hủy worker hoặc dừng replay |

`Start` trong Phase 1 chỉ đọc trajectory artifact. Không gọi `StartProgram()`, `START_JOB` hoặc `RUN_APPROVED_SKILL_AUTONOMOUS`.

#### Operation record tối thiểu

**[NEW]**

```json
{
  "operation_id": "op_b22_0001",
  "request_id": "req_0001",
  "idempotency_key": "idem_b22_0001",
  "skill_version": "1.0",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "authority_epoch": 12,
  "execution_state": "PREVIEW_READY",
  "execution_backend": "SIM_ONLY",
  "result": "PASS",
  "fault_code": null,
  "recovery_required": false
}
```

#### Idempotency và recovery

- `operation_id` do server sinh.
- Mỗi mutating RPC có `idempotency_key`.
- Deduplication key gồm authenticated principal, RPC và idempotency key.
- Cùng key, cùng request digest trả kết quả trước.
- Cùng key, khác request digest trả `[NEW] IDEMPOTENCY_CONFLICT`.
- Timeout chưa xác định kết quả trả trạng thái cần đối soát bằng `GetState`.
- `Cancel` cần acknowledgment và terminal state.
- Daemon restart không tự replay, không tự resume.
- Lease expiry hoặc takeover vô hiệu approval transaction đang mở và dừng replay theo policy fail-closed.
- E-stop hoặc safety latch vô hiệu quyền bắt đầu và hủy operation đang hoạt động.

Worker chạy bất đồng bộ trên non-RT thread với bounded queue. Phase 1 giới hạn một preview đang chạy cho mỗi workcell.

Không thực hiện 64-corner verification trực tiếp trong synchronous ZeroMQ REP handler của `APP/src/ipc/ZmqIpcServer.cpp`.

### 1.d.5. HMI phải có màn hình SIM riêng

**[EXISTING]**

`HMI/src/RobotHmi.Protocol/BoundedAutonomyContractsAndClient.cs`

| Method | Dòng |
|---|---:|
| `RegisterSkillTemplate()` | 335 |
| `VerifySkillTemplateEnvelope()` | 373 |
| `FreezeSkillTemplate()` | 382 |
| `GetSkillTemplateState()` | 393 |
| `RunApprovedSkillAutonomous()` | 404 |

`KUKA/src/RobotHmi.Kuka.App/Hmi/TechPacks/KukaShellHostAndTechPacks.cs:330–358` có `FreezeTemplateWithTwoStepPromptAsync()`.

`COBOT/src/RobotHmi.Cobot.App/Autonomy/OperatorAutonomyScreenView.cs:98` gọi trực tiếp `RUN_APPROVED_SKILL_AUTONOMOUS`.

**[NEW]** Tách client và view:

```text
HMI/src/RobotHmi.Protocol/
    TeachingOperationsClient.cs
    TeachingPreviewContracts.cs

KUKA/src/RobotHmi.Kuka.App/Hmi/Teaching/
    TeachingSimulationView.cs

COBOT/src/RobotHmi.Cobot.App/Teaching/
    TeachingSimulationView.cs
```

Màn hình Phase 1 có:

- Banner cố định **SIMULATION ONLY**.
- Original path và proposed path.
- Robot, TCP, fixture, clamp và workpiece.
- Envelope và clearance.
- Node gây lỗi.
- World revision, recipe ID và verification status.
- Nút Review, Reject, Approve Simulation, Replay, Cancel.

Không reuse nút Run Autonomy cũ và không cho view mới gọi generic raw command API.

---

# 2. JSON Contracts — C07/C08

## 2.0. Quy ước chung

Bốn contract mới:

| Contract `[NEW]` | Producer | Consumer |
|---|---|---|
| `semantic-world/1.0` | Controller world snapshot owner | Teaching service, verifier, HMI |
| `skill-catalog/1.0` | Controller | Teaching service, HMI |
| `semantic-skill-flow/1.0` | LLM Teaching Adapter | Controller resolver |
| `preview-diagnostic/1.0` | Controller verifier | Teaching service, HMI |

Theo Gate 3, bốn schema này dùng chung một semantic binding layer và một native compiler. Không tạo thêm universal IR hoặc transport abstraction.

### Shared definitions

**[NEW]** `CON/schemas/common/teaching-types-1.0.schema.json`

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "urn:grc:teaching-types:1.0",
  "$defs": {
    "id": {
      "type": "string",
      "pattern": "^[A-Za-z0-9_-]{1,128}$"
    },
    "revision": {
      "type": "integer",
      "minimum": 1,
      "maximum": 18446744073709551615
    },
    "sha256": {
      "type": "string",
      "pattern": "^[a-f0-9]{64}$"
    },
    "vec3": {
      "type": "array",
      "minItems": 3,
      "maxItems": 3,
      "items": {"type": "number"}
    },
    "check": {
      "enum": ["PASS", "FAIL", "NOT_RUN", "UNAVAILABLE"]
    }
  }
}
```

Các `$ref` dạng `urn:grc:...` được resolve bằng local schema registry đóng gói offline.

Validation ngoài JSON Schema bắt buộc kiểm tra thêm:

- Safe ID theo `IsSafeCatalogId()` và `IsSafePerceptionId()`, bao gồm reserved DOS device names.
- UTF-8 hợp lệ.
- Không duplicate key.
- Không số non-finite.
- Không mất precision khi xử lý `uint64_t`.
- Referential integrity giữa các object.
- Authorization và provenance phía server.

`IpcDispatcher::kMaxMessageBytes` hiện là **65.536 bytes**. Artifact lớn phải đọc theo reference và chunk có kiểm tra digest. Không tăng giới hạn generic IPC chỉ để phục vụ teaching.

---

## 2.1. `semantic-world/1.0`

**[NEW]** `CON/schemas/world/semantic-world-1.0.schema.json`

### 2.1.1. Nguyên tắc

Bao bọc nguyên `world-snapshot/0.1`.

**[EXISTING]**

`PER/include/robotperception/scene_graph/WorldSnapshot.hpp`

- `BuildValidated()`
- `FromJsonString()`
- `CheckFreshness()`
- `ResolveTransformFromBase()`
- `ResolveObstacleInBase()`

`PER/src/scene_graph/WorldSnapshot.cpp:338–356` xác nhận inner JSON sử dụng:

```text
schema_version
ts_ns
scene_revision
producer
units
frames
obstacles
```

Không đổi tên các field này.

### 2.1.2. JSON Schema

**[NEW]**

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "urn:grc:semantic-world:1.0",
  "type": "object",
  "additionalProperties": false,
  "required": [
    "schema_version", "world_id", "world_kind", "revision",
    "calibration_revision", "provenance", "snapshot",
    "workpieces", "fixtures", "clamps", "seams"
  ],
  "properties": {
    "schema_version": {"const": "semantic-world/1.0"},
    "world_id": {"$ref": "#/$defs/id"},
    "world_kind": {"enum": ["static", "belief", "sim"]},
    "revision": {"$ref": "#/$defs/rev"},
    "calibration_revision": {"$ref": "#/$defs/rev"},
    "provenance": {
      "type": "object",
      "additionalProperties": false,
      "required": ["source", "clock_domain", "source_id"],
      "properties": {
        "source": {
          "enum": ["CAD", "CALIBRATED_SCAN", "SIM_FIXTURE"]
        },
        "clock_domain": {
          "enum": ["MONOTONIC", "SIMULATION"]
        },
        "source_id": {"$ref": "#/$defs/id"},
        "confidence": {
          "type": "number",
          "minimum": 0,
          "maximum": 1
        },
        "model_sha256": {
          "$ref": "urn:grc:teaching-types:1.0#/$defs/sha256"
        }
      }
    },
    "snapshot": {"$ref": "#/$defs/snapshot"},
    "workpieces": {
      "type": "array",
      "minItems": 1,
      "maxItems": 16,
      "items": {"$ref": "#/$defs/object"}
    },
    "fixtures": {
      "type": "array",
      "maxItems": 32,
      "items": {"$ref": "#/$defs/object"}
    },
    "clamps": {
      "type": "array",
      "maxItems": 32,
      "items": {"$ref": "#/$defs/object"}
    },
    "seams": {
      "type": "array",
      "minItems": 1,
      "maxItems": 64,
      "items": {"$ref": "#/$defs/seam"}
    }
  },
  "$defs": {
    "id": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/id"
    },
    "rev": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/revision"
    },
    "object": {
      "type": "object",
      "additionalProperties": false,
      "required": ["object_id", "frame_id", "obstacle_id"],
      "properties": {
        "object_id": {"$ref": "#/$defs/id"},
        "frame_id": {"$ref": "#/$defs/id"},
        "obstacle_id": {"$ref": "#/$defs/id"}
      }
    },
    "seam": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "seam_id", "workpiece_id", "frame_id", "path_ref",
        "entry_pose_ref", "exit_pose_ref", "approved_recipe_ids"
      ],
      "properties": {
        "seam_id": {"$ref": "#/$defs/id"},
        "workpiece_id": {"$ref": "#/$defs/id"},
        "frame_id": {"$ref": "#/$defs/id"},
        "path_ref": {"$ref": "#/$defs/id"},
        "entry_pose_ref": {"$ref": "#/$defs/id"},
        "exit_pose_ref": {"$ref": "#/$defs/id"},
        "approved_recipe_ids": {
          "type": "array",
          "minItems": 1,
          "maxItems": 16,
          "uniqueItems": true,
          "items": {"$ref": "#/$defs/id"}
        }
      }
    },
    "snapshot": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "schema_version", "ts_ns", "scene_revision",
        "producer", "units", "frames", "obstacles"
      ],
      "properties": {
        "schema_version": {"const": "world-snapshot/0.1"},
        "ts_ns": {"$ref": "#/$defs/rev"},
        "scene_revision": {"$ref": "#/$defs/rev"},
        "producer": {"$ref": "#/$defs/id"},
        "units": {
          "const": {"length": "mm", "angle": "rad"}
        },
        "frames": {
          "type": "array",
          "maxItems": 32,
          "items": {"$ref": "#/$defs/frame"}
        },
        "obstacles": {
          "type": "array",
          "minItems": 1,
          "maxItems": 64,
          "items": {"$ref": "#/$defs/obb"}
        }
      }
    },
    "frame": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "frame_id", "parent_id", "transform_parent_to_frame"
      ],
      "properties": {
        "frame_id": {"$ref": "#/$defs/id"},
        "parent_id": {"$ref": "#/$defs/id"},
        "transform_parent_to_frame": {
          "type": "array",
          "minItems": 16,
          "maxItems": 16,
          "items": {"type": "number"}
        }
      }
    },
    "obb": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "obstacle_id", "frame_id", "kind",
        "center_mm", "half_extents_mm", "quat_wxyz"
      ],
      "properties": {
        "obstacle_id": {"$ref": "#/$defs/id"},
        "frame_id": {"$ref": "#/$defs/id"},
        "kind": {
          "enum": ["table", "fixture", "workpiece", "keepout"]
        },
        "center_mm": {
          "$ref": "urn:grc:teaching-types:1.0#/$defs/vec3"
        },
        "half_extents_mm": {
          "type": "array",
          "minItems": 3,
          "maxItems": 3,
          "items": {
            "type": "number",
            "exclusiveMinimum": 0,
            "maximum": 20000
          }
        },
        "quat_wxyz": {
          "type": "array",
          "minItems": 4,
          "maxItems": 4,
          "items": {"type": "number"}
        }
      }
    }
  }
}
```

### 2.1.3. Payload welding MVP

**[NEW]**

```json
{
  "schema_version": "semantic-world/1.0",
  "world_id": "cell_b22_sim",
  "world_kind": "sim",
  "revision": 42,
  "calibration_revision": 7,
  "provenance": {
    "source": "SIM_FIXTURE",
    "clock_domain": "SIMULATION",
    "source_id": "bracket_fixture_v1"
  },
  "snapshot": {
    "schema_version": "world-snapshot/0.1",
    "ts_ns": 1000000000,
    "scene_revision": 42,
    "producer": "sim_fixture",
    "units": {
      "length": "mm",
      "angle": "rad"
    },
    "frames": [
      {
        "frame_id": "wp_b22",
        "parent_id": "base",
        "transform_parent_to_frame": [
          1, 0, 0, 400,
          0, 1, 0, 0,
          0, 0, 1, 500,
          0, 0, 0, 1
        ]
      }
    ],
    "obstacles": [
      {
        "obstacle_id": "obb_part_A",
        "frame_id": "wp_b22",
        "kind": "workpiece",
        "center_mm": [10, 0, -10],
        "half_extents_mm": [30, 20, 8],
        "quat_wxyz": [1, 0, 0, 0]
      },
      {
        "obstacle_id": "obb_fixture_B",
        "frame_id": "base",
        "kind": "fixture",
        "center_mm": [410, 0, 460],
        "half_extents_mm": [70, 50, 15],
        "quat_wxyz": [1, 0, 0, 0]
      },
      {
        "obstacle_id": "obb_clamp_C",
        "frame_id": "base",
        "kind": "keepout",
        "center_mm": [435, 30, 500],
        "half_extents_mm": [10, 10, 30],
        "quat_wxyz": [1, 0, 0, 0]
      }
    ]
  },
  "workpieces": [
    {
      "object_id": "part_A",
      "frame_id": "wp_b22",
      "obstacle_id": "obb_part_A"
    }
  ],
  "fixtures": [
    {
      "object_id": "fixture_B",
      "frame_id": "base",
      "obstacle_id": "obb_fixture_B"
    }
  ],
  "clamps": [
    {
      "object_id": "clamp_C",
      "frame_id": "base",
      "obstacle_id": "obb_clamp_C"
    }
  ],
  "seams": [
    {
      "seam_id": "S1",
      "workpiece_id": "part_A",
      "frame_id": "wp_b22",
      "path_ref": "path_S1_v1",
      "entry_pose_ref": "S1_entry",
      "exit_pose_ref": "S1_exit",
      "approved_recipe_ids": ["mig_steel"]
    }
  ]
}
```

### 2.1.4. Semantic validation bắt buộc

- `revision == snapshot.scene_revision`.
- `base` là implicit root theo `WorldSnapshot` hiện hữu.
- Frame transform dạng row-major 4×4, đơn vị translation mm.
- `transform_parent_to_frame` biểu diễn \(T_{parent \leftarrow frame}\).
- Quaternion theo thứ tự WXYZ.
- Không cycle, duplicate ID, orphan frame hoặc invalid SE(3).
- Mỗi semantic object phải resolve đúng obstacle và đúng `kind`.
- Clamp ánh xạ sang `keepout`.
- `path_ref` và pose refs chỉ resolve từ approved asset store phía controller.
- `CALIBRATED_SCAN` yêu cầu provenance và observation quality hợp lệ.
- Phase 1 chỉ cho phép operation sử dụng `world_kind="sim"` và `clock_domain="SIMULATION"`.

Các `static` và `belief` snapshot có thể phục vụ read-only discovery hoặc nguồn tạo SIM snapshot. Chúng chưa được phép trở thành execution context của Phase 1.

---

## 2.2. `skill-catalog/1.0`

**[NEW]** `CON/schemas/skills/skill-catalog-1.0.schema.json`

### 2.2.1. Chốt ba skill MVP

| Skill `[NEW]` | Ý nghĩa | Implementation |
|---|---|---|
| `SelectSeam` | Bind seam, workpiece và recipe | Semantic resolution |
| `MoveToApprovedPose` | Đi tới approved pose | Native `lin` |
| `FollowSeam` | Hàn mô phỏng theo approved path | `arc_start` + `lin` + `arc_end` |

Tạm hoãn `LocateWorkpiece` và `InspectBead` khỏi executable catalog Phase 1.

Lý do cụ thể nằm tại `APP/src/ipc/CellSharedContext.cpp:30`. Perception callback của orchestrator hiện có đường chỉ gọi `GET_MODEL_REGISTRY`.

Compiler nhận được `perception_call` không đồng nghĩa runtime đã thực hiện đầy đủ localization hoặc bead inspection.

Không expose một capability mà server chưa chứng minh được.

### 2.2.2. JSON Schema

**[NEW]**

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "urn:grc:skill-catalog:1.0",
  "type": "object",
  "additionalProperties": false,
  "required": [
    "schema_version", "catalog_id", "revision", "skills"
  ],
  "properties": {
    "schema_version": {"const": "skill-catalog/1.0"},
    "catalog_id": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/id"
    },
    "revision": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/revision"
    },
    "skills": {
      "type": "array",
      "minItems": 3,
      "maxItems": 3,
      "items": {"$ref": "#/$defs/skill"}
    }
  },
  "$defs": {
    "skill": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "skill_id", "version", "input_schema",
        "output_schema", "required_capabilities",
        "resource_footprint", "preconditions",
        "expected_effects", "preview_required",
        "timeout_ms", "recovery_policy"
      ],
      "properties": {
        "skill_id": {
          "enum": [
            "SelectSeam", "MoveToApprovedPose", "FollowSeam"
          ]
        },
        "version": {"const": "1.0"},
        "input_schema": {
          "enum": ["SelectSeamArgs", "MovePoseArgs", "FollowSeamArgs"]
        },
        "output_schema": {
          "enum": ["SeamBinding", "PoseResult", "SeamTrace"]
        },
        "required_capabilities": {
          "type": "array",
          "minItems": 1,
          "uniqueItems": true,
          "items": {
            "enum": [
              "SEMANTIC_WORLD", "CARTESIAN_LIN",
              "WELD_TRACE", "COLLISION_PREFLIGHT"
            ]
          }
        },
        "resource_footprint": {
          "type": "array",
          "minItems": 1,
          "uniqueItems": true,
          "items": {
            "enum": [
              "WORLD_READ", "SIM_ARM_EXCLUSIVE",
              "SIM_WELD_PROCESS_EXCLUSIVE"
            ]
          }
        },
        "preconditions": {
          "type": "array",
          "minItems": 1,
          "uniqueItems": true,
          "items": {
            "enum": [
              "WORLD_VALID", "SEAM_EXISTS",
              "RECIPE_APPROVED", "POSE_APPROVED",
              "SEAM_SELECTED", "AT_SEAM_ENTRY"
            ]
          }
        },
        "expected_effects": {
          "type": "array",
          "minItems": 1,
          "uniqueItems": true,
          "items": {
            "enum": [
              "SEAM_BOUND", "POSE_REACHED",
              "SEAM_TRACE_GENERATED"
            ]
          }
        },
        "preview_required": {"const": true},
        "timeout_ms": {
          "type": "integer",
          "minimum": 1,
          "maximum": 60000
        },
        "recovery_policy": {"const": "STOP_AND_REPORT"}
      }
    }
  }
}
```

Catalog phải được kiểm tra semantic thêm theo mapping cố định giữa `skill_id`, `input_schema`, `output_schema`, resources và preconditions.

Không cho phép caller thay đổi catalog. Controller chỉ publish catalog được build hoặc load từ trusted configuration.

### 2.2.3. Payload

**[NEW]**

```json
{
  "schema_version": "skill-catalog/1.0",
  "catalog_id": "welding_mvp",
  "revision": 1,
  "skills": [
    {
      "skill_id": "SelectSeam",
      "version": "1.0",
      "input_schema": "SelectSeamArgs",
      "output_schema": "SeamBinding",
      "required_capabilities": ["SEMANTIC_WORLD"],
      "resource_footprint": ["WORLD_READ"],
      "preconditions": [
        "WORLD_VALID", "SEAM_EXISTS", "RECIPE_APPROVED"
      ],
      "expected_effects": ["SEAM_BOUND"],
      "preview_required": true,
      "timeout_ms": 1000,
      "recovery_policy": "STOP_AND_REPORT"
    },
    {
      "skill_id": "MoveToApprovedPose",
      "version": "1.0",
      "input_schema": "MovePoseArgs",
      "output_schema": "PoseResult",
      "required_capabilities": [
        "CARTESIAN_LIN", "COLLISION_PREFLIGHT"
      ],
      "resource_footprint": [
        "WORLD_READ", "SIM_ARM_EXCLUSIVE"
      ],
      "preconditions": ["WORLD_VALID", "POSE_APPROVED"],
      "expected_effects": ["POSE_REACHED"],
      "preview_required": true,
      "timeout_ms": 10000,
      "recovery_policy": "STOP_AND_REPORT"
    },
    {
      "skill_id": "FollowSeam",
      "version": "1.0",
      "input_schema": "FollowSeamArgs",
      "output_schema": "SeamTrace",
      "required_capabilities": [
        "CARTESIAN_LIN", "WELD_TRACE", "COLLISION_PREFLIGHT"
      ],
      "resource_footprint": [
        "WORLD_READ",
        "SIM_ARM_EXCLUSIVE",
        "SIM_WELD_PROCESS_EXCLUSIVE"
      ],
      "preconditions": [
        "SEAM_SELECTED", "AT_SEAM_ENTRY", "RECIPE_APPROVED"
      ],
      "expected_effects": ["SEAM_TRACE_GENERATED"],
      "preview_required": true,
      "timeout_ms": 30000,
      "recovery_policy": "STOP_AND_REPORT"
    }
  ]
}
```

`resource_footprint` chỉ dùng để kiểm tra resource requirements trong một operation cục bộ và hiển thị cho operator.

Phase 1 không cần distributed resource locking.

---

## 2.3. `semantic-skill-flow/1.0`

**[NEW]** `CON/schemas/skills/semantic-skill-flow-1.0.schema.json`

Đây là **contract duy nhất cho phép LLM sinh structured program** trong Phase 1.

### 2.3.1. JSON Schema

**[NEW]**

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "urn:grc:semantic-skill-flow:1.0",
  "type": "object",
  "additionalProperties": false,
  "required": [
    "schema_version", "world_id", "world_revision",
    "catalog_id", "catalog_revision", "nodes"
  ],
  "properties": {
    "schema_version": {"const": "semantic-skill-flow/1.0"},
    "world_id": {"$ref": "#/$defs/id"},
    "world_revision": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/revision"
    },
    "catalog_id": {"$ref": "#/$defs/id"},
    "catalog_revision": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/revision"
    },
    "nodes": {
      "type": "array",
      "minItems": 4,
      "maxItems": 32,
      "items": {
        "oneOf": [
          {"$ref": "#/$defs/SelectSeam"},
          {"$ref": "#/$defs/MoveToApprovedPose"},
          {"$ref": "#/$defs/FollowSeam"}
        ]
      }
    }
  },
  "$defs": {
    "id": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/id"
    },
    "node_id": {
      "type": "string",
      "pattern": "^[A-Za-z][A-Za-z0-9_]{0,23}$"
    },
    "SelectSeamArgs": {
      "type": "object",
      "additionalProperties": false,
      "required": ["workpiece_ref", "seam_ref", "recipe_ref"],
      "properties": {
        "workpiece_ref": {"$ref": "#/$defs/id"},
        "seam_ref": {"$ref": "#/$defs/id"},
        "recipe_ref": {"$ref": "#/$defs/id"}
      }
    },
    "MovePoseArgs": {
      "type": "object",
      "additionalProperties": false,
      "required": ["pose_ref"],
      "properties": {
        "pose_ref": {"$ref": "#/$defs/id"}
      }
    },
    "FollowSeamArgs": {
      "type": "object",
      "additionalProperties": false,
      "required": ["seam_ref"],
      "properties": {
        "seam_ref": {"$ref": "#/$defs/id"}
      }
    },
    "SelectSeam": {
      "type": "object",
      "additionalProperties": false,
      "required": ["node_id", "skill_id", "version", "args"],
      "properties": {
        "node_id": {"$ref": "#/$defs/node_id"},
        "skill_id": {"const": "SelectSeam"},
        "version": {"const": "1.0"},
        "args": {"$ref": "#/$defs/SelectSeamArgs"}
      }
    },
    "MoveToApprovedPose": {
      "type": "object",
      "additionalProperties": false,
      "required": ["node_id", "skill_id", "version", "args"],
      "properties": {
        "node_id": {"$ref": "#/$defs/node_id"},
        "skill_id": {"const": "MoveToApprovedPose"},
        "version": {"const": "1.0"},
        "args": {"$ref": "#/$defs/MovePoseArgs"}
      }
    },
    "FollowSeam": {
      "type": "object",
      "additionalProperties": false,
      "required": ["node_id", "skill_id", "version", "args"],
      "properties": {
        "node_id": {"$ref": "#/$defs/node_id"},
        "skill_id": {"const": "FollowSeam"},
        "version": {"const": "1.0"},
        "args": {"$ref": "#/$defs/FollowSeamArgs"}
      }
    }
  }
}
```

### 2.3.2. Payload LLM

Operator yêu cầu:

> Hàn mô phỏng đường S1 trên chi tiết A bằng recipe MIG thép đã duyệt. Kiểm tra tránh kẹp C và cho tôi xem đường chạy.

**[NEW]**

```json
{
  "schema_version": "semantic-skill-flow/1.0",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "catalog_id": "welding_mvp",
  "catalog_revision": 1,
  "nodes": [
    {
      "node_id": "s1",
      "skill_id": "SelectSeam",
      "version": "1.0",
      "args": {
        "workpiece_ref": "part_A",
        "seam_ref": "S1",
        "recipe_ref": "mig_steel"
      }
    },
    {
      "node_id": "s2",
      "skill_id": "MoveToApprovedPose",
      "version": "1.0",
      "args": {"pose_ref": "S1_entry"}
    },
    {
      "node_id": "s3",
      "skill_id": "FollowSeam",
      "version": "1.0",
      "args": {"seam_ref": "S1"}
    },
    {
      "node_id": "s4",
      "skill_id": "MoveToApprovedPose",
      "version": "1.0",
      "args": {"pose_ref": "S1_exit"}
    }
  ]
}
```

Không có `avoid_clamp=true`.

Clamp C đã là mandatory collision object trong world. LLM không có quyền chọn bỏ qua obstacle khác.

### 2.3.3. Deterministic lowering sang `skill-flow/1.0`

**[NEW]**

```text
APP/include/robotcontroller/exec/SemanticSkillFlowResolver.hpp
APP/src/exec/SemanticSkillFlowResolver.cpp
APP/src/exec/WeldingSkillFlowLowering.cpp
```

**[EXISTING]**

`APP/src/exec/SkillFlowFrontendCompiler.cpp:79–177`

```cpp
CompileStatus CompileSkillFlowToBurstIr(
    const std::string& skill_flow_json,
    BurstProgramIr& out_ir,
    CompileDiagnostic* out_diag);
```

Compiler hiện yêu cầu hoặc hỗ trợ các key:

```text
schema_version = "skill-flow/1.0"
program_id
module_name
nodes[]
node_id
type
target_xyz_rpy_mm_rad
speed_mm_s
vel_scale
c_dis_mm
recipe_id
```

`node_id` có giới hạn thực tế **1–35 bytes**.

Vì vậy semantic node ID giới hạn 24 ký tự ASCII để còn đủ chỗ cho suffix sinh bởi resolver.

#### Mapping xác định

| Semantic skill | Native lowering | Nguồn dữ liệu |
|---|---|---|
| `SelectSeam` | Không emit motion node | Bind seam, recipe và approved path |
| `MoveToApprovedPose` | Một `lin` | Approved pose registry |
| `FollowSeam` bắt đầu | Một `arc_start` | Exact approved recipe ID |
| `FollowSeam` đoạn thứ i | Một `lin` cho mỗi approved waypoint tiếp theo | Approved path + recipe travel speed |
| `FollowSeam` kết thúc | Một `arc_end` | Exact approved recipe ID |

Đây là mapping deterministic theo từng action. `SelectSeam` là compile-time binding và `FollowSeam` là macro expansion vì native compiler chưa có node `select_seam` hay `follow_seam`.

Không nên thêm hai node mới vào compiler chỉ để đạt tỷ lệ một semantic node trên một native node.

#### Trình tự semantic bắt buộc

```text
SelectSeam
    → MoveToApprovedPose(entry)
    → FollowSeam
    → MoveToApprovedPose(exit)
```

Mỗi seam group phải hoàn chỉnh trước khi bắt đầu group tiếp theo.

- Tối đa tám group trong 32 semantic nodes.
- Một workpiece trong một operation Phase 1.
- Không implicit repeat cùng seam.
- Không implicit repair pass.
- Entry pose phải khớp điểm đầu approved path.
- Exit pose phải được duyệt trước.
- Mọi target thuộc cùng workpiece transform.
- Không tạo đường tránh collision bằng interpolation tự phát.

### 2.3.4. Native output example

`APP/tests/test_b22_canary_autonomy_ipc.cpp:201–216` hiện sử dụng recipe `mig_steel`, `wp_b22`, motion `lin`, `arc_start`, `lin`, `arc_end`, approach speed 100 mm/s và weld speed 80 mm/s.

Ví dụ dưới dùng cùng cấu trúc native. Giả sử approved SIM fixture đã định nghĩa entry, seam endpoint và exit tương ứng.

**[EXISTING schema — NEW fixture values]**

```json
{
  "schema_version": "skill-flow/1.0",
  "program_id": "teach_b22_s1",
  "module_name": "TEACH_SIM",
  "nodes": [
    {
      "node_id": "s2",
      "type": "lin",
      "target_xyz_rpy_mm_rad": [405, 0, 500, 0, 0, 0],
      "speed_mm_s": 100,
      "c_dis_mm": 0
    },
    {
      "node_id": "s3_on",
      "type": "arc_start",
      "recipe_id": "mig_steel"
    },
    {
      "node_id": "s3_001",
      "type": "lin",
      "target_xyz_rpy_mm_rad": [414, 0, 500, 0, 0, 0],
      "speed_mm_s": 80,
      "c_dis_mm": 0
    },
    {
      "node_id": "s3_off",
      "type": "arc_end",
      "recipe_id": "mig_steel"
    },
    {
      "node_id": "s4",
      "type": "lin",
      "target_xyz_rpy_mm_rad": [414, 0, 540, 0, 0, 0],
      "speed_mm_s": 100,
      "c_dis_mm": 0
    }
  ]
}
```

Các tọa độ trên do approved fixture giả định cung cấp và resolver sinh ra. Chưa có bằng chứng IK hoặc collision PASS cho fixture minh họa này.

Resolver phải luôn emit `recipe_id` rõ ràng cho cả `arc_start` và `arc_end`, vì `SkillFlowFrontendCompiler.cpp:176` có default `mig_steel_default`.

### 2.3.5. Source map cho diagnostic

**[NEW]**

```json
{
  "s2": "s2",
  "s3_on": "s3",
  "s3_001": "s3",
  "s3_off": "s3",
  "s4": "s4"
}
```

`SkillFlowFrontendCompiler.cpp:113` coalesce các motion liên tiếp thành `MOTION_BURST`.

Do đó cần giữ source map theo từng `MotionSegmentIr::span` và node ID, không chỉ theo burst index.

Khi preflight reject, HMI phải highlight đúng semantic node và đúng đoạn native path.

### 2.3.6. Các field LLM tuyệt đối không được sinh

| Nhóm | Field hoặc capability bị cấm |
|---|---|
| Joint commands | `target_q_rad`, `target_q_deg`, `ext_q_rad` |
| Cartesian commands | `target_xyz_rpy_mm_rad`, `aux_xyz_rpy_mm_rad` |
| Motion parameters | `speed_mm_s`, `vel_scale`, `c_dis_mm` |
| Extended motion | `use_rtcp`, `ex_ax_ignore_mask`, relative motion, spline |
| Welding parameters | `wire_feed_mm_min`, `voltage_v`, `current_a`, `travel_speed_mm_s`, timing, trim |
| Weave | `pattern`, `amplitude_mm`, `wavelength_mm` |
| I/O | `triggers`, `out_pin`, `out_val`, digital masks |
| Program control | `isr_subroutines`, loop, arbitrary condition, interrupt |
| Geometry | Frame transforms, OBB dimensions, obstacle edits |
| Safety | Safety margins, bypass flags, speed override, envelope |
| Authority | `mastership_token`, user role, approval boolean |
| Execution | `auto_start`, `dry_run`, backend selector, raw IPC type |

Mọi field ngoài semantic schema bị reject bằng `additionalProperties:false`.

Sau lowering cần kiểm tra lại native IR allowlist. Đây là lớp bảo vệ bổ sung nếu resolver hoặc compiler có lỗi.

---

## 2.4. `preview-diagnostic/1.0`

**[NEW]** `CON/schemas/verification/preview-diagnostic-1.0.schema.json`

### 2.4.1. Khoảng trống trong code hiện tại

**[EXISTING]** `APP/include/robotcontroller/exec/BurstPreflightPipeline.hpp:34–38`

`BurstPreflightResult` hiện có:

```text
status
failed_stage
offending_span
diagnostic_code
detail
conflict_out_mask64
shield_violation_code
max_tcp_speed_mm_s
weave_cdis_suppressed_exact_stop
is_t1_compatible
samples
```

`CollisionReport` tại `CollisionPreflightChecker.hpp:43–48` có:

```text
verdict
colliding_id
segment_index
link_index
min_clearance_mm
```

`TrajectoryZoneReport` tại `ExternalCalibAndZoneRegistry.hpp:39–44` có:

```text
verdict
violated_zone_id
violated_axis_index
violating_step
```

Nhưng `BurstPreflightPipeline.cpp:93,100` chưa propagate đầy đủ collision report và zone report ra result.

Đặc biệt, dòng 37 gọi:

```cpp
out.samples.clear();
```

khi reject.

Điều này đúng với nguyên tắc zero-motion-on-reject, nhưng làm mất dữ liệu cần cho visual diagnostic nếu chưa capture trước đó.

### 2.4.2. Bổ sung diagnostic capture

**[MODIFY]** `BurstPreflightResult`

**[NEW]**

```cpp
struct BurstVerificationEvidence {
    bool has_collision_report = false;
    planning::CollisionReport collision{};

    bool has_zone_report = false;
    planning::TrajectoryZoneReport zone{};

    bool has_failed_sample = false;
    uint64_t failed_sample_index = 0;

    bool has_clearance = false;
    double min_clearance_mm = 0.0;

    bool clearance_complete = false;
};
```

Bổ sung member evidence vào `BurstPreflightResult`.

Trước khi reject:

1. Copy collision hoặc zone report.
2. Ghi failed sample index.
3. Ghi `offending_span`.
4. Ghi observed clearance và trạng thái coverage.
5. Lưu visual diagnostic geometry riêng nếu cần.
6. Tiếp tục `out.samples.clear()` như hiện tại.

Diagnostic trace không được chuyển thành executable trajectory.

**Quy tắc clearance**

`CollisionPreflightChecker.cpp:76–99` kiểm tra floor, self-collision và OBB, đồng thời có thể return ngay tại va chạm đầu tiên.

Vì vậy:

- PASS toàn trajectory → `FULL_TRAJECTORY`.
- Reject giữa chừng → `CHECKED_PREFIX`.
- Chưa chạy collision → `NOT_COMPUTED` và `min_clearance_mm=null`.

Không dùng clearance `0` hoặc sentinel `1.0e9` để biểu thị chưa kiểm tra.

### 2.4.3. JSON Schema

**[NEW]**

```json
{
  "$schema": "https://json-schema.org/draft/2020-12/schema",
  "$id": "urn:grc:preview-diagnostic:1.0",
  "type": "object",
  "additionalProperties": false,
  "required": [
    "schema_version", "operation_id",
    "world_id", "world_revision",
    "draft_sha256", "preview_hash",
    "result", "failed_stage", "diagnostic_code",
    "source", "checks", "collision", "workspace_zone",
    "t1_velocity", "shield", "envelope",
    "repairable", "visual_trace_ref"
  ],
  "properties": {
    "schema_version": {"const": "preview-diagnostic/1.0"},
    "operation_id": {"$ref": "#/$defs/id"},
    "world_id": {"$ref": "#/$defs/id"},
    "world_revision": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/revision"
    },
    "draft_sha256": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/sha256"
    },
    "preview_hash": {
      "oneOf": [
        {"$ref": "urn:grc:teaching-types:1.0#/$defs/sha256"},
        {"type": "null"}
      ]
    },
    "result": {"enum": ["PASS", "REJECTED", "ERROR"]},
    "failed_stage": {
      "enum": [
        "NONE",
        "P1_IK_AND_WEAVE",
        "P2_VELOCITY_AND_T1",
        "P3_SUBMIT_IO_CONFLICT",
        "P4_COLLISION",
        "P5_WORKSPACE_ZONES",
        "P6_SAFETY_SHIELD_DRY_RUN",
        "WORLD_VALIDATION",
        "SEMANTIC_VALIDATION",
        "ENVELOPE_VERIFICATION"
      ]
    },
    "diagnostic_code": {
      "type": "string",
      "pattern": "^[A-Z0-9_]{1,96}$"
    },
    "source": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "semantic_node_id", "native_node_id", "sample_index"
      ],
      "properties": {
        "semantic_node_id": {"$ref": "#/$defs/nullableId"},
        "native_node_id": {"$ref": "#/$defs/nullableId"},
        "sample_index": {"$ref": "#/$defs/nullableIndex"}
      }
    },
    "checks": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "ik", "reachability", "singularity", "collision",
        "workspace_zones", "t1_velocity", "submit_io", "shield"
      ],
      "properties": {
        "ik": {"$ref": "#/$defs/check"},
        "reachability": {"$ref": "#/$defs/check"},
        "singularity": {"$ref": "#/$defs/check"},
        "collision": {"$ref": "#/$defs/check"},
        "workspace_zones": {"$ref": "#/$defs/check"},
        "t1_velocity": {"$ref": "#/$defs/check"},
        "submit_io": {"$ref": "#/$defs/check"},
        "shield": {"$ref": "#/$defs/check"}
      }
    },
    "collision": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "verdict", "obstacle_id", "link_index",
        "min_clearance_mm", "clearance_scope"
      ],
      "properties": {
        "verdict": {
          "enum": [
            "CLEAR", "INVALID_INPUT", "SCENE_PARSE_ERROR",
            "SCENE_STALE", "FLOOR_COLLISION",
            "SELF_COLLISION", "OBB_COLLISION", "NOT_RUN"
          ]
        },
        "obstacle_id": {"$ref": "#/$defs/nullableId"},
        "link_index": {"$ref": "#/$defs/nullableIndex"},
        "min_clearance_mm": {"type": ["number", "null"]},
        "clearance_scope": {
          "enum": [
            "FULL_TRAJECTORY", "CHECKED_PREFIX", "NOT_COMPUTED"
          ]
        }
      }
    },
    "workspace_zone": {
      "type": "object",
      "additionalProperties": false,
      "required": ["zone_id", "axis_index", "violating_step"],
      "properties": {
        "zone_id": {
          "type": ["integer", "null"],
          "minimum": 0,
          "maximum": 255
        },
        "axis_index": {
          "type": ["integer", "null"],
          "minimum": 0,
          "maximum": 10
        },
        "violating_step": {"$ref": "#/$defs/nullableIndex"}
      }
    },
    "t1_velocity": {
      "type": "object",
      "additionalProperties": false,
      "required": ["limit_mm_s", "max_observed_mm_s"],
      "properties": {
        "limit_mm_s": {"const": 250},
        "max_observed_mm_s": {
          "type": ["number", "null"],
          "minimum": 0
        }
      }
    },
    "shield": {
      "type": "object",
      "additionalProperties": false,
      "required": ["verdict", "violation_code", "reason"],
      "properties": {
        "verdict": {
          "enum": ["ACCEPT", "CLAMP", "REJECT", "NOT_RUN"]
        },
        "violation_code": {
          "type": ["integer", "null"],
          "minimum": 0,
          "maximum": 65535
        },
        "reason": {
          "type": ["string", "null"],
          "maxLength": 96
        }
      }
    },
    "envelope": {
      "type": "object",
      "additionalProperties": false,
      "required": [
        "nominal_checked", "corners_checked",
        "failed_corner_index", "all_clear"
      ],
      "properties": {
        "nominal_checked": {"type": "boolean"},
        "corners_checked": {
          "type": "integer",
          "minimum": 0,
          "maximum": 64
        },
        "failed_corner_index": {
          "type": "integer",
          "minimum": -1,
          "maximum": 63
        },
        "all_clear": {"type": "boolean"}
      }
    },
    "repairable": {"type": "boolean"},
    "visual_trace_ref": {"$ref": "#/$defs/nullableId"}
  },
  "$defs": {
    "id": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/id"
    },
    "check": {
      "$ref": "urn:grc:teaching-types:1.0#/$defs/check"
    },
    "nullableId": {
      "oneOf": [
        {"$ref": "#/$defs/id"},
        {"type": "null"}
      ]
    },
    "nullableIndex": {
      "type": ["integer", "null"],
      "minimum": 0
    }
  }
}
```

### 2.4.4. Payload — collision với clamp C

Ví dụ giả định preflight phát hiện va chạm tại đoạn native `s3_001` thuộc semantic skill `FollowSeam`.

**[NEW]**

```json
{
  "schema_version": "preview-diagnostic/1.0",
  "operation_id": "op_b22_0001",
  "world_id": "cell_b22_sim",
  "world_revision": 42,
  "draft_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
  "preview_hash": null,
  "result": "REJECTED",
  "failed_stage": "P4_COLLISION",
  "diagnostic_code": "COLLISION_REJECTED",
  "source": {
    "semantic_node_id": "s3",
    "native_node_id": "s3_001",
    "sample_index": 418
  },
  "checks": {
    "ik": "PASS",
    "reachability": "PASS",
    "singularity": "NOT_RUN",
    "collision": "FAIL",
    "workspace_zones": "NOT_RUN",
    "t1_velocity": "NOT_RUN",
    "submit_io": "PASS",
    "shield": "NOT_RUN"
  },
  "collision": {
    "verdict": "OBB_COLLISION",
    "obstacle_id": "obb_clamp_C",
    "link_index": 5,
    "min_clearance_mm": -3.2,
    "clearance_scope": "CHECKED_PREFIX"
  },
  "workspace_zone": {
    "zone_id": null,
    "axis_index": null,
    "violating_step": null
  },
  "t1_velocity": {
    "limit_mm_s": 250,
    "max_observed_mm_s": null
  },
  "shield": {
    "verdict": "NOT_RUN",
    "violation_code": null,
    "reason": null
  },
  "envelope": {
    "nominal_checked": false,
    "corners_checked": 0,
    "failed_corner_index": -1,
    "all_clear": false
  },
  "repairable": false,
  "visual_trace_ref": "diag_trace_b22_0001"
}
```

Ở ví dụ này, chưa có approved alternative path nên `repairable=false`.

`T1_velocity` chưa được xác nhận đầy đủ vì pipeline reject tại P4 trước khi kiểm tra actual TCP speed trong vòng Shield dry-run.

### 2.4.5. Mapping lỗi thực tế

| Source hiện hữu | Diagnostic |
|---|---|
| `IK_UNREACHABLE_OR_DISCONTINUOUS` | `ik=FAIL` hoặc `reachability=FAIL` tùy nguyên nhân xác định được |
| `CART_IK_UNREACHABLE` | `reachability=FAIL` |
| `START_Q_OUT_OF_LIMITS` | `ik=FAIL`, chặn operation |
| `T1_SPEED_LIMIT_EXCEEDED` | `t1_velocity=FAIL` |
| `T1_TCP_SPEED_EXCEEDED` | `t1_velocity=FAIL` |
| `SUBMIT_IO_CONFLICT` | `submit_io=FAIL` |
| `CollisionVerdict::OBB_COLLISION` | Copy `colliding_id`, `link_index`, clearance |
| `CollisionVerdict::SELF_COLLISION` | `collision=FAIL` |
| `CollisionVerdict::SCENE_STALE` | World stale, không cho LLM tự sửa geometry |
| `WORKSPACE_ZONE_REJECTED` | Copy `violated_zone_id`, `violated_axis_index`, `violating_step` |
| `ViolationCode::SINGULARITY` | `singularity=FAIL`, `shield=FAIL` |
| `Verdict::CLAMP` | Reject preview |
| `Verdict::REJECT` | Reject preview |

Không suy diễn singularity từ mọi lỗi IK. Nếu solver chỉ báo discontinuity mà không xác định được nguyên nhân, giữ `diagnostic_code` gốc và đánh dấu check chưa xác định phù hợp.

### 2.4.6. Điều kiện duy nhất để preview PASS

**[NEW]**

```text
result == PASS
AND failed_stage == NONE
AND all mandatory checks == PASS
AND collision.verdict == CLEAR
AND collision.clearance_scope == FULL_TRAJECTORY
AND shield.verdict == ACCEPT
AND envelope.nominal_checked == true
AND envelope.corners_checked == 64
AND envelope.all_clear == true
AND preview_hash != null
AND immutable context pins still match
```

`NOT_RUN` hoặc `UNAVAILABLE` tại bất kỳ mandatory check nào đều chặn approval.

### 2.4.7. Phân quyền diagnostic giữa HMI và LLM

| Dữ liệu | HMI 3D | LLM |
|---|---:|---:|
| Semantic node gây lỗi | ✅ | ✅ |
| Obstacle ID | ✅ | ✅ |
| Clearance | ✅ | ✅ |
| Failed stage | ✅ | ✅ |
| Approved alternative reference | ✅ | ✅ |
| Full trajectory samples | ✅ Read-only | ❌ |
| Raw joint state | ✅ Theo quyền | ❌ |
| Calibration matrix đầy đủ | ✅ Theo quyền | ❌ |
| Safety configuration nội bộ | ✅ Theo quyền | ❌ |
| Approval challenge | ✅ Session tương ứng | ❌ |
| Mastership token | Không hiển thị | ❌ |

LLM chỉ nhận diagnostic projection đã lọc. `visual_trace_ref` khi trả cho LLM phải được loại bỏ hoặc đặt `null`.

HMI đọc trace qua dedicated read-only API có authorization và digest verification.

---

# Kết luận thiết kế Phần 1

**Kiến trúc hiện tại đủ nền tảng để triển khai `AI-TEACH-01` theo Phương án C mà không cần viết lại motion controller.** Phần bổ sung quan trọng nhất là biến verification hiện hữu thành một quy trình có immutable world, authenticated approval và execution context cô lập.

Năm ranh giới contract đã chốt tại tài liệu `02_redteam_architecture_decision_A_B_C.md` được bảo toàn:

| Boundary | Implementation Phase 1 |
|---|---|
| C07 World Snapshot | `semantic-world/1.0` bọc `world-snapshot/0.1` |
| C08 Skill Definition | `skill-catalog/1.0` với ba skill welding |
| C08 Operation Lifecycle | Teaching operation manager với bảy lifecycle actions |
| Preview & Approval Artifact | `preview-diagnostic/1.0`, immutable trace và approval transaction |
| Capability & Authority | `TEACHING_PROPOSAL_ONLY`, strict mastership, SIM-only backend |

`semantic-skill-flow/1.0` là proposal format đi qua các boundary trên và được lower trực tiếp sang native `skill-flow/1.0`.

Phase 1 chưa cần BT runtime tổng quát, distributed registry, k3s, Gazebo, Intrinsic connector hoặc ROS 2 adapter.

**Điều kiện mở kết nối LLM là cả bốn blocker tại Mục 1 đã được khép kín.** Trong mọi trường hợp, giữ `hardware_validated=false`, `live_arc_execution_authorized=false` và `PENDING_LINUX_HW`.

Bản spec này được xây dựng từ khảo sát mã nguồn read-only. Chưa có thay đổi code, schema trên đĩa, build, test hoặc hardware verification.
