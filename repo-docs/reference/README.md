# Reference — Tài liệu ngoài (không tự viết)

**Trạng thái:** Reference collection
**Last updated:** 2026-11-20

---

> **Nguyên tắc:** Tài liệu trong folder này là **tài liệu gốc từ vendor/nhóm khác**.
> KHÔNG sửa nội dung. Chỉ thêm index + context ở đây.

---

## 1. Index

| File | Nguồn | Nội dung | Liên quan |
|---|---|---|---|
| [CYPWELD_INTEGRATION.md](CYPWELD_INTEGRATION.md) | `E:\DEV_CONTEXT_PROJECTs\robot_powermill\cypweld-powermill-robot-integration-overview.md` | CypWeld ↔ PowerMill integration: contract, boundary, 3 options (A/B/C) | M3 (scan-to-weld) |
| [vendor/](vendor/) | Vendor docs (KUKA, Nabot, Delta...) | Manual, datasheet | Sẽ thêm dần |

---

## 2. CypWeld Integration — Tóm tắt

**File:** [CYPWELD_INTEGRATION.md](CYPWELD_INTEGRATION.md)

**North star:** Full CypWeld-inspired scan-to-weld application:
```
scan/replay → reconstruction/registration → seam perception → candidate review
→ recipe/torch pose → offline planning → WeldJob → controller adapter
```

**Trạng thái hiện tại (SW00/SW01):**
- ✅ Scan session, replay, candidate review foundation
- ✅ Offline planar-fillet vertical slice
- ❌ Chưa có: live scanner SDK, proprietary algorithm, benchmark accuracy
- ❌ Chưa có: full robot IK/collision acceptance, Mach3 adapter
- ❌ Chưa có: Linux rt_core, EtherCAT

**3 Options tích hợp với PowerMill:**

| Option | Mô tả | Khi nào |
|---|---|---|
| **A** (recommended) | CypWeld xuất seam geometry → PowerMill import → IK/post → Mach3 | Giai đoạn đầu |
| **B** | CypWeld xuất seam + torch pose proposal | Sau A, khi có recipe semantics |
| **C** | CypWeld full offline planning | Để sau, khi có RobotPackage + IK + collision verified |

**WeldJob schema (PROPOSED, chưa phải OEM):**
```json
{
  "schema_version": "weld-job/0.1",
  "units": { "length": "mm", "angle": "rad", "feed": "mm_s" },
  "seams": [{ "geometry": "polyline3d", "review_status": "accepted" }],
  "torch_path": { "samples": [{ "position_mm": [...], "orientation": "xyzw" }] },
  "validation": {
    "geometry_checked": true,
    "ik_checked": false,      // ← CypWeld KHÔNG tính IK
    "collision_checked": false
  }
}
```

**Quy tắc contract:**
1. Không default ngầm cho units, frame, quaternion
2. `accepted` chỉ nghĩa operator chấp thuận, KHÔNG nghĩa reachable
3. `ik_checked`, `collision_checked` phải reflect evidence thật
4. Transform ghi rõ chiều + test inverse
5. Không gửi point cloud vào servo/RT loop

**Áp dụng cho project này:**
- Controller-app cần importer cho `WeldJob` (schema ở [IPC_CONTRACTS §4](../architecture/IPC_CONTRACTS.md))
- Core-kernel cần `ValidateWeldJob()` API (preflight IK + collision)
- M3: integration Milestone

---

## 3. Vendor docs (sẽ thêm)

### Đã có (ở project cũ, sẽ copy dần khi cần)
- `Robot_controller/docs/kuka manual/` — KUKA manual index
- `Robot_controller/official_development_documents/inexbot_sdk/` — Nabot SDK
- `Robot_controller/docs/KUKA_*.md` — KUKA gap analysis, features

### Cần thu thập
- Delta B3-E servo manual (datasheet, EtherCAT ESI, CiA402 profile)
- Intel I350-T4 datasheet
- IgH EtherLab documentation
- FlatBuffers documentation
- Safety standards (ISO 13849, IEC 62061, ISO 10218)

---

## 4. background source papers (từ NotebookLM nếu có)

**Chưa có notebook ID cho project này.** Khi bắt đầu task background source:
1. Hỏi user notebook ID
2. Query notebook trước (theo [background source-methodology](../../../../../.claude/rules/background source-methodology.md))
3. Nếu không có → deep background source (Tavily/web) → đề xuất add vào notebook

---

## 5. Liên kết

- CypWeld detail: [CYPWELD_INTEGRATION.md](CYPWELD_INTEGRATION.md)
- Architecture: [../architecture/](../architecture/)
- Roadmap M3: [../roadmap/](../roadmap/)
