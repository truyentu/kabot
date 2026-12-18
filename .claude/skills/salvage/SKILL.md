---
name: salvage
description: Port (salvage) 1 file/code từ project cũ Robot_controller sang project mới, kèm test verify — KHÔNG rewrite theo trí nhớ
argument-hint: "<file-path-cu hoặc asset-name, vd: AnalyticalKinematics.cpp>"
---

# Salvage code từ project cũ

Asset chỉ định: **$ARGUMENTS**

Nguồn: `E:\DEV_CONTEXT_PROJECTs\Robot_controller`
Nguyên tắc: **copy + refactor theo spec, KHÔNG rewrite theo trí nhớ.**
Golden test = bằng chứng port đúng.

## Workflow

### 1. Phân loại asset
- Đọc `repo-docs/archive/PROJECT_OLD_SURVEY_2026-11-20.md`
- Xác nhận asset thuộc **Tier 1/2** (port được) chứ không phải debt
  (D1-D6 — KHÔNG mang đi: god object, if/else dispatch, dead code)
- Nếu asset là dead code (DoubleSCurve, TrajectoryExecutor, teach/*,
  welding header-only) → vẫn port được NHƯNG phải ghi rõ "chưa wire" và
  cần task riêng để kết nối

### 2. Đọc code gốc
- Đọc TOÀN BỘ file gốc + file header liên quan (adapter, types)
- Ghi lại: dependencies, convention (DH, units, sign), bug đã fix trong lịch sử
  (vd: AnalyticalIK h3/h4 sign — xem memory/archive)
- Xác định test cũ tương ứng trong `Robot_controller/src/core/tests/`

### 3. Port sang project mới
- Copy vào đúng chỗ theo kiến trúc mới:
  - kinematics → `repo-core-kernel/src/kinematics/`
  - trajectory/motion → `repo-core-kernel/src/trajectory/`
  - safety → `repo-core-kernel/src/safety/`
- Refactor THEO SPEC (đừng sáng tạo):
  - Types unified: dùng `repo-core-kernel/include/robotcore/kinematics/KinematicsTypes.hpp`
    (hết namespace `analytical::` song song)
  - DH nhận từ config: constructor nhận `DHTable`, bỏ hard-code MA2010 (ADR-005)
  - Naming: PascalCase class, camelCase function
- KHÔNG port: log calls trong hot path, hardcoded values, old includes

### 4. Port + chạy test
- Port test tương ứng → `repo-core-kernel/tests/`
- CMake tự GLOB — KHÔNG sửa CMakeLists
- Chạy `cmake --build build && ctest --test-dir build --output-on-failure`
- **Golden test:** nếu asset có golden CSV → copy CSV vào
  `repo-core-kernel/tests/golden/`, test phải pass với tolerance cũ

### 5. Verify + report
So sánh với spec (không phải "trông giống"):
- [ ] Build pass Linux/Windows (hoặc local)
- [ ] Test cũ pass (số lượng test ≥ test cũ)
- [ ] Golden CSV pass nếu có
- [ ] Convention verify: units, sign, DH convention khớp spec
- [ ] RT-safety: không port được code alloc/log trong hot path

Report: file nào port, test nào pass, gì cần refactor thêm, commit.

## Cấm

- Rewrite theo trí nhớ (mất subtle bug fixes — lesson từ AnalyticalIK)
- Port cả file mà không đọc dependencies
- Claim pass khi chưa chạy test
