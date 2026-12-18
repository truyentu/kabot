---
name: m1-acceptance
description: Chạy full M1 acceptance checklist — collect evidence thật, tính điểm, KHÔNG claim pass khi chưa chạy test
disable-model-invocation: true
argument-hint: "(không cần args — chạy full checklist)"
allowed-tools: Bash(cmake *), Bash(ctest *), Bash(gcovr *), Read
---

# M1 Acceptance — nghiệm thu milestone

Checklist: `repo-docs/roadmap/M1_core_data_plane/M1_ACCEPTANCE.md`

Nguyên tắc: **mọi criterion phải có evidence thật** (test output, CI log,
coverage file, diff). "Có vẻ OK" = FAIL.

## Workflow

### 1. Chạy test thực
```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DROBOTKERNEL_BUILD_TESTS=ON -DROBOTKERNEL_ENABLE_COVERAGE=ON
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
```
- Paste output THẬT (số test pass/fail)
- Fail → dừng, list fail items, KHÔNG đi tiếp acceptance

### 2. Thu evidence theo từng mục
| Nhóm | Evidence |
|---|---|
| A (build/test/coverage) | ctest output, gcovr report |
| B (kinematics) | FK/IK test output, benchmark log |
| C (trajectory) | golden CSV test output |
| **D (safety — hard gate)** | 4 nhóm test output + timing percentile |
| E (data plane) | query timing, retention test |
| F (contract) | round-trip test, fuzz output |
| G (CI) | workflow links / status badges |
| H (docs) | git diff (tag [TARGET]→[CURRENT]) |
| I (M2 deps) | API doc links |

### 3. Tính điểm
- **Hard gates: A1-A5, D1-D9, G1-G7** → fail bất kỳ = **KHÔNG ACCEPT**
- Soft gates fail < 5% → accept có điều kiện (list việc cần fix)
- Ghi vào `M1_ACCEPTANCE_REPORT.md` (tạo mới trong
  `repo-docs/roadmap/M1_core_data_plane/`): bảng criterion × pass × evidence

### 4. Điển hình 2 hard gate hay bị "quên"
- **D8 — Safety Shield human review:** AI KHÔNG tự đánh dấu pass được.
  Báo user: "D8 cần bạn review tay. Bạn review chưa?"
- **G3/G4 — merge gate demo:** phải demo cả 2 chiều: test fail → PR bị chặn.

### 5. Report cuối
- X/Y criterion pass, list hard-gate failures (nếu có = blocking)
- Acceptance report file path
- Đề xuất bước tiếp: fix items hay start M2

## Cấm

- Ghi evidence "sắp chạy" / "đã chạy trước đó" — phải chạy trong session này
- Đánh dấu pass criterion không có evidence link
- Accept khi D8 (human safety review) chưa có xác nhận của user
- Tự sửa acceptance criterion
