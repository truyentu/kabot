# ADR-014: Sử Dụng Chính Antigravity (Gemini) Làm MCP Host / LLM Cho `AI-TEACH-01` (Không Dùng Local LLM, Không Dùng Gemini API Rời)

**Trạng thái:** Accepted (owner decision, 2026-12-17)
**Last updated:** 2026-12-17
**Date:** 2026-12-17
**Deciders:** Chủ dự án (CEO/Architect)
**Extends:** [ADR-004](ADR-004-safety-shield.md), [ADR-008](ADR-008-hybrid-burst-ir-execution.md), [ADR-010](ADR-010-two-tier-bounded-autonomy.md), [ADR-013](ADR-013-single-studio-two-hmi-product-line.md) *(bảo toàn nguyên vẹn `ADR-001..013`, không sửa file cũ)*
**Supersedes:** Quyết định đề xuất dùng Local LLM (`Ollama` / `llama.cpp` / `vLLM`) và lớp inference adapter rời trong [04_tech_spec_AI_TEACH_01_part2.md](../../up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md) (§3.1.2, §3.2.2 `model_client.py`, §4.11 `TP06`, §4.20 Gate 4) *(giữ nguyên hai tài liệu spec gốc `up_grade_LLM/03..04_*.md` ở trạng thái archive chỉ đọc)*

---

## Context

1. Trong bản đặc tả đề xuất ban đầu (`up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md`), tầng dạy robot bằng ngôn ngữ tự nhiên dự kiến tự xây thêm một Planner Host gọi Local LLM (`Ollama` / `llama.cpp` / `vLLM`) qua `model_client.py`, rồi mới nối xuống `PER/teaching/mcp_server.py` (gồm đúng 8 MCP tools qua `stdio`).
2. Thực tế vận hành và phát triển hiện tại (`2026-12-17`):
   - Máy phát triển hiện tại dùng `AMD Ryzen 5 2600`, `NVIDIA GeForce GTX 750` (`2 GB VRAM`, Maxwell `sm_50`), `23.9 GB RAM`, dung lượng ổ đĩa trống hạn chế (`~11 GB`/phân vùng) — không phù hợp chạy Local LLM cỡ lớn.
   - Chủ dự án đang trực tiếp sử dụng **Antigravity (chạy mô hình Gemini)**, vốn đã là một **MCP Host (`stdio`) hoàn chỉnh** tích hợp sẵn khả năng hiểu ngôn ngữ tự nhiên tiếng Việt/Anh và gọi MCP tool trực tiếp.
   - Không cần trả thêm chi phí hay quản lý khóa `GEMINI_API_KEY` của Gemini API rời, và cũng không cần dựng thêm một ứng dụng chat/LLM runtime thứ hai song song với Antigravity.
3. Trong kiến trúc Phương án C của `AI-TEACH-01`, mọi ranh giới an toàn `R3` nằm ở **MCP Server (`PER/teaching/`) + Restricted Local Named Pipe + Controller C++ (`APP`) + Machine HMI (`COBOT`/`KUKA`)**, không nằm ở bản thân mô hình LLM.

---

## Options

### Option A — Dùng Local LLM (`Ollama` / `llama.cpp` / `vLLM`) trên máy/IPC
- **Nhược điểm:** Nghẽn phần cứng (`GTX 750 2 GB VRAM`, ổ trống `11 GB`), tốn thêm công sức vận hành runtime riêng, model nhỏ 3B–4B trên CPU kém hơn rõ rệt về tiếng Việt kỹ thuật hàn & vòng sửa lỗi va chạm.

### Option B — Dùng Google Gemini API rời qua `GEMINI_API_KEY` trong `PER/teaching/model_client.py`
- **Nhược điểm:** Phát sinh chi phí API riêng, phải quản lý & bảo vệ vòng đời `GEMINI_API_KEY`, và phải viết/duy trì thêm một lớp Chat UI / Planner Host riêng ngoài Antigravity.

### Option C — Dùng chính Antigravity (Gemini) làm MCP Host kết nối trực tiếp `PER/teaching/` MCP Server (`stdio`, đúng 8 tools) ⭐
- **Ưu điểm:**
  - `0` Local LLM runtime, `0` VRAM/đĩa model, `0` chi phí API rời, `0` quản lý `GEMINI_API_KEY`.
  - Tận dụng nguyên vẹn thiết kế **MCP Server `stdio` đúng 8 tools** của `PER/teaching/` (`mcp_server.py`, `tool_registry.py`, `tool_schemas.py`, `tool_handlers.py`, `controller_client.py`, `restricted_pipe.py`, `schema_guard.py`, `diagnostic_projection.py`, `audit_logger.py`).
  - **Không sửa bất kỳ dòng code nào** ở tầng `repo-contracts`, `repo-core-kernel`, `repo-controller-app` C++ (`CF01–CF07B`, `SH01–SH13`) hay HMI (`COBOT`/`KUKA`).
- **Nhược điểm / Lưu ý ranh giới bảo mật:**
  - Phụ thuộc vào kết nối và môi trường chạy Antigravity cho riêng thao tác Chat dạy robot (không chạy AI Teaching hoàn toàn offline ngoài Antigravity).
  - Vì phiên Antigravity IDE của lập trình viên có thể sở hữu các tool hệ thống ngoài MCP Teaching (như shell/filesystem), bắt buộc khóa rõ ranh giới: mọi tương tác dạy robot chỉ đi qua 8 MCP tools của `PER/teaching/`, còn quyền thực thi/duyệt thực tế trên workcell được bảo vệ độc lập bởi Controller C++ & Machine HMI (`T1 + EXPERT + Strict Mastership`).

---

## Decision

**Chọn Option C — Chốt dùng chính Antigravity (Gemini) làm MCP Host / LLM cho `AI-TEACH-01`:**

1. **Kiến trúc luồng tương tác chính thức (`Phase 1 — SIM_ONLY`):**
   ```text
   Người vận hành (Chat tiếng Việt/Anh trong Antigravity)
       ↓
   Antigravity MCP Host (Gemini) — vai trò Planner / Proposal Generator
       ↓  MCP / JSON-RPC 2.0 / stdio (đúng 8 tools)
   PER/teaching/ MCP Server (schema_guard, intent/repair policy, diagnostic_projection, redacted audit)
       ↓  Restricted Local Named Pipe (\\.\pipe\GRC.Teaching.Proposal.v1, TEACHING_PROPOSAL_ONLY)
   APP/robotcontroller_daemon (Semantic Resolver -> Isolated Preview Worker -> 64-corner -> preview_hash -> Approval Journal)
       ↓  Authenticated Machine HMI Channel (T1 + EXPERT + Strict Mastership)
   COBOT HMI / KUKA HMI (Teaching Simulation View 3D -> Review -> Approve Simulation -> SIM Trace Replay)
   ```
2. **Tinh gọn phạm vi `PER/teaching/` (`TP01–TP06`):**
   - **Không triển khai** Local LLM runtime (`Ollama`, `llama.cpp`, `vLLM`) và **không gọi Gemini API rời** (`0` `GEMINI_API_KEY`, `0` SDK gọi cloud rời trong `PER/teaching/`).
   - `PER/teaching/` tập trung 100% vào vai trò **MCP Server chuẩn (`stdio`, 8 tools)**, `schema_guard.py`, `intent_policy.py`, `clarification.py`, `controller_client.py`, `restricted_pipe.py`, `diagnostic_projection.py`, `repair_policy.py` / bounded repair guard (`<= 3` attempts, `<= 45 s`, chống trùng draft / dao động A-B-A), `audit_logger.py`, và file cấu hình/hướng dẫn kết nối MCP server vào Antigravity (`TP06` kiểm chứng kết nối thực giữa MCP Client / Antigravity Host ↔ `PER/teaching/` ↔ `robotcontroller_daemon` thay cho local model client).
3. **Bảo toàn 100% Bất biến An toàn `R3` & Ranh giới Tin cậy:**
   - MCP Server `PER/teaching/` chỉ expose đúng **8 tools** (`READ/PROPOSE/VALIDATE/PREVIEW`), quyền tối đa `TEACHING_PROPOSAL_ONLY`, không có tool duyệt, chạy, jog, I/O, shell hay filesystem.
   - Controller C++ (`repo-controller-app`) tiếp tục là cổng kiểm chứng duy nhất (IK, T1 `<= 250 mm/s`, va chạm, workspace zones, `SafetyShield ACCEPT`, 64 góc, `preview_hash`, atomic approval journal).
   - Machine HMI (`COBOT` / `KUKA`) giữ nguyên toàn quyền duyệt và replay (`T1 + EXPERT + Strict Mastership`, `F058 <= 250 ms`, không auto-approve, không auto-replay).
   - Projection zero-leak vẫn bắt buộc ở phía server (`LLM_PROJECTION` đặt `visual_trace_ref=null`, chỉ trả semantic ID/diagnostic lọc; không rò raw trajectory, calibration matrix, `WeldRecipe` bí mật, `mastership_token`, `approval_challenge`).
   - **Ranh giới triển khai (Boundary Disclosure):** Khi dùng Antigravity trên máy phát triển, cần dùng hồ sơ/phiên chỉ bật MCP Teaching Server cho tác vụ vận hành dạy robot (không dùng shell/file tool vượt rào chỉnh trực tiếp trạng thái daemon/journal); khi thương mại hóa ra tủ máy ngoài xưởng sau này, chỉ cần thay lớp MCP Host bằng ứng dụng operator độc lập mà giữ nguyên `PER/teaching/` MCP Server + Controller + HMI.
4. **Cách ly lỗi & Độc lập Offline của Controller/HMI:**
   - `robotcontroller_daemon`, `repo-core-kernel` Hard-RT và Machine HMI (`COBOT`/`KUKA`) vận hành **100% cục bộ không phụ thuộc Antigravity hay Internet**.
   - Nếu Antigravity hoặc tiến trình `PER/teaching/` ngắt kết nối/crash ở bất kỳ trạng thái nào: controller fail-closed (**0** motion, **0** auto-approve, **0** auto-start, **0** duplicate execution).
5. **Cập nhật tiêu chí nghiệm thu liên quan (`M0`, `M4`, `M5` / `TP06`, `FI06`, `FI07`):**
   - **Mốc `M0`:** Dùng chính Gemini trong Antigravity chạy **10 bài prompt tiếng Việt/Anh** (7 hợp lệ + 3 bẫy + tự sửa theo `diagnostic-collision.json`) chỉ dựa trên semantic projection (`semantic-world-b22.json` lọc + `skill-catalog-welding.json`), chấm tự động bằng `repo-contracts/tests/test_teaching_schemas.py` và lưu chứng cứ tại `debug_output/AI-TEACH-01/m0_antigravity_gemini_feasibility_report.json`.
   - **Mốc `M4` (`TP06`):** Nối thật **Antigravity (Gemini MCP Host) ↔ `PER/teaching/` MCP Server (`stdio`, 8 tools) ↔ `robotcontroller_daemon` ↔ COBOT HMI 3D**.
   - **Mốc `M5` (`FI06`, `FI07`):** Live 3-process E2E trên KUKA HMI + Soak/Resource Benchmark cho `PER/teaching/` MCP Server + Controller + HMI (gồm kịch bản ngắt kết nối MCP Host/client fail-closed, 0 memory leak, 0 duplicate execution).
   - Giữ nguyên: `PENDING_TWO_ACCOUNT_WIN_FIXTURE`, `PENDING_REMOTE_SMB_FIXTURE`, `PENDING_LINUX_HW`, `hardware_validated=false`, `live_arc_execution_authorized=false`.

---

## Consequences

- **Tích cực:**
  - Không tốn chi phí API rời, không cần `GEMINI_API_KEY`, không cài Local LLM, `0` áp lực VRAM/RAM/ổ đĩa.
  - Đơn giản hóa mạnh `PER/teaching/` về đúng trọng tâm **MCP Server chuẩn 8 tools + guard/audit**; tận dụng trực tiếp trí tuệ Gemini trong Antigravity.
  - Giữ nguyên 100% kiến trúc C++ (`APP`), Contract (`CON`) và HMI (`COBOT`/`KUKA`), vẫn mở đường thay thế MCP Host độc lập cho tủ xưởng tương lai.
- **Hạn chế / Đánh đổi:**
  - Tính năng Chat dạy robot trong Phase 1 gắn với phiên chạy Antigravity (cần có Antigravity + Internet).
  - Trong môi trường dev dùng chung Antigravity, kỷ luật tách biệt tool của IDE và MCP Teaching cần được tuân thủ nghiêm (không đánh đồng quyền dev IDE với OS principal sản xuất khi đánh giá tách quyền ở `FI06`).

---

## References

- [ADR-004](ADR-004-safety-shield.md) — Safety Shield deterministic
- [ADR-008](ADR-008-hybrid-burst-ir-execution.md) — Hybrid Burst IR Execution
- [ADR-010](ADR-010-two-tier-bounded-autonomy.md) — Two-Tier Bounded Autonomy
- [ADR-013](ADR-013-single-studio-two-hmi-product-line.md) — Single Studio + 2 HMI Product Line
- [AI-TEACH-01-MILESTONES.md](../../docs/plans/AI-TEACH-01-MILESTONES.md) — Hợp đồng nghiệm thu 6 Mốc (`M0`–`M5`)
- [03_tech_spec_AI_TEACH_01_part1.md](../../up_grade_LLM/03_tech_spec_AI_TEACH_01_part1.md) & [04_tech_spec_AI_TEACH_01_part2.md](../../up_grade_LLM/04_tech_spec_AI_TEACH_01_part2.md) *(archive gốc)*
