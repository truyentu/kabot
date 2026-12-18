#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "BurstSwitchInternal.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_set>

namespace robotcontroller::exec { namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0, kMaxCoordAbs = 1.0e6;
constexpr uint32_t kMaxBoundedLoopIter = 1000000u;

SourceSpanPod MakeSfSpan(uint32_t mod_id, uint32_t idx, const std::string& node_id, uint8_t flags) noexcept {
    SourceSpanPod sp{}; sp.module_id = mod_id; sp.line_no = idx; sp.col_no = 1u; sp.dialect = SourceDialect::SKILL_FLOW_JSON; sp.flags = flags;
    const std::size_t n = std::min<std::size_t>(node_id.size(), sizeof(sp.node_id) - 1u);
    if (n > 0u) std::memcpy(sp.node_id, node_id.data(), n);
    return sp;
}
bool ReadFin(const nlohmann::json& j, const char* k, double& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number()) return false;
    out = it->get<double>(); return std::isfinite(out) && std::fabs(out) <= kMaxCoordAbs;
}
bool OptFin(const nlohmann::json& j, const char* k, double def, double& out) noexcept { return (j.find(k) == j.end()) ? (out = def, true) : ReadFin(j, k, out); }
template <std::size_t N> bool ReadFinArr(const nlohmann::json& j, const char* k, std::array<double, N>& out) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>(); if (!std::isfinite(v) || std::fabs(v) > kMaxCoordAbs) return false;
        out[i] = v;
    }
    return true;
}
bool ParseWeaveStr(const std::string& s, welding::WeavePattern& out) noexcept {
    if (s == "NONE" || s == "none") return (out = welding::WeavePattern::NONE, true);
    if (s == "TRIANGULAR" || s == "triangular") return (out = welding::WeavePattern::TRIANGULAR, true);
    if (s == "SINUSOIDAL" || s == "sinusoidal") return (out = welding::WeavePattern::SINUSOIDAL, true);
    if (s == "LINEAR" || s == "linear") return (out = welding::WeavePattern::LINEAR, true);
    if (s == "CIRCULAR" || s == "circular") return (out = welding::WeavePattern::CIRCULAR, true);
    if (s == "FIGURE8" || s == "figure8") return (out = welding::WeavePattern::FIGURE8, true);
    return (s == "CRESCENT" || s == "crescent") && (out = welding::WeavePattern::CRESCENT, true);
}
bool ParseCondJson(const nlohmann::json& j, FlowConditionIr& oc) {
    oc = {}; if (!j.is_object()) return false;
    if (j.contains("const_val") && j["const_val"].is_boolean()) return (oc.const_val = j["const_val"].get<bool>(), true);
    if (j.contains("in_pin") && j["in_pin"].is_number_integer()) {
        const int p = j["in_pin"].get<int>(); if (p < 1 || p > 4096) return false;
        if (j.contains("expected_val") && !j["expected_val"].is_boolean()) return false;
        oc.use_digital_in = true; oc.in_pin = static_cast<uint16_t>(p); oc.expected_val = j.value("expected_val", true); return true;
    }
    if (j.contains("symbol") && j["symbol"].is_string() && j.contains("rhs_int") && j["rhs_int"].is_number_integer()) {
        if (j.contains("expected_val") && !j["expected_val"].is_boolean()) return false;
        if (j.contains("op") && !j["op"].is_string()) return false;
        oc.symbol = j["symbol"].get<std::string>(); oc.rhs_int = j["rhs_int"].get<int64_t>();
        oc.less_than = (j.contains("op") && j["op"].get<std::string>() == "<");
        oc.expected_val = j.value("expected_val", true); return !oc.symbol.empty();
    }
    return false;
}
bool ReadExactInt64Json(const nlohmann::json& j, int64_t& out) noexcept {
    if (j.is_boolean() || !j.is_number_integer()) return false;
    if (j.is_number_unsigned()) {
        const uint64_t u = j.get<uint64_t>();
        if (u > static_cast<uint64_t>(std::numeric_limits<int64_t>::max())) return false;
        out = static_cast<int64_t>(u); return true;
    }
    out = j.get<int64_t>(); return true;
}
std::string UpperTrimStr(std::string s) {
    auto ns = [](unsigned char c) { return !std::isspace(c); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), ns));
    s.erase(std::find_if(s.rbegin(), s.rend(), ns).base(), s.end());
    for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}
}  // namespace

CompileStatus CompileSkillFlowToBurstIr(const std::string& skill_flow_json, BurstProgramIr& out_ir, CompileDiagnostic* out_diag) {
    out_ir = BurstProgramIr{}; out_ir.schema_version = "burst-ir/1.0";
    auto fail = [&](CompileStatus st, const char* code, const std::string& msg, uint32_t idx, const std::string& nid, uint8_t fl = 0) {
        out_ir = BurstProgramIr{};
        if (out_diag != nullptr) *out_diag = {st, code, msg, MakeSfSpan(0u, idx, nid, fl)};
        return st;
    };
    uint32_t seq_idx = 0;
    try {
    if (skill_flow_json.empty()) return fail(CompileStatus::EMPTY_INPUT, "EMPTY_JSON", "SkillFlow JSON is empty", 0u, "");
    const auto doc = nlohmann::json::parse(skill_flow_json, nullptr, false);
    if (!doc.is_object()) return fail(CompileStatus::SYNTAX_ERROR, "INVALID_JSON", "Malformed JSON object", 0u, "");
    if (!doc.contains("schema_version") || !doc["schema_version"].is_string() || doc["schema_version"].get<std::string>() != "skill-flow/1.0")
        return fail(CompileStatus::UNSUPPORTED_SCHEMA, "BAD_SCHEMA", "Expected skill-flow/1.0", 0u, "");
    out_ir.program_id = doc.value("program_id", "skill_flow_main");
    out_ir.module_table = {doc.value("module_name", "SKILL_MAIN")};
    if (!doc.contains("nodes") || !doc["nodes"].is_array() || doc["nodes"].empty())
        return fail(CompileStatus::EMPTY_INPUT, "EMPTY_NODES", "SkillFlow nodes array is empty", 0u, "");

    std::unordered_set<std::string> defined_isrs;
    if (doc.contains("isr_subroutines")) {
        if (!doc["isr_subroutines"].is_array()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_ISR_ARRAY", "isr_subroutines must be array", 0u, "");
        for (const auto& isr_j : doc["isr_subroutines"]) {
            if (!isr_j.is_object() || !isr_j.contains("name") || !isr_j["name"].is_string() || isr_j["name"].get<std::string>().empty())
                return fail(CompileStatus::SYNTAX_ERROR, "BAD_ISR_ENTRY", "ISR missing name", 0u, "");
            defined_isrs.insert(isr_j["name"].get<std::string>());
        }
    }

    auto lower_seq = [&](auto& self, const nlohmann::json& arr, bool is_isr, int depth, bool& inside_seam, bool& weave_on,
                         welding::WeaveConfig& active_weave, std::vector<IrBlock>& dst) -> CompileStatus {
        if (depth > static_cast<int>(detail::kMaxFlowNestingDepth)) return fail(CompileStatus::SYNTAX_ERROR, "MAX_NESTING_DEPTH", "SkillFlow nesting exceeds 32", seq_idx, "");
        if (!arr.is_array()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_NODE_LIST", "Expected node array", seq_idx, "");
        std::vector<MotionSegmentIr> burst;
        auto flush = [&]() { if (!burst.empty()) { IrBlock b{}; b.kind = IrBlockKind::MOTION_BURST; b.span = burst.front().span; b.motion_segments = std::move(burst); burst.clear(); dst.push_back(std::move(b)); } };
        for (const auto& nd : arr) {
            ++seq_idx;
            if (!nd.is_object() || !nd.contains("type") || !nd["type"].is_string()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_NODE", "Node missing string type", seq_idx, "");
            const std::string tp = nd["type"].get<std::string>(), nid = nd.value("node_id", "sf_" + std::to_string(seq_idx));
            if (nid.empty() || nid.size() >= sizeof(SourceSpanPod::node_id)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_NODE_ID", "node_id must be 1..35 chars", seq_idx, nid);
            const uint8_t base_fl = inside_seam ? kSpanFlagInsideSeam : 0u;

            if (tp == "weave_set") {
                welding::WeavePattern pat = welding::WeavePattern::NONE; double amp = 0.0, wl = 8.0;
                if (!ParseWeaveStr(nd.value("pattern", "NONE"), pat) || !OptFin(nd, "amplitude_mm", 0.0, amp) || !OptFin(nd, "wavelength_mm", 8.0, wl) || amp < 0.0 || wl <= 0.0)
                    return fail(CompileStatus::NON_FINITE_VALUE, "BAD_WEAVE", "Invalid weave_set", seq_idx, nid, base_fl);
                weave_on = (pat != welding::WeavePattern::NONE && amp > 0.0); active_weave.pattern = pat; active_weave.amplitude_mm = amp; active_weave.wavelength_mm = wl; continue;
            }
            if (tp == "arc_switch") {
                const std::string rid = nd.value("recipe_id", ""); if (rid.empty()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_ARCSWITCH", "arc_switch missing recipe_id", seq_idx, nid, base_fl);
                MotionSegmentIr seg{}; seg.kind = MotionPrimitiveKind::ARC_SWITCH; seg.recipe_id = rid;
                seg.span = MakeSfSpan(0u, seq_idx, nid, base_fl | kSpanFlagInsideSeam); burst.push_back(std::move(seg)); continue;
            }
            if (tp == "ptp" || tp == "ptp_rel" || tp == "lin" || tp == "lin_rel" || tp == "circ" || tp == "ptp_spline" || tp == "slin") {
                MotionSegmentIr seg{};
                seg.kind = (tp == "ptp") ? MotionPrimitiveKind::PTP : (tp == "ptp_rel" ? MotionPrimitiveKind::PTP_REL : (tp == "lin" ? MotionPrimitiveKind::LIN :
                           (tp == "lin_rel" ? MotionPrimitiveKind::LIN_REL : (tp == "circ" ? MotionPrimitiveKind::CIRC : (tp == "ptp_spline" ? MotionPrimitiveKind::PTP_SPLINE : MotionPrimitiveKind::SLIN)))));
                const uint8_t mfl = base_fl | ((tp == "ptp_rel" || tp == "lin_rel") ? kSpanFlagRelativeMotion : 0u);
                seg.span = MakeSfSpan(0u, seq_idx, nid, mfl);
                if (!OptFin(nd, "c_dis_mm", 0.0, seg.c_dis_mm) || !OptFin(nd, "speed_mm_s", 100.0, seg.speed_mm_s) || !OptFin(nd, "vel_scale", 0.25, seg.vel_scale) || seg.c_dis_mm < 0.0 || seg.speed_mm_s <= 0.0)
                    return fail(CompileStatus::NON_FINITE_VALUE, "BAD_MOTION_PARAM", "Non-finite motion parameter", seq_idx, nid, mfl);
                seg.ex_ax_ignore_mask = static_cast<uint8_t>(nd.value("ex_ax_ignore_mask", 0u) & 0xFFu);
                seg.use_rtcp = nd.value("use_rtcp", false); seg.has_weave = weave_on; if (weave_on) seg.weave = active_weave;
                if (nd.contains("target_q_rad")) {
                    seg.space = TargetSpaceKind::JOINT_RAD;
                    if (!ReadFinArr<11>(nd, "target_q_rad", seg.target_q_rad)) {
                        std::array<double, 6> q6{}; if (!ReadFinArr<6>(nd, "target_q_rad", q6)) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_Q_RAD", "Invalid target_q_rad", seq_idx, nid, mfl);
                        for (std::size_t i = 0; i < 6u; ++i) seg.target_q_rad[i] = q6[i];
                    } else seg.has_ext_axes = true;
                } else if (nd.contains("target_q_deg")) {
                    seg.space = TargetSpaceKind::JOINT_RAD; std::array<double, 6> qd6{};
                    if (!ReadFinArr<6>(nd, "target_q_deg", qd6)) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_Q_DEG", "Invalid target_q_deg", seq_idx, nid, mfl);
                    for (std::size_t i = 0; i < 6u; ++i) seg.target_q_rad[i] = qd6[i] * kDegToRad;
                } else if (ReadFinArr<6>(nd, "target_xyz_rpy_mm_rad", seg.target_xyz_rpy_mm_rad)) seg.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
                else return fail(CompileStatus::NON_FINITE_VALUE, "MISSING_TARGET", "Motion node missing finite target", seq_idx, nid, mfl);
                if (nd.contains("ext_q_rad")) {
                    std::array<double, 5> eq{}; if (!ReadFinArr<5>(nd, "ext_q_rad", eq)) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_EXT_Q", "Invalid ext_q_rad", seq_idx, nid, mfl);
                    for (std::size_t i = 0; i < 5u; ++i) seg.target_q_rad[6u + i] = eq[i];
                    seg.has_ext_axes = true;
                }
                if (tp == "circ" && !ReadFinArr<6>(nd, "aux_xyz_rpy_mm_rad", seg.aux_xyz_rpy_mm_rad))
                    return fail(CompileStatus::NON_FINITE_VALUE, "BAD_CIRC_AUX", "circ requires finite aux_xyz_rpy_mm_rad", seq_idx, nid, mfl);
                if (nd.contains("triggers") && nd["triggers"].is_array()) {
                    for (const auto& tj : nd["triggers"]) {
                        double pmm = 0.0; if (!tj.is_object() || !OptFin(tj, "path_mm", 0.0, pmm)) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_TRIG", "Invalid trigger", seq_idx, nid, mfl);
                        const int pin = tj.value("out_pin", 1); if (pin < 1 || pin > 4096) return fail(CompileStatus::SYNTAX_ERROR, "BAD_TRIG_PIN", "Invalid trigger pin", seq_idx, nid, mfl);
                        seg.triggers.push_back({pmm, static_cast<uint16_t>(pin), tj.value("out_val", false), tj.value("at_end", false), seg.span});
                    }
                }
                burst.push_back(std::move(seg)); continue;
            }

            flush();
            if (tp == "arc_start" || tp == "arc_end") {
                const bool is_st = (tp == "arc_start");
                if (is_st == inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "ARC_STATE_ERR", "Mismatched arc_start/arc_end", seq_idx, nid, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::WELD_BARRIER; b.span = b.weld.span = MakeSfSpan(0u, seq_idx, nid, kSpanFlagInsideSeam);
                b.weld.op = is_st ? WeldBarrierOpKind::ARC_START : WeldBarrierOpKind::ARC_END; b.weld.recipe_id = nd.value("recipe_id", "mig_steel_default");
                inside_seam = is_st; if (!is_st) weave_on = false; dst.push_back(std::move(b)); continue;
            }
            if (tp == "wait_sec" || tp == "wait_in" || tp == "set_out") {
                IrBlock b{}; b.kind = IrBlockKind::IO_SYNC_BARRIER; b.span = b.io_sync.span = MakeSfSpan(0u, seq_idx, nid, base_fl);
                if (tp == "wait_sec") {
                    b.io_sync.op = IoSyncOpKind::WAIT_SEC;
                    if (!ReadFin(nd, "wait_sec", b.io_sync.wait_sec) || b.io_sync.wait_sec < 0.0) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_WAIT_SEC", "Invalid wait_sec", seq_idx, nid, base_fl);
                } else {
                    const int pin = nd.value("pin", 0); if (pin < 1 || pin > 4096) return fail(CompileStatus::SYNTAX_ERROR, "BAD_IO_PIN", "Invalid pin", seq_idx, nid, base_fl);
                    b.io_sync.op = (tp == "wait_in") ? IoSyncOpKind::WAIT_FOR_IN : IoSyncOpKind::SET_OUT; b.io_sync.pin = static_cast<uint16_t>(pin); b.io_sync.val = nd.value("val", true);
                    if (!OptFin(nd, "timeout_sec", 5.0, b.io_sync.timeout_sec) || b.io_sync.timeout_sec <= 0.0) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_TIMEOUT", "Invalid timeout_sec", seq_idx, nid, base_fl);
                }
                dst.push_back(std::move(b)); continue;
            }
            if (tp == "perception_call") {
                IrBlock b{}; b.kind = IrBlockKind::PERCEPTION_CALL; b.span = b.perception.span = MakeSfSpan(0u, seq_idx, nid, base_fl);
                const std::string op = nd.value("op", "");
                if (op == "LOCATE_6D") b.perception.op = PerceptionOpKind::LOCATE_6D;
                else if (op == "ANALYZE_GROOVE") b.perception.op = PerceptionOpKind::ANALYZE_GROOVE;
                else if (op == "INSPECT_BEAD") b.perception.op = PerceptionOpKind::INSPECT_BEAD;
                else return fail(CompileStatus::SYNTAX_ERROR, "BAD_PERC_OP", "Unknown perception op", seq_idx, nid, base_fl);
                b.perception.target_id = nd.value("target_id", ""); b.perception.frame_id = nd.value("frame_id", ""); dst.push_back(std::move(b)); continue;
            }
            if (tp == "if") {
                const uint32_t if_idx = seq_idx;
                IrBlock b{}; b.kind = IrBlockKind::FLOW_BRANCH; b.span = b.branch.span = MakeSfSpan(0u, if_idx, nid, base_fl); b.branch.op = BranchOpKind::IF_GOTO;
                if (!nd.contains("cond") || !ParseCondJson(nd["cond"], b.branch.cond) || !nd.contains("then_nodes") || !nd["then_nodes"].is_array() ||
                    (nd.contains("else_nodes") && !nd["else_nodes"].is_array())) return fail(CompileStatus::SYNTAX_ERROR, "BAD_IF", "Invalid if node", if_idx, nid, base_fl);
                const auto br_idx = static_cast<uint32_t>(dst.size()); b.branch.target_block = br_idx + 1u; dst.push_back(std::move(b));
                bool then_seam = inside_seam, then_wv = weave_on; auto then_wcfg = active_weave;
                if (const auto st = self(self, nd["then_nodes"], is_isr, depth + 1, then_seam, then_wv, then_wcfg, dst); st != CompileStatus::OK) return st;
                if (nd.contains("else_nodes") && !nd["else_nodes"].empty()) {
                    IrBlock jb{}; jb.kind = IrBlockKind::FLOW_BRANCH; jb.span = jb.branch.span = MakeSfSpan(0u, if_idx, nid, base_fl); jb.branch.op = BranchOpKind::JUMP;
                    const auto j_idx = static_cast<uint32_t>(dst.size()); dst.push_back(std::move(jb)); dst[br_idx].branch.false_block = static_cast<uint32_t>(dst.size());
                    bool else_seam = inside_seam, else_wv = weave_on; auto else_wcfg = active_weave;
                    if (const auto st = self(self, nd["else_nodes"], is_isr, depth + 1, else_seam, else_wv, else_wcfg, dst); st != CompileStatus::OK) return st;
                    if (then_seam != else_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "IF_SEAM_MISMATCH", "if/else branches diverge in arc/seam state", if_idx, nid, base_fl);
                    if (then_wv != else_wv || (then_wv && !detail::SameWeaveConfig(then_wcfg, else_wcfg)))
                        return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "IF_WEAVE_MISMATCH", "if/else branches diverge in weave state", if_idx, nid, base_fl);
                    dst[j_idx].branch.target_block = static_cast<uint32_t>(dst.size());
                    inside_seam = then_seam; weave_on = then_wv; active_weave = then_wcfg;
                } else {
                    if (then_seam != inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "IF_SEAM_MISMATCH", "if without else alters arc/seam state", if_idx, nid, base_fl);
                    if (then_wv != weave_on || (then_wv && !detail::SameWeaveConfig(then_wcfg, active_weave)))
                        return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "IF_WEAVE_MISMATCH", "if without else alters weave state", if_idx, nid, base_fl);
                    dst[br_idx].branch.false_block = static_cast<uint32_t>(dst.size());
                }
                continue;
            }
            if (tp == "while") {
                const uint32_t wh_idx = seq_idx;
                const uint32_t max_it = nd.value("max_loop_iterations", 0u);
                if (max_it == 0u || max_it > kMaxBoundedLoopIter) return fail(CompileStatus::UNBOUNDED_LOOP, "UNBOUNDED_WHILE", "while requires bounded max_loop_iterations", wh_idx, nid, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::FLOW_BRANCH; b.span = b.branch.span = MakeSfSpan(0u, wh_idx, nid, base_fl);
                b.branch.op = BranchOpKind::WHILE_HEAD; b.branch.max_loop_iterations = max_it;
                if (!nd.contains("cond") || !ParseCondJson(nd["cond"], b.branch.cond) || !nd.contains("body_nodes") || !nd["body_nodes"].is_array())
                    return fail(CompileStatus::SYNTAX_ERROR, "BAD_WHILE", "Invalid while node", wh_idx, nid, base_fl);
                const auto hd_idx = static_cast<uint32_t>(dst.size()); b.branch.target_block = hd_idx + 1u; dst.push_back(std::move(b));
                bool body_seam = inside_seam, body_wv = weave_on; auto body_wcfg = active_weave;
                if (const auto st = self(self, nd["body_nodes"], is_isr, depth + 1, body_seam, body_wv, body_wcfg, dst); st != CompileStatus::OK) return st;
                if (body_seam != inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "WHILE_SEAM_MISMATCH", "while body alters arc/seam state", wh_idx, nid, base_fl);
                if (body_wv != weave_on || (body_wv && !detail::SameWeaveConfig(body_wcfg, active_weave)))
                    return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "WHILE_WEAVE_MISMATCH", "while body alters weave state", wh_idx, nid, base_fl);
                IrBlock jb{}; jb.kind = IrBlockKind::FLOW_BRANCH; jb.span = jb.branch.span = MakeSfSpan(0u, wh_idx, nid, base_fl);
                jb.branch.op = BranchOpKind::JUMP; jb.branch.target_block = hd_idx; dst.push_back(std::move(jb));
                dst[hd_idx].branch.false_block = static_cast<uint32_t>(dst.size()); continue;
            }
            if (tp == "switch") {
                const uint32_t sw_idx = seq_idx;
                if (!nd.contains("symbol") || !nd["symbol"].is_string()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH", "switch requires string symbol", sw_idx, nid, base_fl);
                const std::string sym = UpperTrimStr(nd["symbol"].get<std::string>());
                if (!detail::IsValidSwitchSymbol(sym)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH", "Invalid switch symbol", sw_idx, nid, base_fl);
                const bool has_cases = nd.contains("cases"), has_def = nd.contains("default_nodes");
                if ((has_cases && !nd["cases"].is_array()) || (has_def && !nd["default_nodes"].is_array()))
                    return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH", "switch cases/default_nodes must be arrays", sw_idx, nid, base_fl);
                const std::size_t n_cases = has_cases ? nd["cases"].size() : 0u;
                if ((n_cases == 0u && !has_def) || n_cases > detail::kMaxSwitchCases)
                    return fail(CompileStatus::SYNTAX_ERROR, n_cases == 0u ? "EMPTY_SWITCH" : "BAD_SWITCH_CASE", "Invalid or empty switch cases", sw_idx, nid, base_fl);
                const auto br_idx = static_cast<uint32_t>(dst.size());
                IrBlock b{}; b.kind = IrBlockKind::FLOW_BRANCH; b.span = b.branch.span = MakeSfSpan(0u, sw_idx, nid, base_fl);
                b.branch.op = BranchOpKind::SWITCH_DISPATCH; b.branch.switch_symbol = sym; dst.push_back(std::move(b));
                detail::SwitchCompileState sw{}; sw.branch_idx = br_idx; sw.entry_seam = inside_seam; sw.entry_wv = weave_on; sw.entry_wcfg = active_weave;
                for (std::size_t ci = 0u; ci < n_cases; ++ci) {
                    const auto& cj = nd["cases"][ci];
                    if (!cj.is_object() || !cj.contains("nodes") || !cj["nodes"].is_array() || (cj.contains("value") == cj.contains("values")))
                        return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH_CASE", "case requires nodes and value or values", sw_idx, nid, base_fl);
                    const auto tgt = static_cast<uint32_t>(dst.size());
                    if (cj.contains("value")) {
                        int64_t cv = 0; if (!ReadExactInt64Json(cj["value"], cv)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH_CASE", "Invalid case integer value", sw_idx, nid, base_fl);
                        if (!sw.seen_vals.insert(cv).second) return fail(CompileStatus::SYNTAX_ERROR, "DUPLICATE_SWITCH_CASE", "Duplicate switch case value", sw_idx, nid, base_fl);
                        dst[br_idx].branch.switch_cases.push_back({cv, tgt});
                    } else {
                        if (!cj["values"].is_array() || cj["values"].empty() || cj["values"].size() > detail::kMaxSwitchCaseValues)
                            return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH_CASE", "Invalid case values array", sw_idx, nid, base_fl);
                        for (const auto& vj : cj["values"]) {
                            int64_t cv = 0; if (!ReadExactInt64Json(vj, cv)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH_CASE", "Invalid case integer value", sw_idx, nid, base_fl);
                            if (!sw.seen_vals.insert(cv).second) return fail(CompileStatus::SYNTAX_ERROR, "DUPLICATE_SWITCH_CASE", "Duplicate switch case value", sw_idx, nid, base_fl);
                            dst[br_idx].branch.switch_cases.push_back({cv, tgt});
                        }
                    }
                    bool c_seam = inside_seam, c_wv = weave_on; auto c_wcfg = active_weave;
                    if (const auto st = self(self, cj["nodes"], is_isr, depth + 1, c_seam, c_wv, c_wcfg, dst); st != CompileStatus::OK) return st;
                    if (const auto berr = detail::RecordSwitchBranchExit(sw, c_seam, c_wv, c_wcfg); berr != detail::SwitchBalanceError::OK)
                        return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(berr), "switch branches diverge in seam/weave state", sw_idx, nid, base_fl);
                    if (ci + 1u < n_cases || has_def) detail::EmitSwitchEndJump(sw, dst, MakeSfSpan(0u, sw_idx, nid, base_fl));
                }
                if (has_def) {
                    sw.seen_default = true; dst[br_idx].branch.false_block = static_cast<uint32_t>(dst.size());
                    bool d_seam = inside_seam, d_wv = weave_on; auto d_wcfg = active_weave;
                    if (const auto st = self(self, nd["default_nodes"], is_isr, depth + 1, d_seam, d_wv, d_wcfg, dst); st != CompileStatus::OK) return st;
                    if (const auto berr = detail::RecordSwitchBranchExit(sw, d_seam, d_wv, d_wcfg); berr != detail::SwitchBalanceError::OK)
                        return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(berr), "switch default diverges in seam/weave state", sw_idx, nid, base_fl);
                }
                if (const auto ferr = detail::FinalizeSwitchBranches(sw, dst, inside_seam, weave_on, active_weave); ferr != detail::SwitchBalanceError::OK)
                    return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(ferr), "switch without default alters seam/weave state", sw_idx, nid, base_fl);
                continue;
            }
            if (tp == "interrupt_decl" || tp == "interrupt_on" || tp == "interrupt_off" || tp == "brake" || tp == "brake_f" || tp == "krl_isr_resume") {
                if ((tp == "brake" || tp == "brake_f" || tp == "krl_isr_resume") && !is_isr) return fail(CompileStatus::ILLEGAL_ISR_RESUME, "ISR_ONLY_OP", tp + " forbidden outside ISR", seq_idx, nid, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::INTERRUPT_CONTROL; b.span = b.interrupt.span = MakeSfSpan(0u, seq_idx, nid, base_fl);
                b.interrupt.priority = static_cast<uint8_t>(std::clamp<int>(nd.value("priority", 1), 1, 128));
                if (tp == "interrupt_decl") {
                    const std::string sub = nd.value("isr_subroutine", ""); const int pin = nd.value("in_pin", 0);
                    if (sub.empty() || pin < 1 || pin > 4096) return fail(CompileStatus::SYNTAX_ERROR, "BAD_INT_DECL", "Invalid interrupt_decl", seq_idx, nid, base_fl);
                    if (defined_isrs.count(sub) == 0u) return fail(CompileStatus::UNRESOLVED_SYMBOL, "MISSING_ISR_SUB", "Undefined ISR: " + sub, seq_idx, nid, base_fl);
                    b.interrupt.op = InterruptOpKind::DECL; b.interrupt.in_pin = static_cast<uint16_t>(pin);
                    b.interrupt.edge_val = nd.value("edge_val", true); b.interrupt.isr_subroutine = sub;
                } else b.interrupt.op = (tp == "interrupt_on") ? InterruptOpKind::ON : (tp == "interrupt_off" ? InterruptOpKind::OFF : (tp == "brake" ? InterruptOpKind::BRAKE : (tp == "brake_f" ? InterruptOpKind::BRAKE_F : InterruptOpKind::KRL_ISR_RESUME)));
                dst.push_back(std::move(b)); continue;
            }
            return fail(CompileStatus::SYNTAX_ERROR, "UNKNOWN_NODE", "Unknown SkillFlow node: " + tp, seq_idx, nid, base_fl);
        }
        flush(); return CompileStatus::OK;
    };

    bool seam = false, wv_on = false; welding::WeaveConfig wv{};
    if (const auto st = lower_seq(lower_seq, doc["nodes"], false, 0, seam, wv_on, wv, out_ir.blocks); st != CompileStatus::OK) return st;
    if (seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_SEAM", "Unclosed arc_start at end of SkillFlow", seq_idx, "");
    if (doc.contains("isr_subroutines")) {
        for (const auto& isr_j : doc["isr_subroutines"]) {
            IsrSubroutineIr sub{isr_j["name"].get<std::string>(), 0u, MakeSfSpan(0u, ++seq_idx, "isr:" + isr_j["name"].get<std::string>(), 0u), {}};
            bool isr_seam = false, isr_wv = false; welding::WeaveConfig iwv{};
            if (!isr_j.contains("nodes") || !isr_j["nodes"].is_array()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_ISR_NODES", "ISR missing nodes", seq_idx, sub.name);
            if (const auto st = lower_seq(lower_seq, isr_j["nodes"], true, 0, isr_seam, isr_wv, iwv, sub.blocks); st != CompileStatus::OK) return st;
            if (isr_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_ISR_SEAM", "Unclosed arc in ISR", seq_idx, sub.name);
            out_ir.isr_subroutines.push_back(std::move(sub));
        }
    }
    if (out_diag != nullptr) *out_diag = {CompileStatus::OK, "OK", "", {}};
    return CompileStatus::OK;
    } catch (const nlohmann::json::exception&) {
        out_ir = BurstProgramIr{};
        return fail(CompileStatus::SYNTAX_ERROR, "INVALID_JSON_TYPE", "Invalid JSON field type", seq_idx, "");
    } catch (...) {
        out_ir = BurstProgramIr{};
        return fail(CompileStatus::SYNTAX_ERROR, "COMPILE_EXCEPTION", "Unexpected SkillFlow compiler error", seq_idx, "");
    }
}
}  // namespace robotcontroller::exec
