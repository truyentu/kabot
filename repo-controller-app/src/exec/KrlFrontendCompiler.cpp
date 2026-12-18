#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "BurstSwitchInternal.hpp"
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace robotcontroller::exec { namespace {
constexpr double kDegToRad = 3.14159265358979323846 / 180.0, kMaxCoordAbs = 1.0e6;
constexpr uint32_t kMaxBoundedLoopIter = 1000000u;

std::string Trim(std::string s) {
    auto ns = [](unsigned char c) { return !std::isspace(c); };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), ns));
    s.erase(std::find_if(s.rbegin(), s.rend(), ns).base(), s.end());
    return s;
}
std::string Upper(std::string s) { for (char& c : s) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c))); return s; }
SourceSpanPod MakeKrlSpan(uint32_t mod_id, uint32_t line_no, uint16_t col_no, uint8_t flags) noexcept {
    SourceSpanPod sp{}; sp.module_id = mod_id; sp.line_no = line_no; sp.col_no = col_no; sp.dialect = SourceDialect::KRL_SRC; sp.flags = flags;
    char buf[32]{}; std::snprintf(buf, sizeof(buf), "krl:L%u", line_no);
    std::memcpy(sp.node_id, buf, std::min<std::size_t>(std::strlen(buf), sizeof(sp.node_id) - 1u));
    return sp;
}
bool ParseFiniteDouble(const std::string& tok, double& out) noexcept {
    const std::string t = Trim(tok), u = Upper(t);
    if (t.empty() || u.find("NAN") != std::string::npos || u.find("INF") != std::string::npos) return false;
    errno = 0; char* end = nullptr; const double v = std::strtod(t.c_str(), &end);
    if (end == t.c_str() || *Trim(end).c_str() != '\0' || errno == ERANGE || !std::isfinite(v) || std::fabs(v) > kMaxCoordAbs) return false;
    out = v; return true;
}
bool ParsePinIndex(const std::string& expr, const char* prefix, uint16_t& out_pin) {
    const std::string u = Upper(Trim(expr)); const auto p = u.find(prefix); if (p == std::string::npos) return false;
    const auto lb = u.find('[', p), rb = u.find(']', lb == std::string::npos ? 0 : lb);
    if (lb == std::string::npos || rb == std::string::npos || rb <= lb + 1u) return false;
    double v = 0.0; if (!ParseFiniteDouble(u.substr(lb + 1u, rb - lb - 1u), v) || v < 1.0 || v > 4096.0 || std::floor(v) != v) return false;
    out_pin = static_cast<uint16_t>(v); return true;
}
struct DatTarget { TargetSpaceKind space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD; std::array<double, 11> q_rad{}; std::array<double, 6> xyz_rpy{}; bool has_ext = false; };
CompileStatus ParseAggregateFields(const std::string& brace_body, bool is_axis, DatTarget& out) {
    out = {}; out.space = is_axis ? TargetSpaceKind::JOINT_RAD : TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
    double a_deg = 0.0, b_deg = 0.0, c_deg = 0.0; bool saw_axis = false, saw_cart = false;
    std::stringstream ss(brace_body); std::string item;
    while (std::getline(ss, item, ',')) {
        item = Trim(item); if (item.empty()) continue;
        std::istringstream is(item); std::string key, val_s; const auto eq = item.find('=');
        if (eq != std::string::npos) { key = Upper(Trim(item.substr(0, eq))); val_s = Trim(item.substr(eq + 1u)); }
        else { is >> key; std::getline(is, val_s); key = Upper(Trim(key)); val_s = Trim(val_s); }
        if (key.empty() || val_s.empty()) {
            if (key == "E6POS:" || key == "POS:" || key == "FRAME:" || key == "E6AXIS:" || key == "AXIS:") continue;
            return CompileStatus::SYNTAX_ERROR;
        }
        if (key.back() == ':') {
            const auto sp = val_s.find(' '); if (sp == std::string::npos) return CompileStatus::SYNTAX_ERROR;
            key = Upper(Trim(val_s.substr(0, sp))); val_s = Trim(val_s.substr(sp + 1u));
        }
        if (key == "S" || key == "T") continue;
        double v = 0.0; if (!ParseFiniteDouble(val_s, v)) return CompileStatus::NON_FINITE_VALUE;
        if (key == "X") { out.xyz_rpy[0] = v; saw_cart = true; }
        else if (key == "Y") { out.xyz_rpy[1] = v; saw_cart = true; }
        else if (key == "Z") { out.xyz_rpy[2] = v; saw_cart = true; }
        else if (key == "A") { a_deg = v; saw_cart = true; }
        else if (key == "B") { b_deg = v; saw_cart = true; }
        else if (key == "C") { c_deg = v; saw_cart = true; }
        else if (key.size() == 2u && key[0] == 'A' && key[1] >= '1' && key[1] <= '6') { out.q_rad[static_cast<std::size_t>(key[1] - '1')] = v * kDegToRad; saw_axis = true; }
        else if (key.size() == 2u && key[0] == 'E' && key[1] >= '1' && key[1] <= '5') { out.q_rad[6u + static_cast<std::size_t>(key[1] - '1')] = v * kDegToRad; out.has_ext = true; }
        else if (key.size() == 4u && key[0] == 'E' && key[1] >= '1' && key[1] <= '5' && key.substr(2) == "_M") { out.q_rad[6u + static_cast<std::size_t>(key[1] - '1')] = v; out.has_ext = true; }
        else return CompileStatus::SYNTAX_ERROR;
    }
    if (!is_axis && saw_axis && !saw_cart) out.space = TargetSpaceKind::JOINT_RAD;
    if (out.space == TargetSpaceKind::CARTESIAN_MM_RPY_RAD) { out.xyz_rpy[3] = c_deg * kDegToRad; out.xyz_rpy[4] = b_deg * kDegToRad; out.xyz_rpy[5] = a_deg * kDegToRad; }
    return (saw_axis || saw_cart || out.has_ext) ? CompileStatus::OK : CompileStatus::SYNTAX_ERROR;
}
bool ParseWeaveName(const std::string& s, welding::WeavePattern& out) noexcept {
    const std::string u = Upper(Trim(s));
    if (u == "NONE" || u == "OFF") return (out = welding::WeavePattern::NONE, true);
    if (u == "TRIANGULAR" || u == "ZIGZAG" || u == "PENDEL") return (out = welding::WeavePattern::TRIANGULAR, true);
    if (u == "SINUSOIDAL" || u == "SINE") return (out = welding::WeavePattern::SINUSOIDAL, true);
    if (u == "LINEAR") return (out = welding::WeavePattern::LINEAR, true);
    if (u == "CIRCULAR" || u == "SPIRAL") return (out = welding::WeavePattern::CIRCULAR, true);
    if (u == "FIGURE8") return (out = welding::WeavePattern::FIGURE8, true);
    return (u == "CRESCENT") && (out = welding::WeavePattern::CRESCENT, true);
}
std::vector<std::string> SplitCallArgs(const std::string& line) {
    const auto lp = line.find('('), rp = line.rfind(')'); if (lp == std::string::npos || rp == std::string::npos || rp < lp) return {};
    std::vector<std::string> res; std::stringstream ss(line.substr(lp + 1u, rp - lp - 1u)); std::string tok;
    while (std::getline(ss, tok, ',')) {
        tok = Trim(tok);
        if (tok.size() >= 2u && ((tok.front() == '"' && tok.back() == '"') || (tok.front() == '\'' && tok.back() == '\''))) tok = tok.substr(1u, tok.size() - 2u);
        if (!tok.empty()) res.push_back(tok);
    }
    return res;
}
struct SrcRoutine { std::string name; uint32_t def_line = 0; std::vector<std::pair<uint32_t, std::string>> lines; };
}  // namespace

const char* ToString(CompileStatus s) noexcept {
    static const char* const k[] = {"OK", "EMPTY_INPUT", "SYNTAX_ERROR", "UNRESOLVED_SYMBOL", "NON_FINITE_VALUE", "UNBOUNDED_LOOP", "ILLEGAL_ISR_RESUME", "UNCLOSED_ARC_OR_BLOCK", "UNSUPPORTED_SCHEMA"};
    return static_cast<unsigned>(s) < 9u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(IrBlockKind k) noexcept {
    static const char* const n[] = {"MOTION_BURST", "FLOW_BRANCH", "IO_SYNC_BARRIER", "WELD_BARRIER", "PERCEPTION_CALL", "INTERRUPT_CONTROL"};
    return static_cast<unsigned>(k) < 6u ? n[static_cast<unsigned>(k)] : "UNKNOWN";
}
const char* ToString(MotionPrimitiveKind k) noexcept {
    static const char* const n[] = {"PTP", "PTP_REL", "LIN", "LIN_REL", "CIRC", "PTP_SPLINE", "SLIN", "ARC_SWITCH"};
    return static_cast<unsigned>(k) < 8u ? n[static_cast<unsigned>(k)] : "UNKNOWN";
}

CompileStatus CompileKrlToBurstIr(const KrlCompileInput& input, BurstProgramIr& out_ir, CompileDiagnostic* out_diag) {
    out_ir = BurstProgramIr{}; out_ir.schema_version = "burst-ir/1.0";
    out_ir.program_id = input.program_id.empty() ? "krl_main" : input.program_id;
    out_ir.module_table = {input.module_name.empty() ? "MAIN" : input.module_name};
    auto fail = [&](CompileStatus st, const char* code, const std::string& msg, uint32_t ln, uint8_t fl = 0) {
        out_ir = BurstProgramIr{};
        if (out_diag != nullptr) *out_diag = {st, code, msg, MakeKrlSpan(0u, ln, 1u, fl)};
        return st;
    };
    if (Trim(input.src_source).empty()) return fail(CompileStatus::EMPTY_INPUT, "EMPTY_SRC", "KRL .src is empty", 0u);

    std::unordered_map<std::string, DatTarget> sym_targets;
    {
        std::istringstream ds(input.dat_source); std::string raw; uint32_t dln = 0;
        while (std::getline(ds, raw)) {
            ++dln; const auto sc = raw.find(';'); const std::string ln = Trim(sc == std::string::npos ? raw : raw.substr(0, sc)), u = Upper(ln);
            if (ln.empty() || u.rfind("DEFDAT", 0) == 0 || u.rfind("ENDDAT", 0) == 0 || u.rfind("&", 0) == 0) continue;
            const auto lb = ln.find('{'), rb = ln.rfind('}'), eq = ln.find('=');
            if (lb != std::string::npos && rb != std::string::npos && eq != std::string::npos && eq < lb && lb < rb) {
                std::istringstream hs(ln.substr(0, eq)); std::vector<std::string> w; std::string t; while (hs >> t) w.push_back(Upper(t));
                if (w.size() < 2u) return fail(CompileStatus::SYNTAX_ERROR, "BAD_DAT_DECL", "Malformed .dat declaration", dln);
                DatTarget dt{}; const auto st = ParseAggregateFields(ln.substr(lb + 1u, rb - lb - 1u), w[w.size() - 2u].find("AXIS") != std::string::npos, dt);
                if (st != CompileStatus::OK) return fail(st, ToString(st), "Invalid .dat aggregate literal", dln);
                sym_targets[w.back()] = dt; sym_targets["X" + w.back()] = dt;
            }
        }
    }

    std::vector<SrcRoutine> routines;
    {
        std::istringstream ss(input.src_source); std::string raw; uint32_t sln = 0; int active = -1;
        while (std::getline(ss, raw)) {
            ++sln; const std::string trimmed = Trim(raw); if (trimmed.empty() || trimmed[0] == '&') continue;
            const std::string no_cmt = Trim(trimmed.substr(0, trimmed.find(';'))), u = Upper(no_cmt);
            if (u.rfind("DEF ", 0) == 0 || u.rfind("GLOBAL DEF ", 0) == 0) {
                if (active >= 0) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "NESTED_DEF", "Unclosed DEF before new DEF", sln);
                const auto p0 = u.find("DEF ") + 4u, lp = no_cmt.find('(', p0);
                const std::string rname = Upper(Trim(lp == std::string::npos ? no_cmt.substr(p0) : no_cmt.substr(p0, lp - p0)));
                if (rname.empty()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_DEF", "Missing routine name", sln);
                routines.push_back({rname, sln, {}}); active = static_cast<int>(routines.size() - 1u); continue;
            }
            if (u == "END") { if (active < 0) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_END", "END without DEF", sln); active = -1; continue; }
            if (no_cmt.empty()) continue;
            if (active < 0) { routines.push_back({"MAIN", sln, {}}); active = 0; }
            routines[static_cast<std::size_t>(active)].lines.emplace_back(sln, trimmed);
        }
        if (active >= 0) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_DEF", "Missing END for DEF", sln);
    }
    if (routines.empty()) return fail(CompileStatus::EMPTY_INPUT, "NO_ROUTINE", "No executable statements", 0u);

    std::unordered_set<std::string> isr_names;
    for (const auto& rt : routines) for (const auto& [ln, raw] : rt.lines) {
        const std::string u = Upper(Trim(raw.substr(0, raw.find(';'))));
        if (u.rfind("INTERRUPT DECL ", 0) == 0) {
            const auto dpos = u.find(" DO "); if (dpos == std::string::npos) return fail(CompileStatus::SYNTAX_ERROR, "BAD_INT_DECL", "Missing DO in INTERRUPT DECL", ln);
            std::string sub = Trim(u.substr(dpos + 4u)); const auto lp = sub.find('('); if (lp != std::string::npos) sub = Trim(sub.substr(0, lp));
            if (sub.empty()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_ISR_NAME", "Empty ISR target", ln);
            isr_names.insert(sub);
        }
    }

    auto compile_routine = [&](const SrcRoutine& rt, bool is_isr, std::vector<IrBlock>& dst) -> CompileStatus {
        std::vector<MotionSegmentIr> burst; std::vector<TriggerActionIr> pending_trig;
        bool inside_seam = false, in_spline = false, weave_on = false;
        detail::KrlModalState modal{};
        welding::WeaveConfig active_weave{};
        enum class FlowKind : uint8_t { IF = 0, WHILE = 1, SWITCH = 2 };
        struct FlowFrame { FlowKind kind = FlowKind::IF; uint32_t else_jmp_idx = UINT32_MAX, line = 0; detail::SwitchCompileState sw{}; };
        std::vector<FlowFrame> flow_stack;
        auto reset_branch = [&](const detail::SwitchCompileState& s) noexcept { inside_seam = s.entry_seam; weave_on = s.entry_wv; active_weave = s.entry_wcfg; modal = s.entry_modal; };
        auto check_boundary = [&](bool closing, uint32_t ln, uint8_t fl) -> CompileStatus {
            if (closing && in_spline) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_SPLINE", "Missing ENDSPLINE inside control-flow", ln, fl);
            if (!pending_trig.empty()) return fail(CompileStatus::SYNTAX_ERROR, "DANGLING_TRIGGER", "Pending TRIGGER across control-flow boundary", ln, fl);
            if (!closing && flow_stack.size() >= detail::kMaxFlowNestingDepth) return fail(CompileStatus::SYNTAX_ERROR, "MAX_NESTING_DEPTH", "Flow nesting exceeds 32", ln, fl);
            return CompileStatus::OK;
        };
        auto push_flow = [&](FlowKind fk, BranchOpKind op, uint32_t ln, uint8_t fl, IrBlock b) {
            const auto bi = static_cast<uint32_t>(dst.size()); b.kind = IrBlockKind::FLOW_BRANCH; b.span = b.branch.span = MakeKrlSpan(0u, ln, 1u, fl); b.branch.op = op;
            if (op != BranchOpKind::SWITCH_DISPATCH) b.branch.target_block = bi + 1u;
            flow_stack.push_back({fk, UINT32_MAX, ln, {bi, inside_seam, weave_on, active_weave, modal}}); dst.push_back(std::move(b));
        };
        auto flush_burst = [&]() {
            if (!burst.empty()) { IrBlock b{}; b.kind = IrBlockKind::MOTION_BURST; b.span = burst.front().span; b.motion_segments = std::move(burst); burst.clear(); dst.push_back(std::move(b)); }
        };
        auto resolve_target = [&](const std::string& expr, bool force_axis, DatTarget& out_t) -> CompileStatus {
            const std::string te = Trim(expr); const auto lb = te.find('{'), rb = te.rfind('}');
            if (lb != std::string::npos && rb != std::string::npos && rb > lb) return ParseAggregateFields(te.substr(lb + 1u, rb - lb - 1u), force_axis, out_t);
            const auto it = sym_targets.find(Upper(te)); return (it == sym_targets.end()) ? CompileStatus::UNRESOLVED_SYMBOL : (out_t = it->second, CompileStatus::OK);
        };
        auto parse_cond = [&](const std::string& cexpr, FlowConditionIr& oc) -> bool {
            std::string cu = Upper(Trim(cexpr)); oc = {};
            if (cu == "TRUE" || cu == "FALSE") { oc.const_val = (cu == "TRUE"); return true; }
            bool inv = false; if (cu.rfind("NOT ", 0) == 0) { inv = true; cu = Trim(cu.substr(4u)); }
            uint16_t pin = 1;
            if (ParsePinIndex(cu, "$IN", pin)) {
                oc.use_digital_in = true; oc.in_pin = pin;
                oc.expected_val = (cu.find("==FALSE") != std::string::npos || cu.find("== FALSE") != std::string::npos) ? inv : !inv;
                return true;
            }
            const auto lt = cu.find('<'), eq = cu.find("==");
            if (lt == std::string::npos && eq == std::string::npos) return false;
            const bool is_lt = (lt != std::string::npos);
            const auto p = is_lt ? lt : eq; oc.symbol = Trim(cu.substr(0, p)); double rv = 0.0;
            if (oc.symbol.empty() || !ParseFiniteDouble(cu.substr(p + (is_lt ? 1u : 2u)), rv)) return false;
            oc.rhs_int = static_cast<int64_t>(rv); oc.less_than = is_lt; oc.expected_val = !inv; return true;
        };

        for (const auto& [ln, raw_full] : rt.lines) {
            const auto cmt_pos = raw_full.find(';');
            const std::string cmt = (cmt_pos == std::string::npos) ? "" : Upper(raw_full.substr(cmt_pos + 1u));
            const std::string stmt = Trim(cmt_pos == std::string::npos ? raw_full : raw_full.substr(0, cmt_pos));
            if (stmt.empty()) continue;
            const std::string u = Upper(stmt); const uint8_t base_fl = inside_seam ? kSpanFlagInsideSeam : 0u;
            if (!flow_stack.empty() && flow_stack.back().kind == FlowKind::SWITCH && !flow_stack.back().sw.in_branch &&
                u != "CASE" && u.rfind("CASE ", 0) != 0 && u != "DEFAULT" && u != "ENDSWITCH")
                return fail(CompileStatus::SYNTAX_ERROR, "STMT_BEFORE_CASE", "Statement inside SWITCH before CASE/DEFAULT", ln, base_fl);

            if (u == "SPLINE" || u == "PTP_SPLINE") { in_spline = true; continue; }
            if (u == "ENDSPLINE") { if (!in_spline) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_ENDSPLINE", "ENDSPLINE without SPLINE", ln, base_fl); in_spline = false; continue; }
            if (u.rfind("$APO.CDIS", 0) == 0) {
                const auto eq = stmt.find('='); double v = 0.0; if (eq == std::string::npos || !ParseFiniteDouble(stmt.substr(eq + 1u), v) || v < 0.0) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_CDIS", "Invalid $APO.CDIS", ln, base_fl);
                modal.cdis_mm = v; continue;
            }
            if (u.rfind("$VEL.CP", 0) == 0) {
                const auto eq = stmt.find('='); double v = 0.0; if (eq == std::string::npos || !ParseFiniteDouble(stmt.substr(eq + 1u), v) || v <= 0.0) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_VEL_CP", "Invalid $VEL.CP", ln, base_fl);
                modal.speed_mm_s = v * 1000.0; continue;
            }
            if (u.rfind("$EX_AX_IGNORE", 0) == 0) {
                const auto eq = stmt.find('='); double v = 0.0; if (eq == std::string::npos || !ParseFiniteDouble(stmt.substr(eq + 1u), v) || v < 0.0 || v > 255.0) return fail(CompileStatus::SYNTAX_ERROR, "BAD_EX_IGNORE", "Invalid $EX_AX_IGNORE", ln, base_fl);
                modal.ex_ignore = static_cast<uint8_t>(v); continue;
            }
            if (u.rfind("$RTCP", 0) == 0) { modal.use_rtcp = (u.find("TRUE") != std::string::npos); continue; }
            if (u.rfind("WEAVESTART", 0) == 0 || u.rfind("WEAVE_ON", 0) == 0) {
                const auto args = SplitCallArgs(stmt); welding::WeavePattern pat = welding::WeavePattern::TRIANGULAR; double amp = 1.5, wl = 8.0;
                if (args.empty() || !ParseWeaveName(args[0], pat) || (args.size() > 1u && !ParseFiniteDouble(args[1], amp)) || (args.size() > 2u && !ParseFiniteDouble(args[2], wl)) || amp < 0.0 || wl <= 0.0)
                    return fail(CompileStatus::SYNTAX_ERROR, "BAD_WEAVE", "Invalid WeaveStart arguments", ln, base_fl);
                weave_on = (pat != welding::WeavePattern::NONE && amp > 0.0); active_weave.pattern = pat; active_weave.amplitude_mm = amp; active_weave.wavelength_mm = wl; continue;
            }
            if (u.rfind("WEAVEEND", 0) == 0 || u.rfind("WEAVE_OFF", 0) == 0) { weave_on = false; active_weave = {}; continue; }
            if (u.rfind("TRIGGER WHEN ", 0) == 0) {
                uint16_t pin = 1; if (!ParsePinIndex(u, "$OUT", pin)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_TRIGGER", "Invalid TRIGGER $OUT[n]", ln, base_fl);
                double pmm = 0.0; const auto pp = u.find("PATH=");
                if (pp != std::string::npos && !ParseFiniteDouble(u.substr(pp + 5u, u.find(' ', pp + 5u) - (pp + 5u)), pmm)) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_TRIG_PATH", "Invalid TRIGGER PATH", ln, base_fl);
                const bool val = (u.find("=TRUE") != std::string::npos || u.find("= TRUE") != std::string::npos);
                const bool at_end = (u.find("DISTANCE=1") != std::string::npos || u.find("DISTANCE = 1") != std::string::npos);
                TriggerActionIr tr{pmm, pin, val, at_end, MakeKrlSpan(0u, ln, 1u, base_fl)};
                if (!burst.empty() && at_end) burst.back().triggers.push_back(tr); else pending_trig.push_back(tr);
                continue;
            }
            if (u.rfind("ARCSWITCH", 0) == 0) {
                const auto args = SplitCallArgs(stmt); if (args.empty()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_ARCSWITCH", "ArcSwitch requires recipe_id", ln, base_fl);
                MotionSegmentIr seg{}; seg.kind = MotionPrimitiveKind::ARC_SWITCH; seg.recipe_id = args[0]; seg.span = MakeKrlSpan(0u, ln, 1u, base_fl | kSpanFlagInsideSeam);
                burst.push_back(std::move(seg)); continue;
            }
            const bool is_ptp_rel = (u.rfind("PTP_REL ", 0) == 0), is_lin_rel = (u.rfind("LIN_REL ", 0) == 0);
            const bool is_ptp = !is_ptp_rel && (u.rfind("PTP ", 0) == 0), is_lin = !is_lin_rel && (u.rfind("LIN ", 0) == 0);
            const bool is_circ = (u.rfind("CIRC ", 0) == 0), is_spl = (u.rfind("SPL ", 0) == 0 || u.rfind("PTP_SPLINE ", 0) == 0), is_slin = (u.rfind("SLIN ", 0) == 0);
            if (is_ptp || is_ptp_rel || is_lin || is_lin_rel || is_circ || is_spl || is_slin) {
                MotionSegmentIr seg{};
                seg.kind = is_ptp_rel ? MotionPrimitiveKind::PTP_REL : (is_lin_rel ? MotionPrimitiveKind::LIN_REL : (is_ptp ? (in_spline ? MotionPrimitiveKind::PTP_SPLINE : MotionPrimitiveKind::PTP) :
                           (is_lin ? (in_spline ? MotionPrimitiveKind::SLIN : MotionPrimitiveKind::LIN) : (is_circ ? MotionPrimitiveKind::CIRC : (is_spl ? MotionPrimitiveKind::PTP_SPLINE : MotionPrimitiveKind::SLIN)))));
                const uint8_t mfl = base_fl | ((is_ptp_rel || is_lin_rel) ? kSpanFlagRelativeMotion : 0u);
                seg.span = MakeKrlSpan(0u, ln, 1u, mfl);
                std::string body = Trim(stmt.substr(stmt.find(' ') + 1u));
                const std::string ub = Upper(body);
                bool has_cdis = false;
                for (const char* suf : {" C_DIS", " C_PTP", " C_VEL", " C_ORI"}) {
                    const auto pos = ub.rfind(suf);
                    if (pos != std::string::npos && pos + std::strlen(suf) == ub.size()) { has_cdis = true; body = Trim(body.substr(0, pos)); break; }
                }
                seg.c_dis_mm = has_cdis ? std::max(1.0, modal.cdis_mm) : 0.0; seg.speed_mm_s = modal.speed_mm_s; seg.vel_scale = modal.vel_scale;
                seg.ex_ax_ignore_mask = modal.ex_ignore; seg.use_rtcp = modal.use_rtcp; seg.has_weave = weave_on; if (weave_on) seg.weave = active_weave;
                seg.triggers = std::move(pending_trig); pending_trig.clear();
                if (is_circ) {
                    int depth = 0; std::size_t sc = std::string::npos;
                    for (std::size_t i = 0; i < body.size(); ++i) { if (body[i] == '{') ++depth; else if (body[i] == '}') --depth; else if (body[i] == ',' && depth == 0) { sc = i; break; } }
                    if (sc == std::string::npos) return fail(CompileStatus::SYNTAX_ERROR, "BAD_CIRC", "CIRC requires aux, target", ln, mfl);
                    DatTarget aux_t{}, end_t{};
                    if (const auto s1 = resolve_target(body.substr(0, sc), false, aux_t); s1 != CompileStatus::OK) return fail(s1, ToString(s1), "CIRC aux error", ln, mfl);
                    if (const auto s2 = resolve_target(body.substr(sc + 1u), false, end_t); s2 != CompileStatus::OK) return fail(s2, ToString(s2), "CIRC end error", ln, mfl);
                    seg.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD; seg.aux_xyz_rpy_mm_rad = aux_t.xyz_rpy; seg.target_xyz_rpy_mm_rad = end_t.xyz_rpy; seg.target_q_rad = end_t.q_rad; seg.has_ext_axes = end_t.has_ext;
                } else {
                    DatTarget tgt{}; if (const auto st = resolve_target(body, false, tgt); st != CompileStatus::OK) return fail(st, ToString(st), "Target error", ln, mfl);
                    seg.space = tgt.space; seg.target_q_rad = tgt.q_rad; seg.target_xyz_rpy_mm_rad = tgt.xyz_rpy; seg.has_ext_axes = tgt.has_ext;
                }
                burst.push_back(std::move(seg)); continue;
            }

            flush_burst();
            if (u.rfind("ARCSTART", 0) == 0 || u.rfind("WELD_ARC_START", 0) == 0) {
                if (inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "DOUBLE_ARCSTART", "ArcStart while seam active", ln, base_fl);
                const auto args = SplitCallArgs(stmt); IrBlock b{}; b.kind = IrBlockKind::WELD_BARRIER;
                b.span = b.weld.span = MakeKrlSpan(0u, ln, 1u, kSpanFlagInsideSeam); b.weld.op = WeldBarrierOpKind::ARC_START;
                b.weld.recipe_id = args.empty() ? "mig_steel_default" : args[0];
                if (args.size() >= 4u) {
                    if (!ParseFiniteDouble(args[1], b.weld.inline_recipe.wire_feed_mm_min) || !ParseFiniteDouble(args[2], b.weld.inline_recipe.voltage_v) || !ParseFiniteDouble(args[3], b.weld.inline_recipe.current_a))
                        return fail(CompileStatus::NON_FINITE_VALUE, "BAD_RECIPE", "Non-finite inline ArcStart recipe", ln, kSpanFlagInsideSeam);
                    b.weld.inline_recipe.recipe_id = b.weld.recipe_id; b.weld.inline_recipe.travel_speed_mm_s = modal.speed_mm_s; b.weld.has_inline_recipe = true;
                }
                inside_seam = true; dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("ARCEND", 0) == 0 || u.rfind("WELD_ARC_STOP", 0) == 0) {
                if (!inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "STRAY_ARCEND", "ArcEnd without ArcStart", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::WELD_BARRIER; b.span = b.weld.span = MakeKrlSpan(0u, ln, 1u, kSpanFlagInsideSeam);
                b.weld.op = WeldBarrierOpKind::ARC_END; inside_seam = false; weave_on = false; dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("WAIT SEC ", 0) == 0) {
                double ws = 0.0; if (!ParseFiniteDouble(stmt.substr(9u), ws) || ws < 0.0) return fail(CompileStatus::NON_FINITE_VALUE, "BAD_WAIT_SEC", "Invalid WAIT SEC", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::IO_SYNC_BARRIER; b.span = b.io_sync.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.io_sync.op = IoSyncOpKind::WAIT_SEC; b.io_sync.wait_sec = ws; dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("WAIT FOR ", 0) == 0) {
                uint16_t pin = 1; if (!ParsePinIndex(u.substr(9u), "$IN", pin)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_WAIT_FOR", "Invalid WAIT FOR $IN[n]", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::IO_SYNC_BARRIER; b.span = b.io_sync.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.io_sync.op = IoSyncOpKind::WAIT_FOR_IN; b.io_sync.pin = pin;
                b.io_sync.val = (u.find("NOT ") == std::string::npos && u.find("==FALSE") == std::string::npos && u.find("== FALSE") == std::string::npos);
                dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("$OUT[", 0) == 0) {
                uint16_t pin = 1; if (!ParsePinIndex(u, "$OUT", pin) || (u.find("TRUE") == std::string::npos && u.find("FALSE") == std::string::npos))
                    return fail(CompileStatus::SYNTAX_ERROR, "BAD_SET_OUT", "Invalid $OUT[n] assignment", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::IO_SYNC_BARRIER; b.span = b.io_sync.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.io_sync.op = IoSyncOpKind::SET_OUT; b.io_sync.pin = pin; b.io_sync.val = (u.find("TRUE") != std::string::npos); dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("PERCEPTION_CALL", 0) == 0) {
                const auto args = SplitCallArgs(stmt); if (args.empty()) return fail(CompileStatus::SYNTAX_ERROR, "BAD_PERCEPTION", "Empty PERCEPTION_CALL", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::PERCEPTION_CALL; b.span = b.perception.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                const std::string kind = Upper(args[0]);
                if (kind == "LOCATE_6D") b.perception.op = PerceptionOpKind::LOCATE_6D;
                else if (kind == "ANALYZE_GROOVE") b.perception.op = PerceptionOpKind::ANALYZE_GROOVE;
                else if (kind == "INSPECT_BEAD") b.perception.op = PerceptionOpKind::INSPECT_BEAD;
                else return fail(CompileStatus::SYNTAX_ERROR, "BAD_PERC_OP", "Unknown PERCEPTION_CALL op", ln, base_fl);
                if (args.size() > 1u) b.perception.target_id = args[1];
                if (args.size() > 2u) b.perception.frame_id = args[2];
                dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("IF ", 0) == 0) {
                if (const auto st = check_boundary(false, ln, base_fl); st != CompileStatus::OK) return st;
                const auto tp = u.rfind(" THEN"); if (tp == std::string::npos) return fail(CompileStatus::SYNTAX_ERROR, "BAD_IF", "Missing THEN in IF", ln, base_fl);
                IrBlock b{}; if (!parse_cond(stmt.substr(3u, tp - 3u), b.branch.cond)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_IF_COND", "Invalid IF condition", ln, base_fl);
                push_flow(FlowKind::IF, BranchOpKind::IF_GOTO, ln, base_fl, std::move(b)); continue;
            }
            if (u == "ELSE") {
                if (flow_stack.empty() || flow_stack.back().kind != FlowKind::IF || flow_stack.back().else_jmp_idx != UINT32_MAX) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_ELSE", "Invalid ELSE", ln, base_fl);
                if (const auto st = check_boundary(true, ln, base_fl); st != CompileStatus::OK) return st;
                auto& fr = flow_stack.back(); (void)detail::RecordSwitchBranchExit(fr.sw, inside_seam, weave_on, active_weave); reset_branch(fr.sw);
                fr.else_jmp_idx = static_cast<uint32_t>(dst.size()); detail::EmitSwitchEndJump(fr.sw, dst, MakeKrlSpan(0u, ln, 1u, base_fl));
                dst[fr.sw.branch_idx].branch.false_block = static_cast<uint32_t>(dst.size()); continue;
            }
            if (u == "ENDIF") {
                if (flow_stack.empty() || flow_stack.back().kind != FlowKind::IF) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_ENDIF", "ENDIF without IF", ln, base_fl);
                if (const auto st = check_boundary(true, ln, base_fl); st != CompileStatus::OK) return st;
                auto fr = std::move(flow_stack.back()); flow_stack.pop_back(); fr.sw.seen_default = (fr.else_jmp_idx != UINT32_MAX);
                if (const auto be = detail::RecordSwitchBranchExit(fr.sw, inside_seam, weave_on, active_weave); be != detail::SwitchBalanceError::OK) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(be, 0u), "IF branches diverge", ln, base_fl);
                if (const auto fe = detail::FinalizeSwitchBranches(fr.sw, dst, inside_seam, weave_on, active_weave); fe != detail::SwitchBalanceError::OK) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(fe, 0u), "IF without ELSE alters seam/weave", ln, base_fl);
                modal = fr.sw.entry_modal; continue;
            }
            if (u.rfind("WHILE ", 0) == 0) {
                if (const auto st = check_boundary(false, ln, base_fl); st != CompileStatus::OK) return st;
                uint32_t max_it = input.default_max_loop_iterations; const auto mp = cmt.find("MAX_ITER=");
                if (mp != std::string::npos) { double mv = 0.0; max_it = (!ParseFiniteDouble(cmt.substr(mp + 9u), mv) || mv < 1.0) ? 0u : static_cast<uint32_t>(mv); }
                if (max_it == 0u || max_it > kMaxBoundedLoopIter) return fail(CompileStatus::UNBOUNDED_LOOP, "UNBOUNDED_WHILE", "WHILE requires bounded @MAX_ITER", ln, base_fl);
                IrBlock b{}; b.branch.max_loop_iterations = max_it; if (!parse_cond(stmt.substr(6u), b.branch.cond)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_WHILE_COND", "Invalid WHILE condition", ln, base_fl);
                push_flow(FlowKind::WHILE, BranchOpKind::WHILE_HEAD, ln, base_fl, std::move(b)); continue;
            }
            if (u == "ENDWHILE") {
                if (flow_stack.empty() || flow_stack.back().kind != FlowKind::WHILE) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_ENDWHILE", "ENDWHILE without WHILE", ln, base_fl);
                if (const auto st = check_boundary(true, ln, base_fl); st != CompileStatus::OK) return st;
                auto fr = std::move(flow_stack.back()); flow_stack.pop_back();
                IrBlock jb{}; jb.kind = IrBlockKind::FLOW_BRANCH; jb.span = jb.branch.span = MakeKrlSpan(0u, ln, 1u, base_fl); jb.branch.op = BranchOpKind::JUMP; jb.branch.target_block = fr.sw.branch_idx; dst.push_back(std::move(jb));
                (void)detail::RecordSwitchBranchExit(fr.sw, inside_seam, weave_on, active_weave);
                if (const auto fe = detail::FinalizeSwitchBranches(fr.sw, dst, inside_seam, weave_on, active_weave); fe != detail::SwitchBalanceError::OK) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, detail::BalanceErrorCode(fe, 1u), "WHILE alters seam/weave", ln, base_fl);
                modal = fr.sw.entry_modal; continue;
            }
            if (u == "SWITCH" || u.rfind("SWITCH ", 0) == 0) {
                if (const auto st = check_boundary(false, ln, base_fl); st != CompileStatus::OK) return st;
                const std::string sym = (stmt.size() > 6u) ? Upper(Trim(stmt.substr(6u))) : std::string{};
                if (!detail::IsValidSwitchSymbol(sym)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_SWITCH", "Invalid SWITCH symbol", ln, base_fl);
                IrBlock b{}; b.branch.switch_symbol = sym; push_flow(FlowKind::SWITCH, BranchOpKind::SWITCH_DISPATCH, ln, base_fl, std::move(b)); continue;
            }
            if (u == "CASE" || u.rfind("CASE ", 0) == 0 || u == "DEFAULT" || u == "ENDSWITCH") {
                if (flow_stack.empty() || flow_stack.back().kind != FlowKind::SWITCH) return fail(CompileStatus::SYNTAX_ERROR, "STRAY_SWITCH_CLAUSE", "CASE/DEFAULT/ENDSWITCH outside SWITCH", ln, base_fl);
                if (const auto st = check_boundary(true, ln, base_fl); st != CompileStatus::OK) return st;
                const bool is_end = (u == "ENDSWITCH"), is_def = (u == "DEFAULT");
                const std::string rest = (!is_end && !is_def && stmt.size() > 4u) ? Trim(stmt.substr(4u)) : std::string{};
                if (const auto err = detail::ApplyKrlSwitchClause(flow_stack.back().sw, is_end, is_def, rest, MakeKrlSpan(0u, ln, 1u, base_fl), dst, inside_seam, weave_on, active_weave, modal); err.status != CompileStatus::OK)
                    return fail(err.status, err.code, err.msg, ln, base_fl);
                if (is_end) flow_stack.pop_back();
                continue;
            }
            if (u.rfind("INTERRUPT DECL ", 0) == 0) {
                double prio = 0.0; uint16_t pin = 1; const auto wp = u.find(" WHEN "), dp = u.find(" DO ");
                if (wp == std::string::npos || dp == std::string::npos || !ParseFiniteDouble(u.substr(15u, wp - 15u), prio) || prio < 1.0 || prio > 128.0 || !ParsePinIndex(u.substr(wp, dp - wp), "$IN", pin))
                    return fail(CompileStatus::SYNTAX_ERROR, "BAD_INT_DECL", "Malformed INTERRUPT DECL", ln, base_fl);
                std::string sub = Trim(u.substr(dp + 4u)); const auto lp = sub.find('('); if (lp != std::string::npos) sub = Trim(sub.substr(0, lp));
                bool found_sub = false; for (const auto& r2 : routines) if (r2.name == sub) found_sub = true;
                if (!found_sub) return fail(CompileStatus::UNRESOLVED_SYMBOL, "MISSING_ISR_SUB", "ISR subroutine not defined: " + sub, ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::INTERRUPT_CONTROL; b.span = b.interrupt.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.interrupt.op = InterruptOpKind::DECL; b.interrupt.priority = static_cast<uint8_t>(prio); b.interrupt.in_pin = pin;
                b.interrupt.edge_val = (u.substr(wp, dp - wp).find("FALSE") == std::string::npos); b.interrupt.isr_subroutine = sub;
                dst.push_back(std::move(b)); continue;
            }
            if (u.rfind("INTERRUPT ON", 0) == 0 || u.rfind("INTERRUPT OFF", 0) == 0) {
                const bool is_on = (u.rfind("INTERRUPT ON", 0) == 0); const std::string rest = Trim(u.substr(is_on ? 12u : 13u)); double prio = 1.0;
                if (!rest.empty() && (!ParseFiniteDouble(rest, prio) || prio < 1.0 || prio > 128.0)) return fail(CompileStatus::SYNTAX_ERROR, "BAD_INT_PRIO", "Invalid INTERRUPT priority", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::INTERRUPT_CONTROL; b.span = b.interrupt.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.interrupt.op = is_on ? InterruptOpKind::ON : InterruptOpKind::OFF; b.interrupt.priority = static_cast<uint8_t>(prio);
                dst.push_back(std::move(b)); continue;
            }
            if (u == "BRAKE" || u == "BRAKE F" || u == "RESUME") {
                if (!is_isr) return fail(CompileStatus::ILLEGAL_ISR_RESUME, "ISR_ONLY_KRL", "BRAKE/RESUME forbidden outside ISR", ln, base_fl);
                IrBlock b{}; b.kind = IrBlockKind::INTERRUPT_CONTROL; b.span = b.interrupt.span = MakeKrlSpan(0u, ln, 1u, base_fl);
                b.interrupt.op = (u == "RESUME") ? InterruptOpKind::KRL_ISR_RESUME : ((u == "BRAKE F") ? InterruptOpKind::BRAKE_F : InterruptOpKind::BRAKE);
                dst.push_back(std::move(b)); continue;
            }
            return fail(CompileStatus::SYNTAX_ERROR, "UNKNOWN_KRL_STMT", "Unsupported KRL statement: " + stmt, ln, base_fl);
        }
        flush_burst();
        if (in_spline) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_SPLINE", "Missing ENDSPLINE", rt.def_line);
        if (!flow_stack.empty()) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_FLOW", "Missing ENDIF/ENDWHILE/ENDSWITCH", flow_stack.back().line);
        if (inside_seam) return fail(CompileStatus::UNCLOSED_ARC_OR_BLOCK, "UNCLOSED_SEAM", "Missing ArcEnd before END", rt.def_line);
        return CompileStatus::OK;
    };

    if (const auto st = compile_routine(routines.front(), false, out_ir.blocks); st != CompileStatus::OK) return st;
    for (std::size_t i = 1u; i < routines.size(); ++i) {
        const bool is_isr = (isr_names.count(routines[i].name) > 0u);
        IsrSubroutineIr sub{routines[i].name, 0u, MakeKrlSpan(0u, routines[i].def_line, 1u, 0u), {}};
        if (const auto st = compile_routine(routines[i], is_isr, sub.blocks); st != CompileStatus::OK) return st;
        if (is_isr) out_ir.isr_subroutines.push_back(std::move(sub));
    }
    if (out_diag != nullptr) *out_diag = {CompileStatus::OK, "OK", "", {}};
    return CompileStatus::OK;
}
}  // namespace robotcontroller::exec
