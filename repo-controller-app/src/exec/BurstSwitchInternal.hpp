// Internal helper shared by KRL and SkillFlow compilers for SWITCH/IF/WHILE balance & lowering (B21-DEBT01-U2).
#pragma once
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_set>
#include <vector>

namespace robotcontroller::exec::detail {
inline constexpr std::size_t kMaxSwitchCases = 128u;
inline constexpr std::size_t kMaxSwitchCaseValues = 64u;
inline constexpr std::size_t kMaxFlowNestingDepth = 32u;

inline bool SameWeaveConfig(const welding::WeaveConfig& a, const welding::WeaveConfig& b) noexcept {
    return a.pattern == b.pattern &&
           std::fabs(a.amplitude_mm - b.amplitude_mm) <= 1.0e-9 &&
           std::fabs(a.wavelength_mm - b.wavelength_mm) <= 1.0e-9 &&
           std::fabs(a.figure8_ratio - b.figure8_ratio) <= 1.0e-9;
}

inline bool IsValidSwitchSymbol(const std::string& sym) noexcept {
    if (sym.empty() || sym.size() > 64u) return false;
    const unsigned char c0 = static_cast<unsigned char>(sym[0]);
    if (!(std::isalpha(c0) || c0 == '_' || c0 == '$')) return false;
    for (unsigned char c : sym) if (!(std::isalnum(c) || c == '_' || c == '$')) return false;
    return true;
}

inline bool ParseExactInt64(const std::string& raw, int64_t& out) noexcept {
    std::size_t s = 0u, e = raw.size();
    while (s < e && std::isspace(static_cast<unsigned char>(raw[s]))) ++s;
    while (e > s && std::isspace(static_cast<unsigned char>(raw[e - 1u]))) --e;
    if (s == e) return false;
    if (raw[s] == '+') { ++s; if (s == e || raw[s] == '+' || raw[s] == '-') return false; }
    int64_t val = 0;
    const char* const beg = raw.data() + s;
    const char* const end = raw.data() + e;
    const auto [ptr, ec] = std::from_chars(beg, end, val);
    if (ec != std::errc{} || ptr != end) return false;
    out = val;
    return true;
}

struct KrlModalState {
    double cdis_mm = 8.0, speed_mm_s = 100.0, vel_scale = 0.25;
    uint8_t ex_ignore = 0u;
    bool use_rtcp = false;
};

struct SwitchCompileState {
    uint32_t branch_idx = 0u;
    bool entry_seam = false, entry_wv = false;
    welding::WeaveConfig entry_wcfg{};
    KrlModalState entry_modal{};
    bool has_branch_exit = false, exit_seam = false, exit_wv = false;
    welding::WeaveConfig exit_wcfg{};
    bool in_branch = false, seen_default = false;
    std::size_t case_count = 0u;
    std::unordered_set<int64_t> seen_vals;
    std::vector<uint32_t> end_jmps;
};

enum class SwitchBalanceError : uint8_t { OK = 0, SEAM_MISMATCH = 1, WEAVE_MISMATCH = 2 };

inline SwitchBalanceError RecordSwitchBranchExit(SwitchCompileState& sw, bool seam, bool wv, const welding::WeaveConfig& wcfg) noexcept {
    if (!sw.has_branch_exit) {
        sw.has_branch_exit = true; sw.exit_seam = seam; sw.exit_wv = wv; sw.exit_wcfg = wcfg;
        return SwitchBalanceError::OK;
    }
    if (seam != sw.exit_seam) return SwitchBalanceError::SEAM_MISMATCH;
    if (wv != sw.exit_wv || (wv && !SameWeaveConfig(wcfg, sw.exit_wcfg))) return SwitchBalanceError::WEAVE_MISMATCH;
    return SwitchBalanceError::OK;
}

inline SwitchBalanceError FinalizeSwitchBranches(SwitchCompileState& sw, std::vector<IrBlock>& dst,
                                                 bool& io_seam, bool& io_wv, welding::WeaveConfig& io_wcfg) noexcept {
    if (!sw.seen_default) {
        if (sw.exit_seam != sw.entry_seam) return SwitchBalanceError::SEAM_MISMATCH;
        if (sw.exit_wv != sw.entry_wv || (sw.exit_wv && !SameWeaveConfig(sw.exit_wcfg, sw.entry_wcfg))) return SwitchBalanceError::WEAVE_MISMATCH;
        dst[sw.branch_idx].branch.false_block = static_cast<uint32_t>(dst.size());
    }
    const auto end_idx = static_cast<uint32_t>(dst.size());
    for (const uint32_t jidx : sw.end_jmps) dst[jidx].branch.target_block = end_idx;
    io_seam = sw.exit_seam; io_wv = sw.exit_wv; io_wcfg = sw.exit_wcfg;
    return SwitchBalanceError::OK;
}

inline const char* BalanceErrorCode(SwitchBalanceError err, uint8_t flow_kind = 2u) noexcept {
    const bool sm = (err == SwitchBalanceError::SEAM_MISMATCH);
    if (flow_kind == 0u) return sm ? "IF_SEAM_MISMATCH" : "IF_WEAVE_MISMATCH";
    if (flow_kind == 1u) return sm ? "WHILE_SEAM_MISMATCH" : "WHILE_WEAVE_MISMATCH";
    return sm ? "SWITCH_SEAM_MISMATCH" : "SWITCH_WEAVE_MISMATCH";
}

inline void EmitSwitchEndJump(SwitchCompileState& sw, std::vector<IrBlock>& dst, const SourceSpanPod& sp) {
    IrBlock jb{}; jb.kind = IrBlockKind::FLOW_BRANCH; jb.span = jb.branch.span = sp; jb.branch.op = BranchOpKind::JUMP;
    sw.end_jmps.push_back(static_cast<uint32_t>(dst.size())); dst.push_back(std::move(jb));
}

inline const char* ParseKrlSwitchCaseList(const std::string& rest, SwitchCompileState& sw, std::vector<IrBlock>& dst) {
    if (rest.empty() || rest.back() == ',' || ++sw.case_count > kMaxSwitchCases) return "BAD_SWITCH_CASE";
    const auto tgt = static_cast<uint32_t>(dst.size());
    std::size_t pos = 0u, nvals = 0u;
    while (pos <= rest.size()) {
        const auto comma = rest.find(',', pos);
        const std::string tok = (comma == std::string::npos) ? rest.substr(pos) : rest.substr(pos, comma - pos);
        int64_t cv = 0;
        if (++nvals > kMaxSwitchCaseValues || !ParseExactInt64(tok, cv)) return "BAD_SWITCH_CASE";
        if (!sw.seen_vals.insert(cv).second) return "DUPLICATE_SWITCH_CASE";
        dst[sw.branch_idx].branch.switch_cases.push_back({cv, tgt});
        if (comma == std::string::npos) break;
        pos = comma + 1u;
    }
    return nullptr;
}

struct FlowClauseError {
    CompileStatus status = CompileStatus::OK;
    const char* code = nullptr;
    const char* msg = nullptr;
};

inline FlowClauseError ApplyKrlSwitchClause(
    SwitchCompileState& sw, bool is_end, bool is_def, const std::string& case_rest,
    const SourceSpanPod& sp, std::vector<IrBlock>& dst, bool& inside_seam, bool& weave_on,
    welding::WeaveConfig& active_weave, KrlModalState& modal) {
    if (sw.in_branch) {
        if (const auto be = RecordSwitchBranchExit(sw, inside_seam, weave_on, active_weave); be != SwitchBalanceError::OK)
            return {CompileStatus::UNCLOSED_ARC_OR_BLOCK, BalanceErrorCode(be), "SWITCH branches diverge"};
        if (!is_end) EmitSwitchEndJump(sw, dst, sp);
        inside_seam = sw.entry_seam; weave_on = sw.entry_wv; active_weave = sw.entry_wcfg; modal = sw.entry_modal;
    }
    if (is_end) {
        if (sw.case_count == 0u && !sw.seen_default)
            return {CompileStatus::SYNTAX_ERROR, "EMPTY_SWITCH", "SWITCH requires CASE or DEFAULT"};
        if (const auto fe = FinalizeSwitchBranches(sw, dst, inside_seam, weave_on, active_weave); fe != SwitchBalanceError::OK)
            return {CompileStatus::UNCLOSED_ARC_OR_BLOCK, BalanceErrorCode(fe), "SWITCH alters seam/weave"};
        modal = sw.entry_modal;
        return {};
    }
    if (sw.seen_default) return {CompileStatus::SYNTAX_ERROR, "BAD_SWITCH_ORDER", "CASE/DEFAULT after DEFAULT"};
    if (is_def) { sw.seen_default = true; sw.in_branch = true; dst[sw.branch_idx].branch.false_block = static_cast<uint32_t>(dst.size()); return {}; }
    if (const char* err_code = ParseKrlSwitchCaseList(case_rest, sw, dst); err_code != nullptr)
        return {CompileStatus::SYNTAX_ERROR, err_code, "Invalid CASE clause"};
    sw.in_branch = true;
    return {};
}
}  // namespace robotcontroller::exec::detail
