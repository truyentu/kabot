// Non-RT G-06 Two-Phase Atomic Stage-and-Swap 4-CAS Store, Durable Hash-Chained Receipt Journal & Tombstones (R3B-W2).
#include "robotcontroller/ipc/StageTransactionStore.hpp"
#include "robotcontroller/ipc/ControlAuthorityManager.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <vector>
namespace robotcontroller::planning {
std::string ComputeSha256Hex(const void* data, std::size_t size);
namespace detail { bool IsPathSafeNonSymlink(const std::filesystem::path& raw_p, bool expect_dir, bool allow_missing) noexcept; }
}  // namespace robotcontroller::planning
namespace robotcontroller::ipc {
namespace {
using JSt = planning::TeachingJournalStatus; using JSg = planning::TeachingJournalStage;
constexpr uint64_t kMaxU53 = 9007199254740991ULL;
constexpr std::size_t kMaxInlineJobBytes = 61440u, kMaxWeldJobBytes = 1048576u, kMaxJsonMetaBytes = 262144u, kMaxStlBytes = 16777216u, kMaxJournalBytes = 16777216u;
constexpr std::size_t kMaxPreparedCandidates = 32u, kMaxExecReceipts = 256u;
bool IsHex64(std::string_view s) noexcept { if (s.size() != 64u) return false; for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false; return true; }
bool IsAlnum(unsigned char c) noexcept { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); }
bool IsDosDev(std::string_view s) noexcept {
    const std::size_t dot = s.find('.'); const std::string_view base = (dot == std::string_view::npos) ? s : s.substr(0, dot);
    if (base.size() != 3u && base.size() != 4u) return false;
    char u[4]{}; for (std::size_t i = 0; i < base.size(); ++i) u[i] = (base[i] >= 'a' && base[i] <= 'z') ? static_cast<char>(base[i] - 32) : base[i];
    const std::string_view sv(u, base.size());
    return (sv.size() == 3u) ? (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL") : ((sv.substr(0, 3) == "COM" || sv.substr(0, 3) == "LPT") && sv[3] >= '1' && sv[3] <= '9');
}
bool IsId128(std::string_view s) noexcept { if (s.empty() || s.size() > 128u || !IsAlnum(static_cast<unsigned char>(s[0])) || IsDosDev(s)) return false; for (unsigned char c : s) if (!(IsAlnum(c) || c == '_' || c == '-')) return false; return true; }
bool IsSlug64(std::string_view s) noexcept { if (s.size() < 2u || s.size() > 64u || !((s[0] >= 'a' && s[0] <= 'z') || (s[0] >= '0' && s[0] <= '9'))) return false; for (unsigned char c : s) if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false; return true; }
bool IsBootId(std::string_view s) noexcept { return s.size() >= 8u && IsId128(s); }
bool IsUpperSnake64(std::string_view s) noexcept { if (s.empty() || s.size() > 64u || !(s[0] >= 'A' && s[0] <= 'Z')) return false; for (unsigned char c : s) if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_')) return false; return true; }
std::string SanitizeDetail(std::string_view s) {
    std::string o; o.reserve(std::min<std::size_t>(s.size(), 256u));
    for (std::size_t i = 0; i < s.size() && o.size() < 256u; ++i) { const unsigned char c = static_cast<unsigned char>(s[i]); o.push_back((c <= 0x1Fu || c == 0x7Fu) ? ' ' : static_cast<char>(c)); }
    return o;
}
bool IsSafePathStr(std::string_view s) noexcept { if (s.empty() || s.size() > 1024u) return false; for (unsigned char c : s) if (c <= 0x1Fu || c == 0x7Fu) return false; return true; }
bool HasUnsafeRelSegments(const std::filesystem::path& p) noexcept {
    for (const auto& part : p) { const auto u8 = part.u8string(); const std::string_view sv(u8.data(), u8.size()); if (sv == ".." || sv == "." || IsDosDev(sv)) return true; }
    return false;
}
bool IsSafeLocalAbsoluteRoot(std::string_view s, std::filesystem::path& out_root) noexcept {
    try {
        if (!IsSafePathStr(s) || (s.size() >= 2u && ((s[0] == '\\' && s[1] == '\\') || (s[0] == '/' && s[1] == '/')))) return false;
        for (std::size_t i = 0; i < s.size(); ++i) if (s[i] == ':' && !(i == 1u && ((s[0] >= 'A' && s[0] <= 'Z') || (s[0] >= 'a' && s[0] <= 'z')))) return false;
        out_root = std::filesystem::u8path(s); const auto rn = out_root.root_name().u8string();
        if (out_root.empty() || !out_root.is_absolute() || (rn.size() >= 2u && (rn[0] == '\\' || rn[0] == '/'))) return false;
        for (const auto& part : out_root) {
            const auto u8 = part.u8string(); const std::string_view sv(u8.data(), u8.size());
            if (sv == ".." || sv == "." || (part != out_root.root_name() && part != out_root.root_directory() && IsDosDev(sv))) return false;
        }
        for (auto cur = out_root; !cur.empty(); cur = cur.parent_path()) { if (!planning::detail::IsPathSafeNonSymlink(cur, true, false)) return false; if (cur == cur.root_path()) break; }
        return true;
    } catch (...) { return false; }
}
uint64_t SatAddNs(uint64_t base, uint64_t add) noexcept { return (base > std::numeric_limits<uint64_t>::max() - add) ? std::numeric_limits<uint64_t>::max() : (base + add); }
bool OnlyAllowedKeys(const nlohmann::json& obj, const char* const* allowed, std::size_t n) noexcept {
    if (!obj.is_object()) return false;
    for (auto it = obj.begin(); it != obj.end(); ++it) { bool ok = false; for (std::size_t i = 0; i < n; ++i) if (it.key() == allowed[i]) { ok = true; break; } if (!ok) return false; }
    return true;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) { const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true); }
std::string StrOr(const nlohmann::json& j, const char* k, const char* def = "") { const auto it = j.is_object() ? j.find(k) : j.end(); return (it != j.end() && it->is_string()) ? it->get<std::string>() : std::string(def); }
bool OptNullOrHex64(const nlohmann::json& j, const char* k, std::string& o, bool& has_val) { o.clear(); has_val = false; const auto it = j.find(k); return (it == j.end() || it->is_null()) || (it->is_string() && (o = it->get<std::string>(), has_val = true, IsHex64(o))); }
bool ReqU53(const nlohmann::json& j, const char* k, uint64_t& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) return (o = it->get<uint64_t>()) <= kMaxU53;
    const int64_t v = it->get<int64_t>(); return v >= 0 && static_cast<uint64_t>(v) <= kMaxU53 && (o = static_cast<uint64_t>(v), true);
}
bool ReqFiniteRange(const nlohmann::json& j, const char* k, double lo, double hi, bool excl_lo, double& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>(); return std::isfinite(v) && (excl_lo ? (v > lo) : (v >= lo)) && v <= hi && (o = v, true);
}
bool OptMsToNs(const nlohmann::json& j, const char* k, uint64_t def_ns, uint64_t& o) { double ms = 0.0; return (j.find(k) == j.end()) ? (o = def_ns, true) : (ReqFiniteRange(j, k, 0.0, 60000.0, false, ms) && (o = static_cast<uint64_t>(std::llround(ms * 1000000.0)), true)); }
bool ReqConstFalse(const nlohmann::json& j, const char* k) { const auto it = j.find(k); return it != j.end() && it->is_boolean() && !it->get<bool>(); }
bool HashCanonicalJson(const nlohmann::json& j, std::string& out_sha) noexcept {
    try { std::string c; return planning::CanonicalizeTeachingJsonStrict(j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), c, &out_sha) == planning::TeachingHashStatus::OK && out_sha.size() == 64u; } catch (...) { return false; }
}
std::string Sha256Str(std::string_view sv) { return planning::ComputeSha256Hex(sv.data(), sv.size()); }
std::string ExtractHex64OrSha(const std::string& p, const std::string& fb) { return IsHex64(p) ? p : ((p.size() == 71u && p.compare(0, 7, "sha256:") == 0 && IsHex64(std::string_view(p).substr(7))) ? p.substr(7) : Sha256Str(fb)); }
std::string GenId(const char* pfx, uint64_t seq) { std::string hex; return (ControlAuthorityManager::GenerateCsprngTokenHex32(hex) && hex.size() >= 24u) ? (std::string(pfx) + hex.substr(0, 24u)) : (std::string(pfx) + std::to_string(seq) + "00000000"); }
std::string MakeIdemKey(const std::string& a, const std::string& d, const std::string& r) { return std::to_string(a.size()) + ":" + a + ":" + std::to_string(d.size()) + ":" + d + ":" + r; }
bool ParseEmbeddedRecipe(const nlohmann::json& j, const robotcore::safety::SafetyConfig& sc, welding::WeldRecipe& out) {
    static constexpr const char* kK[] = {"recipe_id", "wire_feed_mm_min", "voltage_v", "current_a", "travel_speed_mm_s", "preflow_ms", "postflow_ms", "crater_fill_ms", "crater_wire_feed_mm_min", "crater_voltage_v", "ignition_timeout_ms", "arc_loss_timeout_ms", "stale_feedback_ms"};
    return OnlyAllowedKeys(j, kK, 13u) && ReqStr(j, "recipe_id", out.recipe_id) && IsId128(out.recipe_id) &&
           ReqFiniteRange(j, "wire_feed_mm_min", 0.0, 100000.0, false, out.wire_feed_mm_min) && ReqFiniteRange(j, "voltage_v", 0.0, 100.0, false, out.voltage_v) &&
           ReqFiniteRange(j, "current_a", 0.0, 1000.0, false, out.current_a) && ReqFiniteRange(j, "travel_speed_mm_s", 0.0, 5000.0, true, out.travel_speed_mm_s) &&
           OptMsToNs(j, "preflow_ms", 5000000ULL, out.preflow_ns) && OptMsToNs(j, "postflow_ms", 5000000ULL, out.postflow_ns) &&
           OptMsToNs(j, "crater_fill_ms", 0ULL, out.crater_fill_ns) && OptMsToNs(j, "ignition_timeout_ms", 50000000ULL, out.ignition_timeout_ns) &&
           OptMsToNs(j, "arc_loss_timeout_ms", 0ULL, out.arc_loss_timeout_ns) && OptMsToNs(j, "stale_feedback_ms", 15000000ULL, out.stale_feedback_ns) &&
           (!j.contains("crater_wire_feed_mm_min") || ReqFiniteRange(j, "crater_wire_feed_mm_min", 0.0, 100000.0, false, out.crater_wire_feed_mm_min)) &&
           (!j.contains("crater_voltage_v") || ReqFiniteRange(j, "crater_voltage_v", 0.0, 100.0, false, out.crater_voltage_v)) &&
           welding::ValidateWeldRecipe(out, sc) == welding::WeldStatus::OK;
}
bool ParseEmbeddedWeave(const nlohmann::json& p, double travel_mm_s, const robotcore::safety::SafetyConfig& sc, bool is_t1, welding::WeaveConfig& out, std::string& out_owner) {
    out = {}; out_owner.clear(); const auto it = p.find("embedded_weave"); if (it == p.end()) return true;
    static constexpr const char* kK[] = {"enabled", "pattern", "amplitude_mm", "wavelength_mm", "figure8_ratio", "lateral_dir_base", "dwell_left_ms", "dwell_right_ms", "weave_ownership"};
    static constexpr const char* kP[] = {"NONE", "TRIANGULAR", "SINUSOIDAL", "LINEAR", "CIRCULAR", "FIGURE8", "CRESCENT"};
    if (!OnlyAllowedKeys(*it, kK, 9u) || !it->contains("enabled") || !(*it)["enabled"].is_boolean()) return false;
    const bool en = (*it)["enabled"].get<bool>(); std::string pat; double amp = 0.0, wl = 0.0, dl = 0.0, dr = 0.0; bool p_ok = false;
    if (!ReqStr(*it, "pattern", pat) || !ReqFiniteRange(*it, "amplitude_mm", 0.0, 50.0, false, amp) || !ReqFiniteRange(*it, "wavelength_mm", 0.0, 500.0, false, wl)) return false;
    for (std::size_t i = 0; i < 7u; ++i) if (pat == kP[i]) { out.pattern = static_cast<welding::WeavePattern>(i); p_ok = true; break; }
    if (!p_ok || (it->contains("figure8_ratio") && !ReqFiniteRange(*it, "figure8_ratio", 0.0, 1.0, false, out.figure8_ratio)) ||
        (it->contains("dwell_left_ms") && !ReqFiniteRange(*it, "dwell_left_ms", 0.0, 5000.0, false, dl)) || (it->contains("dwell_right_ms") && !ReqFiniteRange(*it, "dwell_right_ms", 0.0, 5000.0, false, dr))) return false;
    out.pattern = en ? out.pattern : welding::WeavePattern::NONE; out.amplitude_mm = en ? amp : 0.0; out.wavelength_mm = en ? wl : 0.0;
    if (it->contains("lateral_dir_base") && !(*it)["lateral_dir_base"].is_null()) {
        const auto& ld = (*it)["lateral_dir_base"]; if (!ld.is_array() || ld.size() != 3u) return false;
        for (std::size_t i = 0; i < 3u; ++i) { if (!ld[i].is_number() || !std::isfinite(ld[i].get<double>()) || std::fabs(ld[i].get<double>()) > 1.000001) return false; out.lateral_dir_base[i] = ld[i].get<double>(); }
    }
    if (it->contains("weave_ownership") && (!ReqStr(*it, "weave_ownership", out_owner) || (out_owner != "none" && out_owner != "upstream_preexpanded" && out_owner != "controller_parametric"))) return false;
    return welding::ValidateWeaveConfig(out, travel_mm_s, sc, is_t1) == welding::WeldStatus::OK;
}
bool MatchOptSha(const nlohmann::json& j, const char* k, const std::string& exp_sha) { const auto it = j.find(k); return exp_sha.empty() ? (it == j.end() || it->is_null()) : (it != j.end() && it->is_string() && it->get<std::string>() == exp_sha); }
bool VerifyArtifactSetOnDisk(planning::ITeachingJournalStorageOps& ops, const std::string& root_str, const std::string& exp_aset_sha, const std::string& exp_man_sha, const std::string& exp_wire_sha,
                             const std::string& exp_fb_sha, const std::string& exp_dm_sha, const std::string& exp_stl_sha, const std::string& exp_bind_sha, const std::string& job_or_batch_id, std::string& inout_job, std::string& out_det) {
    std::filesystem::path root; if (!IsSafeLocalAbsoluteRoot(root_str, root)) return (out_det = "artifact_root_unsafe_or_missing", false);
    auto rd = [&](const std::filesystem::path& rel, std::size_t cap, std::string& raw) {
        if (rel.empty() || rel.is_absolute() || HasUnsafeRelSegments(rel)) return false;
        const auto fp = root / rel; for (auto cur = fp.parent_path(); !cur.empty() && cur != root; cur = cur.parent_path()) if (!planning::detail::IsPathSafeNonSymlink(cur, true, false)) return false;
        std::string d; return planning::detail::IsPathSafeNonSymlink(fp, false, false) && ops.ReadRegularFile(fp, cap, raw, &d) == JSt::OK;
    };
    auto strict_j = [](const std::string& raw) { std::string c, h; return planning::CanonicalizeTeachingJsonStrict(raw, c, &h) == planning::TeachingHashStatus::OK; };
    std::string aset_raw, man_raw, job_raw, calc_aset_sha;
    if (!rd("artifact_set.json", kMaxJsonMetaBytes, aset_raw) || !strict_j(aset_raw)) return (out_det = "artifact_set_missing_or_corrupt", false);
    auto aset_j = nlohmann::json::parse(aset_raw, nullptr, false); if (!aset_j.is_object()) return (out_det = "artifact_set_not_object", false);
    nlohmann::json aset_pre = aset_j; aset_pre.erase("artifact_set_sha256"); aset_pre["domain"] = "weldstudio.artifact_set/1";
    if (!HashCanonicalJson(aset_pre, calc_aset_sha) || (calc_aset_sha != exp_aset_sha && Sha256Str(aset_raw) != exp_aset_sha)) return (out_det = "artifact_set_sha256_mismatch", false);
    if (StrOr(aset_j, "execution_manifest_sha256") != exp_man_sha || StrOr(aset_j, "wire_payload_sha256") != exp_wire_sha ||
        !MatchOptSha(aset_j, "frame_binding_sha256", exp_fb_sha) || !MatchOptSha(aset_j, "display_mesh_manifest_sha256", exp_dm_sha) || !MatchOptSha(aset_j, "stl_sha256", exp_stl_sha))
        return (out_det = "artifact_set_member_digest_mismatch", false);
    if (!rd("execution_manifest.json", kMaxJsonMetaBytes, man_raw) || Sha256Str(man_raw) != exp_man_sha || !strict_j(man_raw)) return (out_det = "execution_manifest_sha256_mismatch", false);
    const auto man_j = nlohmann::json::parse(man_raw, nullptr, false); if (!man_j.is_object()) return (out_det = "execution_manifest_not_object", false);
    bool req_cad = false;
    if (man_j.contains("workpiece_provenance") && man_j["workpiece_provenance"].is_object()) {
        const auto& wp = man_j["workpiece_provenance"]; const std::string sk = StrOr(wp, "source_kind");
        req_cad = (sk == "CAD_BREP" || sk == "CadBrep") || (wp.contains("stl_sha256") && wp["stl_sha256"].is_string());
    }
    if (req_cad && (exp_dm_sha.empty() || exp_stl_sha.empty())) return (out_det = "cad_manifest_missing_display_mesh", false);
    if (!rd(std::filesystem::path("jobs") / (job_or_batch_id + ".json"), kMaxWeldJobBytes, job_raw) || Sha256Str(job_raw) != exp_wire_sha) return (out_det = "staged_job_file_sha256_mismatch", false);
    if (!inout_job.empty() && inout_job != job_raw) return (out_det = "inline_vs_artifact_job_mismatch", false);
    inout_job = std::move(job_raw);
    if (!exp_fb_sha.empty()) {
        std::string fb_raw; if (!rd("frame_binding.json", kMaxJsonMetaBytes, fb_raw) || Sha256Str(fb_raw) != exp_fb_sha || !strict_j(fb_raw)) return (out_det = "frame_binding_sha256_mismatch", false);
        const auto fb_j = nlohmann::json::parse(fb_raw, nullptr, false);
        if (!fb_j.is_object() || StrOr(fb_j, "schema_id") != "weldstudio.frame_binding/1" || StrOr(fb_j, "binding_key_sha256") != exp_bind_sha || !MatchOptSha(fb_j, "display_mesh_manifest_sha256", exp_dm_sha))
            return (out_det = "frame_binding_identity_or_mesh_mismatch", false);
    }
    if (!exp_dm_sha.empty()) {
        std::string dm_raw, stl_raw; if (!rd("display_mesh.json", kMaxJsonMetaBytes, dm_raw) || Sha256Str(dm_raw) != exp_dm_sha || !strict_j(dm_raw)) return (out_det = "display_mesh_manifest_sha256_mismatch", false);
        const auto dm_j = nlohmann::json::parse(dm_raw, nullptr, false); if (!dm_j.is_object()) return (out_det = "display_mesh_not_object", false);
        std::string dm_stl = StrOr(dm_j, "stl_sha256"); if (dm_stl.empty()) dm_stl = StrOr(dm_j, "mesh_sha256");
        if (dm_stl != exp_stl_sha) return (out_det = "display_mesh_stl_digest_mismatch", false);
        if (!rd(std::filesystem::path("artifacts") / "cad" / (exp_stl_sha + ".stl"), kMaxStlBytes, stl_raw) || stl_raw.size() < 84u || Sha256Str(stl_raw) != exp_stl_sha) return (out_det = "stl_binary_missing_or_sha256_mismatch", false);
        uint32_t tri = 0; std::memcpy(&tri, stl_raw.data() + 80u, sizeof(uint32_t));
        if (tri == 0u || tri > 65536u || stl_raw.size() != 84u + static_cast<std::size_t>(tri) * 50u) return (out_det = "stl_binary_header_invalid", false);
    }
    return true;
}
}  // namespace
const char* ToString(StageStoreStatus s) noexcept {
    static constexpr const char* k[] = {"OK", "NOT_RECOVERED", "INVALID_PAYLOAD", "STALE_CELL_BINDING", "REQUEST_ID_CONFLICT", "IN_PROGRESS", "PREPARED_STAGE_NOT_FOUND", "PREPARED_STAGE_EXPIRED", "PREPARED_STAGE_DIGEST_MISMATCH", "ARTIFACT_VERIFICATION_FAILED", "BUSY", "MASTERSHIP_HELD", "CROSS_OLP_CONFLICT", "START_CANCELLED", "IO_ERROR", "CORRUPT_JOURNAL", "NOT_FOUND"};
    return static_cast<std::size_t>(s) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<std::size_t>(s)] : "UNKNOWN";
}
struct PreparedStageEntry {
    std::string prepared_stage_id, prepared_stage_digest, prepare_request_id, producer_app_id, process_domain, job_id, batch_id, controller_boot_id, binding_key_sha256, cell_context_sha256, execution_manifest_sha256, wire_payload_sha256, artifact_root, artifact_set_sha256, frame_binding_sha256, display_mesh_manifest_sha256, stl_sha256, raw_weld_job_json;
    uint64_t base_staging_revision = 0ULL, expires_at_ns = 0ULL;
    adapters::ConvertedWeldJob converted{}; jobs::PreparedJobArtifact prepared_job{}; welding::WeldRecipe recipe{}; welding::WeaveConfig weave{}; nlohmann::json prepare_response{};
};
struct IdempotencyEntry { std::string op_kind, request_digest, prepared_stage_id, stage_receipt_id; bool in_progress = false, committed = false; };
struct StopTombstone { std::string boot_id, attempt_id, stage_receipt_id; uint64_t cancel_through_gen = 0ULL; };
struct StageTransactionStore::Impl {
    std::filesystem::path dir; planning::ITeachingJournalStorageOps* storage = nullptr; std::string current_boot_id, last_rcpt_id, chain_head_sha = planning::kTeachingJournalGenesisHash64;
    uint64_t journal_seq = 0ULL, staging_rev = 0ULL, local_id_seq = 1ULL; bool ready = false, corrupt = false; StageActiveMeta active{};
    std::map<std::string, PreparedStageEntry> prepared; std::map<std::string, IdempotencyEntry> idem; std::map<std::string, nlohmann::json> receipts_by_id, exec_receipts; std::vector<StopTombstone> tombstones;
    void SweepPrepared(uint64_t now_ns, bool make_room) {
        for (auto it = prepared.begin(); it != prepared.end();) it = (now_ns > it->second.expires_at_ns) ? prepared.erase(it) : std::next(it);
        if (make_room && prepared.size() >= kMaxPreparedCandidates) {
            auto oldest = prepared.begin(); for (auto it = prepared.begin(); it != prepared.end(); ++it) if (it->second.expires_at_ns < oldest->second.expires_at_ns) oldest = it;
            prepared.erase(oldest);
        }
        for (auto it = idem.begin(); it != idem.end();) it = (!it->second.committed && it->second.op_kind == "STAGE_PREPARE" && !prepared.count(it->second.prepared_stage_id)) ? idem.erase(it) : std::next(it);
    }
};
StageTransactionStore::StageTransactionStore(std::filesystem::path store_dir, planning::ITeachingJournalStorageOps* storage_ops) : impl_(std::make_unique<Impl>()) {
    impl_->dir = std::move(store_dir); impl_->storage = (storage_ops != nullptr) ? storage_ops : &planning::TeachingTransactionJournal::DefaultOsStorageOps();
}
StageTransactionStore::~StageTransactionStore() noexcept = default;
bool StageTransactionStore::IsReady() const noexcept { return impl_->ready && !impl_->corrupt; }
uint64_t StageTransactionStore::StagingRevision() const noexcept { return impl_->staging_rev; }
std::size_t StageTransactionStore::PreparedCandidateCount() const noexcept { return impl_->prepared.size(); }
const StageActiveMeta& StageTransactionStore::ActiveStage() const noexcept { return impl_->active; }
StageStoreStatus StageTransactionStore::Recover(const std::string& current_boot_id, std::string* out_detail) noexcept {
    try {
        if (!IsBootId(current_boot_id) || impl_->dir.empty()) { if (out_detail) *out_detail = "invalid_boot_or_dir"; return StageStoreStatus::INVALID_PAYLOAD; }
        impl_->current_boot_id = current_boot_id; impl_->last_rcpt_id.clear(); impl_->prepared.clear(); impl_->idem.clear(); impl_->receipts_by_id.clear(); impl_->tombstones.clear(); impl_->exec_receipts.clear(); impl_->active = {};
        impl_->chain_head_sha = planning::kTeachingJournalGenesisHash64; impl_->journal_seq = 0ULL; impl_->staging_rev = 0ULL; impl_->ready = false; impl_->corrupt = false;
        const auto jpath = impl_->dir / "stage_journal.jsonl"; std::string raw, det, clean_prefix;
        const JSt rs = impl_->storage->ReadRegularFile(jpath, kMaxJournalBytes, raw, &det);
        if (rs == JSt::NOT_FOUND) return (impl_->ready = true, StageStoreStatus::OK);
        if (rs != JSt::OK) { impl_->corrupt = (rs == JSt::CORRUPT_JOURNAL); if (out_detail) *out_detail = det; return impl_->corrupt ? StageStoreStatus::CORRUPT_JOURNAL : StageStoreStatus::IO_ERROR; }
        for (std::size_t pos = 0u; pos < raw.size();) {
            const std::size_t nl = raw.find('\n', pos);
            if (nl == std::string::npos) {
                const JSt hs = clean_prefix.empty() ? impl_->storage->MoveToQuarantine(jpath, impl_->dir / ("stage_journal.torn." + current_boot_id + "." + std::to_string(++impl_->local_id_seq)), &det)
                                                    : impl_->storage->WriteAtomicAndSync(JSg::RECOVERY_ROTATE, jpath, clean_prefix, &det);
                if (hs != JSt::OK) return (out_detail ? (*out_detail = "torn_tail_heal_failed", StageStoreStatus::IO_ERROR) : StageStoreStatus::IO_ERROR);
                break;
            }
            std::string_view line(raw.data() + pos, nl - pos); if (!line.empty() && line.back() == '\r') line.remove_suffix(1u); pos = nl + 1u;
            if (line.empty()) return (impl_->corrupt = true, out_detail ? (*out_detail = "empty_journal_line", StageStoreStatus::CORRUPT_JOURNAL) : StageStoreStatus::CORRUPT_JOURNAL);
            const auto jf = nlohmann::json::parse(line.begin(), line.end(), nullptr, false);
            uint64_t fseq = 0, srev = 0; std::string prev_h, fsha, ev, req_dig, calc_fsha, rid;
            if (!jf.is_object() || !ReqU53(jf, "seq", fseq) || fseq != impl_->journal_seq + 1ULL || !ReqStr(jf, "prev_sha256", prev_h) || prev_h != impl_->chain_head_sha ||
                !ReqStr(jf, "frame_sha256", fsha) || !ReqStr(jf, "event", ev) || !jf.contains("receipt") || !jf["receipt"].is_object() || !ReqStr(jf["receipt"], "stage_receipt_id", rid) || !IsId128(rid))
                return (impl_->corrupt = true, out_detail ? (*out_detail = "journal_chain_broken", StageStoreStatus::CORRUPT_JOURNAL) : StageStoreStatus::CORRUPT_JOURNAL);
            nlohmann::json vf = jf; vf.erase("frame_sha256"); vf["receipt"].erase("journal_chain_sha256");
            if (!HashCanonicalJson(vf, calc_fsha) || calc_fsha != fsha || StrOr(jf["receipt"], "journal_chain_sha256") != fsha)
                return (impl_->corrupt = true, out_detail ? (*out_detail = "frame_sha256_tampered", StageStoreStatus::CORRUPT_JOURNAL) : StageStoreStatus::CORRUPT_JOURNAL);
            auto rcpt = jf["receipt"];
            if (ev == "STAGE_COMMIT") {
                if (!ReqU53(rcpt, "staging_revision", srev) || srev == 0ULL) return (impl_->corrupt = true, out_detail ? (*out_detail = "invalid_receipt_revision", StageStoreStatus::CORRUPT_JOURNAL) : StageStoreStatus::CORRUPT_JOURNAL);
                if (!impl_->last_rcpt_id.empty() && impl_->receipts_by_id.count(impl_->last_rcpt_id)) impl_->receipts_by_id[impl_->last_rcpt_id]["receipt_status"] = "SUPERSEDED";
                if (StrOr(rcpt, "controller_boot_id") != current_boot_id) { rcpt["receipt_status"] = "STALE"; rcpt["job_state"] = "EMPTY"; }
                impl_->staging_rev = std::max(impl_->staging_rev, srev); impl_->receipts_by_id[rid] = rcpt; impl_->last_rcpt_id = rid;
                const std::string req_id = StrOr(rcpt, "request_id"), app = StrOr(rcpt, "producer_app_id"), dom = StrOr(rcpt, "process_domain");
                if (ReqStr(jf, "request_digest", req_dig) && !app.empty() && !dom.empty() && !req_id.empty()) impl_->idem[MakeIdemKey(app, dom, req_id)] = {"STAGE_COMMIT", req_dig, "", rid, false, true};
            } else if (ev == "STAGE_AUDIT_DEGRADED" && impl_->receipts_by_id.count(rid)) {
                if (StrOr(impl_->receipts_by_id[rid], "receipt_status") == "COMMITTED") impl_->receipts_by_id[rid]["receipt_status"] = "COMMITTED_AUDIT_DEGRADED";
                impl_->receipts_by_id[rid]["detail"] = SanitizeDetail(StrOr(rcpt, "detail", "audit_degraded")); impl_->receipts_by_id[rid]["journal_chain_sha256"] = fsha;
            } else return (impl_->corrupt = true, out_detail ? (*out_detail = "unknown_journal_event", StageStoreStatus::CORRUPT_JOURNAL) : StageStoreStatus::CORRUPT_JOURNAL);
            impl_->journal_seq = fseq; impl_->chain_head_sha = fsha; clean_prefix.append(line.data(), line.size()).push_back('\n');
        }
        if (!impl_->last_rcpt_id.empty() && impl_->receipts_by_id.count(impl_->last_rcpt_id))
            (void)impl_->storage->WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, impl_->dir / "head_receipt.json", impl_->receipts_by_id[impl_->last_rcpt_id].dump(2) + "\n", &det);
        return (impl_->ready = true, StageStoreStatus::OK);
    } catch (...) { return (impl_->corrupt = true, StageStoreStatus::IO_ERROR); }
}
nlohmann::json StageTransactionStore::BuildActiveCellSnapshotPayload(const CellBindingTokens& c) const {
    const bool has_act = impl_->active.active && !impl_->active.stale; const std::string z64(64u, '0');
    auto id_or = [](const std::string& s, const char* fb) { return IsId128(s) ? s : std::string(fb); };
    auto hex_or = [&](const std::string& s) { return IsHex64(s) ? s : z64; };
    nlohmann::json j = {{"schema", "robotcontroller.active_cell_snapshot/1"}, {"ok", true}, {"controller_boot_id", IsBootId(c.controller_boot_id) ? c.controller_boot_id : std::string("boot-00000000000000000000000000000000")},
        {"telemetry_epoch", std::min(c.telemetry_epoch, kMaxU53)}, {"staging_revision", std::min(impl_->staging_rev, kMaxU53)}, {"robot_config_revision", std::min(c.robot_config_revision, kMaxU53)},
        {"cell_id", id_or(c.cell_id, "cell_default")}, {"cell_revision", std::min(c.cell_revision, kMaxU53)}, {"cell_digest", hex_or(c.cell_digest)}, {"binding_key_sha256", hex_or(c.binding_key_sha256)},
        {"cell_context_sha256", hex_or(c.cell_context_sha256)}, {"robot_instance_id", id_or(c.robot_instance_id, "robot_0")}, {"active_model_id", id_or(c.active_model_id, "unconfigured")},
        {"motion_group_id", id_or(c.motion_group_id, "arm_6r")}, {"active_tcp_id", id_or(c.active_tcp_id, "welding_torch")}, {"tool_catalog_revision", std::min(c.tool_catalog_revision, kMaxU53)},
        {"tool_catalog_sha256", hex_or(c.tool_catalog_sha256)}, {"calibration_revision", std::min(c.calibration_revision, kMaxU53)}, {"calibration_digest", hex_or(c.calibration_digest)},
        {"frame_revision", std::min(c.frame_revision, kMaxU53)}, {"setup_revision", std::min(c.setup_revision, kMaxU53)}, {"maintenance_revision", std::min(c.maintenance_revision, kMaxU53)},
        {"active_stage_receipt_id", (has_act && IsId128(impl_->active.stage_receipt_id)) ? nlohmann::json(impl_->active.stage_receipt_id) : nlohmann::json(nullptr)},
        {"active_job_id", (has_act && IsId128(impl_->active.job_id)) ? nlohmann::json(impl_->active.job_id) : nlohmann::json(nullptr)},
        {"runner_state", IsUpperSnake64(c.runner_state) ? c.runner_state : std::string("IDLE")}, {"mastership_active", c.mastership_active},
        {"mastership_client_kind", (c.mastership_active && IsUpperSnake64(c.mastership_client_kind)) ? nlohmann::json(c.mastership_client_kind) : nlohmann::json(nullptr)},
        {"hardware_validated", false}, {"live_arc_execution_authorized", false}};
    if (IsHex64(c.robot_model_digest)) j["robot_model_digest"] = c.robot_model_digest;
    if (IsHex64(c.robot_package_digest)) j["robot_package_digest"] = c.robot_package_digest;
    return j;
}
StageStoreStatus StageTransactionStore::PrepareStage(const nlohmann::json& p, const CellBindingTokens& cell, const jobs::PreflightSnapshot& pf_snap,
                                                     const robotcore::safety::SafetyConfig& safety_cfg, uint64_t now_mono_ns, StagePrepareOutput& out, std::string& out_detail) try {
    out = {}; out_detail.clear();
    if (!IsReady()) return (out_detail = "stage_store_not_ready", impl_->corrupt ? StageStoreStatus::CORRUPT_JOURNAL : StageStoreStatus::NOT_RECOVERED);
    impl_->SweepPrepared(now_mono_ns, false);
    static constexpr const char* kK[] = {"schema", "request_id", "producer_app_id", "process_domain", "controller_boot_id", "expected_staging_revision", "expected_binding_key_sha256",
        "expected_cell_context_sha256", "execution_manifest_sha256", "wire_payload_sha256", "job_id", "batch_id", "weld_job_json", "artifact_root", "artifact_set_sha256",
        "frame_binding_sha256", "display_mesh_manifest_sha256", "stl_sha256", "ttl_ms", "embedded_recipe", "embedded_weave", "execution_intent", "hardware_validated", "live_arc_execution_authorized"};
    std::string schema, req_id, app_id, dom, boot_id, exp_bind, exp_ctx, man_sha, wire_sha, job_id, batch_id, intent, raw_job, art_root, aset_sha, fb_sha, dm_sha, stl_sha, req_dig, prep_dig;
    uint64_t exp_srev = 0ULL, ttl_ms = kDefaultPrepareTtlMs; bool has_aset = false, has_fb = false, has_dm = false, has_stl = false, has_inline = false, has_root = false;
    if (!OnlyAllowedKeys(p, kK, 24u) || !ReqStr(p, "schema", schema) || schema != "robotcontroller.stage_prepare/1" || !ReqStr(p, "request_id", req_id) || !IsId128(req_id) ||
        !ReqStr(p, "producer_app_id", app_id) || !IsSlug64(app_id) || !ReqStr(p, "process_domain", dom) || !IsSlug64(dom) || !ReqStr(p, "controller_boot_id", boot_id) || !IsBootId(boot_id) ||
        !ReqU53(p, "expected_staging_revision", exp_srev) || !ReqStr(p, "expected_binding_key_sha256", exp_bind) || !IsHex64(exp_bind) || !ReqStr(p, "expected_cell_context_sha256", exp_ctx) || !IsHex64(exp_ctx) ||
        !ReqStr(p, "execution_manifest_sha256", man_sha) || !IsHex64(man_sha) || !ReqStr(p, "wire_payload_sha256", wire_sha) || !IsHex64(wire_sha) || !ReqStr(p, "job_id", job_id) || !IsId128(job_id) ||
        !p.contains("embedded_recipe") || !ReqStr(p, "execution_intent", intent) || intent != "DRY_RUN" || !ReqConstFalse(p, "hardware_validated") || !ReqConstFalse(p, "live_arc_execution_authorized") ||
        (p.contains("batch_id") && (!ReqStr(p, "batch_id", batch_id) || !IsId128(batch_id))) || (p.contains("ttl_ms") && (!ReqU53(p, "ttl_ms", ttl_ms) || ttl_ms < 1000ULL || ttl_ms > 300000ULL)))
        return (out_detail = "invalid_stage_prepare_schema", StageStoreStatus::INVALID_PAYLOAD);
    if (p.contains("weld_job_json") && !p["weld_job_json"].is_null()) {
        if (!ReqStr(p, "weld_job_json", raw_job) || raw_job.size() < 2u || raw_job.size() > kMaxInlineJobBytes) return (out_detail = "invalid_weld_job_json", StageStoreStatus::INVALID_PAYLOAD);
        has_inline = true;
    }
    if (p.contains("artifact_root") && !p["artifact_root"].is_null()) {
        if (!ReqStr(p, "artifact_root", art_root) || !IsSafePathStr(art_root)) return (out_detail = "invalid_artifact_root", StageStoreStatus::INVALID_PAYLOAD);
        has_root = true;
    }
    if (!OptNullOrHex64(p, "artifact_set_sha256", aset_sha, has_aset) || !OptNullOrHex64(p, "frame_binding_sha256", fb_sha, has_fb) ||
        !OptNullOrHex64(p, "display_mesh_manifest_sha256", dm_sha, has_dm) || !OptNullOrHex64(p, "stl_sha256", stl_sha, has_stl) ||
        (p.contains("display_mesh_manifest_sha256") != p.contains("stl_sha256")) || (has_dm != has_stl) ||
        (!has_inline && !(has_root && has_aset)) || (has_root && !has_aset) || (!has_root && (has_aset || has_fb || has_dm || has_stl)))
        return (out_detail = "invalid_artifact_or_paired_cad_fields", StageStoreStatus::INVALID_PAYLOAD);
    if (!HashCanonicalJson(p, req_dig)) return (out_detail = "non_canonical_prepare_payload", StageStoreStatus::INVALID_PAYLOAD);
    const std::string ikey = MakeIdemKey(app_id, dom, req_id);
    if (const auto iit = impl_->idem.find(ikey); iit != impl_->idem.end()) {
        if (iit->second.op_kind != "STAGE_PREPARE" || iit->second.request_digest != req_dig) return (out_detail = "prepare_request_id_conflict", StageStoreStatus::REQUEST_ID_CONFLICT);
        if (const auto pit = impl_->prepared.find(iit->second.prepared_stage_id); pit != impl_->prepared.end() && now_mono_ns <= pit->second.expires_at_ns)
            return (out = {pit->second.prepared_stage_id, pit->second.prepared_stage_digest, pit->second.prepare_response}, StageStoreStatus::OK);
    }
    if (boot_id != cell.controller_boot_id || exp_srev != impl_->staging_rev || exp_bind != cell.binding_key_sha256 || exp_ctx != cell.cell_context_sha256) return (out_detail = "prepare_cas_mismatch", StageStoreStatus::STALE_CELL_BINDING);
    if (has_root && !VerifyArtifactSetOnDisk(*impl_->storage, art_root, aset_sha, man_sha, wire_sha, fb_sha, dm_sha, stl_sha, cell.binding_key_sha256, batch_id.empty() ? job_id : batch_id, raw_job, out_detail)) return StageStoreStatus::ARTIFACT_VERIFICATION_FAILED;
    if (Sha256Str(raw_job) != wire_sha) return (out_detail = "wire_payload_sha256_mismatch", StageStoreStatus::ARTIFACT_VERIFICATION_FAILED);
    const bool is_t1 = jobs::RequiresT1SpeedCap(pf_snap.mode); welding::WeldRecipe rcp{}; welding::WeaveConfig wv{}; std::string wv_owner;
    if (!ParseEmbeddedRecipe(p["embedded_recipe"], safety_cfg, rcp)) return (out_detail = "invalid_embedded_recipe", StageStoreStatus::INVALID_PAYLOAD);
    if (!ParseEmbeddedWeave(p, rcp.travel_speed_mm_s, safety_cfg, is_t1, wv, wv_owner)) return (out_detail = "invalid_embedded_weave", StageStoreStatus::INVALID_PAYLOAD);
    if (pf_snap.package == nullptr) return (out_detail = "robot_unconfigured", StageStoreStatus::INVALID_PAYLOAD);
    adapters::ConvertedWeldJob conv{};
    if (adapters::ImportCypWeldJobJson(raw_job, pf_snap.package->kinematics.name, pf_snap.active_tool.tcp_id, safety_cfg, wv, is_t1, conv) != adapters::WeldJobImportStatus::OK ||
        conv.waypoint_job.job_id != job_id || conv.provenance.scan_revision > kMaxU53 || (!wv_owner.empty() && wv_owner != adapters::ToString(conv.provenance.weave_ownership)))
        return (out_detail = conv.diagnostic.empty() ? "weld_job_import_validation_failed" : conv.diagnostic, StageStoreStatus::INVALID_PAYLOAD);
    jobs::PreparedJobArtifact prep_job{};
    if (const auto js = jobs::JobManager::PrepareJob(conv.waypoint_job, pf_snap, &conv.segment_weld_active, prep_job); js != jobs::JobStatus::OK) return (out_detail = jobs::ToString(js), StageStoreStatus::INVALID_PAYLOAD);
    impl_->SweepPrepared(now_mono_ns, true); const std::string prep_id = GenId("prep-", ++impl_->local_id_seq);
    if (!HashCanonicalJson({{"domain", "robotcontroller.prepared-stage/1"}, {"prepared_stage_id", prep_id}, {"request_id", req_id}, {"controller_boot_id", boot_id}, {"base_staging_revision", exp_srev},
                            {"binding_key_sha256", exp_bind}, {"cell_context_sha256", exp_ctx}, {"execution_manifest_sha256", man_sha}, {"wire_payload_sha256", wire_sha},
                            {"resolved_joint_path_digest", prep_job.resolved_joint_path_digest}, {"motion_plan_digest", prep_job.motion_plan_digest}, {"display_mesh_manifest_sha256", dm_sha}, {"stl_sha256", stl_sha}}, prep_dig))
        return (out_detail = "prepared_digest_failed", StageStoreStatus::IO_ERROR);
    nlohmann::json resp = {{"ok", true}, {"request_id", req_id}, {"prepared_stage_id", prep_id}, {"prepared_stage_digest", prep_dig}, {"base_staging_revision", exp_srev},
                           {"resolved_joint_path_digest", prep_job.resolved_joint_path_digest}, {"motion_plan_digest", prep_job.motion_plan_digest},
                           {"start_pose_digest", prep_job.start_pose_digest}, {"segment_map_digest", prep_job.segment_map_digest}, {"expires_in_ms", ttl_ms}};
    impl_->prepared[prep_id] = {prep_id, prep_dig, req_id, app_id, dom, job_id, batch_id, boot_id, exp_bind, exp_ctx, man_sha, wire_sha, art_root, aset_sha, fb_sha, dm_sha, stl_sha,
                                std::move(raw_job), exp_srev, SatAddNs(now_mono_ns, ttl_ms * 1000000ULL), std::move(conv), std::move(prep_job), rcp, wv, resp};
    impl_->idem[ikey] = {"STAGE_PREPARE", req_dig, prep_id, "", false, false};
    return (out = {prep_id, prep_dig, std::move(resp)}, StageStoreStatus::OK);
} catch (...) { return (out_detail = "stage_prepare_exception", StageStoreStatus::IO_ERROR); }
StageStoreStatus StageTransactionStore::CommitStage(const nlohmann::json& p, const CellBindingTokens& cell, const jobs::PreflightSnapshot& pf_snap,
                                                    const robotcore::safety::SafetyConfig& safety_cfg, uint64_t now_mono_ns, int64_t ts_ms, bool& out_is_replay,
                                                    StageCommitMaterial& out_commit, std::string& out_detail) try {
    out_is_replay = false; out_commit = {}; out_detail.clear();
    if (!IsReady()) return (out_detail = "stage_store_not_ready", impl_->corrupt ? StageStoreStatus::CORRUPT_JOURNAL : StageStoreStatus::NOT_RECOVERED);
    static constexpr const char* kK[] = {"schema", "request_id", "prepare_request_id", "producer_app_id", "process_domain", "prepared_stage_id", "prepared_stage_digest", "controller_boot_id",
        "expected_staging_revision", "expected_binding_key_sha256", "expected_cell_context_sha256", "execution_manifest_sha256", "expected_resolved_joint_path_digest",
        "expected_motion_plan_digest", "verification_certificate_sha256", "execution_intent", "hardware_validated", "live_arc_execution_authorized"};
    std::string schema, req_id, prep_req_id, app_id, dom, prep_id, prep_dig, boot_id, exp_bind, exp_ctx, man_sha, exp_rjp, exp_mp, vcert, intent, req_dig, fsha, head_det;
    uint64_t exp_srev = 0ULL; bool has_vcert = false;
    if (!OnlyAllowedKeys(p, kK, 18u) || !ReqStr(p, "schema", schema) || schema != "robotcontroller.stage_commit/1" || !ReqStr(p, "request_id", req_id) || !IsId128(req_id) ||
        !ReqStr(p, "prepare_request_id", prep_req_id) || !IsId128(prep_req_id) || !ReqStr(p, "producer_app_id", app_id) || !IsSlug64(app_id) || !ReqStr(p, "process_domain", dom) || !IsSlug64(dom) ||
        !ReqStr(p, "prepared_stage_id", prep_id) || !IsId128(prep_id) || !ReqStr(p, "prepared_stage_digest", prep_dig) || !IsHex64(prep_dig) || !ReqStr(p, "controller_boot_id", boot_id) || !IsBootId(boot_id) ||
        !ReqU53(p, "expected_staging_revision", exp_srev) || !ReqStr(p, "expected_binding_key_sha256", exp_bind) || !IsHex64(exp_bind) || !ReqStr(p, "expected_cell_context_sha256", exp_ctx) || !IsHex64(exp_ctx) ||
        !ReqStr(p, "execution_manifest_sha256", man_sha) || !IsHex64(man_sha) || !ReqStr(p, "expected_resolved_joint_path_digest", exp_rjp) || !IsHex64(exp_rjp) || !ReqStr(p, "expected_motion_plan_digest", exp_mp) || !IsHex64(exp_mp) ||
        !OptNullOrHex64(p, "verification_certificate_sha256", vcert, has_vcert) || !ReqStr(p, "execution_intent", intent) || intent != "DRY_RUN" ||
        !ReqConstFalse(p, "hardware_validated") || !ReqConstFalse(p, "live_arc_execution_authorized") || !HashCanonicalJson(p, req_dig))
        return (out_detail = "invalid_stage_commit_schema", StageStoreStatus::INVALID_PAYLOAD);
    const std::string ikey = MakeIdemKey(app_id, dom, req_id);
    if (const auto iit = impl_->idem.find(ikey); iit != impl_->idem.end()) {
        if (iit->second.op_kind != "STAGE_COMMIT" || iit->second.request_digest != req_dig) return (out_detail = "commit_request_id_conflict", StageStoreStatus::REQUEST_ID_CONFLICT);
        if (iit->second.in_progress) return (out_detail = "commit_in_progress", StageStoreStatus::IN_PROGRESS);
        if (iit->second.committed && impl_->receipts_by_id.count(iit->second.stage_receipt_id)) return (out_is_replay = true, out_commit.receipt_payload = impl_->receipts_by_id[iit->second.stage_receipt_id], StageStoreStatus::OK);
    }
    if (cell.mastership_active) return (out_detail = "mastership_lease_held", StageStoreStatus::MASTERSHIP_HELD);
    if (boot_id != cell.controller_boot_id || exp_srev != impl_->staging_rev || exp_bind != cell.binding_key_sha256 || exp_ctx != cell.cell_context_sha256) return (out_detail = "commit_cas_mismatch", StageStoreStatus::STALE_CELL_BINDING);
    const auto pit = impl_->prepared.find(prep_id); if (pit == impl_->prepared.end()) return (out_detail = "prepared_stage_not_found", StageStoreStatus::PREPARED_STAGE_NOT_FOUND);
    if (now_mono_ns > pit->second.expires_at_ns) return (impl_->SweepPrepared(now_mono_ns, false), out_detail = "prepared_stage_expired", StageStoreStatus::PREPARED_STAGE_EXPIRED);
    const auto& e = pit->second;
    if (e.prepare_request_id != prep_req_id || e.producer_app_id != app_id || e.process_domain != dom || e.prepared_stage_digest != prep_dig || e.execution_manifest_sha256 != man_sha ||
        e.base_staging_revision != exp_srev || e.binding_key_sha256 != exp_bind || e.cell_context_sha256 != exp_ctx || e.prepared_job.resolved_joint_path_digest != exp_rjp || e.prepared_job.motion_plan_digest != exp_mp)
        return (out_detail = "prepared_stage_digest_or_identity_mismatch", StageStoreStatus::PREPARED_STAGE_DIGEST_MISMATCH);
    if (pf_snap.package == nullptr || pf_snap.mode != e.prepared_job.preflight_mode || pf_snap.synced_robot_name != pf_snap.package->kinematics.name ||
        pf_snap.package->kinematics.name != e.prepared_job.job.robot_name || pf_snap.active_tool.tcp_id != e.prepared_job.tool.tcp_id || pf_snap.active_tool.frame_id != "base")
        return (out_detail = "commit_runtime_dependency_changed", StageStoreStatus::STALE_CELL_BINDING);
    for (std::size_t i = 0; i < 3u; ++i) if (std::fabs(pf_snap.active_tool.tcp_xyz_mm[i] - e.prepared_job.tool.tcp_xyz_mm[i]) > 1e-9 || std::fabs(pf_snap.active_tool.tcp_rpy_rad[i] - e.prepared_job.tool.tcp_rpy_rad[i]) > 1e-9) return (out_detail = "commit_tool_geometry_changed", StageStoreStatus::STALE_CELL_BINDING);
    for (std::size_t i = 0; i < 6u; ++i) if (std::fabs(pf_snap.start_q_rad[i] - e.prepared_job.start_q_rad[i]) > 1e-6) return (out_detail = "commit_start_pose_shifted", StageStoreStatus::STALE_CELL_BINDING);
    if (welding::ValidateWeldRecipe(e.recipe, safety_cfg) != welding::WeldStatus::OK || welding::ValidateWeaveConfig(e.weave, e.recipe.travel_speed_mm_s, safety_cfg, jobs::RequiresT1SpeedCap(pf_snap.mode)) != welding::WeldStatus::OK) return (out_detail = "commit_recipe_or_weave_invalid", StageStoreStatus::INVALID_PAYLOAD);
    if (!e.artifact_root.empty()) {
        std::string job_chk = e.raw_weld_job_json;
        if (!VerifyArtifactSetOnDisk(*impl_->storage, e.artifact_root, e.artifact_set_sha256, e.execution_manifest_sha256, e.wire_payload_sha256, e.frame_binding_sha256, e.display_mesh_manifest_sha256, e.stl_sha256, cell.binding_key_sha256, e.batch_id.empty() ? e.job_id : e.batch_id, job_chk, out_detail)) return StageStoreStatus::ARTIFACT_VERIFICATION_FAILED;
    }
    const uint64_t new_rev = impl_->staging_rev + 1ULL, next_jseq = impl_->journal_seq + 1ULL;
    const std::string rcpt_id = GenId("rcpt-", ++impl_->local_id_seq), content_hex = ExtractHex64OrSha(e.converted.provenance.content_hash, e.raw_weld_job_json);
    const std::size_t w_segs = static_cast<std::size_t>(std::count(e.converted.segment_weld_active.begin(), e.converted.segment_weld_active.end(), true));
    const char* wv_own = (e.converted.provenance.weave_ownership == adapters::WeaveOwnership::UNSPECIFIED) ? "none" : adapters::ToString(e.converted.provenance.weave_ownership);
    auto opt_j = [](const std::string& s) -> nlohmann::json { return s.empty() ? nlohmann::json(nullptr) : nlohmann::json(s); };
    nlohmann::json rcpt = {{"schema", "robotcontroller.stage_receipt/1"}, {"ok", true}, {"request_id", req_id}, {"stage_receipt_id", rcpt_id}, {"staging_revision", new_rev},
        {"controller_boot_id", cell.controller_boot_id}, {"producer_app_id", app_id}, {"process_domain", dom}, {"job_id", e.job_id}, {"job_hash", e.wire_payload_sha256},
        {"content_hash", content_hex}, {"execution_manifest_sha256", e.execution_manifest_sha256}, {"binding_key_sha256", cell.binding_key_sha256},
        {"cell_context_sha256", cell.cell_context_sha256}, {"cell_revision", cell.cell_revision}, {"calibration_revision", cell.calibration_revision},
        {"frame_revision", cell.frame_revision}, {"resolved_joint_path_digest", e.prepared_job.resolved_joint_path_digest}, {"motion_plan_digest", e.prepared_job.motion_plan_digest},
        {"artifact_root", opt_j(e.artifact_root)}, {"artifact_set_sha256", opt_j(e.artifact_set_sha256)}, {"frame_binding_sha256", opt_j(e.frame_binding_sha256)},
        {"display_mesh_manifest_sha256", opt_j(e.display_mesh_manifest_sha256)}, {"stl_sha256", opt_j(e.stl_sha256)},
        {"committed_ts_ms", static_cast<uint64_t>(std::max<int64_t>(0, ts_ms))}, {"total_segments", e.prepared_job.segment_plans.size()}, {"weld_segments", w_segs},
        {"scan_revision", e.converted.provenance.scan_revision}, {"upstream_ik_checked", e.converted.provenance.upstream_ik_checked}, {"weave_ownership", wv_own},
        {"trajectory_contains_weave", e.converted.provenance.trajectory_contains_weave}, {"detail", "OK"}, {"receipt_status", "COMMITTED"}, {"job_state", "PREFLIGHT_OK"},
        {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}};
    if (!HashCanonicalJson({{"seq", next_jseq}, {"prev_sha256", impl_->chain_head_sha}, {"event", "STAGE_COMMIT"}, {"request_digest", req_dig}, {"receipt", rcpt}}, fsha)) return (out_detail = "journal_sign_failed", StageStoreStatus::IO_ERROR);
    rcpt["journal_chain_sha256"] = fsha;
    nlohmann::json sf = {{"seq", next_jseq}, {"prev_sha256", impl_->chain_head_sha}, {"event", "STAGE_COMMIT"}, {"request_digest", req_dig}, {"receipt", rcpt}, {"frame_sha256", fsha}};
    if (impl_->storage->AppendAndSync(JSg::WRITE_APPROVAL_RECEIPT, impl_->dir / "stage_journal.jsonl", sf.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict) + "\n", &out_detail) != JSt::OK) return (out_detail = out_detail.empty() ? "journal_append_failed" : out_detail, StageStoreStatus::IO_ERROR);
    if (!impl_->last_rcpt_id.empty() && impl_->receipts_by_id.count(impl_->last_rcpt_id)) impl_->receipts_by_id[impl_->last_rcpt_id]["receipt_status"] = "SUPERSEDED";
    impl_->journal_seq = next_jseq; impl_->chain_head_sha = fsha; impl_->staging_rev = new_rev; impl_->last_rcpt_id = rcpt_id;
    if (impl_->storage->WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, impl_->dir / "head_receipt.json", rcpt.dump(2) + "\n", &head_det) != JSt::OK) { rcpt["receipt_status"] = "COMMITTED_AUDIT_DEGRADED"; rcpt["detail"] = "head_receipt_sync_degraded"; }
    impl_->receipts_by_id[rcpt_id] = rcpt; impl_->idem[ikey] = {"STAGE_COMMIT", req_dig, prep_id, rcpt_id, false, true};
    impl_->active = {true, false, new_rev, cell.frame_revision, rcpt_id, req_id, app_id, dom, e.job_id, e.wire_payload_sha256, e.execution_manifest_sha256, cell.binding_key_sha256, cell.cell_context_sha256,
                     e.prepared_job.resolved_joint_path_digest, e.prepared_job.motion_plan_digest, e.artifact_root, e.artifact_set_sha256, e.frame_binding_sha256, e.display_mesh_manifest_sha256, e.stl_sha256, "DRY_RUN"};
    out_commit = {e.converted, e.prepared_job, e.recipe, e.weave, e.raw_weld_job_json, rcpt};
    return (impl_->prepared.erase(pit), impl_->SweepPrepared(now_mono_ns, false), StageStoreStatus::OK);
} catch (...) { return (out_detail = "stage_commit_exception", StageStoreStatus::IO_ERROR); }
void StageTransactionStore::MarkReceiptAuditDegraded(const std::string& rcpt_id, const std::string& detail, nlohmann::json& inout_rcpt) noexcept {
    try {
        const std::string clean_det = SanitizeDetail(detail); inout_rcpt["receipt_status"] = "COMMITTED_AUDIT_DEGRADED"; inout_rcpt["detail"] = clean_det;
        if (!impl_->receipts_by_id.count(rcpt_id)) return;
        const uint64_t nseq = impl_->journal_seq + 1ULL; std::string fsha, d;
        nlohmann::json cand = impl_->receipts_by_id[rcpt_id]; cand["receipt_status"] = "COMMITTED_AUDIT_DEGRADED"; cand["detail"] = clean_det;
        nlohmann::json pre_r = cand; pre_r.erase("journal_chain_sha256");
        if (HashCanonicalJson({{"seq", nseq}, {"prev_sha256", impl_->chain_head_sha}, {"event", "STAGE_AUDIT_DEGRADED"}, {"receipt", std::move(pre_r)}}, fsha)) {
            cand["journal_chain_sha256"] = fsha;
            nlohmann::json f = {{"seq", nseq}, {"prev_sha256", impl_->chain_head_sha}, {"event", "STAGE_AUDIT_DEGRADED"}, {"receipt", cand}, {"frame_sha256", fsha}};
            if (impl_->storage->AppendAndSync(JSg::APPEND_AUDIT, impl_->dir / "stage_journal.jsonl", f.dump(-1) + "\n", &d) == JSt::OK) {
                impl_->journal_seq = nseq; impl_->chain_head_sha = fsha; impl_->receipts_by_id[rcpt_id] = cand; inout_rcpt["journal_chain_sha256"] = fsha;
                if (impl_->last_rcpt_id == rcpt_id) (void)impl_->storage->WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, impl_->dir / "head_receipt.json", cand.dump(2) + "\n", &d);
            }
        }
    } catch (...) {}
}
bool StageTransactionStore::CanLegacyImportProceed(std::string& out_detail) const noexcept { try { return !(impl_->active.active && !impl_->active.stale) || (out_detail = "active_transactional_stage_requires_cas_commit", false); } catch (...) { return false; } }
void StageTransactionStore::InvalidateOnCellOrConfigChange(const char*) noexcept { try { impl_->prepared.clear(); if (impl_->active.active) { impl_->active.stale = true; if (impl_->receipts_by_id.count(impl_->active.stage_receipt_id)) impl_->receipts_by_id[impl_->active.stage_receipt_id]["receipt_status"] = "STALE"; } } catch (...) {} }
StageStoreStatus StageTransactionStore::QueryStageReceipt(const nlohmann::json& q, const std::string& cur_job_state, nlohmann::json& out_rcpt, std::string& out_detail) const try {
    out_rcpt = {}; out_detail.clear(); if (!IsReady()) return (out_detail = "stage_store_not_ready", StageStoreStatus::NOT_RECOVERED);
    if (!q.is_object() || (q.contains("latest") && !q["latest"].is_boolean())) return (out_detail = "invalid_query_payload", StageStoreStatus::INVALID_PAYLOAD);
    std::string rcpt_id, req_id, app_id, dom;
    if (ReqStr(q, "stage_receipt_id", rcpt_id) && IsId128(rcpt_id)) {
        const auto it = impl_->receipts_by_id.find(rcpt_id); if (it == impl_->receipts_by_id.end()) return (out_detail = "stage_receipt_not_found", StageStoreStatus::NOT_FOUND);
        out_rcpt = it->second;
    } else if (ReqStr(q, "request_id", req_id) && IsId128(req_id)) {
        if (ReqStr(q, "producer_app_id", app_id) && ReqStr(q, "process_domain", dom)) {
            const auto iit = impl_->idem.find(MakeIdemKey(app_id, dom, req_id));
            if (iit == impl_->idem.end() || !iit->second.committed || !impl_->receipts_by_id.count(iit->second.stage_receipt_id)) return (out_detail = "stage_receipt_not_found", StageStoreStatus::NOT_FOUND);
            out_rcpt = impl_->receipts_by_id.at(iit->second.stage_receipt_id);
        } else {
            bool found = false; for (const auto& kv : impl_->receipts_by_id) if (StrOr(kv.second, "request_id") == req_id) { out_rcpt = kv.second; found = true; break; }
            if (!found) return (out_detail = "stage_receipt_not_found", StageStoreStatus::NOT_FOUND);
        }
    } else if (q.contains("latest") && q["latest"].get<bool>()) {
        if (impl_->last_rcpt_id.empty() || !impl_->receipts_by_id.count(impl_->last_rcpt_id)) return (out_detail = "stage_receipt_not_found", StageStoreStatus::NOT_FOUND);
        out_rcpt = impl_->receipts_by_id.at(impl_->last_rcpt_id);
    } else return (out_detail = "specify_stage_receipt_id_or_request_id", StageStoreStatus::INVALID_PAYLOAD);
    if (impl_->active.active && !impl_->active.stale && StrOr(out_rcpt, "stage_receipt_id") == impl_->active.stage_receipt_id && IsUpperSnake64(cur_job_state)) out_rcpt["job_state"] = cur_job_state;
    return StageStoreStatus::OK;
} catch (...) { return (out_detail = "query_receipt_exception", StageStoreStatus::INVALID_PAYLOAD); }
bool StageTransactionStore::RegisterStopCancellationTombstone(const std::string& boot_id, const std::string& attempt_id, uint64_t cancel_gen, const std::string& rcpt_id) noexcept {
    try {
        if (boot_id.empty() || (attempt_id.empty() && cancel_gen == 0ULL)) return false;
        for (auto& t : impl_->tombstones) if (t.boot_id == boot_id && ((!attempt_id.empty() && t.attempt_id == attempt_id) || (attempt_id.empty() && t.attempt_id.empty()))) {
            t.cancel_through_gen = std::max(t.cancel_through_gen, cancel_gen); if (!rcpt_id.empty()) t.stage_receipt_id = rcpt_id; return true;
        }
        if (impl_->tombstones.size() >= 256u) impl_->tombstones.erase(impl_->tombstones.begin());
        return (impl_->tombstones.push_back({boot_id, attempt_id, rcpt_id, cancel_gen}), true);
    } catch (...) { return false; }
}
bool StageTransactionStore::IsStartCancelledByTombstone(const std::string& boot_id, const std::string& attempt_id, uint64_t op_gen, std::string& out_detail) const noexcept {
    try { for (const auto& t : impl_->tombstones) if (t.boot_id == boot_id && ((!attempt_id.empty() && t.attempt_id == attempt_id) || (op_gen > 0ULL && t.cancel_through_gen >= op_gen))) return (out_detail = "START_CANCELLED", true); } catch (...) {}
    return false;
}
void StageTransactionStore::RecordExecutionAttemptState(const std::string& attempt_id, const std::string& rcpt_id, const std::string& job_id, const std::string& job_state, const std::string& runner_state, uint64_t op_gen, bool is_terminal, int64_t ts_ms) noexcept {
    try {
        if (!IsId128(attempt_id)) return;
        if (!impl_->exec_receipts.count(attempt_id) && impl_->exec_receipts.size() >= kMaxExecReceipts) impl_->exec_receipts.erase(impl_->exec_receipts.begin());
        impl_->exec_receipts[attempt_id] = {{"ok", true}, {"controller_boot_id", impl_->current_boot_id}, {"execution_attempt_id", attempt_id}, {"stage_receipt_id", rcpt_id}, {"job_id", job_id}, {"job_state", job_state}, {"runner_state", runner_state}, {"operation_generation", op_gen}, {"is_terminal", is_terminal}, {"recorded_ts_ms", static_cast<uint64_t>(std::max<int64_t>(0, ts_ms))}, {"execution_intent", "DRY_RUN"}, {"hardware_validated", false}, {"live_arc_execution_authorized", false}};
    } catch (...) {}
}
StageStoreStatus StageTransactionStore::QueryExecutionReceipt(const nlohmann::json& q, nlohmann::json& out_rcpt, std::string& out_detail) const try {
    out_rcpt = {}; out_detail.clear(); if (!IsReady()) return (out_detail = "stage_store_not_ready", StageStoreStatus::NOT_RECOVERED);
    std::string aid; if (!q.is_object() || !ReqStr(q, "execution_attempt_id", aid) || !IsId128(aid)) return (out_detail = "invalid_execution_attempt_id", StageStoreStatus::INVALID_PAYLOAD);
    const auto it = impl_->exec_receipts.find(aid); return (it == impl_->exec_receipts.end()) ? (out_detail = "execution_receipt_not_found", StageStoreStatus::NOT_FOUND) : (out_rcpt = it->second, StageStoreStatus::OK);
} catch (...) { return (out_detail = "query_exec_receipt_exception", StageStoreStatus::INVALID_PAYLOAD); }
}  // namespace robotcontroller::ipc
