// Non-RT 06-E Instance-Keyed Calibration SSoT Registry & Dual-CAS Transaction Store (R3B-W3-D1).
#include "robotcontroller/planning/CalibrationSetRegistry.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <mutex>
#include <vector>

namespace robotcontroller::planning {
std::string ComputeSha256Hex(const void* data, std::size_t size);
namespace detail {
std::filesystem::path ToLongSafePath(const std::filesystem::path& p);
bool CheckDirChainSafe(const std::filesystem::path& root, std::initializer_list<std::string_view> subdirs, bool allow_missing) noexcept;
}  // namespace detail
namespace {
using JSt = TeachingJournalStatus; using JSg = TeachingJournalStage; using PSt = CalibrationPublishStatus;
static_assert(sizeof(double) == 8u && std::numeric_limits<double>::is_iec559, "weldstudio.fp/1 requires IEEE-754 binary64");
constexpr uint64_t kMaxU53 = 9007199254740991ULL;
constexpr std::size_t kMaxCalibFileBytes = 524288u, kMaxPublishJsonBytes = 65536u;
constexpr double kMaxTcpMm = 5000.0, kMaxTcpRpyRad = 4.0 * 3.14159265358979323846 + 1.0e-6;

double CleanZ(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
double Norm3(const std::array<double, 3>& v) noexcept { return std::hypot(v[0], std::hypot(v[1], v[2])); }
bool IsHex64(std::string_view s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
bool IsAlnum(unsigned char c) noexcept { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); }
bool IsDosDev(std::string_view s) noexcept {
    if (s.size() != 3u && s.size() != 4u) return false;
    char u[4]{}; for (std::size_t i = 0; i < s.size(); ++i) u[i] = (s[i] >= 'a' && s[i] <= 'z') ? static_cast<char>(s[i] - 32) : s[i];
    const std::string_view sv(u, s.size());
    return (sv.size() == 3u) ? (sv == "CON" || sv == "PRN" || sv == "AUX" || sv == "NUL")
                             : ((sv.substr(0, 3) == "COM" || sv.substr(0, 3) == "LPT") && sv[3] >= '1' && sv[3] <= '9');
}
bool IsId128(std::string_view s) noexcept {
    if (s.empty() || s.size() > 128u || !IsAlnum(static_cast<unsigned char>(s[0])) || IsDosDev(s)) return false;
    for (unsigned char c : s) if (!(IsAlnum(c) || c == '_' || c == '-')) return false;
    return true;
}
bool OnlyAllowedKeys(const nlohmann::json& obj, std::initializer_list<const char*> allowed) noexcept {
    if (!obj.is_object()) return false;
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        bool ok = false; for (const char* k : allowed) if (it.key() == k) { ok = true; break; }
        if (!ok) return false;
    }
    return true;
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true);
}
bool ReqBool(const nlohmann::json& j, const char* k, bool& o) {
    const auto it = j.find(k); return it != j.end() && it->is_boolean() && (o = it->get<bool>(), true);
}
bool ReqId128(const nlohmann::json& j, const char* k, std::string& o) { return ReqStr(j, k, o) && IsId128(o); }
bool ReqHex64(const nlohmann::json& j, const char* k, std::string& o) { return ReqStr(j, k, o) && IsHex64(o); }
bool ReqU53(const nlohmann::json& j, const char* k, uint64_t& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) return (o = it->get<uint64_t>()) <= kMaxU53;
    const int64_t v = it->get<int64_t>(); return v >= 0 && static_cast<uint64_t>(v) <= kMaxU53 && (o = static_cast<uint64_t>(v), true);
}
bool ReqNum(const nlohmann::json& j, const char* k, double lo, double hi, double& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_number()) return false;
    const double v = it->get<double>(); return std::isfinite(v) && v >= lo && v <= hi && (o = CleanZ(v), true);
}
template <std::size_t N> bool ReqVec(const nlohmann::json& j, const char* k, double lo, double hi, std::array<double, N>& o) {
    const auto it = j.find(k); if (it == j.end() || !it->is_array() || it->size() != N) return false;
    for (std::size_t i = 0; i < N; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>(); if (!std::isfinite(v) || v < lo || v > hi) return false;
        o[i] = CleanZ(v);
    }
    return true;
}
bool ReqFalse(const nlohmann::json& j, const char* k) { bool b = true; return ReqBool(j, k, b) && !b; }
bool ParseStrictJson(std::string_view raw, nlohmann::json& out_doc) noexcept {
    try {
        std::string canon;
        if (CanonicalizeTeachingJsonStrict(raw, canon, nullptr) != TeachingHashStatus::OK) return false;
        out_doc = nlohmann::json::parse(canon, nullptr, false);
        return !out_doc.is_discarded() && out_doc.is_object();
    } catch (...) { return false; }
}
bool HashCanonJson(const nlohmann::json& j, std::string& out_sha, std::string* out_canon = nullptr) noexcept {
    try {
        std::string c;
        if (CanonicalizeTeachingJsonStrict(j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), c, &out_sha) !=
                TeachingHashStatus::OK || out_sha.size() != 64u) return false;
        if (out_canon != nullptr) *out_canon = std::move(c);
        return true;
    } catch (...) { return false; }
}
nlohmann::json MakeGenesisSetJson() {
    return {{"bindings", nlohmann::json::object()}, {"domain", "robotcontroller.calibration-set/1"},
            {"frames", nlohmann::json::object()}, {"laser_planes", nlohmann::json::object()},
            {"positioners", nlohmann::json::object()}, {"sensors", nlohmann::json::object()},
            {"sync_delays", nlohmann::json::object()}, {"tools", nlohmann::json::object()}};
}
bool IsValidCalibrationSetShape(const nlohmann::json& cs) noexcept {
    if (!cs.is_object()) return false;
    std::string dom;
    if (!ReqStr(cs, "domain", dom) || dom != "robotcontroller.calibration-set/1") return false;
    for (const char* k : {"bindings", "frames", "laser_planes", "positioners", "sensors", "sync_delays", "tools"}) {
        const auto it = cs.find(k); if (it == cs.end() || !it->is_object()) return false;
    }
    return true;
}
std::string FormatRevFile(uint64_t rev) {
    char buf[48]{}; std::snprintf(buf, sizeof(buf), "rev_%06llu.json", static_cast<unsigned long long>(rev)); return std::string(buf);
}
std::array<double, 9> RpyZyxToMat3(const std::array<double, 3>& r) noexcept {
    const double cr = std::cos(r[0]), sr = std::sin(r[0]), cp = std::cos(r[1]), sp = std::sin(r[1]), cy = std::cos(r[2]), sy = std::sin(r[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr};
}
bool QuatXyzwToMat3AndRpy(const std::array<double, 4>& q, std::array<double, 9>& out_m, std::array<double, 3>& out_rpy) noexcept {
    const double n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!std::isfinite(n2) || std::fabs(std::sqrt(n2) - 1.0) > 1.0e-4) return false;
    const double inv = 1.0 / std::sqrt(n2), x = q[0] * inv, y = q[1] * inv, z = q[2] * inv, w = q[3] * inv;
    out_m = {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
             2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
             2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)};
    const double cp = std::hypot(out_m[0], out_m[3]), pitch = std::atan2(-out_m[6], cp);
    const double yaw = (cp > 1.0e-15) ? std::atan2(out_m[3], out_m[0]) : 0.0, cy = std::cos(yaw), sy = std::sin(yaw);
    const double roll = std::atan2(sy * out_m[2] - cy * out_m[5], cy * out_m[4] - sy * out_m[1]);
    out_rpy = {CleanZ(roll), CleanZ(pitch), CleanZ(yaw)};
    return std::isfinite(out_rpy[0]) && std::isfinite(out_rpy[1]) && std::isfinite(out_rpy[2]);
}
bool ResolvePose6D(const nlohmann::json& pp, std::array<double, 3>& out_xyz, std::array<double, 3>& out_rpy,
                   std::array<double, 16>& out_tf, double max_norm_mm = 1.0e7, double max_abs_rpy = 1.0e6) {
    if (!ReqVec<3>(pp, "translation_mm", -1.0e6, 1.0e6, out_xyz) || Norm3(out_xyz) > max_norm_mm) return false;
    const bool has_q = pp.contains("rotation_xyzw"), has_r = pp.contains("rpy_rad");
    if (!has_q && !has_r) return false;
    std::array<double, 9> m{};
    if (has_r && (!ReqVec<3>(pp, "rpy_rad", -max_abs_rpy, max_abs_rpy, out_rpy) || (m = RpyZyxToMat3(out_rpy), false))) return false;
    if (has_q) {
        std::array<double, 4> q{}; std::array<double, 9> mq{}; std::array<double, 3> rq{};
        if (!ReqVec<4>(pp, "rotation_xyzw", -1.0001, 1.0001, q) || !QuatXyzwToMat3AndRpy(q, mq, rq)) return false;
        if (has_r) {
            double sq = 0.0; for (std::size_t i = 0; i < 9u; ++i) { const double d = m[i] - mq[i]; sq += d * d; }
            if (std::sqrt(sq) > 1.0e-3) return false;
        } else { m = mq; out_rpy = rq; }
    }
    for (double r : out_rpy) if (std::fabs(r) > max_abs_rpy) return false;
    out_tf = {CleanZ(m[0]), CleanZ(m[1]), CleanZ(m[2]), out_xyz[0], CleanZ(m[3]), CleanZ(m[4]), CleanZ(m[5]), out_xyz[1],
              CleanZ(m[6]), CleanZ(m[7]), CleanZ(m[8]), out_xyz[2], 0.0, 0.0, 0.0, 1.0};
    std::array<double, 16> inv{}; double err = 1.0;
    return adapters::VerifyRigidTransformAndInverse(out_tf, inv, err);
}
bool ValidateEventJson(std::string_view raw, std::string_view bkey, std::string_view cmd_id,
                       std::string& out_req_sha, CalibrationPublishReceipt& out_rec) noexcept {
    nlohmann::json doc; std::string schema, dcid;
    if (!ParseStrictJson(raw, doc) || !ReqStr(doc, "schema", schema) || schema != "robotcontroller.calibration_event/1" ||
        !ReqId128(doc, "command_id", dcid) || dcid != cmd_id || !ReqHex64(doc, "request_sha256", out_req_sha) ||
        !doc.contains("receipt") || !doc["receipt"].is_object()) return false;
    const auto& r = doc["receipt"];
    if (!ReqId128(r, "command_id", out_rec.command_id) || out_rec.command_id != cmd_id ||
        !ReqId128(r, "proposal_id", out_rec.proposal_id) || !ReqHex64(r, "binding_key_sha256", out_rec.binding_key_sha256) ||
        out_rec.binding_key_sha256 != bkey || !ReqStr(r, "calibration_kind", out_rec.calibration_kind) ||
        !ReqId128(r, "subject_id", out_rec.subject_id) || !ReqU53(r, "revision", out_rec.revision) || out_rec.revision == 0ULL ||
        !ReqHex64(r, "content_sha256", out_rec.content_sha256) || !ReqHex64(r, "artifact_sha256", out_rec.artifact_sha256)) return false;
    out_rec.receipt_json = r.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    out_rec.idempotent_replay = true;
    return true;
}
PSt LoadBaseTool(const std::string& subj_id, ToolCatalogRegistry* opt_cat, const nlohmann::json& cur_set,
                 const nlohmann::json& tool_revs, ToolEntry& out_te, bool& out_found) {
    out_te = {}; out_found = false;
    if (opt_cat != nullptr) {
        const auto fs = opt_cat->FindTool(subj_id, out_te);
        if (fs == CatalogStatus::OK) { out_found = true; return PSt::OK; }
        if (fs != CatalogStatus::NOT_FOUND) return (fs == CatalogStatus::PARSE_ERROR) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR;
    }
    const auto& tools = cur_set["tools"];
    if (!tools.contains(subj_id)) return PSt::OK;
    const auto& tj = tools[subj_id];
    if (!tj.is_object()) return PSt::CORRUPT_REGISTRY;
    std::string fid, desc, osrc; bool oknown = true; uint64_t trev = 1ULL;
    if (!ReqStr(tj, "frame_id", fid) || fid != "base" || !ReqStr(tj, "description", desc) || desc.size() > 256u ||
        !ReqVec<3>(tj, "tcp_xyz_mm", -1.0e6, 1.0e6, out_te.tcp_xyz_mm) || !ReqVec<3>(tj, "tcp_rpy_rad", -1.0e6, 1.0e6, out_te.tcp_rpy_rad) ||
        !ReqBool(tj, "orientation_known", oknown) ||
        (tj.contains("orientation_source_sha256") && (!ReqStr(tj, "orientation_source_sha256", osrc) || (!osrc.empty() && !IsHex64(osrc)))) ||
        (tool_revs.contains(subj_id) && (!ReqU53(tool_revs, subj_id.c_str(), trev) || trev == 0ULL)))
        return PSt::CORRUPT_REGISTRY;
    out_te.tcp_id = subj_id; out_te.frame_id = fid; out_te.description = std::move(desc);
    out_te.tool_revision = trev; out_te.orientation_known = oknown; out_te.orientation_source_sha256 = std::move(osrc);
    out_found = true; return PSt::OK;
}
}  // namespace

const char* ToString(CalibrationPublishStatus s) noexcept {
    static constexpr const char* kNames[] = {"OK", "INVALID_PAYLOAD", "SAFETY_LOCK_VIOLATION", "BINDING_MISMATCH",
        "REVISION_CONFLICT", "DEPENDENCY_STALE", "IDEMPOTENCY_KEY_REUSED", "SAFETY_TCP_MISMATCH", "NOT_FOUND", "CORRUPT_REGISTRY", "IO_ERROR"};
    return static_cast<unsigned>(s) < 11u ? kNames[static_cast<unsigned>(s)] : "UNKNOWN";
}
bool IsSupportedMountFrame(std::string_view mf) noexcept { return mf == "flange" || mf == "world_fixed" || mf == "cell_frame"; }
std::string ComputeInstanceBindingKeySha256(std::string_view robot_id, std::string_view serial_hex64, uint64_t mount_rev) {
    if (!IsId128(robot_id) || !IsHex64(serial_hex64) || mount_rev > kMaxU53) return {};
    static constexpr std::string_view kHdr = "weldstudio.fp/1", kDom = "robotcontroller.binding-key/1";
    std::vector<uint8_t> buf; buf.reserve(160u);
    buf.insert(buf.end(), kHdr.begin(), kHdr.end()); buf.push_back(0u);
    buf.insert(buf.end(), kDom.begin(), kDom.end()); buf.push_back(0u);
    auto u32 = [&](uint32_t v) { for (int s = 24; s >= 0; s -= 8) buf.push_back(static_cast<uint8_t>((v >> static_cast<unsigned>(s)) & 0xFFu)); };
    auto str = [&](std::string_view s) { buf.push_back('s'); u32(static_cast<uint32_t>(s.size())); buf.insert(buf.end(), s.begin(), s.end()); };
    buf.push_back('a'); u32(3u); str(robot_id); str(serial_hex64);
    const double d = static_cast<double>(mount_rev); uint64_t bits = 0; std::memcpy(&bits, &d, sizeof(bits));
    buf.push_back('d'); for (int i = 7; i >= 0; --i) buf.push_back(static_cast<uint8_t>((bits >> (i * 8)) & 0xFFu));
    return ComputeSha256Hex(buf.data(), buf.size());
}
std::string CalibrationSetRegistry::GenesisContentSha256() { std::string sha; return HashCanonJson(MakeGenesisSetJson(), sha) ? sha : std::string{}; }

struct CalibrationSetRegistry::Impl {
    std::filesystem::path tools_root;
    ITeachingJournalStorageOps& ops;
    mutable std::mutex mtx;
    Impl(std::filesystem::path root, ITeachingJournalStorageOps* c)
        : tools_root(std::move(root)), ops(c != nullptr ? *c : TeachingTransactionJournal::DefaultOsStorageOps()) {}
    std::filesystem::path InstanceDir(std::string_view bkey) const {
        return detail::ToLongSafePath(tools_root / "instances" / std::string(bkey));
    }
    PSt LoadAndRecoverLocked(std::string_view bkey, CalibrationSetHead& out_head, nlohmann::json& out_set, nlohmann::json* out_trevs, std::string* det) const {
        auto set_d = [&](const char* m) { if (det != nullptr) *det = m; };
        if (!IsHex64(bkey) || tools_root.empty()) { set_d("invalid_binding_key_or_root"); return PSt::INVALID_PAYLOAD; }
        if (!detail::CheckDirChainSafe(tools_root, {"instances", bkey}, true)) { set_d("unsafe_instance_directory"); return PSt::CORRUPT_REGISTRY; }
        const auto idir = InstanceDir(bkey);
        std::string raw_act;
        const auto ast = ops.ReadRegularFile(idir / "active.json", kMaxCalibFileBytes, raw_act, det);
        if (ast == JSt::NOT_FOUND) {
            const std::string gsha = GenesisContentSha256();
            if (!IsHex64(gsha)) { set_d("genesis_hash_failed"); return PSt::IO_ERROR; }
            out_set = MakeGenesisSetJson(); if (out_trevs != nullptr) *out_trevs = nlohmann::json::object();
            out_head = {std::string(bkey), gsha, "", "", 0ULL, 0ULL, 0ULL, 0ULL};
            return PSt::OK;
        }
        if (ast != JSt::OK) return (ast == JSt::CORRUPT_JOURNAL) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR;
        nlohmann::json adoc; std::string schema, abk, csha, tcsha, lcmd, cref; uint64_t rev = 0, tcrev = 0, srev = 0, mrev = 0;
        if (!ParseStrictJson(raw_act, adoc) || !ReqStr(adoc, "schema", schema) || schema != "robotcontroller.calibration_active_head/1" ||
            !ReqHex64(adoc, "binding_key_sha256", abk) || abk != bkey || !ReqU53(adoc, "registry_revision", rev) || rev == 0ULL ||
            !ReqHex64(adoc, "registry_content_sha256", csha) || !ReqStr(adoc, "calibration_set_ref", cref) || cref != ("artifacts/" + csha + ".json") ||
            !ReqU53(adoc, "tool_catalog_revision", tcrev) || !ReqHex64(adoc, "tool_catalog_sha256", tcsha) ||
            !ReqU53(adoc, "setup_revision", srev) || !ReqU53(adoc, "maintenance_revision", mrev) || !ReqId128(adoc, "last_command_id", lcmd)) {
            set_d("corrupt_active_head"); return PSt::CORRUPT_REGISTRY;
        }
        if (!detail::CheckDirChainSafe(tools_root, {"instances", bkey, "registry"}, false) ||
            !detail::CheckDirChainSafe(tools_root, {"instances", bkey, "artifacts"}, false) ||
            !detail::CheckDirChainSafe(tools_root, {"instances", bkey, "events"}, false)) {
            set_d("unsafe_instance_subdir"); return PSt::CORRUPT_REGISTRY;
        }
        std::string raw_rev, raw_art, rsch, rbk, rcsha, rcmd, ver_sha, art_sha; uint64_t rrev = 0;
        if (ops.ReadRegularFile(idir / "registry" / FormatRevFile(rev), kMaxCalibFileBytes, raw_rev, det) != JSt::OK ||
            ops.ReadRegularFile(idir / "artifacts" / (csha + ".json"), kMaxCalibFileBytes, raw_art, det) != JSt::OK) {
            set_d("missing_committed_revision_or_artifact"); return PSt::CORRUPT_REGISTRY;
        }
        nlohmann::json rdoc, artdoc;
        if (!ParseStrictJson(raw_rev, rdoc) || !ParseStrictJson(raw_art, artdoc) ||
            !ReqStr(rdoc, "schema", rsch) || rsch != "robotcontroller.calibration_registry_rev/1" ||
            !ReqHex64(rdoc, "binding_key_sha256", rbk) || rbk != bkey || !ReqU53(rdoc, "revision", rrev) || rrev != rev ||
            !ReqHex64(rdoc, "content_sha256", rcsha) || rcsha != csha || !ReqId128(rdoc, "command_id", rcmd) || rcmd != lcmd ||
            !rdoc.contains("calibration_set") || !IsValidCalibrationSetShape(rdoc["calibration_set"]) ||
            !HashCanonJson(rdoc["calibration_set"], ver_sha) || ver_sha != csha || !HashCanonJson(artdoc, art_sha) || art_sha != csha) {
            set_d("committed_content_sha256_mismatch"); return PSt::CORRUPT_REGISTRY;
        }
        const auto ev_final = idir / "events" / (lcmd + ".json"); std::string dummy, raw_intent, ireq;
        const auto est = ops.ReadRegularFile(ev_final, kMaxCalibFileBytes, dummy, nullptr);
        if (est == JSt::NOT_FOUND) {
            const auto ist = ops.ReadRegularFile(idir / "events" / (lcmd + ".intent.json"), kMaxCalibFileBytes, raw_intent, det);
            if (ist != JSt::OK) { set_d("missing_committed_intent"); return (ist == JSt::NOT_FOUND || ist == JSt::CORRUPT_JOURNAL) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR; }
            CalibrationPublishReceipt irec{};
            if (!ValidateEventJson(raw_intent, bkey, lcmd, ireq, irec) || irec.revision != rev || irec.content_sha256 != csha || irec.artifact_sha256 != csha) {
                set_d("corrupt_committed_intent"); return PSt::CORRUPT_REGISTRY;
            }
            if (ops.WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, ev_final, raw_intent, det) != JSt::OK) {
                set_d("receipt_heal_failed"); return PSt::IO_ERROR;
            }
        } else if (est != JSt::OK) {
            set_d("corrupt_committed_event"); return (est == JSt::CORRUPT_JOURNAL) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR;
        }
        if (rdoc.contains("tool_revisions") && !rdoc["tool_revisions"].is_object()) { set_d("corrupt_tool_revisions"); return PSt::CORRUPT_REGISTRY; }
        out_set = std::move(rdoc["calibration_set"]);
        if (out_trevs != nullptr) *out_trevs = rdoc.contains("tool_revisions") ? std::move(rdoc["tool_revisions"]) : nlohmann::json::object();
        out_head = {abk, csha, tcsha, lcmd, rev, tcrev, srev, mrev};
        return PSt::OK;
    }
    PSt ReadCommittedEventLocked(std::string_view bkey, std::string_view cmd_id, std::string& out_req_sha, CalibrationPublishReceipt& out_rec) const {
        if (!detail::CheckDirChainSafe(tools_root, {"instances", bkey, "events"}, true)) return PSt::CORRUPT_REGISTRY;
        std::string raw;
        const auto st = ops.ReadRegularFile(InstanceDir(bkey) / "events" / (std::string(cmd_id) + ".json"), kMaxCalibFileBytes, raw, nullptr);
        if (st == JSt::NOT_FOUND) return PSt::NOT_FOUND;
        if (st != JSt::OK) return (st == JSt::CORRUPT_JOURNAL) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR;
        return ValidateEventJson(raw, bkey, cmd_id, out_req_sha, out_rec) ? PSt::OK : PSt::CORRUPT_REGISTRY;
    }
};

CalibrationSetRegistry::CalibrationSetRegistry(std::filesystem::path tools_root, ITeachingJournalStorageOps* storage_ops)
    : impl_(std::make_unique<Impl>(std::move(tools_root), storage_ops)) {}
CalibrationSetRegistry::~CalibrationSetRegistry() noexcept = default;
void CalibrationSetRegistry::ConfigureRoot(std::filesystem::path tools_root) { std::lock_guard<std::mutex> lk(impl_->mtx); impl_->tools_root = std::move(tools_root); }
std::filesystem::path CalibrationSetRegistry::ToolsRoot() const { std::lock_guard<std::mutex> lk(impl_->mtx); return impl_->tools_root; }

CalibrationPublishStatus CalibrationSetRegistry::LoadHead(std::string_view bkey, CalibrationSetHead& out_head, std::string* det) const {
    try { std::lock_guard<std::mutex> lk(impl_->mtx); nlohmann::json unused_set; return impl_->LoadAndRecoverLocked(bkey, out_head, unused_set, nullptr, det); }
    catch (...) { if (det != nullptr) *det = "registry_exception"; return PSt::CORRUPT_REGISTRY; }
}
CalibrationPublishStatus CalibrationSetRegistry::QueryReceipt(std::string_view bkey, std::string_view cmd_id,
                                                              CalibrationPublishReceipt& out_rec, std::string* det) const {
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx); out_rec = {};
        if (!IsHex64(bkey) || !IsId128(cmd_id)) { if (det != nullptr) *det = "invalid_binding_key_or_command_id"; return PSt::INVALID_PAYLOAD; }
        CalibrationSetHead head{}; nlohmann::json cur_set; std::string req_sha;
        if (const auto hs = impl_->LoadAndRecoverLocked(bkey, head, cur_set, nullptr, det); hs != PSt::OK) return hs;
        const auto rs = impl_->ReadCommittedEventLocked(bkey, cmd_id, req_sha, out_rec);
        if (rs == PSt::NOT_FOUND && det != nullptr) *det = "receipt_not_found";
        return rs;
    } catch (...) { if (det != nullptr) *det = "registry_exception"; return PSt::CORRUPT_REGISTRY; }
}

CalibrationPublishStatus CalibrationSetRegistry::PublishFromJson(std::string_view raw_publish_json, const CalibrationPreconditions& pre,
                                                                 ToolCatalogRegistry* opt_tool_catalog, CalibrationPublishMutation& out_mut,
                                                                 CalibrationPublishReceipt& out_receipt, CalibrationSetHead& out_current_head,
                                                                 std::string& out_detail) {
    try {
        std::lock_guard<std::mutex> lk(impl_->mtx);
        out_mut = {}; out_receipt = {}; out_current_head = {}; out_detail.clear();
        std::string req_canon, req_sha;
        if (raw_publish_json.empty() || raw_publish_json.size() > kMaxPublishJsonBytes ||
            CanonicalizeTeachingJsonStrict(raw_publish_json, req_canon, &req_sha) != TeachingHashStatus::OK || req_sha.size() != 64u) {
            out_detail = "invalid_or_oversize_publish_json"; return PSt::INVALID_PAYLOAD;
        }
        const auto j = nlohmann::json::parse(req_canon, nullptr, false);
        if (j.is_discarded() || !OnlyAllowedKeys(j, {"schema", "command_id", "proposal_id", "proposal_content_sha256",
            "binding_key_sha256", "bundle_content_hashes", "calibration_kind", "mount_frame", "expected_revision",
            "expected_content_sha256", "expected_tool_catalog_revision", "expected_tool_catalog_sha256", "expected_cell_digest",
            "expected_setup_revision", "expected_maintenance_revision", "mastership_lease_id", "proposal_payload",
            "live_acquisition", "hardware_validated", "live_arc_execution_authorized", "physical_metrology_qualified"})) {
            out_detail = "unexpected_or_malformed_top_level_fields"; return PSt::INVALID_PAYLOAD;
        }
        if (!ReqFalse(j, "hardware_validated") || !ReqFalse(j, "live_arc_execution_authorized") ||
            !ReqFalse(j, "physical_metrology_qualified") || (j.contains("live_acquisition") && !ReqFalse(j, "live_acquisition"))) {
            out_detail = "safety_qualification_flags_must_be_false"; return PSt::SAFETY_LOCK_VIOLATION;
        }
        std::string schema, cmd_id, prop_id, prop_sha, bkey, kind, mframe, exp_csha, exp_tcsha, exp_cdig, lease_id;
        uint64_t exp_rev = 0, exp_tcrev = 0, exp_srev = 0, exp_mrev = 0;
        if (!ReqStr(j, "schema", schema) || schema != "robotcontroller.calibration_publish/1" ||
            !ReqId128(j, "command_id", cmd_id) || !ReqId128(j, "proposal_id", prop_id) || !ReqHex64(j, "proposal_content_sha256", prop_sha) ||
            !ReqHex64(j, "binding_key_sha256", bkey) || !ReqStr(j, "calibration_kind", kind) || !ReqStr(j, "mount_frame", mframe) ||
            !IsSupportedMountFrame(mframe) || !ReqU53(j, "expected_revision", exp_rev) || !ReqHex64(j, "expected_content_sha256", exp_csha) ||
            !ReqU53(j, "expected_tool_catalog_revision", exp_tcrev) || !ReqHex64(j, "expected_tool_catalog_sha256", exp_tcsha) ||
            !ReqHex64(j, "expected_cell_digest", exp_cdig) || !ReqU53(j, "expected_setup_revision", exp_srev) ||
            !ReqU53(j, "expected_maintenance_revision", exp_mrev) || !ReqId128(j, "mastership_lease_id", lease_id) ||
            !j.contains("proposal_payload") || !j["proposal_payload"].is_object()) {
            out_detail = "invalid_required_publish_fields"; return PSt::INVALID_PAYLOAD;
        }
        if (j.contains("bundle_content_hashes")) {
            const auto& bh = j["bundle_content_hashes"];
            if (!bh.is_array() || bh.size() > 32u) { out_detail = "invalid_bundle_content_hashes"; return PSt::INVALID_PAYLOAD; }
            for (const auto& h : bh) if (!h.is_string() || !IsHex64(h.get_ref<const std::string&>())) { out_detail = "invalid_bundle_hash_entry"; return PSt::INVALID_PAYLOAD; }
        }
        const auto& pp = j["proposal_payload"];
        std::string subj_id, frame_id, opt_base_sha, opt_osrc_sha;
        double rms_err = 0.0, max_err = 0.0; uint64_t inliers = 0, samples = 4ULL;
        const bool has_rms = pp.contains("rms_error_mm"), has_max = pp.contains("max_error_mm"), has_samp = pp.contains("sample_count");
        if (!ReqId128(pp, "subject_id", subj_id) || !ReqId128(pp, "frame_id", frame_id) ||
            (has_rms && !ReqNum(pp, "rms_error_mm", 0.0, 1000.0, rms_err)) || (has_max && !ReqNum(pp, "max_error_mm", 0.0, 1000.0, max_err)) ||
            (has_rms && has_max && max_err + 1.0e-9 < rms_err) ||
            (pp.contains("inlier_count") && (!ReqU53(pp, "inlier_count", inliers) || inliers > 100000ULL)) ||
            (has_samp && (!ReqU53(pp, "sample_count", samples) || samples > 100000ULL)) ||
            (pp.contains("base_tool_sha256") && !ReqHex64(pp, "base_tool_sha256", opt_base_sha)) ||
            (pp.contains("orientation_source_sha256") && !ReqHex64(pp, "orientation_source_sha256", opt_osrc_sha))) {
            out_detail = "invalid_proposal_payload_fields"; return PSt::INVALID_PAYLOAD;
        }
        auto allow_pp = [&](std::initializer_list<const char*> ks) { return OnlyAllowedKeys(pp, ks); };
        const bool kind_keys_ok =
            (kind == "TCP_XYZ_4PT" && allow_pp({"subject_id", "frame_id", "translation_mm", "base_tool_sha256", "orientation_source_sha256", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"})) ||
            (kind == "TCP_ABC_ORIENT" && allow_pp({"subject_id", "frame_id", "translation_mm", "rotation_xyzw", "rpy_rad", "base_tool_sha256", "orientation_source_sha256", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"})) ||
            ((kind == "BASE_4PT" || kind == "HAND_EYE_AX_XB") && allow_pp({"subject_id", "frame_id", "translation_mm", "rotation_xyzw", "rpy_rad", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"})) ||
            (kind == "LASER_PLANE_EXTRINSICS" && allow_pp({"subject_id", "frame_id", "normal", "offset_mm", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"})) ||
            (kind == "SYNC_DELAY" && allow_pp({"subject_id", "frame_id", "delay_ms", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"})) ||
            (kind == "POSITIONER_BENCH_FRAME" && allow_pp({"subject_id", "frame_id", "translation_mm", "rotation_xyzw", "rpy_rad", "axis_zero_offsets", "rms_error_mm", "max_error_mm", "inlier_count", "sample_count"}));
        if (!kind_keys_ok) { out_detail = "unsupported_kind_or_unexpected_proposal_fields"; return PSt::INVALID_PAYLOAD; }

        nlohmann::json cur_set, tool_revs = nlohmann::json::object();
        if (const auto hs = impl_->LoadAndRecoverLocked(bkey, out_current_head, cur_set, &tool_revs, &out_detail); hs != PSt::OK) return hs;
        std::string prev_req_sha;
        const auto es = impl_->ReadCommittedEventLocked(bkey, cmd_id, prev_req_sha, out_receipt);
        if (es == PSt::OK) {
            if (prev_req_sha != req_sha) { out_receipt = {}; out_detail = "command_id_reused_with_different_payload"; return PSt::IDEMPOTENCY_KEY_REUSED; }
            return PSt::OK;
        }
        if (es != PSt::NOT_FOUND) { out_detail = "event_receipt_read_failed"; return es; }
        {
            if (!detail::CheckDirChainSafe(impl_->tools_root, {"instances", bkey, "events"}, true)) { out_detail = "unsafe_events_dir"; return PSt::CORRUPT_REGISTRY; }
            std::string raw_int, ir_sha;
            const auto ist = impl_->ops.ReadRegularFile(impl_->InstanceDir(bkey) / "events" / (cmd_id + ".intent.json"), kMaxCalibFileBytes, raw_int, nullptr);
            if (ist == JSt::OK) {
                nlohmann::json idoc;
                if (!ParseStrictJson(raw_int, idoc) || !ReqHex64(idoc, "request_sha256", ir_sha)) { out_detail = "corrupt_pending_intent"; return PSt::CORRUPT_REGISTRY; }
                if (ir_sha != req_sha) { out_detail = "command_id_intent_reused_with_different_payload"; return PSt::IDEMPOTENCY_KEY_REUSED; }
            } else if (ist != JSt::NOT_FOUND) {
                out_detail = "intent_read_failed"; return (ist == JSt::CORRUPT_JOURNAL) ? PSt::CORRUPT_REGISTRY : PSt::IO_ERROR;
            }
        }
        if (!IsHex64(pre.active_binding_key_sha256) || bkey != pre.active_binding_key_sha256) { out_detail = "binding_key_sha256_mismatch"; return PSt::BINDING_MISMATCH; }
        if (exp_rev != out_current_head.revision || exp_csha != out_current_head.content_sha256) { out_detail = "calibration_set_dual_cas_conflict"; return PSt::REVISION_CONFLICT; }
        if (!IsHex64(pre.tool_catalog_sha256) || !IsHex64(pre.cell_digest) ||
            exp_tcrev != pre.tool_catalog_revision || exp_tcsha != pre.tool_catalog_sha256 ||
            exp_cdig != pre.cell_digest || exp_srev != pre.setup_revision || exp_mrev != pre.maintenance_revision) {
            out_detail = "dependency_token_precondition_stale"; return PSt::DEPENDENCY_STALE;
        }
        if (opt_tool_catalog != nullptr) {
            const std::string live_tc_sha = opt_tool_catalog->ContentSha256();
            if (!IsHex64(live_tc_sha) || pre.tool_catalog_revision != opt_tool_catalog->Revision() || pre.tool_catalog_sha256 != live_tc_sha) {
                out_detail = "live_tool_catalog_precondition_stale"; return PSt::DEPENDENCY_STALE;
            }
        }

        nlohmann::json next_set = cur_set, next_trevs = tool_revs;
        out_mut = {kind, subj_id, frame_id, mframe, false, false, false, {}, {}, {}};
        if (kind == "TCP_XYZ_4PT") {
            std::array<double, 3> xyz{};
            if (frame_id != "base" || !ReqVec<3>(pp, "translation_mm", -1.0e6, 1.0e6, xyz) || Norm3(xyz) > kMaxTcpMm) {
                out_detail = "invalid_tcp_xyz_4pt_translation"; return PSt::INVALID_PAYLOAD;
            }
            ToolEntry base_te{}; bool found_base = false;
            if (const auto bs = LoadBaseTool(subj_id, opt_tool_catalog, cur_set, tool_revs, base_te, found_base); bs != PSt::OK) { out_mut = {}; out_detail = "corrupt_base_tool"; return bs; }
            if (!found_base && !opt_osrc_sha.empty()) { out_mut = {}; out_detail = "orientation_source_forbidden_when_unknown"; return PSt::INVALID_PAYLOAD; }
            if (!opt_base_sha.empty() && (!found_base || ComputeToolEntrySha256(base_te) != opt_base_sha)) { out_mut = {}; out_detail = "base_tool_sha256_mismatch"; return PSt::DEPENDENCY_STALE; }
            if (found_base && !opt_osrc_sha.empty() && !base_te.orientation_source_sha256.empty() && base_te.orientation_source_sha256 != opt_osrc_sha) {
                out_mut = {}; out_detail = "orientation_source_sha256_conflict"; return PSt::DEPENDENCY_STALE;
            }
            ToolEntry te{subj_id, "base", (found_base && !base_te.description.empty()) ? base_te.description : "06-E XYZ_4PT calibrated TCP",
                         xyz, found_base ? base_te.tcp_rpy_rad : std::array<double, 3>{0.0, 0.0, 0.0},
                         found_base ? (base_te.tool_revision + 1ULL) : 1ULL, found_base ? base_te.orientation_known : false,
                         !opt_osrc_sha.empty() ? opt_osrc_sha : (found_base ? base_te.orientation_source_sha256 : std::string{})};
            if (pre.has_active_robot && subj_id == pre.active_tcp_id && !MatchesCertifiedSafetyTcp(te.tcp_xyz_mm, te.tcp_rpy_rad, pre.safety_cfg)) {
                out_mut = {}; out_detail = "cannot_overwrite_certified_active_tcp"; return PSt::SAFETY_TCP_MISMATCH;
            }
            next_set["tools"][subj_id] = {{"description", te.description}, {"frame_id", "base"}, {"orientation_known", te.orientation_known},
                                          {"orientation_source_sha256", te.orientation_source_sha256}, {"tcp_rpy_rad", te.tcp_rpy_rad}, {"tcp_xyz_mm", te.tcp_xyz_mm}};
            next_trevs[subj_id] = te.tool_revision;
            out_mut.updates_tool = true; out_mut.tool = std::move(te);
        } else if (kind == "TCP_ABC_ORIENT") {
            std::array<double, 3> xyz{}, rpy{}; std::array<double, 16> tf{};
            if (frame_id != "base" || !ResolvePose6D(pp, xyz, rpy, tf, kMaxTcpMm, kMaxTcpRpyRad)) { out_mut = {}; out_detail = "invalid_tcp_abc_orient_pose"; return PSt::INVALID_PAYLOAD; }
            ToolEntry base_te{}; bool found_base = false;
            if (const auto bs = LoadBaseTool(subj_id, opt_tool_catalog, cur_set, tool_revs, base_te, found_base); bs != PSt::OK) { out_mut = {}; out_detail = "corrupt_base_tool"; return bs; }
            if (!opt_base_sha.empty() && (!found_base || ComputeToolEntrySha256(base_te) != opt_base_sha)) { out_mut = {}; out_detail = "base_tool_sha256_mismatch"; return PSt::DEPENDENCY_STALE; }
            ToolEntry te{subj_id, "base", (found_base && !base_te.description.empty()) ? base_te.description : "06-E 6D ABC calibrated TCP",
                         xyz, rpy, found_base ? (base_te.tool_revision + 1ULL) : 1ULL, true, opt_osrc_sha};
            if (pre.has_active_robot && subj_id == pre.active_tcp_id && !MatchesCertifiedSafetyTcp(te.tcp_xyz_mm, te.tcp_rpy_rad, pre.safety_cfg)) {
                out_mut = {}; out_detail = "cannot_overwrite_certified_active_tcp"; return PSt::SAFETY_TCP_MISMATCH;
            }
            next_set["tools"][subj_id] = {{"description", te.description}, {"frame_id", "base"}, {"orientation_known", true},
                                          {"orientation_source_sha256", te.orientation_source_sha256}, {"tcp_rpy_rad", te.tcp_rpy_rad}, {"tcp_xyz_mm", te.tcp_xyz_mm}};
            next_trevs[subj_id] = te.tool_revision;
            out_mut.updates_tool = true; out_mut.tool = std::move(te);
        } else if (kind == "BASE_4PT") {
            std::array<double, 3> xyz{}, rpy{}; std::array<double, 16> tf{};
            if (subj_id == "base" || frame_id != "base" || !ResolvePose6D(pp, xyz, rpy, tf)) { out_mut = {}; out_detail = "invalid_base_4pt_pose"; return PSt::INVALID_PAYLOAD; }
            out_mut.updates_frame = true; out_mut.frame = {subj_id, "base", "06-E published workpiece frame", tf};
            next_set["frames"][subj_id] = {{"parent_id", "base"}, {"rpy_rad", rpy}, {"transform_parent_to_frame", tf}, {"translation_mm", xyz}};
        } else if (kind == "HAND_EYE_AX_XB") {
            std::array<double, 3> xyz{}, rpy{}; std::array<double, 16> tf{};
            if ((has_samp && samples < 4ULL) || !ResolvePose6D(pp, xyz, rpy, tf, kMaxTcpMm)) { out_mut = {}; out_detail = "invalid_hand_eye_pose"; return PSt::INVALID_PAYLOAD; }
            out_mut.updates_sensor = true;
            out_mut.sensor = {subj_id, mframe, tf, rms_err, max_err, 0.0, 1.0, static_cast<std::size_t>(samples), true};
            next_set["sensors"][subj_id] = {{"T_mount_sensor", tf}, {"frame_id", frame_id}, {"mount_frame", mframe}, {"rpy_rad", rpy}, {"translation_mm", xyz}};
        } else if (kind == "LASER_PLANE_EXTRINSICS") {
            std::array<double, 3> n{}; double d = 0.0;
            if (!ReqVec<3>(pp, "normal", -1.0e6, 1.0e6, n) || !ReqNum(pp, "offset_mm", -1.0e6, 1.0e6, d)) { out_mut = {}; out_detail = "invalid_laser_plane_params"; return PSt::INVALID_PAYLOAD; }
            const double nm = Norm3(n);
            if (!std::isfinite(nm) || std::fabs(nm - 1.0) > 1.0e-4) { out_mut = {}; out_detail = "laser_plane_normal_not_unit"; return PSt::INVALID_PAYLOAD; }
            n = {CleanZ(n[0] / nm), CleanZ(n[1] / nm), CleanZ(n[2] / nm)}; d = CleanZ(d / nm);
            std::size_t dom = 0u;
            if (std::fabs(n[1]) > std::fabs(n[dom])) dom = 1u;
            if (std::fabs(n[2]) > std::fabs(n[dom])) dom = 2u;
            const double sgn = (n[dom] < 0.0) ? -1.0 : 1.0;
            n = {CleanZ(sgn * n[0]), CleanZ(sgn * n[1]), CleanZ(sgn * n[2])}; d = CleanZ(sgn * d);
            next_set["laser_planes"][subj_id] = {{"frame_id", frame_id}, {"mount_frame", mframe}, {"normal", n}, {"offset_mm", d}};
        } else if (kind == "SYNC_DELAY") {
            double delay_ms = 0.0;
            if (!ReqNum(pp, "delay_ms", -10000.0, 10000.0, delay_ms)) { out_mut = {}; out_detail = "invalid_sync_delay_ms"; return PSt::INVALID_PAYLOAD; }
            next_set["sync_delays"][subj_id] = {{"delay_ms", delay_ms}, {"frame_id", frame_id}, {"mount_frame", mframe}};
        } else {
            std::array<double, 3> xyz{}, rpy{}; std::array<double, 16> tf{};
            const bool any_pose = pp.contains("translation_mm") || pp.contains("rpy_rad") || pp.contains("rotation_xyzw"), has_zeros = pp.contains("axis_zero_offsets");
            if (!any_pose && !has_zeros) { out_mut = {}; out_detail = "positioner_requires_pose_or_zero_offsets"; return PSt::INVALID_PAYLOAD; }
            nlohmann::json pj{{"frame_id", frame_id}, {"mount_frame", mframe}};
            if (any_pose) {
                if (!ResolvePose6D(pp, xyz, rpy, tf)) { out_mut = {}; out_detail = "invalid_or_partial_positioner_pose"; return PSt::INVALID_PAYLOAD; }
                pj["translation_mm"] = xyz; pj["rpy_rad"] = rpy; pj["transform"] = tf;
            }
            if (has_zeros) {
                const auto& az = pp["axis_zero_offsets"];
                if (!az.is_array() || az.empty() || az.size() > 11u) { out_mut = {}; out_detail = "invalid_axis_zero_offsets"; return PSt::INVALID_PAYLOAD; }
                std::vector<double> zv; zv.reserve(az.size());
                for (const auto& v : az) {
                    if (!v.is_number() || !std::isfinite(v.get<double>()) || std::fabs(v.get<double>()) > 1.0e6) { out_mut = {}; out_detail = "invalid_axis_zero_offset_value"; return PSt::INVALID_PAYLOAD; }
                    zv.push_back(CleanZ(v.get<double>()));
                }
                pj["axis_zero_offsets"] = std::move(zv);
            }
            next_set["positioners"][subj_id] = std::move(pj);
        }

        if (out_current_head.revision >= kMaxU53) { out_mut = {}; out_detail = "revision_overflow"; return PSt::IO_ERROR; }
        std::string next_sha, next_canon;
        if (!HashCanonJson(next_set, next_sha, &next_canon)) { out_mut = {}; out_detail = "canonical_hash_failed"; return PSt::IO_ERROR; }
        if (!detail::CheckDirChainSafe(impl_->tools_root, {"instances", bkey, "artifacts"}, true) ||
            !detail::CheckDirChainSafe(impl_->tools_root, {"instances", bkey, "registry"}, true) ||
            !detail::CheckDirChainSafe(impl_->tools_root, {"instances", bkey, "events"}, true)) {
            out_mut = {}; out_detail = "unsafe_instance_write_dir"; return PSt::CORRUPT_REGISTRY;
        }
        const uint64_t next_rev = out_current_head.revision + 1ULL;
        const auto idir = impl_->InstanceDir(bkey);
        nlohmann::json rec_obj = {
            {"schema", "robotcontroller.calibration_receipt/1"}, {"status", "ACTIVE_PUBLISHED"}, {"command_id", cmd_id},
            {"proposal_id", prop_id}, {"proposal_content_sha256", prop_sha}, {"binding_key_sha256", bkey},
            {"calibration_kind", kind}, {"mount_frame", mframe}, {"subject_id", subj_id}, {"frame_id", frame_id},
            {"revision", next_rev}, {"content_sha256", next_sha}, {"artifact_sha256", next_sha}, {"mastership_lease_id", lease_id},
            {"hardware_validated", false}, {"live_acquisition", false}, {"live_arc_execution_authorized", false}, {"physical_metrology_qualified", false}
        };
        nlohmann::json rev_obj = {{"schema", "robotcontroller.calibration_registry_rev/1"}, {"binding_key_sha256", bkey},
            {"revision", next_rev}, {"content_sha256", next_sha}, {"command_id", cmd_id}, {"proposal_id", prop_id},
            {"calibration_set", next_set}, {"tool_revisions", next_trevs}};
        if (j.contains("bundle_content_hashes")) { rec_obj["bundle_content_hashes"] = j["bundle_content_hashes"]; rev_obj["bundle_content_hashes"] = j["bundle_content_hashes"]; }
        const std::string event_body = nlohmann::json{{"schema", "robotcontroller.calibration_event/1"}, {"command_id", cmd_id}, {"request_sha256", req_sha}, {"receipt", rec_obj}}.dump(2) + "\n";
        const std::string rev_body = rev_obj.dump(2) + "\n";
        const std::string act_body = nlohmann::json{{"schema", "robotcontroller.calibration_active_head/1"}, {"binding_key_sha256", bkey},
            {"registry_revision", next_rev}, {"registry_content_sha256", next_sha}, {"tool_catalog_revision", exp_tcrev}, {"tool_catalog_sha256", exp_tcsha},
            {"calibration_set_ref", "artifacts/" + next_sha + ".json"}, {"setup_revision", exp_srev}, {"maintenance_revision", exp_mrev}, {"last_command_id", cmd_id}}.dump(2) + "\n";
        if (impl_->ops.WriteAtomicAndSync(JSg::WRITE_FROZEN_RECORD, idir / "artifacts" / (next_sha + ".json"), next_canon + "\n", &out_detail) != JSt::OK ||
            impl_->ops.WriteAtomicAndSync(JSg::WRITE_FROZEN_RECORD, idir / "registry" / FormatRevFile(next_rev), rev_body, &out_detail) != JSt::OK ||
            impl_->ops.WriteAtomicAndSync(JSg::APPEND_COMMIT_INTENT, idir / "events" / (cmd_id + ".intent.json"), event_body, &out_detail) != JSt::OK ||
            impl_->ops.WriteAtomicAndSync(JSg::APPEND_COMMITTED_MARKER, idir / "active.json", act_body, &out_detail) != JSt::OK) {
            out_mut = {}; return PSt::IO_ERROR;
        }
        (void)impl_->ops.WriteAtomicAndSync(JSg::WRITE_APPROVAL_RECEIPT, idir / "events" / (cmd_id + ".json"), event_body, nullptr);
        out_current_head = {bkey, next_sha, exp_tcsha, cmd_id, next_rev, exp_tcrev, exp_srev, exp_mrev};
        out_receipt = {cmd_id, prop_id, bkey, kind, subj_id, next_rev, next_sha, next_sha, rec_obj.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace), false};
        return PSt::OK;
    } catch (...) { out_mut = {}; out_detail = "registry_exception"; return PSt::CORRUPT_REGISTRY; }
}
}  // namespace robotcontroller::planning
