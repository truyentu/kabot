#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingArtifactHasher.hpp"
#include "robotcontroller/planning/TeachingTransactionJournal.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <string_view>

namespace robotcontroller::planning {
namespace detail {
bool IsPathSafeNonSymlink(const std::filesystem::path& raw_p, bool expect_dir, bool allow_missing) noexcept;
std::filesystem::path ToLongSafePath(const std::filesystem::path& p) {
#ifdef _WIN32
    if (p.empty()) return p;
    std::error_code ec;
    const auto abs_p = (p.is_absolute() ? p : std::filesystem::absolute(p, ec)).lexically_normal();
    if (ec || abs_p.empty()) return p;
    std::wstring w = abs_p.wstring();
    for (wchar_t& ch : w) if (ch == L'/') ch = L'\\';
    if (w.size() >= 4u && w.compare(0, 4, L"\\\\?\\") == 0) return std::filesystem::path(w);
    if (w.size() >= 2u && w[0] == L'\\' && w[1] == L'\\') return std::filesystem::path(L"\\\\?\\UNC\\" + w.substr(2u));
    if (w.size() >= 3u && ((w[0] >= L'A' && w[0] <= L'Z') || (w[0] >= L'a' && w[0] <= L'z')) && w[1] == L':' && w[2] == L'\\')
        return std::filesystem::path(L"\\\\?\\" + w);
    return abs_p;
#else
    return p;
#endif
}
bool CheckDirChainSafe(const std::filesystem::path& root, std::initializer_list<std::string_view> subdirs, bool allow_missing) noexcept {
    try {
        if (root.empty()) return false;
        std::filesystem::path cur = ToLongSafePath(root);
        if (!IsPathSafeNonSymlink(cur, true, allow_missing)) return false;
        for (const std::string_view s : subdirs) {
            cur /= std::string(s);
            if (!IsPathSafeNonSymlink(cur, true, allow_missing)) return false;
        }
        return true;
    } catch (...) { return false; }
}
}  // namespace detail
namespace {
constexpr double kTcpMatchTol = 1e-9;
constexpr std::uintmax_t kMaxRegistryFileBytes = 262144u;
constexpr uint64_t kMaxRevisionNumber = 999999999999ULL;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
std::string PathUtf8(const std::filesystem::path& p) {
    const auto u8 = p.u8string();
    return std::string(u8.begin(), u8.end());
}
bool IsOrphanTempFile(const std::string& fn) noexcept {
    if (fn.size() >= 4u && fn.compare(fn.size() - 4u, 4u, ".tmp") == 0) return true;
    const auto pos = fn.find(".json.tmp.");
    if (pos == std::string::npos || pos + 10u >= fn.size()) return false;
    for (std::size_t i = pos + 10u; i < fn.size(); ++i) if (!((fn[i] >= '0' && fn[i] <= '9') || fn[i] == '_')) return false;
    return true;
}
bool IsDosDevice(const std::string& s) noexcept {
    if (s.size() != 3u && s.size() != 4u) return false;
    std::string u = s;
    for (char& c : u) if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 32);
    if (u.size() == 3u) return u == "CON" || u == "PRN" || u == "AUX" || u == "NUL";
    return (u.compare(0, 3, "COM") == 0 || u.compare(0, 3, "LPT") == 0) && u[3] >= '1' && u[3] <= '9';
}
bool AllFinite3(const std::array<double, 3>& a) noexcept {
    return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]);
}
bool SameGeom(const ToolEntry& a, const ToolEntry& b) noexcept {
    for (std::size_t i = 0; i < 3u; ++i) {
        if (std::fabs(a.tcp_xyz_mm[i] - b.tcp_xyz_mm[i]) > kTcpMatchTol ||
            std::fabs(a.tcp_rpy_rad[i] - b.tcp_rpy_rad[i]) > kTcpMatchTol) return false;
    }
    return a.frame_id == b.frame_id;
}
bool ParseRevFilename(const std::string& name, uint64_t& out_rev) noexcept {
    constexpr const char* kPrefix = "registry_rev_";
    constexpr const char* kSuffix = ".json";
    constexpr std::size_t kPreLen = 13u, kSufLen = 5u;
    if (name.size() <= kPreLen + kSufLen || name.compare(0, kPreLen, kPrefix) != 0 ||
        name.compare(name.size() - kSufLen, kSufLen, kSuffix) != 0) return false;
    const std::size_t digits = name.size() - kPreLen - kSufLen;
    if (digits == 0u || digits > 12u) return false;
    uint64_t val = 0;
    for (std::size_t i = 0; i < digits; ++i) {
        const char c = name[kPreLen + i];
        if (c < '0' || c > '9') return false;
        val = val * 10ULL + static_cast<uint64_t>(c - '0');
    }
    return val > 0ULL && (out_rev = val, true);
}
std::string FormatRevFilename(uint64_t rev) {
    char buf[48]{};
    std::snprintf(buf, sizeof(buf), "registry_rev_%06llu.json", static_cast<unsigned long long>(rev));
    return std::string(buf);
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool ReqArr3(const nlohmann::json& j, const char* k, std::array<double, 3>& out) {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_array() || it->size() != 3u) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        if (!(*it)[i].is_number()) return false;
        const double v = (*it)[i].get<double>();
        if (!std::isfinite(v)) return false;
        out[i] = CleanZero(v);
    }
    return true;
}
bool IsHex64Str(const std::string& s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
bool HashCanonStrict(const nlohmann::json& j, std::string& out_sha) noexcept {
    try {
        std::string canon;
        return CanonicalizeTeachingJsonStrict(j.dump(-1, ' ', false, nlohmann::json::error_handler_t::strict), canon, &out_sha) ==
                   TeachingHashStatus::OK && out_sha.size() == 64u;
    } catch (...) { return false; }
}
bool ParseStrictJson(std::string_view raw, nlohmann::json& out_doc) noexcept {
    try {
        std::string canon;
        if (CanonicalizeTeachingJsonStrict(raw, canon, nullptr) != TeachingHashStatus::OK) return false;
        out_doc = nlohmann::json::parse(canon, nullptr, false);
        return !out_doc.is_discarded() && out_doc.is_object();
    } catch (...) { return false; }
}
bool IsValidToolInput(const ToolEntry& e) noexcept {
    return IsSafeCatalogId(e.tcp_id) && e.description.size() <= 256u && e.description.find('\0') == std::string::npos &&
           AllFinite3(e.tcp_xyz_mm) && AllFinite3(e.tcp_rpy_rad) &&
           (e.orientation_source_sha256.empty() || IsHex64Str(e.orientation_source_sha256));
}
bool ParseToolReceipt(std::string_view raw, const std::string& cmd_id, std::string* out_req_sha, ToolUpsertCasReceipt& out_rec) noexcept {
    nlohmann::json doc; std::string schema, cid, rsha, csha, tsha;
    if (!ParseStrictJson(raw, doc) || !ReqStr(doc, "schema", schema) || schema != "robotcontroller.tool_upsert_receipt/1" ||
        !ReqStr(doc, "command_id", cid) || cid != cmd_id || !ReqStr(doc, "request_sha256", rsha) || !IsHex64Str(rsha) ||
        !doc.contains("revision") || !doc["revision"].is_number_unsigned() || doc["revision"].get<uint64_t>() == 0ULL ||
        !doc.contains("tool_revision") || !doc["tool_revision"].is_number_unsigned() || doc["tool_revision"].get<uint64_t>() == 0ULL ||
        !ReqStr(doc, "content_sha256", csha) || !IsHex64Str(csha) || !ReqStr(doc, "tool_content_sha256", tsha) || !IsHex64Str(tsha))
        return false;
    if (out_req_sha != nullptr) *out_req_sha = std::move(rsha);
    out_rec = {doc["revision"].get<uint64_t>(), doc["tool_revision"].get<uint64_t>(), std::move(csha), std::move(tsha), true};
    return true;
}
}  // namespace

const char* ToString(CatalogStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_ARGUMENT", "IO_ERROR", "PARSE_ERROR",
                                         "UNSUPPORTED_VERSION", "UNSUPPORTED_FRAME", "NOT_FOUND", "TOOL_MISMATCH",
                                         "REVISION_CONFLICT", "IDEMPOTENCY_KEY_REUSED"};
    return static_cast<unsigned>(status) < 10u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}
std::string ComputeToolEntrySha256(const ToolEntry& t) {
    std::string sha;
    if (!HashCanonStrict({{"description", t.description}, {"domain", "robotcontroller.tool-entry/1"}, {"frame_id", t.frame_id},
                          {"orientation_known", t.orientation_known}, {"orientation_source_sha256", t.orientation_source_sha256},
                          {"tcp_id", t.tcp_id},
                          {"tcp_rpy_rad", {CleanZero(t.tcp_rpy_rad[0]), CleanZero(t.tcp_rpy_rad[1]), CleanZero(t.tcp_rpy_rad[2])}},
                          {"tcp_xyz_mm", {CleanZero(t.tcp_xyz_mm[0]), CleanZero(t.tcp_xyz_mm[1]), CleanZero(t.tcp_xyz_mm[2])}}}, sha))
        return {};
    return sha;
}
bool IsSafeCatalogId(const std::string& s) noexcept {
    if (s.empty() || s.size() > 128u || IsDosDevice(s)) return false;
    for (unsigned char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) return false;
    }
    return true;
}
bool MatchesCertifiedSafetyTcp(const std::array<double, 3>& tcp_xyz_mm,
                               const std::array<double, 3>& tcp_rpy_rad,
                               const robotcore::safety::SafetyConfig& sc) noexcept {
    if (!AllFinite3(tcp_xyz_mm) || !AllFinite3(tcp_rpy_rad)) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        if (std::fabs(tcp_xyz_mm[i] - sc.tcp_xyz_mm[i]) > kTcpMatchTol ||
            std::fabs(tcp_rpy_rad[i] - sc.tcp_rpy_rad[i]) > kTcpMatchTol) return false;
    }
    return true;
}
bool ComputeAuthoritativeTcpPose(const robotcore::config::RobotPackage& pkg,
                                 const jobs::ToolFrameSnapshot& active_tool,
                                 const std::array<double, 6>& q_rad,
                                 std::array<double, 3>& out_xyz_mm,
                                 std::array<double, 3>& out_rpy_rad) noexcept {
    if (active_tool.frame_id != "base" ||
        !MatchesCertifiedSafetyTcp(active_tool.tcp_xyz_mm, active_tool.tcp_rpy_rad, pkg.safety)) return false;
    for (double q : q_rad) if (!std::isfinite(q)) return false;
    robotcore::kinematics::FkTransform fk{};
    if (!ComputePackageFk6(
            pkg, q_rad, active_tool.tcp_xyz_mm, active_tool.tcp_rpy_rad, fk)) return false;
    for (int i = 0; i < 12; ++i) if (!std::isfinite(fk[static_cast<std::size_t>(i)])) return false;
    const double cp = std::hypot(fk[0], fk[4]);
    const double pitch = std::atan2(-fk[8], cp);
    double roll = 0.0, yaw = 0.0;
    if (cp > 1e-9) {
        roll = std::atan2(fk[9], fk[10]); yaw = std::atan2(fk[4], fk[0]);
    } else {
        roll = (-fk[8] >= 0.0) ? std::atan2(fk[1], fk[5]) : std::atan2(-fk[1], fk[5]);
    }
    out_xyz_mm = {CleanZero(fk[3]), CleanZero(fk[7]), CleanZero(fk[11])};
    out_rpy_rad = {CleanZero(roll), CleanZero(pitch), CleanZero(yaw)};
    return true;
}

ToolCatalogRegistry::ToolCatalogRegistry(std::filesystem::path packages_dir, std::filesystem::path tools_dir)
    : packages_dir_(std::move(packages_dir)), tools_dir_(std::move(tools_dir)) {}

void ToolCatalogRegistry::ConfigurePaths(std::filesystem::path packages_dir, std::filesystem::path tools_dir) {
    std::lock_guard<std::mutex> lk(mtx_);
    packages_dir_ = std::move(packages_dir); tools_dir_ = std::move(tools_dir);
    persisted_tools_.clear(); certified_default_ = {}; revision_ = 0;
    disk_loaded_ = false; has_certified_default_ = false;
}

CatalogStatus ToolCatalogRegistry::ScanRobotCatalog(std::vector<RobotCatalogEntry>& out) const {
    std::filesystem::path pdir;
    { std::lock_guard<std::mutex> lk(mtx_); pdir = packages_dir_; }
    std::error_code ec;
    if (pdir.empty() || !std::filesystem::is_directory(pdir, ec) || ec) return CatalogStatus::IO_ERROR;
    std::vector<std::pair<std::string, std::filesystem::path>> candidates;
    for (std::filesystem::directory_iterator it(pdir, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const auto p = it->path();
        if (PathUtf8(p.extension()) != ".yaml") continue;
        const std::string stem = PathUtf8(p.stem());
        if (IsSafeCatalogId(stem)) candidates.emplace_back(stem, p);
    }
    if (ec) return CatalogStatus::IO_ERROR;
    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<RobotCatalogEntry> res;
    for (const auto& [model_id, yaml_path] : candidates) {
        robotcore::config::RobotPackage pkg{};
        const auto st = robotcore::config::LoadRobotPackage(PathUtf8(yaml_path), pkg);
        if (!st.ok || !IsSupportedControllerPackage(pkg)) continue;
        const int arm_dof = (pkg.ndof_urdf.configured == 1u) ? static_cast<int>(pkg.ndof_urdf.arm_dof) : pkg.kinematics.num_joints;
        res.push_back({model_id, pkg.kinematics.name, pkg.safety.num_joints, pkg.motion.has_jerk_limits,
                       pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad, arm_dof, pkg.safety.num_external_axes,
                       ComputeJointKindMask11(pkg)});
    }
    out = std::move(res);
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::LoadToolsFromDisk() {
    std::lock_guard<std::mutex> lk(mtx_);
    return LoadToolsFromDiskLocked();
}
CatalogStatus ToolCatalogRegistry::LoadToolsFromDiskLocked() {
    disk_loaded_ = false;
    if (tools_dir_.empty()) return CatalogStatus::INVALID_ARGUMENT;
    if (!detail::CheckDirChainSafe(tools_dir_, {}, true)) return CatalogStatus::IO_ERROR;
    const auto long_dir = detail::ToLongSafePath(tools_dir_);
    std::error_code ec;
    if (!std::filesystem::exists(long_dir, ec)) {
        if (ec) return CatalogStatus::IO_ERROR;
        persisted_tools_.clear(); revision_ = 0; disk_loaded_ = true; return CatalogStatus::OK;
    }
    if (!std::filesystem::is_directory(long_dir, ec) || ec) return CatalogStatus::IO_ERROR;
    uint64_t max_rev = 0;
    std::filesystem::path max_path;
    std::vector<uint64_t> seen_revs;
    for (std::filesystem::directory_iterator it(long_dir, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const std::string fname = PathUtf8(it->path().filename());
        if (IsOrphanTempFile(fname)) continue;
        uint64_t rev = 0;
        if (!ParseRevFilename(fname, rev) || std::find(seen_revs.begin(), seen_revs.end(), rev) != seen_revs.end()) {
            return CatalogStatus::PARSE_ERROR;
        }
        seen_revs.push_back(rev);
        if (rev > max_rev) { max_rev = rev; max_path = it->path(); }
    }
    if (ec) return CatalogStatus::IO_ERROR;
    if (max_rev == 0ULL) { persisted_tools_.clear(); revision_ = 0; disk_loaded_ = true; return CatalogStatus::OK; }
    std::string raw;
    const auto rst = TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(max_path, kMaxRegistryFileBytes, raw, nullptr);
    if (rst != TeachingJournalStatus::OK) return (rst == TeachingJournalStatus::CORRUPT_JOURNAL) ? CatalogStatus::PARSE_ERROR : CatalogStatus::IO_ERROR;
    nlohmann::json doc;
    if (!ParseStrictJson(raw, doc)) return CatalogStatus::PARSE_ERROR;
    std::string schema_ver;
    if (!ReqStr(doc, "schema_version", schema_ver)) return CatalogStatus::PARSE_ERROR;
    if (schema_ver != "tool-registry/0.1") {
        return (schema_ver.compare(0, 14, "tool-registry/") == 0) ? CatalogStatus::UNSUPPORTED_VERSION : CatalogStatus::PARSE_ERROR;
    }
    const auto rev_it = doc.find("revision");
    if (rev_it == doc.end() || !rev_it->is_number_integer()) return CatalogStatus::PARSE_ERROR;
    const uint64_t file_rev = rev_it->is_number_unsigned()
                                  ? rev_it->get<uint64_t>()
                                  : (rev_it->get<int64_t>() > 0 ? static_cast<uint64_t>(rev_it->get<int64_t>()) : 0ULL);
    const auto u_it = doc.find("units");
    std::string len_u, ang_u;
    if (file_rev != max_rev || u_it == doc.end() || !u_it->is_object() ||
        !ReqStr(*u_it, "length", len_u) || !ReqStr(*u_it, "angle", ang_u) || len_u != "mm" || ang_u != "rad") {
        return CatalogStatus::PARSE_ERROR;
    }
    const auto t_it = doc.find("tools");
    if (t_it == doc.end() || !t_it->is_array() || t_it->size() > kMaxTools) return CatalogStatus::PARSE_ERROR;
    std::vector<ToolEntry> parsed;
    parsed.reserve(t_it->size());
    for (const auto& item : *t_it) {
        if (!item.is_object()) return CatalogStatus::PARSE_ERROR;
        ToolEntry te{};
        if (!ReqStr(item, "tcp_id", te.tcp_id) || !IsSafeCatalogId(te.tcp_id) ||
            !ReqStr(item, "frame_id", te.frame_id) || te.frame_id != "base" ||
            !ReqArr3(item, "tcp_xyz_mm", te.tcp_xyz_mm) || !ReqArr3(item, "tcp_rpy_rad", te.tcp_rpy_rad)) return CatalogStatus::PARSE_ERROR;
        if (item.contains("description") && (!ReqStr(item, "description", te.description) || te.description.size() > 256u)) return CatalogStatus::PARSE_ERROR;
        if (item.contains("tool_revision")) {
            if (!item["tool_revision"].is_number_unsigned() || item["tool_revision"].get<uint64_t>() == 0ULL) return CatalogStatus::PARSE_ERROR;
            te.tool_revision = item["tool_revision"].get<uint64_t>();
        }
        if (item.contains("orientation_known")) {
            if (!item["orientation_known"].is_boolean()) return CatalogStatus::PARSE_ERROR;
            te.orientation_known = item["orientation_known"].get<bool>();
        }
        if (item.contains("orientation_source_sha256") && !item["orientation_source_sha256"].is_null()) {
            if (!ReqStr(item, "orientation_source_sha256", te.orientation_source_sha256) ||
                (!te.orientation_source_sha256.empty() && !IsHex64Str(te.orientation_source_sha256))) return CatalogStatus::PARSE_ERROR;
        }
        if (std::any_of(parsed.begin(), parsed.end(), [&](const ToolEntry& x) { return x.tcp_id == te.tcp_id; })) return CatalogStatus::PARSE_ERROR;
        parsed.push_back(std::move(te));
    }
    persisted_tools_ = std::move(parsed); revision_ = max_rev;
    if (doc.contains("last_command_id")) {
        std::string lcmd, lreq, ltcp, lcsha;
        if (!ReqStr(doc, "last_command_id", lcmd) || !IsSafeCatalogId(lcmd) || !ReqStr(doc, "last_request_sha256", lreq) ||
            !IsHex64Str(lreq) || !ReqStr(doc, "last_tcp_id", ltcp) || !IsSafeCatalogId(ltcp)) return CatalogStatus::PARSE_ERROR;
        if (!detail::CheckDirChainSafe(tools_dir_, {"idem"}, true)) return CatalogStatus::IO_ERROR;
        const auto idem_p = detail::ToLongSafePath(tools_dir_ / "idem" / (lcmd + ".json"));
        std::string dummy;
        const auto ist = TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(idem_p, kMaxRegistryFileBytes, dummy, nullptr);
        if (ist == TeachingJournalStatus::NOT_FOUND) {
            const auto tit = std::find_if(persisted_tools_.begin(), persisted_tools_.end(), [&](const ToolEntry& x) { return x.tcp_id == ltcp; });
            const std::string csha = (ReqStr(doc, "last_content_sha256", lcsha) && IsHex64Str(lcsha)) ? lcsha : ContentSha256Locked();
            const std::string tsha = (tit != persisted_tools_.end()) ? ComputeToolEntrySha256(*tit) : std::string{};
            if (!IsHex64Str(csha) || !IsHex64Str(tsha)) return CatalogStatus::PARSE_ERROR;
            const std::string ibody = nlohmann::json{{"schema", "robotcontroller.tool_upsert_receipt/1"}, {"command_id", lcmd},
                {"request_sha256", lreq}, {"revision", revision_}, {"tool_revision", std::max<uint64_t>(1ULL, tit->tool_revision)},
                {"content_sha256", csha}, {"tool_content_sha256", tsha}}.dump(2) + "\n";
            if (TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(
                    TeachingJournalStage::WRITE_APPROVAL_RECEIPT, idem_p, ibody, nullptr) != TeachingJournalStatus::OK)
                return CatalogStatus::IO_ERROR;
        } else if (ist != TeachingJournalStatus::OK) {
            return (ist == TeachingJournalStatus::CORRUPT_JOURNAL) ? CatalogStatus::PARSE_ERROR : CatalogStatus::IO_ERROR;
        }
    }
    disk_loaded_ = true;
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::VerifyPersistedToolMatchesPackage(
    const std::filesystem::path& yaml_path, const std::string& tcp_id) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!IsSafeCatalogId(tcp_id)) return CatalogStatus::INVALID_ARGUMENT;
    if (!disk_loaded_) { if (const auto ls = LoadToolsFromDiskLocked(); ls != CatalogStatus::OK) return ls; }
    const auto it = std::find_if(persisted_tools_.begin(), persisted_tools_.end(),
                                 [&](const ToolEntry& t) { return t.tcp_id == tcp_id; });
    if (it == persisted_tools_.end()) return CatalogStatus::OK;
    robotcore::config::RobotPackage cand{};
    if (!robotcore::config::LoadRobotPackage(PathUtf8(yaml_path), cand).ok) return CatalogStatus::OK;
    return MatchesCertifiedSafetyTcp(it->tcp_xyz_mm, it->tcp_rpy_rad, cand.safety)
               ? CatalogStatus::OK : CatalogStatus::TOOL_MISMATCH;
}

void ToolCatalogRegistry::SyncCertifiedDefaultTool(const jobs::ToolFrameSnapshot& ct) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!IsSafeCatalogId(ct.tcp_id) || ct.frame_id != "base" || !AllFinite3(ct.tcp_xyz_mm) || !AllFinite3(ct.tcp_rpy_rad)) return;
    certified_default_ = {ct.tcp_id, ct.frame_id, "Package certified TCP", ct.tcp_xyz_mm, ct.tcp_rpy_rad};
    has_certified_default_ = true;
}

CatalogStatus ToolCatalogRegistry::WriteRevisionLocked(const std::vector<ToolEntry>& next_tools, uint64_t target_rev, bool strict_target,
                                                       const std::string& cmd_id, const std::string& req_sha, const std::string& tcp_id, uint64_t& out_rev) {
    if (!detail::CheckDirChainSafe(tools_dir_, {}, true)) return CatalogStatus::IO_ERROR;
    const auto long_dir = detail::ToLongSafePath(tools_dir_);
    std::error_code ec; std::filesystem::create_directories(long_dir, ec);
    if (ec || !std::filesystem::is_directory(long_dir, ec)) return CatalogStatus::IO_ERROR;
    uint64_t next_rev = target_rev; std::filesystem::path final_path;
    const unsigned max_skip = strict_target ? 0u : 1024u;
    for (unsigned skip = 0; skip <= max_skip; ++skip, ++next_rev) {
        if (next_rev == 0ULL || next_rev > kMaxRevisionNumber) return CatalogStatus::IO_ERROR;
        final_path = long_dir / FormatRevFilename(next_rev);
        const bool f_ex = std::filesystem::exists(final_path, ec); if (ec) return CatalogStatus::IO_ERROR;
        auto legacy_tmp = final_path; legacy_tmp += ".tmp";
        const bool tmp_ex = !strict_target && std::filesystem::exists(legacy_tmp, ec); if (ec) return CatalogStatus::IO_ERROR;
        if (!f_ex && !tmp_ex) break;
        if (strict_target) return CatalogStatus::REVISION_CONFLICT;
        if (skip == max_skip) return CatalogStatus::IO_ERROR;
    }
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& t : next_tools) {
        nlohmann::json tj{{"tcp_id", t.tcp_id}, {"frame_id", t.frame_id}, {"description", t.description},
                          {"tcp_xyz_mm", t.tcp_xyz_mm}, {"tcp_rpy_rad", t.tcp_rpy_rad},
                          {"tool_revision", std::max<uint64_t>(1ULL, t.tool_revision)}, {"orientation_known", t.orientation_known}};
        if (!t.orientation_source_sha256.empty()) tj["orientation_source_sha256"] = t.orientation_source_sha256;
        arr.push_back(std::move(tj));
    }
    nlohmann::json doc{{"schema_version", "tool-registry/0.1"}, {"revision", next_rev},
                       {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"tools", std::move(arr)}};
    if (!cmd_id.empty()) {
        doc["last_command_id"] = cmd_id; doc["last_request_sha256"] = req_sha; doc["last_tcp_id"] = tcp_id;
        auto saved = persisted_tools_; persisted_tools_ = next_tools;
        const std::string csha = ContentSha256Locked(); persisted_tools_ = std::move(saved);
        if (!IsHex64Str(csha)) return CatalogStatus::PARSE_ERROR;
        doc["last_content_sha256"] = csha;
    }
    const std::string dumped = doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) + "\n";
    if (TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(
            TeachingJournalStage::WRITE_FROZEN_RECORD, final_path, dumped, nullptr) != TeachingJournalStatus::OK)
        return CatalogStatus::IO_ERROR;
    out_rev = next_rev; return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::UpsertTool(const ToolEntry& entry) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!IsValidToolInput(entry)) return CatalogStatus::INVALID_ARGUMENT;
    if (entry.frame_id != "base") return CatalogStatus::UNSUPPORTED_FRAME;
    if (const auto ls = LoadToolsFromDiskLocked(); ls != CatalogStatus::OK) return ls;
    ToolEntry clean = entry;
    for (std::size_t i = 0; i < 3u; ++i) { clean.tcp_xyz_mm[i] = CleanZero(clean.tcp_xyz_mm[i]); clean.tcp_rpy_rad[i] = CleanZero(clean.tcp_rpy_rad[i]); }
    auto next_tools = persisted_tools_;
    auto it = std::find_if(next_tools.begin(), next_tools.end(), [&](const ToolEntry& t) { return t.tcp_id == clean.tcp_id; });
    if (it != next_tools.end()) { clean.tool_revision = it->tool_revision + 1ULL; *it = clean; }
    else if (next_tools.size() >= kMaxTools) return CatalogStatus::INVALID_ARGUMENT;
    else { clean.tool_revision = std::max<uint64_t>(1ULL, clean.tool_revision); next_tools.push_back(clean); }
    uint64_t next_rev = 0;
    if (const auto ws = WriteRevisionLocked(next_tools, revision_ + 1ULL, false, "", "", "", next_rev); ws != CatalogStatus::OK) return ws;
    persisted_tools_ = std::move(next_tools); revision_ = next_rev; disk_loaded_ = true;
    return CatalogStatus::OK;
}

std::string ToolCatalogRegistry::ContentSha256Locked() const {
    std::vector<ToolEntry> all;
    if (has_certified_default_) all.push_back(certified_default_);
    for (const auto& t : persisted_tools_) {
        auto it = std::find_if(all.begin(), all.end(), [&](const ToolEntry& m) { return m.tcp_id == t.tcp_id; });
        if (it != all.end()) { if (SameGeom(*it, t)) *it = t; } else all.push_back(t);
    }
    std::sort(all.begin(), all.end(), [](const ToolEntry& a, const ToolEntry& b) { return a.tcp_id < b.tcp_id; });
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& t : all) {
        const std::string tsha = ComputeToolEntrySha256(t);
        if (!IsHex64Str(tsha)) return {};
        arr.push_back({{"description", t.description}, {"frame_id", t.frame_id}, {"orientation_known", t.orientation_known},
                       {"orientation_source_sha256", t.orientation_source_sha256}, {"tcp_id", t.tcp_id},
                       {"tcp_rpy_rad", t.tcp_rpy_rad}, {"tcp_xyz_mm", t.tcp_xyz_mm}, {"tool_content_sha256", tsha}});
    }
    std::string sha;
    return HashCanonStrict({{"domain", "robotcontroller.tool-catalog/1"}, {"tools", std::move(arr)}}, sha) ? sha : std::string{};
}

std::string ToolCatalogRegistry::ContentSha256() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!disk_loaded_ && LoadToolsFromDiskLocked() != CatalogStatus::OK) return {};
    return ContentSha256Locked();
}

CatalogStatus ToolCatalogRegistry::QueryUpsertReceipt(const std::string& command_id, ToolUpsertCasReceipt& out_receipt) {
    std::lock_guard<std::mutex> lk(mtx_); out_receipt = {};
    if (!IsSafeCatalogId(command_id) || tools_dir_.empty()) return CatalogStatus::INVALID_ARGUMENT;
    if (!detail::CheckDirChainSafe(tools_dir_, {"idem"}, true)) return CatalogStatus::IO_ERROR;
    if (const auto ls = LoadToolsFromDiskLocked(); ls != CatalogStatus::OK) return ls;
    std::string raw;
    const auto st = TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(
        detail::ToLongSafePath(tools_dir_ / "idem" / (command_id + ".json")), kMaxRegistryFileBytes, raw, nullptr);
    if (st == TeachingJournalStatus::NOT_FOUND) return CatalogStatus::NOT_FOUND;
    if (st != TeachingJournalStatus::OK) return (st == TeachingJournalStatus::CORRUPT_JOURNAL) ? CatalogStatus::PARSE_ERROR : CatalogStatus::IO_ERROR;
    return ParseToolReceipt(raw, command_id, nullptr, out_receipt) ? CatalogStatus::OK : CatalogStatus::PARSE_ERROR;
}

CatalogStatus ToolCatalogRegistry::UpsertToolCas(const ToolEntry& entry, uint64_t expected_revision,
                                                 const std::string& expected_content_sha256,
                                                 const std::string& command_id, ToolUpsertCasReceipt& out_receipt) {
    std::lock_guard<std::mutex> lk(mtx_); out_receipt = {};
    if (!IsValidToolInput(entry) || !IsHex64Str(expected_content_sha256) || (!command_id.empty() && !IsSafeCatalogId(command_id)))
        return CatalogStatus::INVALID_ARGUMENT;
    if (entry.frame_id != "base") return CatalogStatus::UNSUPPORTED_FRAME;
    ToolEntry clean = entry;
    for (std::size_t i = 0; i < 3u; ++i) { clean.tcp_xyz_mm[i] = CleanZero(clean.tcp_xyz_mm[i]); clean.tcp_rpy_rad[i] = CleanZero(clean.tcp_rpy_rad[i]); }
    const std::string tool_sha = ComputeToolEntrySha256(clean); std::string req_sha;
    if (!IsHex64Str(tool_sha) || !HashCanonStrict({{"domain", "robotcontroller.tool-upsert-req/1"}, {"expected_content_sha256", expected_content_sha256},
        {"expected_revision", expected_revision}, {"orientation_source_sha256", clean.orientation_source_sha256},
        {"tool_content_sha256", tool_sha}}, req_sha)) return CatalogStatus::INVALID_ARGUMENT;
    if (const auto ls = LoadToolsFromDiskLocked(); ls != CatalogStatus::OK) return ls;
    if (!command_id.empty()) {
        if (!detail::CheckDirChainSafe(tools_dir_, {"idem"}, true)) return CatalogStatus::IO_ERROR;
        std::string raw, prev_req;
        const auto ist = TeachingTransactionJournal::DefaultOsStorageOps().ReadRegularFile(
            detail::ToLongSafePath(tools_dir_ / "idem" / (command_id + ".json")), kMaxRegistryFileBytes, raw, nullptr);
        if (ist == TeachingJournalStatus::OK) {
            if (!ParseToolReceipt(raw, command_id, &prev_req, out_receipt)) return CatalogStatus::PARSE_ERROR;
            if (prev_req != req_sha) { out_receipt = {}; return CatalogStatus::IDEMPOTENCY_KEY_REUSED; }
            return CatalogStatus::OK;
        }
        if (ist != TeachingJournalStatus::NOT_FOUND) return (ist == TeachingJournalStatus::CORRUPT_JOURNAL) ? CatalogStatus::PARSE_ERROR : CatalogStatus::IO_ERROR;
    }
    const uint64_t cur_rev = revision_; const std::string cur_sha = ContentSha256Locked();
    if (!IsHex64Str(cur_sha)) return CatalogStatus::PARSE_ERROR;
    if (expected_revision != cur_rev || expected_content_sha256 != cur_sha) {
        out_receipt = {cur_rev, 0ULL, cur_sha, "", false}; return CatalogStatus::REVISION_CONFLICT;
    }
    auto next_tools = persisted_tools_;
    auto it = std::find_if(next_tools.begin(), next_tools.end(), [&](const ToolEntry& t) { return t.tcp_id == clean.tcp_id; });
    uint64_t next_trev = 1ULL;
    if (it != next_tools.end()) { next_trev = it->tool_revision + 1ULL; clean.tool_revision = next_trev; *it = clean; }
    else if (next_tools.size() >= kMaxTools) return CatalogStatus::INVALID_ARGUMENT;
    else { clean.tool_revision = std::max<uint64_t>(1ULL, clean.tool_revision); next_trev = clean.tool_revision; next_tools.push_back(clean); }
    uint64_t next_rev = 0;
    if (const auto ws = WriteRevisionLocked(next_tools, expected_revision + 1ULL, true, command_id, req_sha, clean.tcp_id, next_rev); ws != CatalogStatus::OK) {
        if (ws == CatalogStatus::REVISION_CONFLICT) { (void)LoadToolsFromDiskLocked(); out_receipt = {revision_, 0ULL, ContentSha256Locked(), "", false}; }
        return ws;
    }
    persisted_tools_ = std::move(next_tools); revision_ = next_rev; disk_loaded_ = true;
    out_receipt = {revision_, next_trev, ContentSha256Locked(), tool_sha, false};
    if (!command_id.empty()) {
        const std::string ibody = nlohmann::json{{"schema", "robotcontroller.tool_upsert_receipt/1"}, {"command_id", command_id},
            {"request_sha256", req_sha}, {"revision", out_receipt.revision}, {"tool_revision", out_receipt.tool_revision},
            {"content_sha256", out_receipt.content_sha256}, {"tool_content_sha256", out_receipt.tool_content_sha256}}.dump(2) + "\n";
        (void)TeachingTransactionJournal::DefaultOsStorageOps().WriteAtomicAndSync(
            TeachingJournalStage::WRITE_APPROVAL_RECEIPT, detail::ToLongSafePath(tools_dir_ / "idem" / (command_id + ".json")), ibody, nullptr);
    }
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::ListTools(std::vector<ToolEntry>& out) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!disk_loaded_) { if (const auto ls = LoadToolsFromDiskLocked(); ls != CatalogStatus::OK) return ls; }
    std::vector<ToolEntry> merged;
    if (has_certified_default_) merged.push_back(certified_default_);
    for (const auto& t : persisted_tools_) {
        auto it = std::find_if(merged.begin(), merged.end(), [&](const ToolEntry& m) { return m.tcp_id == t.tcp_id; });
        if (it != merged.end()) { if (SameGeom(*it, t)) *it = t; }
        else merged.push_back(t);
    }
    out = std::move(merged);
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::FindTool(const std::string& tcp_id, ToolEntry& out) {
    if (!IsSafeCatalogId(tcp_id)) return CatalogStatus::INVALID_ARGUMENT;
    std::vector<ToolEntry> all;
    if (const auto ls = ListTools(all); ls != CatalogStatus::OK) return ls;
    const auto it = std::find_if(all.begin(), all.end(), [&](const ToolEntry& t) { return t.tcp_id == tcp_id; });
    return (it == all.end()) ? CatalogStatus::NOT_FOUND : (out = *it, CatalogStatus::OK);
}

}  // namespace robotcontroller::planning
