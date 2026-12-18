#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <robotcore/kinematics/ForwardKinematics.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>

namespace robotcontroller::planning {
namespace {
constexpr double kTcpMatchTol = 1e-9;
constexpr std::uintmax_t kMaxRegistryFileBytes = 262144u;
constexpr uint64_t kMaxRevisionNumber = 999999999999ULL;

double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
std::string PathUtf8(const std::filesystem::path& p) {
    const auto u8 = p.u8string();
    return std::string(u8.begin(), u8.end());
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
}  // namespace

const char* ToString(CatalogStatus status) noexcept {
    static const char* const kNames[] = {"OK", "INVALID_ARGUMENT", "IO_ERROR", "PARSE_ERROR",
                                         "UNSUPPORTED_VERSION", "UNSUPPORTED_FRAME", "NOT_FOUND", "TOOL_MISMATCH"};
    return static_cast<unsigned>(status) < 8u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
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
    packages_dir_ = std::move(packages_dir); tools_dir_ = std::move(tools_dir);
    persisted_tools_.clear(); certified_default_ = {}; revision_ = 0;
    disk_loaded_ = false; has_certified_default_ = false;
}

CatalogStatus ToolCatalogRegistry::ScanRobotCatalog(std::vector<RobotCatalogEntry>& out) const {
    std::error_code ec;
    if (packages_dir_.empty() || !std::filesystem::is_directory(packages_dir_, ec) || ec) return CatalogStatus::IO_ERROR;
    std::vector<std::pair<std::string, std::filesystem::path>> candidates;
    for (std::filesystem::directory_iterator it(packages_dir_, ec), end; !ec && it != end; it.increment(ec)) {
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
    disk_loaded_ = false;
    if (tools_dir_.empty()) return CatalogStatus::INVALID_ARGUMENT;
    std::error_code ec;
    if (!std::filesystem::exists(tools_dir_, ec)) {
        if (ec) return CatalogStatus::IO_ERROR;
        persisted_tools_.clear(); revision_ = 0; disk_loaded_ = true; return CatalogStatus::OK;
    }
    if (!std::filesystem::is_directory(tools_dir_, ec) || ec) return CatalogStatus::IO_ERROR;
    uint64_t max_rev = 0;
    std::filesystem::path max_path;
    std::vector<uint64_t> seen_revs;
    for (std::filesystem::directory_iterator it(tools_dir_, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || ec) continue;
        const std::string fname = PathUtf8(it->path().filename());
        if (fname.size() >= 4u && fname.compare(fname.size() - 4u, 4u, ".tmp") == 0) continue;
        uint64_t rev = 0;
        if (!ParseRevFilename(fname, rev) || std::find(seen_revs.begin(), seen_revs.end(), rev) != seen_revs.end()) {
            return CatalogStatus::PARSE_ERROR;
        }
        seen_revs.push_back(rev);
        if (rev > max_rev) { max_rev = rev; max_path = it->path(); }
    }
    if (ec) return CatalogStatus::IO_ERROR;
    if (max_rev == 0ULL) { persisted_tools_.clear(); revision_ = 0; disk_loaded_ = true; return CatalogStatus::OK; }
    const auto fsize = std::filesystem::file_size(max_path, ec);
    if (ec || fsize > kMaxRegistryFileBytes) return CatalogStatus::IO_ERROR;
    std::ifstream in(max_path, std::ios::binary);
    if (!in.is_open()) return CatalogStatus::IO_ERROR;
    const auto doc = nlohmann::json::parse(in, nullptr, false);
    if (in.bad()) return CatalogStatus::IO_ERROR;
    if (doc.is_discarded() || !doc.is_object()) return CatalogStatus::PARSE_ERROR;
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
        if (std::any_of(parsed.begin(), parsed.end(), [&](const ToolEntry& x) { return x.tcp_id == te.tcp_id; })) return CatalogStatus::PARSE_ERROR;
        parsed.push_back(std::move(te));
    }
    persisted_tools_ = std::move(parsed); revision_ = max_rev; disk_loaded_ = true;
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::VerifyPersistedToolMatchesPackage(
    const std::filesystem::path& yaml_path, const std::string& tcp_id) {
    if (!IsSafeCatalogId(tcp_id)) return CatalogStatus::INVALID_ARGUMENT;
    if (!disk_loaded_) {
        if (const auto ls = LoadToolsFromDisk(); ls != CatalogStatus::OK) return ls;
    }
    const auto it = std::find_if(persisted_tools_.begin(), persisted_tools_.end(),
                                 [&](const ToolEntry& t) { return t.tcp_id == tcp_id; });
    if (it == persisted_tools_.end()) return CatalogStatus::OK;
    robotcore::config::RobotPackage cand{};
    if (!robotcore::config::LoadRobotPackage(PathUtf8(yaml_path), cand).ok) return CatalogStatus::OK;
    return MatchesCertifiedSafetyTcp(it->tcp_xyz_mm, it->tcp_rpy_rad, cand.safety)
               ? CatalogStatus::OK : CatalogStatus::TOOL_MISMATCH;
}

void ToolCatalogRegistry::SyncCertifiedDefaultTool(const jobs::ToolFrameSnapshot& ct) {
    if (!IsSafeCatalogId(ct.tcp_id) || ct.frame_id != "base" || !AllFinite3(ct.tcp_xyz_mm) || !AllFinite3(ct.tcp_rpy_rad)) return;
    certified_default_ = {ct.tcp_id, ct.frame_id, "Package certified TCP", ct.tcp_xyz_mm, ct.tcp_rpy_rad};
    has_certified_default_ = true;
}

CatalogStatus ToolCatalogRegistry::UpsertTool(const ToolEntry& entry) {
    if (!IsSafeCatalogId(entry.tcp_id) || entry.description.size() > 256u ||
        !AllFinite3(entry.tcp_xyz_mm) || !AllFinite3(entry.tcp_rpy_rad)) return CatalogStatus::INVALID_ARGUMENT;
    if (entry.frame_id != "base") return CatalogStatus::UNSUPPORTED_FRAME;
    if (const auto ls = LoadToolsFromDisk(); ls != CatalogStatus::OK) return ls;
    ToolEntry clean = entry;
    for (std::size_t i = 0; i < 3u; ++i) {
        clean.tcp_xyz_mm[i] = CleanZero(clean.tcp_xyz_mm[i]); clean.tcp_rpy_rad[i] = CleanZero(clean.tcp_rpy_rad[i]);
    }
    auto next_tools = persisted_tools_;
    auto it = std::find_if(next_tools.begin(), next_tools.end(), [&](const ToolEntry& t) { return t.tcp_id == clean.tcp_id; });
    if (it != next_tools.end()) *it = clean;
    else if (next_tools.size() >= kMaxTools) return CatalogStatus::INVALID_ARGUMENT;
    else next_tools.push_back(clean);

    std::error_code ec;
    std::filesystem::create_directories(tools_dir_, ec);
    if (ec || !std::filesystem::is_directory(tools_dir_, ec)) return CatalogStatus::IO_ERROR;
    uint64_t next_rev = revision_ + 1ULL;
    std::filesystem::path final_path, tmp_path;
    for (unsigned skip = 0; skip <= 1024u; ++skip, ++next_rev) {
        if (next_rev == 0ULL || next_rev > kMaxRevisionNumber) return CatalogStatus::IO_ERROR;
        final_path = tools_dir_ / FormatRevFilename(next_rev);
        tmp_path = final_path; tmp_path += ".tmp";
        const bool f_ex = std::filesystem::exists(final_path, ec); if (ec) return CatalogStatus::IO_ERROR;
        const bool t_ex = std::filesystem::exists(tmp_path, ec); if (ec) return CatalogStatus::IO_ERROR;
        if (!f_ex && !t_ex) break;
        if (skip == 1024u) return CatalogStatus::IO_ERROR;
    }
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& t : next_tools) {
        arr.push_back({{"tcp_id", t.tcp_id}, {"frame_id", t.frame_id}, {"description", t.description},
                       {"tcp_xyz_mm", t.tcp_xyz_mm}, {"tcp_rpy_rad", t.tcp_rpy_rad}});
    }
    const std::string dumped = nlohmann::json{{"schema_version", "tool-registry/0.1"}, {"revision", next_rev},
                                              {"units", {{"length", "mm"}, {"angle", "rad"}}}, {"tools", std::move(arr)}}
                                   .dump(2, ' ', false, nlohmann::json::error_handler_t::replace);
    {
        std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) return CatalogStatus::IO_ERROR;
        out << dumped << '\n'; out.flush();
        if (!out.good()) return CatalogStatus::IO_ERROR;
    }
    std::filesystem::rename(tmp_path, final_path, ec);
    if (ec) return CatalogStatus::IO_ERROR;
    persisted_tools_ = std::move(next_tools); revision_ = next_rev; disk_loaded_ = true;
    return CatalogStatus::OK;
}

CatalogStatus ToolCatalogRegistry::ListTools(std::vector<ToolEntry>& out) {
    if (!disk_loaded_) { if (const auto ls = LoadToolsFromDisk(); ls != CatalogStatus::OK) return ls; }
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
