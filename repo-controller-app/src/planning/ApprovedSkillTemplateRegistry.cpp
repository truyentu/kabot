#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <thread>
#include <utility>

namespace robotcontroller::planning {
namespace {
constexpr double kMaxEnvelopeTransMm = 150.0, kMaxEnvelopeRotDeg = 30.0;
constexpr std::uintmax_t kMaxTemplateFileBytes = 524288u;

inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
inline bool IsValidNamespace(TemplateStorageNamespace ns) noexcept { return ns == TemplateStorageNamespace::LEGACY_AUTONOMY_V10 || ns == TemplateStorageNamespace::TEACHING_SIM_V11; }
bool HasAnyV11Key(const nlohmann::json& j) noexcept {
    static const char* const k[7] = {"scene_geometry_hash", "recipe_content_hash", "robot_package_hash", "skill_catalog_hash", "verification_policy_hash", "calibration_content_hash", "execution_backend"};
    for (const char* s : k) if (j.contains(s)) return true;
    return false;
}

std::array<double, 16> MakeSe3(const std::array<double, 3>& xyz, const std::array<double, 3>& rpy_rad) noexcept {
    const double cr = std::cos(rpy_rad[0]), sr = std::sin(rpy_rad[0]), cp = std::cos(rpy_rad[1]), sp = std::sin(rpy_rad[1]), cy = std::cos(rpy_rad[2]), sy = std::sin(rpy_rad[2]);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0], sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1], -sp, cp * sr, cp * cr, xyz[2], 0.0, 0.0, 0.0, 1.0};
}
std::array<double, 16> MulSe3(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{};
    for (std::size_t r = 0; r < 4u; ++r) for (std::size_t k = 0; k < 4u; ++k) for (std::size_t j = 0; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j];
    c[12] = c[13] = c[14] = 0.0; c[15] = 1.0; return c;
}
bool ExtractXyzRpy(const std::array<double, 16>& m, std::array<double, 6>& out) noexcept {
    for (double v : m) if (!std::isfinite(v)) return false;
    out[0] = Cz(m[3]); out[1] = Cz(m[7]); out[2] = Cz(m[11]);
    const double cp = std::hypot(m[0], m[4]), cp_r = std::hypot(m[9], m[10]);
    out[4] = Cz(std::atan2(-m[8], cp));
    if (cp > 1.0e-6 && cp_r > 1.0e-6) { out[3] = Cz(std::atan2(m[9], m[10])); out[5] = Cz(std::atan2(m[4], m[0])); }
    else { out[3] = 0.0; out[5] = Cz(std::atan2(-m[1], m[5])); }
    for (double v : out) if (!std::isfinite(v)) return false;
    return true;
}

bool ValidateBaseFields(const SkillTemplateManifest& m, std::string& out_reason) {
    if (!IsSafeCatalogId(m.template_id) || !IsSafeCatalogId(m.robot_model_id) || !IsSafeCatalogId(m.tcp_id) ||
        !IsSafeCatalogId(m.workpiece_frame_id) || m.workpiece_frame_id == "base" ||
        !IsSafeCatalogId(m.sensor_calibration_id) || !IsSafeCatalogId(m.payload_id)) { out_reason = "invalid_manifest_identifier"; return false; }
    if (m.tcp_revision == 0ULL || m.workpiece_frame_revision == 0ULL || m.sensor_calib_revision == 0ULL ||
        m.workspace_zones_revision == 0ULL || m.payload_revision == 0ULL) { out_reason = "non_positive_context_revision"; return false; }
    if (m.approved_perception_model_hashes.empty() || m.approved_perception_model_hashes.size() > 16u) { out_reason = "invalid_approved_model_hashes_count"; return false; }
    for (const auto& h : m.approved_perception_model_hashes) if (!IsValidSha256Hex64(h)) { out_reason = "invalid_perception_model_sha256"; return false; }
    if (!ValidateEnvelopeAndLimits(m.allowed_pose_envelope, m.autonomy_limits)) { out_reason = "invalid_envelope_or_autonomy_limits"; return false; }
    return true;
}

bool ValidateManifestFields(const SkillTemplateManifest& m, std::string& out_reason) {
    if (m.schema_version != kSkillTemplateSchemaV10) { out_reason = "unsupported_template_schema"; return false; }
    if (m.teaching_pins.has_value()) { out_reason = "teaching_pins_forbidden_on_v10"; return false; }
    return ValidateBaseFields(m, out_reason);
}

bool AuditIrAutonomyBudgets(const exec::BurstProgramIr& ir, const AutonomyLimits& lim, std::string& out_det) {
    bool has_motion = false;
    auto chk_blocks = [&](const std::vector<exec::IrBlock>& blks) -> bool {
        for (const auto& b : blks) {
            if (b.kind == exec::IrBlockKind::MOTION_BURST && !b.motion_segments.empty()) has_motion = true;
            if (b.kind == exec::IrBlockKind::FLOW_BRANCH && b.branch.op == exec::BranchOpKind::WHILE_HEAD &&
                (b.branch.max_loop_iterations == 0u || b.branch.max_loop_iterations > lim.max_loop_iterations)) {
                out_det = "while_loop_exceeds_template_budget"; return false;
            }
            if (b.kind == exec::IrBlockKind::IO_SYNC_BARRIER && b.io_sync.op == exec::IoSyncOpKind::WAIT_FOR_IN &&
                (!std::isfinite(b.io_sync.timeout_sec) || b.io_sync.timeout_sec * 1000.0 > static_cast<double>(lim.wait_timeout_ms) + 1.0e-6)) {
                out_det = "wait_timeout_exceeds_template_budget"; return false;
            }
        }
        return true;
    };
    if (!chk_blocks(ir.blocks)) return false;
    for (const auto& s : ir.isr_subroutines) if (!chk_blocks(s.blocks)) return false;
    if (!has_motion) { out_det = "skill_flow_has_no_motion_burst"; return false; }
    return true;
}

nlohmann::json BuildCanonicalManifestJson(const SkillTemplateManifest& m) {
    std::vector<std::string> hashes = m.approved_perception_model_hashes;
    std::sort(hashes.begin(), hashes.end());
    hashes.erase(std::unique(hashes.begin(), hashes.end()), hashes.end());
    const auto& e = m.allowed_pose_envelope; const auto& l = m.autonomy_limits;
    return nlohmann::json{
        {"schema", m.schema_version}, {"template_id", m.template_id}, {"skill_flow_canonical_sha256", m.skill_flow_canonical_sha256},
        {"robot_model_id", m.robot_model_id}, {"tcp_id", m.tcp_id}, {"tcp_revision", m.tcp_revision},
        {"workpiece_frame_id", m.workpiece_frame_id}, {"workpiece_frame_revision", m.workpiece_frame_revision},
        {"sensor_calibration_id", m.sensor_calibration_id}, {"sensor_calib_revision", m.sensor_calib_revision},
        {"workspace_zones_revision", m.workspace_zones_revision}, {"payload_id", m.payload_id}, {"payload_revision", m.payload_revision},
        {"approved_perception_model_hashes", std::move(hashes)},
        {"allowed_pose_envelope", {{"dx_max_mm", Cz(e.dx_max_mm)}, {"dy_max_mm", Cz(e.dy_max_mm)}, {"dz_max_mm", Cz(e.dz_max_mm)},
            {"droll_max_deg", Cz(e.droll_max_deg)}, {"dpitch_max_deg", Cz(e.dpitch_max_deg)}, {"dyaw_max_deg", Cz(e.dyaw_max_deg)}}},
        {"autonomy_limits", {{"max_online_trim_ratio", Cz(l.max_online_trim_ratio)}, {"max_scene_age_ms", l.max_scene_age_ms},
            {"min_confidence", Cz(l.min_confidence)}, {"min_inlier_ratio", Cz(l.min_inlier_ratio)}, {"max_icp_rms_mm", Cz(l.max_icp_rms_mm)},
            {"max_perception_retries", l.max_perception_retries}, {"max_loop_iterations", l.max_loop_iterations},
            {"max_autonomous_rework_passes", l.max_autonomous_rework_passes}, {"wait_timeout_ms", l.wait_timeout_ms}}}};
}

bool ReqStr(const nlohmann::json& j, const char* k, std::string& o) {
    const auto it = j.find(k); return it != j.end() && it->is_string() && (o = it->get<std::string>(), true);
}
bool ReqU64(const nlohmann::json& j, const char* k, uint64_t& o) noexcept {
    const auto it = j.find(k); if (it == j.end() || !it->is_number_integer()) return false;
    return it->is_number_unsigned() ? (o = it->get<uint64_t>(), true)
                                    : (it->get<int64_t>() >= 0 && (o = static_cast<uint64_t>(it->get<int64_t>()), true));
}
bool ReqFin(const nlohmann::json& j, const char* k, double& o) noexcept {
    const auto it = j.find(k); return it != j.end() && it->is_number() && (o = it->get<double>(), std::isfinite(o));
}
}  // namespace

namespace detail {
bool ValidateTeachingManifestV11Fields(const SkillTemplateManifest& m, std::string& out_reason);
bool BuildCanonicalManifestV11Json(const SkillTemplateManifest& m, std::string& out_canonical);
TemplateGateStatus LoadTeachingManifestV11FromDisk(const std::filesystem::path& fp, const std::string& template_id, SkillTemplateRecord& out_record);
bool ValidateSkillTemplateBaseFields(const SkillTemplateManifest& m, std::string& out_reason) { return ValidateBaseFields(m, out_reason); }
bool ValidateSkillTemplateManifestFields(const SkillTemplateManifest& m, std::string& out_reason) { return ValidateManifestFields(m, out_reason); }
bool AuditSkillTemplateIrAutonomyBudgets(const exec::BurstProgramIr& ir, const AutonomyLimits& lim, std::string& out_det) { return AuditIrAutonomyBudgets(ir, lim, out_det); }
}  // namespace detail

const char* ToString(SkillTemplateStatus s) noexcept {
    static const char* const k[] = {"DRAFT_PROPOSAL", "VERIFIED_OFFLINE", "APPROVED_FROZEN", "INVALIDATED_DRIFT"};
    return static_cast<unsigned>(s) < 4u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(TemplateGateStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_ARGUMENT", "COMPILE_FAILED", "PAYLOAD_UNVERIFIED",
        "ENVELOPE_VERIFICATION_FAILED", "HUMAN_APPROVAL_REQUIRED", "MODE_FORBIDDEN", "TEMPLATE_CONTEXT_DRIFT",
        "NOT_FOUND", "IO_ERROR", "CORRUPT_TEMPLATE"};
    return static_cast<unsigned>(s) < 11u ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}

bool IsValidSha256Hex64(const std::string& hex) noexcept {
    if (hex.size() != 64u) return false;
    for (unsigned char c : hex) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}

bool CanonicalizeSkillFlowJson(const std::string& raw_json, std::string& out_canonical, std::string& out_sha256) {
    if (raw_json.empty() || raw_json.size() > 262144u || raw_json.find('\0') != std::string::npos) return false;
    const auto doc = nlohmann::json::parse(raw_json, nullptr, false);
    if (doc.is_discarded() || !doc.is_object()) return false;
    if (!doc.contains("schema_version") || !doc["schema_version"].is_string() || doc["schema_version"] != "skill-flow/1.0") return false;
    out_canonical = doc.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
    out_sha256 = ComputeSha256Hex(out_canonical.data(), out_canonical.size());
    return IsValidSha256Hex64(out_sha256);
}

bool ValidateEnvelopeAndLimits(const AllowedPoseEnvelope& e, const AutonomyLimits& l) noexcept {
    const bool env_ok = std::isfinite(e.dx_max_mm) && e.dx_max_mm >= 0.0 && e.dx_max_mm <= kMaxEnvelopeTransMm &&
                        std::isfinite(e.dy_max_mm) && e.dy_max_mm >= 0.0 && e.dy_max_mm <= kMaxEnvelopeTransMm &&
                        std::isfinite(e.dz_max_mm) && e.dz_max_mm >= 0.0 && e.dz_max_mm <= kMaxEnvelopeTransMm &&
                        std::isfinite(e.droll_max_deg) && e.droll_max_deg >= 0.0 && e.droll_max_deg <= kMaxEnvelopeRotDeg &&
                        std::isfinite(e.dpitch_max_deg) && e.dpitch_max_deg >= 0.0 && e.dpitch_max_deg <= kMaxEnvelopeRotDeg &&
                        std::isfinite(e.dyaw_max_deg) && e.dyaw_max_deg >= 0.0 && e.dyaw_max_deg <= kMaxEnvelopeRotDeg;
    const bool lim_ok = std::isfinite(l.max_online_trim_ratio) && l.max_online_trim_ratio >= 0.0 && l.max_online_trim_ratio <= 0.20 + 1.0e-12 &&
                        std::isfinite(l.min_confidence) && l.min_confidence >= 0.50 && l.min_confidence <= 1.0 &&
                        std::isfinite(l.min_inlier_ratio) && l.min_inlier_ratio >= 0.30 && l.min_inlier_ratio <= 1.0 &&
                        std::isfinite(l.max_icp_rms_mm) && l.max_icp_rms_mm > 0.0 && l.max_icp_rms_mm <= 5.0 &&
                        l.max_scene_age_ms >= 1u && l.max_scene_age_ms <= 10000u &&
                        l.max_perception_retries <= 5u &&
                        l.max_loop_iterations >= 1u && l.max_loop_iterations <= 10000u &&
                        l.max_autonomous_rework_passes <= 1u &&
                        l.wait_timeout_ms >= 10u && l.wait_timeout_ms <= 60000u;
    return env_ok && lim_ok;
}

bool BuildCanonicalSkillTemplateJson(const SkillTemplateManifest& manifest, std::string& out_canonical_json) {
    if (manifest.schema_version == kSkillTemplateSchemaV10) {
        if (manifest.teaching_pins.has_value()) { out_canonical_json.clear(); return false; }
        std::string built = BuildCanonicalManifestJson(manifest).dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
        if (built.empty()) { out_canonical_json.clear(); return false; }
        out_canonical_json = std::move(built); return true;
    }
    if (manifest.schema_version == kSkillTemplateSchemaV11) return detail::BuildCanonicalManifestV11Json(manifest, out_canonical_json);
    out_canonical_json.clear(); return false;
}

std::string ComputeSkillTemplateSha256(const SkillTemplateManifest& manifest) {
    std::string body;
    if (!BuildCanonicalSkillTemplateJson(manifest, body)) return {};
    return ComputeSha256Hex(body.data(), body.size());
}

bool CanExecuteTemplateInMode(const SkillTemplateRecord& rec, jobs::OperationMode mode) noexcept {
    if (rec.manifest.schema_version != kSkillTemplateSchemaV10 || rec.manifest.teaching_pins.has_value()) return false;
    if (rec.status == SkillTemplateStatus::APPROVED_FROZEN)
        return mode == jobs::OperationMode::MANUAL_T1 || mode == jobs::OperationMode::AUTO || mode == jobs::OperationMode::EXT;
    if (rec.status == SkillTemplateStatus::DRAFT_PROPOSAL || rec.status == SkillTemplateStatus::VERIFIED_OFFLINE)
        return mode == jobs::OperationMode::MANUAL_T1;
    return false;
}

bool ApplyWorkpiecePoseShiftToIr(const exec::BurstProgramIr& nominal_ir, const robotcore::config::RobotPackage& pkg,
                                 const jobs::ToolFrameSnapshot& tool, const std::array<double, 16>& T_base_wp_nom,
                                 const std::array<double, 16>& T_base_wp_target, exec::BurstProgramIr& out_ir) {
    std::array<double, 16> inv_nom{}, inv_tgt{};
    double err_n = 0.0, err_t = 0.0;
    if (!adapters::VerifyRigidTransformAndInverse(T_base_wp_nom, inv_nom, err_n) ||
        !adapters::VerifyRigidTransformAndInverse(T_base_wp_target, inv_tgt, err_t)) return false;
    const auto T_shift = MulSe3(T_base_wp_target, inv_nom);
    auto shift_cart = [&](std::array<double, 6>& pose6, bool is_rel) noexcept -> bool {
        for (double v : pose6) if (!std::isfinite(v)) return false;
        if (is_rel) {
            const double x = pose6[0], y = pose6[1], z = pose6[2];
            pose6[0] = Cz(T_shift[0] * x + T_shift[1] * y + T_shift[2] * z);
            pose6[1] = Cz(T_shift[4] * x + T_shift[5] * y + T_shift[6] * z);
            pose6[2] = Cz(T_shift[8] * x + T_shift[9] * y + T_shift[10] * z);
            for (double& v : pose6) { if (!std::isfinite(v)) return false; v = Cz(v); }
            return true;
        }
        const auto t_nom = MakeSe3({pose6[0], pose6[1], pose6[2]}, {pose6[3], pose6[4], pose6[5]});
        return ExtractXyzRpy(MulSe3(T_shift, t_nom), pose6);
    };
    auto xform_blocks = [&](std::vector<exec::IrBlock>& blks) -> bool {
        for (auto& blk : blks) {
            if (blk.kind != exec::IrBlockKind::MOTION_BURST) continue;
            for (auto& seg : blk.motion_segments) {
                if (seg.kind == exec::MotionPrimitiveKind::ARC_SWITCH) continue;
                const bool is_rel = (seg.kind == exec::MotionPrimitiveKind::PTP_REL || seg.kind == exec::MotionPrimitiveKind::LIN_REL);
                if (seg.space == exec::TargetSpaceKind::CARTESIAN_MM_RPY_RAD) {
                    if (!shift_cart(seg.target_xyz_rpy_mm_rad, is_rel)) return false;
                    if (seg.kind == exec::MotionPrimitiveKind::CIRC && !shift_cart(seg.aux_xyz_rpy_mm_rad, false)) return false;
                } else if ((seg.span.flags & exec::kSpanFlagInsideSeam) != 0u && !is_rel) {
                    std::array<double, 3> xyz{}, rpy{};
                    if (!ComputeAuthoritativeTcpPose11(pkg, tool, seg.target_q_rad, xyz, rpy)) return false;
                    seg.space = exec::TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
                    seg.target_xyz_rpy_mm_rad = {xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]};
                    if (!shift_cart(seg.target_xyz_rpy_mm_rad, false)) return false;
                    if (seg.kind == exec::MotionPrimitiveKind::CIRC && !shift_cart(seg.aux_xyz_rpy_mm_rad, false)) return false;
                }
            }
        }
        return true;
    };
    exec::BurstProgramIr shifted = nominal_ir;
    if (!xform_blocks(shifted.blocks)) return false;
    for (auto& s : shifted.isr_subroutines) if (!xform_blocks(s.blocks)) return false;
    out_ir = std::move(shifted);
    return true;
}

ApprovedSkillTemplateRegistry::ApprovedSkillTemplateRegistry(std::filesystem::path templates_dir, TemplateStorageNamespace ns)
    : templates_dir_(std::move(templates_dir)), ns_(ns) {}
void ApprovedSkillTemplateRegistry::ConfigurePath(std::filesystem::path templates_dir) { templates_dir_ = std::move(templates_dir); records_.clear(); }
void ApprovedSkillTemplateRegistry::ConfigurePath(std::filesystem::path templates_dir, TemplateStorageNamespace ns) { templates_dir_ = std::move(templates_dir); ns_ = ns; records_.clear(); }
std::filesystem::path ApprovedSkillTemplateRegistry::ResolveStoragePath(const std::string& template_id) const {
    if (!IsValidNamespace(ns_) || templates_dir_.empty() || !IsSafeCatalogId(template_id)) return {};
    return (ns_ == TemplateStorageNamespace::TEACHING_SIM_V11)
        ? (templates_dir_ / "teaching_sim_v11" / (template_id + ".teaching_v11.json"))
        : (templates_dir_ / (template_id + ".template.json"));
}

TemplateGateStatus ApprovedSkillTemplateRegistry::RegisterDraft(const SkillTemplateManifest& draft_manifest, SkillTemplateRecord& out_record) {
    if (!IsValidNamespace(ns_)) return TemplateGateStatus::INVALID_ARGUMENT;
    std::string m_err;
    if (ns_ == TemplateStorageNamespace::LEGACY_AUTONOMY_V10) {
        if (draft_manifest.schema_version == kSkillTemplateSchemaV11 || draft_manifest.teaching_pins.has_value()) return TemplateGateStatus::MODE_FORBIDDEN;
        if (!ValidateManifestFields(draft_manifest, m_err)) return TemplateGateStatus::INVALID_ARGUMENT;
    } else {
        if (draft_manifest.schema_version == kSkillTemplateSchemaV10) return TemplateGateStatus::MODE_FORBIDDEN;
        if (draft_manifest.schema_version != kSkillTemplateSchemaV11 || !draft_manifest.teaching_pins.has_value()) return TemplateGateStatus::INVALID_ARGUMENT;
        if (draft_manifest.teaching_pins->execution_backend != kTeachingArtifactBackendSimOnly) return TemplateGateStatus::MODE_FORBIDDEN;
        if (!detail::ValidateTeachingManifestV11Fields(draft_manifest, m_err)) return TemplateGateStatus::INVALID_ARGUMENT;
    }
    std::string canon_sf, sf_sha;
    if (ns_ == TemplateStorageNamespace::TEACHING_SIM_V11) {
        if (ComputeTeachingNativeSkillFlowHash(draft_manifest.skill_flow_json, canon_sf, sf_sha) != TeachingHashStatus::OK) return TemplateGateStatus::COMPILE_FAILED;
    } else if (!CanonicalizeSkillFlowJson(draft_manifest.skill_flow_json, canon_sf, sf_sha)) return TemplateGateStatus::COMPILE_FAILED;
    exec::BurstProgramIr ir{}; exec::CompileDiagnostic diag{};
    if (exec::CompileSkillFlowToBurstIr(canon_sf, ir, &diag) != exec::CompileStatus::OK) return TemplateGateStatus::COMPILE_FAILED;
    std::string bud_err;
    if (!AuditIrAutonomyBudgets(ir, draft_manifest.autonomy_limits, bud_err)) return TemplateGateStatus::INVALID_ARGUMENT;

    SkillTemplateRecord rec{};
    rec.status = SkillTemplateStatus::DRAFT_PROPOSAL; rec.manifest = draft_manifest;
    rec.manifest.skill_flow_json = std::move(canon_sf); rec.manifest.skill_flow_canonical_sha256 = std::move(sf_sha);
    auto& hs = rec.manifest.approved_perception_model_hashes;
    std::sort(hs.begin(), hs.end()); hs.erase(std::unique(hs.begin(), hs.end()), hs.end());
    rec.manifest.template_sha256.clear(); rec.approved_ts_ms = 0;

    SkillTemplateRecord* existing_slot = nullptr;
    for (auto& existing : records_) {
        if (existing.manifest.template_id == rec.manifest.template_id) {
            if (existing.saved_revision == std::numeric_limits<uint64_t>::max()) return TemplateGateStatus::INVALID_ARGUMENT;
            existing_slot = &existing; rec.saved_revision = existing.saved_revision + 1ULL; break;
        }
    }
    if (existing_slot == nullptr) rec.saved_revision = 1ULL;
    if (!templates_dir_.empty()) { if (const auto st = SaveAtomic(rec); st != TemplateGateStatus::OK) return st; }
    if (existing_slot != nullptr) *existing_slot = rec; else records_.push_back(rec);
    out_record = rec; return TemplateGateStatus::OK;
}

TemplateGateStatus ApprovedSkillTemplateRegistry::VerifyAndFreezeTemplate(
    const std::string& template_id, const EnvelopeVerificationContext& vctx,
    bool preview_3d_confirmed, bool operator_freeze_confirmed, int64_t ts_ms,
    SkillTemplateRecord& out_record, EnvelopeVerificationReport& out_report) {
    out_report = {};
    auto deny_v11 = [&]() {
        out_report.status = TemplateGateStatus::MODE_FORBIDDEN; out_report.diagnostic_code = "LEGACY_FREEZE_FORBIDDEN_FOR_TEACHING_V11";
        out_report.detail = "teaching_v11_requires_authenticated_approval_transaction"; return TemplateGateStatus::MODE_FORBIDDEN;
    };
    if (ns_ != TemplateStorageNamespace::LEGACY_AUTONOMY_V10) return deny_v11();
    if (!IsSafeCatalogId(template_id)) return TemplateGateStatus::INVALID_ARGUMENT;
    SkillTemplateRecord* found = nullptr;
    for (auto& r : records_) if (r.manifest.template_id == template_id) { found = &r; break; }
    if (found == nullptr) return TemplateGateStatus::NOT_FOUND;
    if (found->manifest.schema_version != kSkillTemplateSchemaV10 || found->manifest.teaching_pins.has_value()) return deny_v11();
    if (found->saved_revision == std::numeric_limits<uint64_t>::max()) return TemplateGateStatus::INVALID_ARGUMENT;
    if (!preview_3d_confirmed || !operator_freeze_confirmed) return TemplateGateStatus::HUMAN_APPROVAL_REQUIRED;
    if (const auto vst = VerifyTemplateEnvelopeOffline(vctx, found->manifest, out_report); vst != TemplateGateStatus::OK) return vst;

    SkillTemplateRecord frozen = *found;
    frozen.status = SkillTemplateStatus::APPROVED_FROZEN; frozen.manifest.template_sha256 = ComputeSkillTemplateSha256(frozen.manifest);
    frozen.saved_revision = found->saved_revision + 1ULL; frozen.approved_ts_ms = std::max<int64_t>(1, ts_ms);
    if (!templates_dir_.empty()) { if (const auto sst = SaveAtomic(frozen); sst != TemplateGateStatus::OK) return sst; }
    *found = frozen; out_record = frozen; return TemplateGateStatus::OK;
}

TemplateGateStatus ApprovedSkillTemplateRegistry::SaveAtomic(const SkillTemplateRecord& rec) {
    try {
        if (!IsValidNamespace(ns_)) return TemplateGateStatus::INVALID_ARGUMENT;
        if (templates_dir_.empty()) return TemplateGateStatus::OK;
        const auto dst = ResolveStoragePath(rec.manifest.template_id);
        if (dst.empty()) return TemplateGateStatus::INVALID_ARGUMENT;
        std::error_code ec; std::filesystem::create_directories(dst.parent_path(), ec);
        if (ec || !std::filesystem::is_directory(dst.parent_path(), ec)) return TemplateGateStatus::IO_ERROR;
        std::string body;
        if (ns_ == TemplateStorageNamespace::TEACHING_SIM_V11) {
            if (!SerializeTeachingManifestV11RecordJson(rec, body)) return TemplateGateStatus::INVALID_ARGUMENT;
        } else {
            if (rec.manifest.schema_version != kSkillTemplateSchemaV10 || rec.manifest.teaching_pins.has_value()) return TemplateGateStatus::MODE_FORBIDDEN;
            auto doc = BuildCanonicalManifestJson(rec.manifest);
            doc["status"] = ToString(rec.status); doc["saved_revision"] = rec.saved_revision;
            doc["approved_ts_ms"] = rec.approved_ts_ms; doc["skill_flow_json"] = rec.manifest.skill_flow_json;
            doc["template_sha256"] = rec.manifest.template_sha256;
            body = doc.dump(2, ' ', false, nlohmann::json::error_handler_t::replace) + "\n";
        }
        std::filesystem::path tmp; bool found_tmp = false;
        for (int k = 0; k < 64; ++k) {
            tmp = dst; tmp += ".tmp." + std::to_string(++io_nonce_);
            if (!std::filesystem::exists(tmp, ec) && !ec) { found_tmp = true; break; }
        }
        if (!found_tmp) return TemplateGateStatus::IO_ERROR;
        {
            std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
            if (!out.is_open()) return TemplateGateStatus::IO_ERROR;
            out.write(body.data(), static_cast<std::streamsize>(body.size())); out.flush();
            if (!out.good()) { out.close(); std::error_code rm_ec; std::filesystem::remove(tmp, rm_ec); return TemplateGateStatus::IO_ERROR; }
        }
        for (int r = 0; r < 25; ++r) {
            std::filesystem::rename(tmp, dst, ec);
            if (!ec) return TemplateGateStatus::OK;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        std::error_code rm_ec; std::filesystem::remove(tmp, rm_ec);
        return TemplateGateStatus::IO_ERROR;
    } catch (...) { return TemplateGateStatus::IO_ERROR; }
}

TemplateGateStatus ApprovedSkillTemplateRegistry::LoadFromDisk(const std::string& template_id, SkillTemplateRecord& out_record) {
    try {
        const std::string tid = template_id; out_record = {};
        if (!IsValidNamespace(ns_) || !IsSafeCatalogId(tid) || templates_dir_.empty()) return TemplateGateStatus::INVALID_ARGUMENT;
        const auto fp = ResolveStoragePath(tid);
        if (fp.empty()) return TemplateGateStatus::INVALID_ARGUMENT;
        std::error_code ec;
        if (!std::filesystem::exists(fp, ec)) return ec ? TemplateGateStatus::IO_ERROR : TemplateGateStatus::NOT_FOUND;
        if (ns_ == TemplateStorageNamespace::TEACHING_SIM_V11) {
            SkillTemplateRecord rec{};
            if (const auto pst = detail::LoadTeachingManifestV11FromDisk(fp, tid, rec); pst != TemplateGateStatus::OK) return pst;
            bool updated = false;
            for (auto& ex : records_) if (ex.manifest.template_id == tid) { ex = rec; updated = true; break; }
            if (!updated) records_.push_back(rec);
            out_record = std::move(rec); return TemplateGateStatus::OK;
        }
        const auto sz = std::filesystem::file_size(fp, ec);
        if (ec || sz == 0u || sz > kMaxTemplateFileBytes) return TemplateGateStatus::CORRUPT_TEMPLATE;
        std::ifstream in(fp, std::ios::binary);
        if (!in.is_open()) return TemplateGateStatus::IO_ERROR;
        const auto j = nlohmann::json::parse(in, nullptr, false);
        if (j.is_discarded() || !j.is_object() || HasAnyV11Key(j)) return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;

        SkillTemplateRecord rec{};
        auto& m = rec.manifest;
        std::string st_str;
        uint64_t srev = 0, ats = 0, age = 0, ret = 0, lit = 0, rwk = 0, wt = 0;
        if (!ReqStr(j, "schema", m.schema_version) || !ReqStr(j, "template_id", m.template_id) || m.template_id != tid ||
            !ReqStr(j, "status", st_str) || !ReqU64(j, "saved_revision", srev) || srev == 0ULL || !ReqU64(j, "approved_ts_ms", ats) || ats > 0x7FFFFFFFFFFFFFFFULL ||
            !ReqStr(j, "skill_flow_json", m.skill_flow_json) || !ReqStr(j, "skill_flow_canonical_sha256", m.skill_flow_canonical_sha256) ||
            !ReqStr(j, "robot_model_id", m.robot_model_id) || !ReqStr(j, "tcp_id", m.tcp_id) || !ReqU64(j, "tcp_revision", m.tcp_revision) ||
            !ReqStr(j, "workpiece_frame_id", m.workpiece_frame_id) || !ReqU64(j, "workpiece_frame_revision", m.workpiece_frame_revision) ||
            !ReqStr(j, "sensor_calibration_id", m.sensor_calibration_id) || !ReqU64(j, "sensor_calib_revision", m.sensor_calib_revision) ||
            !ReqU64(j, "workspace_zones_revision", m.workspace_zones_revision) ||
            !ReqStr(j, "payload_id", m.payload_id) || !ReqU64(j, "payload_revision", m.payload_revision) ||
            !ReqStr(j, "template_sha256", m.template_sha256) ||
            !j.contains("approved_perception_model_hashes") || !j["approved_perception_model_hashes"].is_array() ||
            !j.contains("allowed_pose_envelope") || !j["allowed_pose_envelope"].is_object() ||
            !j.contains("autonomy_limits") || !j["autonomy_limits"].is_object())
            return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;

        for (const auto& h : j["approved_perception_model_hashes"]) {
            if (!h.is_string()) return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;
            m.approved_perception_model_hashes.push_back(h.get<std::string>());
        }
        const auto& ej = j["allowed_pose_envelope"]; const auto& lj = j["autonomy_limits"];
        if (!ReqFin(ej, "dx_max_mm", m.allowed_pose_envelope.dx_max_mm) || !ReqFin(ej, "dy_max_mm", m.allowed_pose_envelope.dy_max_mm) ||
            !ReqFin(ej, "dz_max_mm", m.allowed_pose_envelope.dz_max_mm) || !ReqFin(ej, "droll_max_deg", m.allowed_pose_envelope.droll_max_deg) ||
            !ReqFin(ej, "dpitch_max_deg", m.allowed_pose_envelope.dpitch_max_deg) || !ReqFin(ej, "dyaw_max_deg", m.allowed_pose_envelope.dyaw_max_deg) ||
            !ReqFin(lj, "max_online_trim_ratio", m.autonomy_limits.max_online_trim_ratio) ||
            !ReqFin(lj, "min_confidence", m.autonomy_limits.min_confidence) || !ReqFin(lj, "min_inlier_ratio", m.autonomy_limits.min_inlier_ratio) ||
            !ReqFin(lj, "max_icp_rms_mm", m.autonomy_limits.max_icp_rms_mm) ||
            !ReqU64(lj, "max_scene_age_ms", age) || !ReqU64(lj, "max_perception_retries", ret) ||
            !ReqU64(lj, "max_loop_iterations", lit) || !ReqU64(lj, "max_autonomous_rework_passes", rwk) || !ReqU64(lj, "wait_timeout_ms", wt) ||
            age > 10000ULL || ret > 5ULL || lit > 10000ULL || rwk > 1ULL || wt > 60000ULL)
            return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;
        m.autonomy_limits.max_scene_age_ms = static_cast<uint32_t>(age);
        m.autonomy_limits.max_perception_retries = static_cast<uint32_t>(ret);
        m.autonomy_limits.max_loop_iterations = static_cast<uint32_t>(lit);
        m.autonomy_limits.max_autonomous_rework_passes = static_cast<uint32_t>(rwk);
        m.autonomy_limits.wait_timeout_ms = static_cast<uint32_t>(wt);

        std::string m_err, canon_sf, sf_sha;
        if (!ValidateManifestFields(m, m_err) || !CanonicalizeSkillFlowJson(m.skill_flow_json, canon_sf, sf_sha) ||
            sf_sha != m.skill_flow_canonical_sha256)
            return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;

        if (st_str == "DRAFT_PROPOSAL") {
            if (ats != 0ULL || !m.template_sha256.empty()) return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;
            rec.status = SkillTemplateStatus::DRAFT_PROPOSAL;
        } else if (st_str == "VERIFIED_OFFLINE") {
            if (ats != 0ULL || !m.template_sha256.empty()) return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;
            rec.status = SkillTemplateStatus::VERIFIED_OFFLINE;
        } else if (st_str == "APPROVED_FROZEN") {
            rec.status = SkillTemplateStatus::APPROVED_FROZEN;
            if (ats == 0ULL || !IsValidSha256Hex64(m.template_sha256) || m.template_sha256 != ComputeSkillTemplateSha256(m))
                return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;
        } else return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT;

        rec.saved_revision = srev; rec.approved_ts_ms = static_cast<int64_t>(ats);
        bool updated = false;
        for (auto& ex : records_) if (ex.manifest.template_id == tid) { ex = rec; updated = true; break; }
        if (!updated) records_.push_back(rec);
        out_record = std::move(rec); return TemplateGateStatus::OK;
    } catch (...) { return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT; }
}

TemplateGateStatus ApprovedSkillTemplateRegistry::GetTemplate(const std::string& template_id, SkillTemplateRecord& out_record) const {
    for (const auto& r : records_) if (r.manifest.template_id == template_id) { out_record = r; return TemplateGateStatus::OK; }
    return TemplateGateStatus::NOT_FOUND;
}
std::vector<SkillTemplateRecord> ApprovedSkillTemplateRegistry::ListTemplates() const { return records_; }

TemplateGateStatus ApprovedSkillTemplateRegistry::VerifyRuntimeContext(
    const SkillTemplateRecord& rec, const SkillTemplateContextPin& live_ctx, std::string* out_drift_detail) {
    auto drift = [&](const char* d) { if (out_drift_detail != nullptr) *out_drift_detail = d; return TemplateGateStatus::TEMPLATE_CONTEXT_DRIFT; };
    if (rec.manifest.schema_version == kSkillTemplateSchemaV11 ||
        rec.manifest.teaching_pins.has_value() || live_ctx.teaching_pins.has_value()) {
        if (out_drift_detail != nullptr) *out_drift_detail = "teaching_sim_only_template_forbidden_on_legacy_execution_path";
        return TemplateGateStatus::MODE_FORBIDDEN;
    }
    if (rec.status != SkillTemplateStatus::APPROVED_FROZEN) return drift("template_not_approved_frozen");
    std::string m_err, canon_sf, sf_sha;
    if (!ValidateManifestFields(rec.manifest, m_err)) return drift(m_err.c_str());
    if (!CanonicalizeSkillFlowJson(rec.manifest.skill_flow_json, canon_sf, sf_sha) || sf_sha != rec.manifest.skill_flow_canonical_sha256)
        return drift("skill_flow_sha256_mismatch");
    if (!IsValidSha256Hex64(rec.manifest.template_sha256) || rec.manifest.template_sha256 != ComputeSkillTemplateSha256(rec.manifest))
        return drift("template_sha256_tampered");
    if (!live_ctx.payload_verified) return drift("payload_not_verified");
    const auto& m = rec.manifest;
    if (live_ctx.robot_model_id != m.robot_model_id) return drift("robot_model_id_drift");
    if (live_ctx.tcp_id != m.tcp_id || live_ctx.tcp_revision != m.tcp_revision) return drift("tcp_id_or_revision_drift");
    if (live_ctx.workpiece_frame_id != m.workpiece_frame_id || live_ctx.workpiece_frame_revision != m.workpiece_frame_revision) return drift("workpiece_frame_or_revision_drift");
    if (live_ctx.sensor_calibration_id != m.sensor_calibration_id || live_ctx.sensor_calib_revision != m.sensor_calib_revision) return drift("sensor_calib_or_revision_drift");
    if (live_ctx.workspace_zones_revision != m.workspace_zones_revision) return drift("workspace_zones_revision_drift");
    if (live_ctx.payload_id != m.payload_id || live_ctx.payload_revision != m.payload_revision) return drift("payload_id_or_revision_drift");
    if (!IsValidSha256Hex64(live_ctx.active_perception_model_sha256) ||
        std::find(m.approved_perception_model_hashes.begin(), m.approved_perception_model_hashes.end(), live_ctx.active_perception_model_sha256) == m.approved_perception_model_hashes.end())
        return drift("perception_model_hash_not_approved");
    if (out_drift_detail != nullptr) *out_drift_detail = "OK";
    return TemplateGateStatus::OK;
}
}  // namespace robotcontroller::planning
