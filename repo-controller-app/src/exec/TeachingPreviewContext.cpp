// Non-RT hardware-isolated TeachingPreviewContext builder, integrity seal & multi-burst preview runner (AI-TEACH-01-CF06, R3).
#include "robotcontroller/exec/TeachingPreviewContext.hpp"
#include "robotcontroller/adapters/WeldJobAdapter.hpp"
#include "robotcontroller/exec/BurstPreflightPipeline.hpp"
#include "robotcontroller/exec/SemanticSkillFlowResolver.hpp"
#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include "robotcontroller/planning/CollisionPreflightChecker.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include "robotcontroller/planning/TeachingSkillCatalog.hpp"
#include "robotcontroller/planning/TeachingWorldSnapshot.hpp"
#include "robotcontroller/planning/ToolCatalogRegistry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace robotcontroller::exec {
namespace {
constexpr double kMaxEnvelopeTransMm = 150.0, kMaxEnvelopeRotDeg = 30.0, kFrameMatchTol = 1.0e-5;
constexpr double kMaxTcpNormMm = 5000.0, kMaxTcpRpyRad = 12.566370614359173;  // 4*pi
inline double Cz(double v) noexcept { return (v == 0.0) ? 0.0 : v; }
void SetDetailNoexcept(std::string* out, const char* msg) noexcept { if (out != nullptr) { try { *out = msg; } catch (...) { out->clear(); } } }
void SetDetailStrNoexcept(std::string* out, const std::string& msg) noexcept { if (out != nullptr) { try { *out = msg; } catch (...) { out->clear(); } } }
TeachingPreviewStatus FailCtx(TeachingPreviewStatus st, const char* msg, std::string* out) noexcept { SetDetailNoexcept(out, msg); return st; }
bool IsHex64(std::string_view s) noexcept {
    if (s.size() != 64u) return false;
    for (unsigned char c : s) if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    return true;
}
bool IsValidPolicyVersion(std::string_view s) noexcept {
    if (s.empty() || s.size() > 64u || s.find("..") != std::string_view::npos) return false;
    for (unsigned char c : s) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '/' || c == '.')) return false;
    return true;
}
bool IsSingularityEnabled(const robotcore::safety::SafetyConfig& sc) noexcept {
    return sc.check_singularity && sc.kinematics_configured && std::isfinite(sc.sigma_min_threshold) && sc.sigma_min_threshold > 0.0 && std::isfinite(sc.jacobian_linear_scale_mm) && sc.jacobian_linear_scale_mm > 0.0;
}
bool ValidToolFrameBounds(const TeachingPreviewToolFrame& t) noexcept {
    double sq = 0.0;
    for (std::size_t i = 0u; i < 3u; ++i) { if (!std::isfinite(t.tcp_xyz_mm[i]) || !std::isfinite(t.tcp_rpy_rad[i]) || std::fabs(t.tcp_rpy_rad[i]) > kMaxTcpRpyRad) return false; sq += t.tcp_xyz_mm[i] * t.tcp_xyz_mm[i]; }
    return std::isfinite(sq) && sq <= (kMaxTcpNormMm * kMaxTcpNormMm);
}
std::array<double, 16> Mul4x4(const std::array<double, 16>& a, const std::array<double, 16>& b) noexcept {
    std::array<double, 16> c{}; for (std::size_t r = 0u; r < 4u; ++r) for (std::size_t k = 0u; k < 4u; ++k) for (std::size_t j = 0u; j < 4u; ++j) c[r * 4u + j] += a[r * 4u + k] * b[k * 4u + j]; return c;
}
bool ComputeWorldFrameInBase(const planning::TeachingWorldSnapshot& world, std::string_view frame_id, std::array<double, 16>& out_tf) noexcept {
    std::array<double, 16> acc{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}; std::string_view cur = frame_id;
    for (std::size_t hops = 0u; hops <= world.frames.size(); ++hops) {
        if (cur == "base") { out_tf = acc; return true; }
        const planning::TeachingWorldFrame* f = nullptr; for (const auto& cand : world.frames) if (cand.frame_id == cur) { f = &cand; break; }
        if (f == nullptr) return false;
        acc = Mul4x4(f->transform_parent_to_frame, acc); cur = f->parent_id;
    }
    return false;
}
planning::CollisionCheckConfig ToCollisionConfig(const TeachingPreviewCollisionPolicy& p) noexcept {
    planning::CollisionCheckConfig c{}; c.floor_z_mm = Cz(p.floor_z_mm); c.safety_margin_mm = Cz(p.safety_margin_mm);
    c.workpiece_torch_clearance_mm = Cz(p.workpiece_torch_clearance_mm); c.max_scene_age_ns = p.max_scene_age_ns;
    c.substeps_per_segment = p.substeps_per_segment; c.max_tcp_substep_mm = Cz(p.max_tcp_substep_mm);
    for (std::size_t i = 0u; i < 11u; ++i) c.capsule_radii.link_radii_mm[i] = Cz(p.link_radii_mm[i]);
    c.capsule_radii.link_count = p.link_count; c.capsule_radii.track_radius_mm = Cz(p.track_radius_mm);
    c.capsule_radii.flange_radius_mm = Cz(p.flange_radius_mm); c.capsule_radii.torch_radius_mm = Cz(p.torch_radius_mm); c.capsule_radii.has_explicit_radii = p.has_explicit_radii;
    return c;
}
jobs::ToolFrameSnapshot ToToolSnapshot(const TeachingPreviewToolFrame& t) {
    jobs::ToolFrameSnapshot s{}; s.tcp_id = t.tcp_id; s.frame_id = t.frame_id;
    for (std::size_t i = 0u; i < 3u; ++i) { s.tcp_xyz_mm[i] = Cz(t.tcp_xyz_mm[i]); s.tcp_rpy_rad[i] = Cz(t.tcp_rpy_rad[i]); }
    return s;
}
planning::TeachingWorldRuntimeCheck MakeWorldRuntimeCheck(const planning::TeachingWorldSnapshot& w, const TeachingPreviewContextPins& pins, uint64_t now_mono_ns, uint64_t max_age_ns) {
    planning::TeachingWorldRuntimeCheck c{}; c.require_sim_phase1 = pins.require_sim_phase1; c.require_fixture = pins.require_fixture; c.require_clamp = pins.require_clamp;
    c.now_monotonic_ns = now_mono_ns; c.max_age_ns = max_age_ns; c.expected_revision = w.revision; c.expected_calibration_revision = w.calibration_revision;
    c.expected_world_id = w.world_id; c.expected_world_sha256 = w.world_sha256; c.expected_snapshot_sha256 = w.snapshot_sha256;
    c.expected_scene_geometry_hash = w.scene_geometry_hash; c.required_object_ids = pins.required_object_ids; return c;
}

// Bijective zero-eliding canonical encoder into a stack buffer for fast full-context SHA-256 sealing.
struct SealBuf {
    static constexpr std::size_t kCap = 4096u;
    uint8_t st[kCap]; std::size_t n = 0u; std::vector<uint8_t> heap;
    void Raw(const void* p, std::size_t sz) {
        if (heap.empty() && n + sz <= kCap) { std::memcpy(st + n, p, sz); n += sz; return; }
        if (heap.empty()) { heap.reserve(std::max(kCap * 2u, n + sz)); heap.insert(heap.end(), st, st + n); }
        const auto* u = static_cast<const uint8_t*>(p); heap.insert(heap.end(), u, u + sz);
    }
    void U8(uint8_t v) { Raw(&v, 1u); } void U16(uint16_t v) { Raw(&v, 2u); }
    void U32(uint32_t v) { Raw(&v, 4u); } void U64(uint64_t v) { Raw(&v, 8u); }
    void F64(double v) { const double z = Cz(v); uint64_t bits = 0ULL; std::memcpy(&bits, &z, 8u); if (bits == 0ULL) U8(0u); else { U8(1u); Raw(&bits, 8u); } }
    void Str(std::string_view s) { U32(static_cast<uint32_t>(s.size())); if (!s.empty()) Raw(s.data(), s.size()); }
    void Hex32(std::string_view hx) {
        if (!IsHex64(hx)) { Str(hx); return; }
        uint8_t raw[32]; auto nib = [](char c) noexcept -> uint8_t { return static_cast<uint8_t>((c >= 'a') ? (c - 'a' + 10) : (c - '0')); };
        for (std::size_t i = 0u; i < 32u; ++i) raw[i] = static_cast<uint8_t>((nib(hx[2u * i]) << 4u) | nib(hx[2u * i + 1u]));
        Raw(raw, 32u);
    }
    void FSeq(const double* a, std::size_t cnt) {
        uint16_t mask = 0u; double nz[16]; std::size_t k = 0u;
        for (std::size_t i = 0u; i < cnt; ++i) { const double z = Cz(a[i]); uint64_t bits = 0ULL; std::memcpy(&bits, &z, 8u); if (bits != 0ULL) { mask |= static_cast<uint16_t>(1u << i); nz[k++] = z; } }
        U16(mask); if (k > 0u) Raw(nz, k * 8u);
    }
    template <class... Ts> void FU8(Ts... vs) { (U8(static_cast<uint8_t>(vs)), ...); }
    template <class... Ts> void FU32(Ts... vs) { (U32(static_cast<uint32_t>(vs)), ...); }
    template <class... Ts> void FU64(Ts... vs) { (U64(static_cast<uint64_t>(vs)), ...); }
    template <class... Ts> void FF(Ts... vs) { static_assert(sizeof...(Ts) <= 16u); const double a[] = {static_cast<double>(vs)...}; FSeq(a, sizeof...(Ts)); }
    template <class... Ts> void FS(Ts&&... vs) { (Str(vs), ...); }
    template <std::size_t N> void FArr(const std::array<double, N>& a) { static_assert(N <= 16u); FSeq(a.data(), N); }
    void FRaw3(const double a[3]) { FSeq(a, 3u); }
    std::string Sha256Hex() const { return planning::ComputeSha256Hex(heap.empty() ? st : heap.data(), heap.empty() ? n : heap.size()); }
};

std::string ComputeContextIntegritySha256(const TeachingPreviewContext& ctx) {
    SealBuf b; b.Str("tpcs/3");
    if (ctx.world) {
        const auto& w = *ctx.world;
        b.Hex32(w.world_sha256); b.Hex32(w.snapshot_sha256); b.Hex32(w.scene_geometry_hash);
        b.FS(w.world_id, w.world_kind, w.clock_domain); b.FU64(w.revision, w.calibration_revision, w.captured_ns);
        b.U32(static_cast<uint32_t>(w.seams.size()));
        for (const auto& sm : w.seams) {
            b.FS(sm.seam_id, sm.workpiece_id, sm.frame_id, sm.path_ref, sm.entry_pose_ref, sm.exit_pose_ref);
            b.U32(static_cast<uint32_t>(sm.approved_recipe_ids.size())); for (const auto& rid : sm.approved_recipe_ids) b.Str(rid);
        }
    }
    if (ctx.catalog) { b.Hex32(ctx.catalog->catalog_sha256); b.Str(ctx.catalog->catalog_id); b.U64(ctx.catalog->revision); }
    if (ctx.assets) {
        b.Hex32(ctx.assets->assets_content_hash); b.Hex32(ctx.assets->recipe_content_hash); b.U32(static_cast<uint32_t>(ctx.assets->recipes.size()));
        for (const auto& re : ctx.assets->recipes) {
            const auto& r = re.recipe; b.Str(r.recipe_id);
            b.FF(r.wire_feed_mm_min, r.voltage_v, r.current_a, r.travel_speed_mm_s, r.crater_wire_feed_mm_min, r.crater_voltage_v);
            b.FU64(r.preflow_ns, r.ignition_timeout_ns, r.crater_fill_ns, r.postflow_ns, r.arc_loss_timeout_ns, r.stale_feedback_ns);
        }
    }
    const auto& sc = ctx.package.safety;
    const uint32_t sc_bits = (sc.check_velocity ? 1u : 0u) | (sc.check_acceleration ? 2u : 0u) | (sc.check_cartesian ? 4u : 0u) |
                             (sc.check_singularity ? 8u : 0u) | (sc.check_process ? 16u : 0u) | (sc.kinematics_configured ? 32u : 0u) | (sc.allow_seam_offset ? 64u : 0u);
    b.FU32(sc.num_joints, sc.num_external_axes, sc.strictness, sc_bits); b.FU64(sc.cycle_ns, sc.stale_feedback_ns, sc.stale_command_ns);
    b.FArr(sc.q_min); b.FArr(sc.q_max); b.FArr(sc.qd_max); b.FArr(sc.qdd_max);
    for (const auto& l : sc.dh) b.FF(l.a_mm, l.alpha_rad, l.d_mm, l.theta_offset_rad, l.sign);
    b.FArr(sc.tcp_xyz_mm); b.FArr(sc.tcp_rpy_rad); b.FArr(sc.work_normal);
    b.FF(sc.workspace_x_min, sc.workspace_x_max, sc.workspace_y_min, sc.workspace_y_max, sc.workspace_z_min, sc.workspace_z_max,
         sc.sigma_min_threshold, sc.jacobian_linear_scale_mm, sc.torch_angle_max_deg, sc.travel_speed_max_mm_s, sc.wire_feed_max_mm_min);
    const auto& kn = ctx.package.kinematics;
    b.FS(kn.name, kn.model_type); b.FU8(kn.num_joints, kn.ik_solver, kn.wrist_type, kn.dh_table.convention, kn.dh_table.num_joints);
    for (const auto& p : kn.dh_table.params) b.FF(p.a, p.alpha, p.d, p.theta_offset, p.sign, p.q_min, p.q_max);
    b.U32(static_cast<uint32_t>(kn.home_position.size())); for (double v : kn.home_position) b.F64(v);
    b.FRaw3(kn.tcp_offset); b.U32(static_cast<uint32_t>(kn.joints.size()));
    for (const auto& jc : kn.joints) {
        b.Str(jc.name); b.U8(jc.is_revolute ? 1u : 0u);
        b.FF(jc.dh.a, jc.dh.alpha, jc.dh.d, jc.dh.theta_offset, jc.dh.sign, jc.min_limit, jc.max_limit, jc.max_velocity, jc.max_acceleration);
        b.FRaw3(jc.origin_xyz); b.FRaw3(jc.origin_rpy); b.FRaw3(jc.axis);
    }
    const auto& u6 = ctx.package.urdf; b.U8(u6.configured ? 1u : 0u);
    if (u6.configured) {
        b.FArr(u6.flange_xyz_mm); b.FArr(u6.flange_rpy_rad);
        for (const auto& j : u6.joints) { b.FArr(j.origin_xyz_mm); b.FArr(j.origin_rpy_rad); b.FArr(j.axis); b.FF(j.q_min_rad, j.q_max_rad); b.U8(j.is_revolute ? 1u : 0u); }
    }
    const auto& nd = ctx.package.ndof_urdf;
    b.FU8(nd.configured, nd.arm_dof, nd.ext_dof, nd.ext_track_count, nd.positioner_configured, nd.family, nd.task_mask);
    if (nd.configured != 0u) {
        b.FArr(nd.flange_xyz_mm); b.FArr(nd.flange_rpy_rad); b.FArr(nd.positioner_base_xyz_mm); b.FArr(nd.positioner_base_rpy_rad);
        b.FArr(nd.positioner_faceplate_xyz_mm); b.FArr(nd.positioner_faceplate_rpy_rad);
        for (const auto& j : nd.joints) { b.FArr(j.origin_xyz_mm); b.FArr(j.origin_rpy_rad); b.FArr(j.axis); b.FF(j.sign, j.q_min, j.q_max); b.U8(static_cast<uint8_t>(j.kind)); }
    }
    b.U8(ctx.package.motion.has_jerk_limits ? 1u : 0u); b.FArr(ctx.package.motion.max_jerk_rad_s3); b.FArr(ctx.package.motion.all_max_jerk_rad_s3);
    b.FU32(ctx.package.external_axes.size(), ctx.package.positioner_frame.configured ? 1u : 0u);
    b.FS(ctx.tool.tcp_id, ctx.tool.frame_id); b.FArr(ctx.tool.tcp_xyz_mm); b.FArr(ctx.tool.tcp_rpy_rad); b.FArr(ctx.start_q11); b.FArr(ctx.nominal_T_base_workpiece);
    const auto& cp = ctx.collision_policy;
    b.FF(cp.floor_z_mm, cp.safety_margin_mm, cp.workpiece_torch_clearance_mm, cp.max_tcp_substep_mm, cp.track_radius_mm, cp.flange_radius_mm, cp.torch_radius_mm);
    b.U64(cp.max_scene_age_ns); b.FU32(cp.substeps_per_segment, cp.link_count, cp.has_explicit_radii ? 1u : 0u); b.FArr(cp.link_radii_mm);
    b.FU8(ctx.zones.cartesian_count, ctx.zones.axis_count);
    for (uint8_t i = 0u; i < ctx.zones.cartesian_count && i < ctx.zones.cartesian.size(); ++i) {
        const auto& z = ctx.zones.cartesian[i]; b.FU8(z.id, z.mode, z.check_flange_and_wrist ? 1u : 0u);
        b.FArr(z.origin_xyz_mm); b.FArr(z.origin_rpy_rad); b.FArr(z.min_xyz_mm); b.FArr(z.max_xyz_mm);
    }
    for (uint8_t i = 0u; i < ctx.zones.axis_count && i < ctx.zones.axis.size(); ++i) {
        const auto& z = ctx.zones.axis[i]; b.FU32(z.id, z.mode, z.axis_mask); b.FArr(z.min_rad); b.FArr(z.max_rad);
    }
    b.U32(static_cast<uint32_t>(ctx.submit_rules.size()));
    for (const auto& r : ctx.submit_rules) { b.FS(r.rule_id, r.raw_statement); b.FU32(r.op, r.in_a, r.in_b, r.target_out_pin, r.stop_mode, r.const_val ? 1u : 0u); }
    b.FF(ctx.envelope.dx_max_mm, ctx.envelope.dy_max_mm, ctx.envelope.dz_max_mm, ctx.envelope.droll_max_deg, ctx.envelope.dpitch_max_deg, ctx.envelope.dyaw_max_deg,
         ctx.payload_velocity_scale, ctx.payload_accel_jerk_scale);
    const auto& p = ctx.pins;
    b.FS(p.robot_model_id, p.tcp_id, p.workpiece_frame_id, p.sensor_calibration_id, p.payload_id, p.policy_version, p.execution_backend);
    b.FU64(p.tcp_revision, p.workpiece_frame_revision, p.sensor_calib_revision, p.workspace_zones_revision, p.payload_revision);
    b.U32(static_cast<uint32_t>(p.required_object_ids.size())); for (const auto& oid : p.required_object_ids) b.Str(oid);
    const uint32_t pbits = (p.require_sim_phase1 ? 1u : 0u) | (p.require_fixture ? 2u : 0u) | (p.require_clamp ? 4u : 0u) |
                           (ctx.payload_verified ? 8u : 0u) | (ctx.is_t1_mode ? 16u : 0u) | (ctx.require_verified_world ? 32u : 0u) | (ctx.hardware_isolated ? 64u : 0u);
    b.U32(pbits); b.FU64(ctx.now_monotonic_ns, ctx.max_world_age_ns);
    return b.Sha256Hex();
}

TeachingPreviewStatus ValidatePolicyAndPins(const TeachingPreviewContextInput& in, std::string* out) {
    const auto& p = in.pins;
    if (!p.require_sim_phase1 || p.execution_backend != kTeachingExecutionBackendSimOnly) return FailCtx(TeachingPreviewStatus::POLICY_VIOLATION, "phase1_sim_only_policy_required", out);
    if (!planning::IsSafeCatalogId(p.robot_model_id) || !planning::IsSafeCatalogId(p.tcp_id) || !planning::IsSafeCatalogId(p.workpiece_frame_id) || p.workpiece_frame_id == "base" ||
        !planning::IsSafeCatalogId(p.sensor_calibration_id) || !planning::IsSafeCatalogId(p.payload_id) || !IsValidPolicyVersion(p.policy_version))
        return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_context_pin_identifier", out);
    if (p.tcp_revision == 0ULL || p.workpiece_frame_revision == 0ULL || p.sensor_calib_revision == 0ULL || p.workspace_zones_revision == 0ULL || p.payload_revision == 0ULL)
        return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "non_positive_context_pin_revision", out);
    for (const auto& oid : p.required_object_ids) if (!planning::IsSafeCatalogId(oid)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_required_object_id", out);
    if (!in.payload_verified) return FailCtx(TeachingPreviewStatus::POLICY_VIOLATION, "payload_not_verified", out);
    if (!std::isfinite(in.payload_velocity_scale) || in.payload_velocity_scale < 0.25 || in.payload_velocity_scale > 1.0 ||
        !std::isfinite(in.payload_accel_jerk_scale) || in.payload_accel_jerk_scale < 0.25 || in.payload_accel_jerk_scale > 1.0)
        return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_payload_derating_scale", out);
    const auto& e = in.envelope; const auto ok_b = [](double v, double hi) noexcept { return std::isfinite(v) && v >= 0.0 && v <= hi; };
    if (!ok_b(e.dx_max_mm, kMaxEnvelopeTransMm) || !ok_b(e.dy_max_mm, kMaxEnvelopeTransMm) || !ok_b(e.dz_max_mm, kMaxEnvelopeTransMm) ||
        !ok_b(e.droll_max_deg, kMaxEnvelopeRotDeg) || !ok_b(e.dpitch_max_deg, kMaxEnvelopeRotDeg) || !ok_b(e.dyaw_max_deg, kMaxEnvelopeRotDeg))
        return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_pose_envelope_bounds", out);
    if (!in.submit_rules.empty()) {
        for (const auto& r : in.submit_rules) if (!planning::IsSafeCatalogId(r.rule_id)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_submit_io_rule", out);
        planning::BackgroundSubmitSupervisor sup{};
        if (sup.ConfigureProgram(in.submit_rules, 0ULL) != planning::SubmitStatus::OK) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_submit_io_rule", out);
    }
    return TeachingPreviewStatus::OK;
}
bool SameSourceMap(const std::vector<SemanticSourceMapEntry>& a, const std::vector<SemanticSourceMapEntry>& b) noexcept {
    if (a.size() != b.size()) return false;
    for (std::size_t i = 0u; i < a.size(); ++i)
        if (a[i].native_node_id != b[i].native_node_id || a[i].semantic_node_id != b[i].semantic_node_id ||
            a[i].block_index != b[i].block_index || a[i].segment_index != b[i].segment_index || a[i].is_weld_barrier != b[i].is_weld_barrier) return false;
    return true;
}
}  // namespace

const char* ToString(TeachingPreviewStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_CONTEXT", "WORLD_INVALID", "CATALOG_OR_ASSETS_INVALID", "PACKAGE_OR_SINGULARITY_INVALID", "POLICY_VIOLATION", "IR_VALIDATION_FAILED", "PREFLIGHT_REJECTED"};
    return static_cast<unsigned>(s) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(RestrictedIrStatus s) noexcept {
    static const char* const k[] = {"OK", "INVALID_HEADER_OR_EMPTY", "FORBIDDEN_BLOCK_KIND", "FORBIDDEN_ISR_SUBROUTINE", "FORBIDDEN_MOTION_PRIMITIVE", "FORBIDDEN_MOTION_ATTRIBUTE", "FORBIDDEN_WELD_BARRIER", "BUDGET_EXCEEDED", "SOURCE_MAP_OR_RECIPE_MISMATCH"};
    return static_cast<unsigned>(s) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(s)] : "UNKNOWN";
}
const char* ToString(SimulationMarkerKind knd) noexcept {
    static const char* const k[] = {"ARC_START_MARKER", "ARC_END_MARKER"};
    return static_cast<unsigned>(knd) < (sizeof(k) / sizeof(k[0])) ? k[static_cast<unsigned>(knd)] : "UNKNOWN";
}

TeachingPreviewStatus BuildVerifiedTeachingPreviewContext(
    const TeachingPreviewContextInput& input, TeachingPreviewContextHandle& out_ctx, std::string* out_detail) noexcept {
    try {
        out_ctx.reset(); if (out_detail != nullptr) out_detail->clear();
        if (const auto pst = ValidatePolicyAndPins(input, out_detail); pst != TeachingPreviewStatus::OK) return pst;
        if (input.world == nullptr) return FailCtx(TeachingPreviewStatus::WORLD_INVALID, "WORLD_REQUIRED", out_detail);
        if (!planning::VerifyTeachingWorldDigestIntegrity(*input.world)) return FailCtx(TeachingPreviewStatus::WORLD_INVALID, "WORLD_GEOMETRY_MISMATCH", out_detail);
        if (input.pins.sensor_calib_revision != input.world->calibration_revision) return FailCtx(TeachingPreviewStatus::WORLD_INVALID, "WORLD_CALIBRATION_MISMATCH", out_detail);
        const auto wchk = MakeWorldRuntimeCheck(*input.world, input.pins, input.now_monotonic_ns, input.max_world_age_ns);
        if (const auto wst = planning::VerifyTeachingWorldHandle(input.world, wchk); wst != planning::TeachingWorldStatus::OK) return FailCtx(TeachingPreviewStatus::WORLD_INVALID, planning::ToString(wst), out_detail);
        if (input.catalog == nullptr || !planning::VerifyTeachingSkillCatalogIntegrity(*input.catalog)) return FailCtx(TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID, "invalid_skill_catalog_handle", out_detail);
        if (input.assets == nullptr || !planning::VerifyTeachingApprovedAssetsIntegrity(*input.assets)) return FailCtx(TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID, "invalid_approved_assets_handle", out_detail);
        std::string bind_det;
        if (planning::VerifyWorldAssetBindings(*input.world, *input.assets, &bind_det) != planning::TeachingCatalogStatus::OK)
            return SetDetailStrNoexcept(out_detail, bind_det.empty() ? "world_asset_binding_failed" : bind_det), TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID;
        if (!input.package.external_axes.empty() || input.package.positioner_frame.configured || input.package.safety.num_external_axes != 0 ||
            input.package.ndof_urdf.ext_dof != 0u || input.package.ndof_urdf.ext_track_count != 0u || input.package.ndof_urdf.positioner_configured != 0u)
            return FailCtx(TeachingPreviewStatus::POLICY_VIOLATION, "external_axes_forbidden_in_phase1", out_detail);
        if (!planning::IsSupportedControllerPackage(input.package)) return FailCtx(TeachingPreviewStatus::PACKAGE_OR_SINGULARITY_INVALID, "unsupported_robot_package", out_detail);
        if (input.package.kinematics.name != input.pins.robot_model_id) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "robot_model_pin_mismatch", out_detail);
        auto sc_tool = input.package.safety;
        if (!planning::IsSafeCatalogId(input.tool.tcp_id) || input.tool.tcp_id != input.pins.tcp_id || input.tool.frame_id != "base" || !ValidToolFrameBounds(input.tool))
            return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_tool_frame_or_pin_mismatch", out_detail);
        for (std::size_t i = 0u; i < 3u; ++i) { sc_tool.tcp_xyz_mm[i] = Cz(input.tool.tcp_xyz_mm[i]); sc_tool.tcp_rpy_rad[i] = Cz(input.tool.tcp_rpy_rad[i]); }
        if (!IsSingularityEnabled(sc_tool)) return FailCtx(TeachingPreviewStatus::PACKAGE_OR_SINGULARITY_INVALID, "SINGULARITY_CHECK_UNAVAILABLE", out_detail);

        const int nj = sc_tool.num_joints; std::array<double, 11> q_norm{};
        for (int i = 0; i < 11; ++i) {
            const auto u = static_cast<std::size_t>(i); const double v = input.start_q11[u];
            if (!std::isfinite(v) || (i >= nj && std::fabs(v) > 1.0e-9)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_start_q11", out_detail);
            if (i < nj && (!std::isfinite(sc_tool.q_min[u]) || !std::isfinite(sc_tool.q_max[u]) || sc_tool.q_min[u] > sc_tool.q_max[u] || !(v >= sc_tool.q_min[u] && v <= sc_tool.q_max[u])))
                return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "START_Q_OUT_OF_LIMITS", out_detail);
            q_norm[u] = (i < nj) ? Cz(v) : 0.0;
        }
        std::array<double, 16> inv_tf{}, world_wp_tf{}; double inv_err = 1.0;
        if (!adapters::VerifyRigidTransformAndInverse(input.nominal_T_base_workpiece, inv_tf, inv_err)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "non_rigid_nominal_workpiece_transform", out_detail);
        if (!ComputeWorldFrameInBase(*input.world, input.pins.workpiece_frame_id, world_wp_tf)) return FailCtx(TeachingPreviewStatus::WORLD_INVALID, "workpiece_frame_missing_in_world", out_detail);
        for (std::size_t k = 0u; k < 16u; ++k) if (!(std::fabs(world_wp_tf[k] - input.nominal_T_base_workpiece[k]) <= kFrameMatchTol))
            return FailCtx(TeachingPreviewStatus::WORLD_INVALID, "nominal_workpiece_transform_world_mismatch", out_detail);

        const auto col_cfg = ToCollisionConfig(input.collision_policy);
        const std::size_t arm_links = (input.package.ndof_urdf.configured == 1u) ? static_cast<std::size_t>(input.package.ndof_urdf.arm_dof) : 6u;
        if (!std::isfinite(col_cfg.floor_z_mm) || !std::isfinite(col_cfg.safety_margin_mm) || col_cfg.safety_margin_mm < 0.0 ||
            !std::isfinite(col_cfg.workpiece_torch_clearance_mm) || col_cfg.workpiece_torch_clearance_mm <= 0.0 || col_cfg.max_scene_age_ns == 0ULL ||
            col_cfg.substeps_per_segment == 0u || col_cfg.substeps_per_segment > 256u || !std::isfinite(col_cfg.max_tcp_substep_mm) ||
            col_cfg.max_tcp_substep_mm < 1.0 || col_cfg.max_tcp_substep_mm > 5000.0 || !planning::ValidateCapsuleRadiiConfig(col_cfg.capsule_radii, arm_links))
            return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_collision_policy", out_detail);

        if (input.zones.cartesian_count > robotcore::safety::MAX_WORKSPACE_ZONES || input.zones.axis_count > robotcore::safety::MAX_WORKSPACE_ZONES)
            return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_workspace_zone_count", out_detail);
        for (uint8_t i = 0u; i < input.zones.cartesian_count; ++i) {
            const auto& z = input.zones.cartesian[i];
            if (static_cast<uint8_t>(z.mode) > static_cast<uint8_t>(robotcore::safety::ZoneMode::INSIDE_PERMITTED)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_cartesian_zone_mode", out_detail);
            for (std::size_t k = 0u; k < 3u; ++k) if (!std::isfinite(z.origin_xyz_mm[k]) || !std::isfinite(z.origin_rpy_rad[k]) || !std::isfinite(z.min_xyz_mm[k]) || !std::isfinite(z.max_xyz_mm[k]) || z.min_xyz_mm[k] > z.max_xyz_mm[k]) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_cartesian_zone_bounds", out_detail);
        }
        for (uint8_t i = 0u; i < input.zones.axis_count; ++i) {
            const auto& z = input.zones.axis[i];
            if (static_cast<uint8_t>(z.mode) > static_cast<uint8_t>(robotcore::safety::ZoneMode::INSIDE_PERMITTED)) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_axis_zone_mode", out_detail);
            for (std::size_t k = 0u; k < static_cast<std::size_t>(robotcore::safety::MAX_JOINTS); ++k) if (!std::isfinite(z.min_rad[k]) || !std::isfinite(z.max_rad[k]) || z.min_rad[k] > z.max_rad[k]) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_axis_zone_bounds", out_detail);
        }
        const auto* ndof_chain = planning::OptionalNdofChainPtr(input.package);
        const bool zones_ok = (ndof_chain != nullptr) ? robotcore::safety::IsValidWorkspaceZoneSet(sc_tool, *ndof_chain, input.zones) : robotcore::safety::IsValidWorkspaceZoneSet(sc_tool, input.zones);
        const auto z_chk = (ndof_chain != nullptr) ? robotcore::safety::EvaluateWorkspaceZones(sc_tool, *ndof_chain, input.zones, q_norm) : robotcore::safety::EvaluateWorkspaceZones(sc_tool, input.zones, q_norm);
        if (!zones_ok || z_chk.verdict == robotcore::safety::ZoneVerdict::INVALID_CONFIG || z_chk.verdict == robotcore::safety::ZoneVerdict::INVALID_INPUT) return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "invalid_workspace_zone_config", out_detail);
        auto built = std::make_shared<TeachingPreviewContext>(); static_cast<TeachingPreviewContextInput&>(*built) = input;
        if (!built->package.urdf.configured) built->package.urdf = {};
        if (built->package.ndof_urdf.configured == 0u) built->package.ndof_urdf = {};
        for (std::size_t i = built->zones.cartesian_count; i < built->zones.cartesian.size(); ++i) built->zones.cartesian[i] = {};
        for (std::size_t i = built->zones.axis_count; i < built->zones.axis.size(); ++i) built->zones.axis[i] = {};
        for (std::size_t i = 0u; i < 3u; ++i) { built->tool.tcp_xyz_mm[i] = Cz(built->tool.tcp_xyz_mm[i]); built->tool.tcp_rpy_rad[i] = Cz(built->tool.tcp_rpy_rad[i]); }
        built->start_q11 = q_norm; for (std::size_t k = 0u; k < 16u; ++k) built->nominal_T_base_workpiece[k] = Cz(input.nominal_T_base_workpiece[k]);
        built->collision_policy.floor_z_mm = Cz(built->collision_policy.floor_z_mm); built->collision_policy.safety_margin_mm = Cz(built->collision_policy.safety_margin_mm);
        built->collision_policy.workpiece_torch_clearance_mm = Cz(built->collision_policy.workpiece_torch_clearance_mm); built->collision_policy.max_tcp_substep_mm = Cz(built->collision_policy.max_tcp_substep_mm);
        built->envelope = {Cz(input.envelope.dx_max_mm), Cz(input.envelope.dy_max_mm), Cz(input.envelope.dz_max_mm), Cz(input.envelope.droll_max_deg), Cz(input.envelope.dpitch_max_deg), Cz(input.envelope.dyaw_max_deg)};
        built->payload_velocity_scale = Cz(input.payload_velocity_scale); built->payload_accel_jerk_scale = Cz(input.payload_accel_jerk_scale);
        built->payload_verified = true; built->is_t1_mode = true; built->require_verified_world = true; built->hardware_isolated = true;
        built->context_integrity_sha256 = ComputeContextIntegritySha256(*built); out_ctx = std::move(built); return TeachingPreviewStatus::OK;
    } catch (...) { out_ctx.reset(); return FailCtx(TeachingPreviewStatus::INVALID_CONTEXT, "internal_preview_context_exception", out_detail); }
}

bool VerifyTeachingPreviewContextIntegrity(const TeachingPreviewContext& ctx, std::string* out_detail) noexcept {
    try {
        if (out_detail != nullptr) out_detail->clear();
        if (!ctx.payload_verified || !ctx.is_t1_mode || !ctx.require_verified_world || !ctx.hardware_isolated) return SetDetailNoexcept(out_detail, "preview_context_policy_flags_tampered"), false;
        if (ctx.pins.execution_backend != kTeachingExecutionBackendSimOnly || !ctx.pins.require_sim_phase1) return SetDetailNoexcept(out_detail, "preview_context_backend_tampered"), false;
        if (ctx.world == nullptr || !ctx.world->collision_view.valid || !IsHex64(ctx.world->world_sha256) || !IsHex64(ctx.world->snapshot_sha256) || !IsHex64(ctx.world->scene_geometry_hash))
            return SetDetailNoexcept(out_detail, "preview_context_world_integrity_failed"), false;
        if (ctx.catalog == nullptr || !IsHex64(ctx.catalog->catalog_sha256) || ctx.assets == nullptr || !IsHex64(ctx.assets->assets_content_hash) || !IsHex64(ctx.assets->recipe_content_hash))
            return SetDetailNoexcept(out_detail, "preview_context_catalog_or_assets_integrity_failed"), false;
        if (!IsHex64(ctx.context_integrity_sha256) || ComputeContextIntegritySha256(ctx) != ctx.context_integrity_sha256) return SetDetailNoexcept(out_detail, "preview_context_seal_mismatch"), false;
        return true;
    } catch (...) { return SetDetailNoexcept(out_detail, "internal_context_integrity_exception"), false; }
}

TeachingPreviewStatus RunIsolatedPreviewPreflight(
    const TeachingPreviewContextHandle& ctx, const BurstProgramIr& ir, const std::vector<SemanticSourceMapEntry>* optional_source_map,
    IsolatedPreviewBurstOutcome& out_outcome, BurstPreflightResult* out_preflight,
    const TeachingDiagnosticBuildInput* optional_diag_input, std::string* out_diagnostic_json,
    TeachingDiagnosticSummary* out_diag_summary) noexcept {
    try {
        out_outcome = {}; if (out_preflight != nullptr) *out_preflight = {};
        if (out_diagnostic_json != nullptr) out_diagnostic_json->clear();
        if (out_diag_summary != nullptr) *out_diag_summary = {};
        auto fail = [&](TeachingPreviewStatus st, const char* code, const std::string& det) {
            out_outcome.status = st; out_outcome.diagnostic_code = code; out_outcome.detail = det;
            out_outcome.bursts_executed = 0u; out_outcome.total_samples = 0u; out_outcome.simulation_markers.clear(); return st;
        };
        if (ctx == nullptr) return fail(TeachingPreviewStatus::INVALID_CONTEXT, "INVALID_CONTEXT", "null_preview_context");
        std::string int_det; if (!VerifyTeachingPreviewContextIntegrity(*ctx, &int_det)) return fail(TeachingPreviewStatus::INVALID_CONTEXT, "INVALID_CONTEXT", int_det);
        if (!planning::VerifyTeachingWorldDigestIntegrity(*ctx->world)) return fail(TeachingPreviewStatus::WORLD_INVALID, "WORLD_GEOMETRY_MISMATCH", "world_deep_digest_failed");
        if (!planning::VerifyTeachingSkillCatalogIntegrity(*ctx->catalog) || !planning::VerifyTeachingApprovedAssetsIntegrity(*ctx->assets) ||
            planning::VerifyWorldAssetBindings(*ctx->world, *ctx->assets) != planning::TeachingCatalogStatus::OK)
            return fail(TeachingPreviewStatus::CATALOG_OR_ASSETS_INVALID, "CATALOG_OR_ASSETS_INVALID", "catalog_or_assets_deep_digest_failed");
        const auto wchk = MakeWorldRuntimeCheck(*ctx->world, ctx->pins, ctx->now_monotonic_ns, ctx->max_world_age_ns);
        if (const auto wst = planning::VerifyTeachingWorldHandle(ctx->world, wchk); wst != planning::TeachingWorldStatus::OK) return fail(TeachingPreviewStatus::WORLD_INVALID, planning::ToString(wst), "world_runtime_check_failed");
        if (optional_diag_input != nullptr && (optional_diag_input->world_id != ctx->world->world_id || optional_diag_input->world_revision != ctx->world->revision ||
            (optional_source_map != nullptr && optional_diag_input->source_map != nullptr && optional_diag_input->source_map != optional_source_map && !SameSourceMap(*optional_source_map, *optional_diag_input->source_map))))
            return fail(TeachingPreviewStatus::INVALID_CONTEXT, "DIAGNOSTIC_WORLD_PIN_MISMATCH", "diagnostic_input_world_or_source_map_mismatch");
        RestrictedIrReport ir_rep{}; if (ValidateTeachingRestrictedIr(ir, *ctx, optional_source_map, ir_rep) != RestrictedIrStatus::OK) return fail(TeachingPreviewStatus::IR_VALIDATION_FAILED, ir_rep.diagnostic_code.c_str(), ir_rep.detail);
        std::size_t last_motion_bi = 0u; for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) if (ir.blocks[bi].kind == IrBlockKind::MOTION_BURST) last_motion_bi = bi;
        auto emit_diag = [&](const BurstPreflightResult& pf, TeachingDiagnosticSummary& sum_out, std::string& derr) -> bool {
            if (optional_diag_input == nullptr) return true;
            std::string tmp_json; std::string& dst = (out_diagnostic_json != nullptr) ? *out_diagnostic_json : tmp_json;
            const bool ok = BuildTeachingPreviewDiagnosticJson(pf, *optional_diag_input, dst, &sum_out, &derr);
            if (ok && out_diag_summary != nullptr) *out_diag_summary = sum_out;
            if (!ok) { if (out_diagnostic_json != nullptr) out_diagnostic_json->clear(); if (out_diag_summary != nullptr) *out_diag_summary = {}; }
            return ok;
        };

        const auto tool_snap = ToToolSnapshot(ctx->tool); const auto col_cfg = ToCollisionConfig(ctx->collision_policy);
        const int nj = ctx->package.safety.num_joints; std::array<double, 11> cur_q = ctx->start_q11;
        std::size_t bursts_ok = 0u, marker_cursor = 0u; uint64_t sample_cursor = 0ULL;
        double agg_min_clr = std::numeric_limits<double>::infinity(), agg_max_v = 0.0; bool agg_has_clr = false, agg_has_v = false;
        std::vector<BurstTrajectorySamplePod> all_samples; std::vector<TeachingSimulationTimelineMarker> markers = ir_rep.simulation_markers;

        for (std::size_t bi = 0u; bi < ir.blocks.size(); ++bi) {
            const auto& blk = ir.blocks[bi];
            if (blk.kind == IrBlockKind::WELD_BARRIER) {
                if (marker_cursor < markers.size() && markers[marker_cursor].block_index == static_cast<uint32_t>(bi)) { markers[marker_cursor].sample_index = sample_cursor; ++marker_cursor; }
                continue;
            }
            BurstPreflightContext pctx{ctx->package, tool_snap, cur_q, true, ctx->payload_velocity_scale, ctx->payload_accel_jerk_scale,
                                       ctx->submit_rules.empty() ? nullptr : &ctx->submit_rules, nullptr, 0ULL, col_cfg, &ctx->zones, nullptr,
                                       SceneRequirement::REQUIRED_VERIFIED_WORLD, ctx->world, wchk};
            BurstPreflightResult bres{};
            if (RunBurstPreflightPipeline(pctx, blk.motion_segments, bres) != BurstPreflightStatus::OK) {
                bres.samples.clear(); bres.evidence.total_samples_checked += sample_cursor;
                if (bres.evidence.has_failed_sample) bres.evidence.failed_sample_index += sample_cursor;
                if (bres.evidence.has_collision_report && bres.evidence.collision.verdict != planning::CollisionVerdict::CLEAR) bres.evidence.collision.segment_index += static_cast<std::size_t>(sample_cursor);
                if (bres.evidence.has_zone_report && bres.evidence.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR) bres.evidence.zone.violating_step += static_cast<std::size_t>(sample_cursor);
                if (agg_has_v && (!bres.evidence.has_observed_tcp_speed || !std::isfinite(bres.max_tcp_speed_mm_s) || agg_max_v > bres.max_tcp_speed_mm_s)) { bres.max_tcp_speed_mm_s = Cz(agg_max_v); bres.evidence.has_observed_tcp_speed = true; }
                if (bi < last_motion_bi && bres.failed_stage != BurstPreflightStage::P4_COLLISION) {
                    bres.evidence.has_collision_report = false; bres.evidence.has_clearance = false; bres.evidence.clearance_complete = false; bres.evidence.clearance_scope = DiagnosticClearanceScope::NOT_COMPUTED;
                } else if (bi == last_motion_bi && bres.failed_stage != BurstPreflightStage::P4_COLLISION && agg_has_clr && bres.evidence.has_clearance && std::isfinite(bres.evidence.min_clearance_mm)) {
                    bres.evidence.min_clearance_mm = Cz(std::min(agg_min_clr, bres.evidence.min_clearance_mm)); bres.evidence.collision.min_clearance_mm = bres.evidence.min_clearance_mm;
                }
                if (out_preflight != nullptr) *out_preflight = bres;
                TeachingDiagnosticSummary rsum{}; std::string derr; const bool dok = emit_diag(bres, rsum, derr);
                return fail(TeachingPreviewStatus::PREFLIGHT_REJECTED, bres.diagnostic_code.c_str(), dok ? bres.detail : (bres.detail + ";diag=" + derr));
            }
            if (bres.samples.empty() || !bres.evidence.has_clearance || !bres.evidence.clearance_complete || bres.evidence.clearance_scope != DiagnosticClearanceScope::FULL_TRAJECTORY ||
                !std::isfinite(bres.evidence.min_clearance_mm) || bres.evidence.min_clearance_mm < 0.0 || !bres.evidence.has_zone_report || bres.evidence.zone.verdict != robotcore::safety::ZoneVerdict::CLEAR ||
                !bres.evidence.has_shield_run || bres.evidence.shield_verdict != robotcore::safety::Verdict::ACCEPT || !bres.evidence.singularity_check_enabled ||
                !bres.evidence.has_observed_tcp_speed || !std::isfinite(bres.max_tcp_speed_mm_s) || bres.max_tcp_speed_mm_s < 0.0 || bres.max_tcp_speed_mm_s > 250.0) {
                bres.samples.clear(); bres.status = BurstPreflightStatus::INVALID_CONFIG; bres.failed_stage = BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN;
                bres.diagnostic_code = "INCOMPLETE_VERIFICATION_EVIDENCE"; bres.detail = "burst_missing_mandatory_pass_evidence";
                if (out_preflight != nullptr) *out_preflight = bres;
                TeachingDiagnosticSummary rsum{}; std::string derr; (void)emit_diag(bres, rsum, derr);
                return fail(TeachingPreviewStatus::PREFLIGHT_REJECTED, "INCOMPLETE_VERIFICATION_EVIDENCE", "burst_missing_mandatory_pass_evidence");
            }
            agg_min_clr = agg_has_clr ? std::min(agg_min_clr, bres.evidence.min_clearance_mm) : bres.evidence.min_clearance_mm;
            agg_has_clr = true; agg_max_v = std::max(agg_max_v, bres.max_tcp_speed_mm_s); agg_has_v = true;
            for (int j = 0; j < 11; ++j) cur_q[static_cast<std::size_t>(j)] = (j < nj) ? Cz(bres.samples.back().q_rad[j]) : 0.0;
            sample_cursor += static_cast<uint64_t>(bres.samples.size()); all_samples.insert(all_samples.end(), bres.samples.begin(), bres.samples.end()); ++bursts_ok;
        }

        BurstPreflightResult agg{}; agg.status = BurstPreflightStatus::OK; agg.failed_stage = BurstPreflightStage::NONE;
        agg.diagnostic_code = "OK"; agg.max_tcp_speed_mm_s = Cz(agg_max_v); agg.is_t1_compatible = (agg_max_v <= 250.0); agg.samples = std::move(all_samples);
        agg.evidence.has_collision_report = agg_has_clr; agg.evidence.collision = {planning::CollisionVerdict::CLEAR, "", 0u, -1, agg_has_clr ? Cz(agg_min_clr) : 0.0};
        agg.evidence.has_clearance = agg_has_clr; agg.evidence.min_clearance_mm = agg_has_clr ? Cz(agg_min_clr) : 0.0; agg.evidence.clearance_complete = agg_has_clr;
        agg.evidence.clearance_scope = agg_has_clr ? DiagnosticClearanceScope::FULL_TRAJECTORY : DiagnosticClearanceScope::NOT_COMPUTED;
        agg.evidence.zones_configured = true; agg.evidence.has_zone_report = true; agg.evidence.zone.verdict = robotcore::safety::ZoneVerdict::CLEAR;
        agg.evidence.has_shield_run = true; agg.evidence.shield_verdict = robotcore::safety::Verdict::ACCEPT;
        agg.evidence.singularity_check_enabled = true; agg.evidence.has_observed_tcp_speed = agg_has_v; agg.evidence.total_samples_checked = sample_cursor;

        if (optional_diag_input != nullptr) {
            TeachingDiagnosticSummary dsum{}; std::string derr; const bool dok = emit_diag(agg, dsum, derr);
            if (!dok || dsum.result != "PASS") {
                agg.samples.clear(); agg.status = BurstPreflightStatus::INVALID_CONFIG; agg.failed_stage = BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN;
                const std::string code = (dok && !dsum.diagnostic_code.empty()) ? dsum.diagnostic_code : "DIAGNOSTIC_BUILD_FAILED", det = dok ? ("preview_diagnostic_result_" + dsum.result) : derr;
                agg.diagnostic_code = code; agg.detail = det; if (out_preflight != nullptr) *out_preflight = std::move(agg);
                return fail(TeachingPreviewStatus::PREFLIGHT_REJECTED, code.c_str(), det);
            }
        }
        if (out_preflight != nullptr) *out_preflight = std::move(agg);
        out_outcome.status = TeachingPreviewStatus::OK; out_outcome.diagnostic_code = "OK"; out_outcome.bursts_executed = bursts_ok;
        out_outcome.total_samples = static_cast<std::size_t>(sample_cursor); out_outcome.simulation_markers = std::move(markers); return TeachingPreviewStatus::OK;
    } catch (...) {
        out_outcome = {}; out_outcome.status = TeachingPreviewStatus::INVALID_CONTEXT;
        SetDetailNoexcept(&out_outcome.diagnostic_code, "INTERNAL_EXCEPTION"); SetDetailNoexcept(&out_outcome.detail, "internal_isolated_preview_exception");
        if (out_preflight != nullptr) { try { *out_preflight = {}; } catch (...) {} }
        if (out_diagnostic_json != nullptr) out_diagnostic_json->clear();
        if (out_diag_summary != nullptr) { try { *out_diag_summary = {}; } catch (...) {} }
        return TeachingPreviewStatus::INVALID_CONTEXT;
    }
}
}  // namespace robotcontroller::exec
