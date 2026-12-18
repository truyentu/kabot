// Read-only staged weld job snapshot builder for unified Studio -> Controller -> HMI IPC (STUDIO-UNIFY U2).
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace robotcontroller::ipc {
namespace {
constexpr std::size_t kMaxStagedSeams = 64u;
constexpr std::size_t kMaxPointsPerSeam = 256u;
constexpr std::size_t kMaxTotalStagedPoints = 512u;
// Strict safety margin under the shared 65,536 B ipc/1.0 & ipc/1.1 wire frame ceiling (ZmtpIpcClient & IpcEnvelope).
constexpr std::size_t kMaxStagedEnvelopeBytes = 60000u;

std::string SafeStr(const nlohmann::json& obj, const char* key, const std::string& def = {}) {
    const auto it = obj.find(key);
    return (it != obj.end() && it->is_string()) ? it->get<std::string>() : def;
}

bool ParseFinite4x4(const nlohmann::json& wf, std::array<double, 16>& out) noexcept {
    const auto it = wf.find("transform_parent_to_frame");
    if (it == wf.end() || !it->is_array()) return false;
    if (it->size() == 16u) {
        for (std::size_t i = 0; i < 16u; ++i) {
            if (!(*it)[i].is_number()) return false;
            out[i] = (*it)[i].get<double>();
            if (!std::isfinite(out[i])) return false;
        }
        return true;
    }
    if (it->size() == 4u) {
        for (std::size_t r = 0; r < 4u; ++r) {
            if (!(*it)[r].is_array() || (*it)[r].size() != 4u) return false;
            for (std::size_t c = 0; c < 4u; ++c) {
                if (!(*it)[r][c].is_number()) return false;
                out[r * 4u + c] = (*it)[r][c].get<double>();
                if (!std::isfinite(out[r * 4u + c])) return false;
            }
        }
        return true;
    }
    return false;
}

bool ParsePoint3(const nlohmann::json& pt, std::array<double, 3>& out) noexcept {
    if (!pt.is_array() || pt.size() != 3u) return false;
    for (std::size_t i = 0; i < 3u; ++i) {
        if (!pt[i].is_number()) return false;
        out[i] = pt[i].get<double>();
        if (!std::isfinite(out[i])) return false;
    }
    return true;
}

bool ApplyTf(const std::array<double, 16>& m, const std::array<double, 3>& p, std::array<double, 3>& out) noexcept {
    out = {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
           m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
           m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
    return std::isfinite(out[0]) && std::isfinite(out[1]) && std::isfinite(out[2]);
}

nlohmann::json DownsampleArrayPreserveEnds(const nlohmann::json& arr, std::size_t cap) {
    if (!arr.is_array() || arr.size() <= cap) return arr;
    nlohmann::json out = nlohmann::json::array();
    if (cap == 0u) return out;
    if (cap == 1u) {
        out.push_back(arr.front());
        return out;
    }
    const std::size_t n = arr.size();
    for (std::size_t k = 0; k < cap; ++k) {
        const std::size_t idx = (k * (n - 1u)) / (cap - 1u);
        out.push_back(arr[idx]);
    }
    return out;
}

void AppendRawWeldJobGeometry(const std::string& raw_json, nlohmann::json& body) {
    if (raw_json.empty()) return;
    const auto doc = nlohmann::json::parse(raw_json, nullptr, false);
    if (doc.is_discarded() || !doc.is_object()) return;

    std::array<double, 16> tf{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::array<double, 16> tf_inv{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    bool has_tf = false;
    std::string wp_frame_id;
    if (const auto wfit = doc.find("workpiece_frame"); wfit != doc.end() && wfit->is_object()) {
        wp_frame_id = SafeStr(*wfit, "frame_id");
        const std::string parent = SafeStr(*wfit, "parent");
        double inv_err = 1.0;
        if (!wp_frame_id.empty() && parent == "base" &&
            ParseFinite4x4(*wfit, tf) && adapters::VerifyRigidTransformAndInverse(tf, tf_inv, inv_err)) {
            has_tf = true;
            body["workpiece_frame"] = {{"frame_id", wp_frame_id}, {"parent", parent}, {"transform_parent_to_frame", tf}};
        }
    }

    const auto sit = doc.find("seams");
    if (sit == doc.end() || !sit->is_array()) return;

    nlohmann::json seams_out = nlohmann::json::array();
    bool truncated = sit->size() > kMaxStagedSeams;
    const std::size_t seam_limit = std::min<std::size_t>(sit->size(), kMaxStagedSeams);
    const std::size_t per_seam_cap = std::min<std::size_t>(
        kMaxPointsPerSeam, std::max<std::size_t>(2u, kMaxTotalStagedPoints / std::max<std::size_t>(1u, seam_limit)));

    for (std::size_t si = 0; si < seam_limit; ++si) {
        const auto& s = (*sit)[si];
        if (!s.is_object()) continue;
        const std::string seam_id = SafeStr(s, "seam_id");
        const std::string review_status = SafeStr(s, "review_status");
        std::string geom_frame = wp_frame_id;
        nlohmann::json pts_wp = nlohmann::json::array();
        nlohmann::json pts_base = nlohmann::json::array();

        if (const auto git = s.find("geometry"); git != s.end() && git->is_object()) {
            const std::string explicit_frame = SafeStr(*git, "frame_id");
            if (!explicit_frame.empty()) geom_frame = explicit_frame;
            const bool is_base_frame = (geom_frame == "base");
            const bool is_wp_frame = (!wp_frame_id.empty() && geom_frame == wp_frame_id);
            if ((is_base_frame || is_wp_frame) && git->contains("points") && (*git)["points"].is_array() && !(*git)["points"].empty()) {
                const auto& pts = (*git)["points"];
                const std::size_t n_pts = pts.size();
                const std::size_t out_n = std::min<std::size_t>(n_pts, per_seam_cap);
                if (n_pts > per_seam_cap) truncated = true;
                for (std::size_t k = 0; k < out_n; ++k) {
                    const std::size_t src_idx = (out_n == n_pts) ? k : ((k * (n_pts - 1u)) / (out_n - 1u));
                    std::array<double, 3> p{};
                    if (!ParsePoint3(pts[src_idx], p)) {
                        pts_wp.clear();
                        pts_base.clear();
                        break;
                    }
                    if (is_base_frame) {
                        pts_base.push_back({p[0], p[1], p[2]});
                        if (has_tf) {
                            std::array<double, 3> p_wp{};
                            if (!ApplyTf(tf_inv, p, p_wp)) { pts_wp.clear(); pts_base.clear(); break; }
                            pts_wp.push_back({p_wp[0], p_wp[1], p_wp[2]});
                        }
                    } else if (is_wp_frame) {
                        pts_wp.push_back({p[0], p[1], p[2]});
                        if (has_tf) {
                            std::array<double, 3> p_b{};
                            if (!ApplyTf(tf, p, p_b)) { pts_wp.clear(); pts_base.clear(); break; }
                            pts_base.push_back({p_b[0], p_b[1], p_b[2]});
                        }
                    }
                }
            }
        }
        seams_out.push_back({{"seam_id", seam_id},
                             {"review_status", review_status},
                             {"frame_id", geom_frame},
                             {"points_wp_mm", std::move(pts_wp)},
                             {"points_base_mm", std::move(pts_base)}});
    }
    body["seams"] = std::move(seams_out);
    body["geometry_truncated"] = truncated;
}

void AppendContinuousJobGeometry(const nlohmann::json& cont_req, nlohmann::json& body) {
    if (!cont_req.is_object()) return;
    nlohmann::json pts = nlohmann::json::array();
    auto push_pose_pos = [&](const nlohmann::json& pose) {
        if (!pose.is_object()) return;
        const auto pit = pose.find("pos_mm");
        std::array<double, 3> p{};
        if (pit != pose.end() && ParsePoint3(*pit, p)) pts.push_back({p[0], p[1], p[2]});
    };
    if (const auto sit = cont_req.find("seam_start_pose"); sit != cont_req.end()) push_pose_pos(*sit);
    if (const auto segs = cont_req.find("segments"); segs != cont_req.end() && segs->is_array()) {
        for (const auto& seg : *segs) {
            if (seg.is_object() && seg.contains("target_pose")) push_pose_pos(seg["target_pose"]);
        }
    }
    if (pts.size() < 2u) return;
    bool truncated = pts.size() > kMaxPointsPerSeam;
    if (truncated) pts = DownsampleArrayPreserveEnds(pts, kMaxPointsPerSeam);
    body["accepted_seam_count"] = 1u;
    body["torch_path_count"] = pts.size();
    body["seams"] = nlohmann::json::array({{{"seam_id", "continuous_seam_01"},
                                            {"review_status", "accepted"},
                                            {"frame_id", "base"},
                                            {"points_wp_mm", pts},
                                            {"points_base_mm", std::move(pts)}}});
    body["geometry_truncated"] = truncated;
}

void EnforceEnvelopeWireBudget(IpcEnvelope& env) {
    if (SerializeEnvelope(env).size() <= kMaxStagedEnvelopeBytes) return;
    auto& body = env.payload;
    if (!body.contains("seams") || !body["seams"].is_array()) return;
    body["geometry_truncated"] = true;
    auto& seams = body["seams"];
    std::size_t cap = 64u;
    while (cap >= 2u && SerializeEnvelope(env).size() > kMaxStagedEnvelopeBytes) {
        for (auto& sm : seams) {
            if (!sm.is_object()) continue;
            if (sm.contains("points_wp_mm")) sm["points_wp_mm"] = DownsampleArrayPreserveEnds(sm["points_wp_mm"], cap);
            if (sm.contains("points_base_mm")) sm["points_base_mm"] = DownsampleArrayPreserveEnds(sm["points_base_mm"], cap);
        }
        if (cap == 2u) break;
        cap /= 2u;
    }
    while (!seams.empty() && SerializeEnvelope(env).size() > kMaxStagedEnvelopeBytes) {
        seams.erase(seams.size() - 1u);
    }
}
}  // namespace

IpcEnvelope WeldWorkflowCoordinator::BuildStagedWeldJobEnvelope(const std::string& corr_id,
                                                                const std::string& active_model_id,
                                                                int64_t ts_ms) const {
    const auto prog = jobs_.Progress();
    const bool model_ready = runner_.IsConfigured() && !active_model_id.empty();
    const bool job_loaded = prog.state != jobs::JobState::EMPTY &&
                            !imported_job_.waypoint_job.job_id.empty() &&
                            prog.job_id == imported_job_.waypoint_job.job_id;
    const auto& act_tx = stage_store_.ActiveStage();
    const bool tx_stale = has_transactional_stage_ && (!act_tx.active || act_tx.stale);
    const bool staged = model_ready && has_imported_job_ && job_loaded && !tx_stale;
    const bool has_tx = staged && has_transactional_stage_ && act_tx.active && !act_tx.stale;
    auto opt_j = [](bool cond, const std::string& s) -> nlohmann::json {
        return (cond && !s.empty()) ? nlohmann::json(s) : nlohmann::json(nullptr);
    };
    const bool fault_free = runner_.State() != jobs::RunnerState::FAULT_LATCHED && !IsWeldFaultLatched();
    const char* src_kind = !staged ? "NONE" : (has_continuous_job_ ? "CONTINUOUS_WELD_JOB" : "WELD_JOB_V01");
    const std::size_t weld_segs = (staged && prog.total_segments > 0u)
                                      ? static_cast<std::size_t>(std::count(imported_job_.segment_weld_active.begin(),
                                                                            imported_job_.segment_weld_active.end(), true))
                                      : 0u;
    const bool preflight_verified = staged && fault_free &&
                                    (prog.state == jobs::JobState::PREFLIGHT_OK || prog.state == jobs::JobState::RUNNING ||
                                     prog.state == jobs::JobState::PAUSING || prog.state == jobs::JobState::PAUSED ||
                                     prog.state == jobs::JobState::COMPLETED);
    const auto& prov = imported_job_.provenance;
    const std::string robot_pkg = staged ? (!imported_job_.waypoint_job.robot_name.empty()
                                                ? imported_job_.waypoint_job.robot_name
                                                : runner_.Package().kinematics.name)
                                         : std::string{};
    const std::string tcp_id = staged ? (!imported_job_.waypoint_job.tcp_id.empty()
                                             ? imported_job_.waypoint_job.tcp_id
                                             : jobs_.ActiveToolSnapshot().tcp_id)
                                      : std::string{};
    const std::string wp_frame_id = staged ? (has_continuous_job_ ? std::string{"base"} : prov.workpiece_frame_id)
                                           : std::string{};

    nlohmann::json body{
        {"ok", true},
        {"has_staged_job", staged},
        {"source_kind", src_kind},
        {"job_id", staged ? imported_job_.waypoint_job.job_id : std::string{}},
        {"content_hash", staged ? prov.content_hash : std::string{}},
        {"project_id", staged ? prov.project_id : std::string{}},
        {"scan_asset_id", staged ? prov.scan_asset_id : std::string{}},
        {"scan_revision", staged ? prov.scan_revision : 0ULL},
        {"producer", staged ? prov.producer : std::string{}},
        {"producer_version", staged ? prov.producer_version : std::string{}},
        {"workpiece_frame_id", wp_frame_id},
        {"robot_package_id", robot_pkg},
        {"tcp_id", tcp_id},
        {"total_segments", staged ? prog.total_segments : 0u},
        {"weld_segments", weld_segs},
        {"accepted_seam_count", staged ? prov.accepted_seam_count : 0u},
        {"torch_path_count", staged ? imported_job_.waypoint_job.waypoints.size() : 0u},
        {"weave_ownership", staged ? adapters::ToString(prov.weave_ownership) : "unspecified"},
        {"trajectory_contains_weave", staged && prov.trajectory_contains_weave},
        {"upstream_validation",
         {{"geometry_checked", staged && prov.upstream_geometry_checked},
          {"ik_checked", staged && prov.upstream_ik_checked},
          {"collision_checked", staged && prov.upstream_collision_checked}}},
        {"controller_preflight_verified", preflight_verified},
        {"job_state", jobs::ToString(prog.state)},
        {"runner_state", jobs::ToString(runner_.State())},
        {"weld_state", welding::ToString(weld_ctrl_.State())},
        {"recipe_configured", weld_ctrl_.IsRecipeConfigured()},
        {"active_recipe_id", weld_ctrl_.IsRecipeConfigured() ? weld_ctrl_.ActiveRecipe().recipe_id : std::string{}},
        {"transactional_stage", has_tx},
        {"controller_boot_id", cell_tokens_.controller_boot_id},
        {"staging_revision", stage_store_.StagingRevision()},
        {"frame_revision", has_tx ? act_tx.frame_revision : cell_tokens_.frame_revision},
        {"stage_receipt_id", has_tx ? act_tx.stage_receipt_id : std::string{}},
        {"execution_manifest_sha256", has_tx ? act_tx.execution_manifest_sha256 : std::string{}},
        {"binding_key_sha256", has_tx ? act_tx.binding_key_sha256 : cell_tokens_.binding_key_sha256},
        {"cell_context_sha256", has_tx ? act_tx.cell_context_sha256 : cell_tokens_.cell_context_sha256},
        {"resolved_joint_path_digest", has_tx ? act_tx.resolved_joint_path_digest : std::string{}},
        {"motion_plan_digest", has_tx ? act_tx.motion_plan_digest : std::string{}},
        {"artifact_root", opt_j(has_tx, act_tx.artifact_root)},
        {"artifact_set_sha256", opt_j(has_tx, act_tx.artifact_set_sha256)},
        {"frame_binding_sha256", opt_j(has_tx, act_tx.frame_binding_sha256)},
        {"display_mesh_manifest_sha256", opt_j(has_tx, act_tx.display_mesh_manifest_sha256)},
        {"stl_sha256", opt_j(has_tx, act_tx.stl_sha256)},
        {"execution_intent", has_tx ? act_tx.execution_intent : std::string{"DRY_RUN"}},
        {"workpiece_frame", nullptr},
        {"seams", nlohmann::json::array()},
        {"geometry_truncated", false}};

    if (staged) {
        if (has_continuous_job_) {
            AppendContinuousJobGeometry(cont_job_req_, body);
        } else {
            AppendRawWeldJobGeometry(imported_raw_json_, body);
        }
    }
    IpcEnvelope env{kIpcSchemaV10, "STAGED_WELD_JOB", corr_id, ts_ms, std::move(body)};
    EnforceEnvelopeWireBudget(env);
    return env;
}

}  // namespace robotcontroller::ipc
