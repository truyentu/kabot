#include "robotperception/policy/PolicyCanaryScorer.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <utility>

namespace robotperception::policy {
namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kMaxJointAbs = 1.0e9;
constexpr double kMaxWeight = 1.0e6;
constexpr double kMaxThreshold = 1.0e9;
constexpr std::size_t kMaxPairs = kMaxPolicySamples * (kMaxPolicySamples - 1u) / 2u;

inline double CleanZero(double v) noexcept { return (v == 0.0) ? 0.0 : v; }

std::string MakeReply(const std::string& type, const std::string& cid, int64_t ts_ms, nlohmann::json payload) {
    return nlohmann::json{{"schema_version", contracts::kPerceptionIpcSchema}, {"type", type},
                          {"correlation_id", cid}, {"ts_ms", ts_ms}, {"payload", std::move(payload)}}
        .dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}
std::string MakeError(const std::string& cid, int64_t ts_ms, const char* code, const std::string& detail) {
    return MakeReply("ERROR", cid, ts_ms, {{"ok", false}, {"error_code", code}, {"detail", detail}});
}
bool ReqStr(const nlohmann::json& j, const char* k, std::string& out) {
    const auto it = j.find(k);
    return it != j.end() && it->is_string() && (out = it->get<std::string>(), true);
}
bool OptStr(const nlohmann::json& j, const char* k, const char* def_v, std::string& out) {
    const auto it = j.find(k);
    return (it == j.end()) ? (out = def_v, true) : (it->is_string() && (out = it->get<std::string>(), true));
}
bool OptFinite(const nlohmann::json& j, const char* k, double def_v, double& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end()) { out = def_v; return true; }
    if (!it->is_number()) return false;
    const double v = it->get<double>();
    return std::isfinite(v) && (out = CleanZero(v), true);
}
bool ParseU8Range(const nlohmann::json& j, const char* k, uint8_t lo, uint8_t hi, uint8_t& out) noexcept {
    const auto it = j.find(k);
    if (it == j.end() || !it->is_number_integer()) return false;
    if (it->is_number_unsigned()) {
        const uint64_t u = it->get<uint64_t>();
        return u >= lo && u <= hi && (out = static_cast<uint8_t>(u), true);
    }
    const int64_t s = it->get<int64_t>();
    return s >= lo && s <= hi && (out = static_cast<uint8_t>(s), true);
}

PolicyScoreStatus ValidateChunkData(const PolicyActionChunk& chunk, const ShadowPolicyChunkJob& job,
                                    std::size_t expected_h) noexcept {
    if (chunk.steps.size() != expected_h) return PolicyScoreStatus::INVALID_DIMENSIONS;
    for (const auto& step : chunk.steps) {
        for (double v : step) if (!std::isfinite(v)) return PolicyScoreStatus::NON_FINITE;
        if (job.space == PolicyActionSpace::JOINT) {
            for (std::size_t k = 0; k < static_cast<std::size_t>(job.active_joints); ++k)
                if (std::fabs(step[k]) > kMaxJointAbs) return PolicyScoreStatus::INVALID_ARGUMENT;
            for (std::size_t k = static_cast<std::size_t>(job.active_joints); k < 16u; ++k)
                if (step[k] != 0.0) return PolicyScoreStatus::NON_ZERO_TAIL;
        } else {
            std::array<double, 16> inv{};
            double err = 0.0;
            if (!scene_graph::VerifyRigidTransformSE3(step, inv, err)) return PolicyScoreStatus::INVALID_SE3;
        }
    }
    return PolicyScoreStatus::OK;
}

bool StepDistanceJoint(const std::array<double, 16>& a, const std::array<double, 16>& b,
                       const std::array<double, 11>& w, uint8_t active_joints, double& out_d) noexcept {
    double max_s = 0.0;
    for (std::size_t k = 0; k < static_cast<std::size_t>(active_joints); ++k) {
        const double s = w[k] * std::fabs(a[k] - b[k]);
        if (!std::isfinite(s)) return false;
        max_s = std::max(max_s, s);
    }
    if (max_s == 0.0) { out_d = 0.0; return true; }
    double sum_sq = 0.0;
    for (std::size_t k = 0; k < static_cast<std::size_t>(active_joints); ++k) {
        const double r = (w[k] * std::fabs(a[k] - b[k])) / max_s;
        sum_sq += r * r;
    }
    out_d = max_s * std::sqrt(sum_sq);
    return std::isfinite(out_d);
}

bool StepDistanceSe3(const std::array<double, 16>& a, const std::array<double, 16>& b,
                     double pos_scale, double rot_weight,
                     double& out_d, double& out_mm, double& out_deg) noexcept {
    const double d_trans_m = std::hypot(std::fabs(a[3] - b[3]),
                                        std::hypot(std::fabs(a[7] - b[7]), std::fabs(a[11] - b[11]))) * pos_scale;
    // Exact SO(3) geodesic angle via R = R_a^T * R_b: atan2(||skew(R)||, tr(R) - 1) avoids acos O(sqrt(eps))
    // blow-up near 0/pi, guarantees d(A, A) == 0 bit-exact on all valid SE(3), and stays bit-exact symmetric.
    auto dot_col = [&](std::size_t ca, std::size_t cb) noexcept {
        return a[ca] * b[cb] + a[4u + ca] * b[4u + cb] + a[8u + ca] * b[8u + cb];
    };
    const double tr = dot_col(0u, 0u) + dot_col(1u, 1u) + dot_col(2u, 2u);
    const double s0 = std::fabs(dot_col(2u, 1u) - dot_col(1u, 2u));
    const double s1 = std::fabs(dot_col(0u, 2u) - dot_col(2u, 0u));
    const double s2 = std::fabs(dot_col(1u, 0u) - dot_col(0u, 1u));
    const double d_rot_rad = std::atan2(std::hypot(s0, std::hypot(s1, s2)), tr - 1.0);
    out_d = std::hypot(d_trans_m, rot_weight * d_rot_rad);
    out_mm = d_trans_m * 1000.0;
    out_deg = d_rot_rad * kRadToDeg;
    return std::isfinite(out_d) && std::isfinite(out_mm) && std::isfinite(out_deg);
}

bool ComputeChunkDistance(const PolicyActionChunk& a, const PolicyActionChunk& b, const ShadowPolicyChunkJob& job,
                          double& out_rho, double& out_mm, double& out_deg) noexcept {
    const std::size_t h = a.steps.size();
    const double pos_scale = job.position_unit_is_mm ? 1.0e-3 : 1.0;
    double sum_d = 0.0, sum_mm = 0.0, sum_deg = 0.0;
    for (std::size_t t = 0; t < h; ++t) {
        double d = 0.0, mm = 0.0, deg = 0.0;
        const bool ok = (job.space == PolicyActionSpace::JOINT)
                            ? StepDistanceJoint(a.steps[t], b.steps[t], job.joint_weights, job.active_joints, d)
                            : StepDistanceSe3(a.steps[t], b.steps[t], pos_scale, job.rotation_weight, d, mm, deg);
        if (!ok) return false;
        sum_d += d; sum_mm += mm; sum_deg += deg;
    }
    const double inv_h = 1.0 / static_cast<double>(h);
    out_rho = sum_d * inv_h; out_mm = sum_mm * inv_h; out_deg = sum_deg * inv_h;
    return std::isfinite(out_rho) && std::isfinite(out_mm) && std::isfinite(out_deg);
}

double SortedSum(double* vals, std::size_t count) noexcept {
    if (count == 0u) return 0.0;
    std::sort(vals, vals + count);
    double acc = 0.0;
    for (std::size_t i = 0; i < count; ++i) acc += vals[i];
    return acc;
}

bool ParseChunkJson(const nlohmann::json& jchunk, PolicyActionSpace space, uint8_t active_joints,
                    std::size_t expected_h, PolicyActionChunk& out_chunk,
                    const char*& ec, std::string& ed) {
    auto fail = [&](const char* c, const char* d) { ec = c; ed = d; return false; };
    if (!jchunk.is_array() || jchunk.empty()) return fail("INVALID_PAYLOAD", "empty_or_non_array_chunk");
    if (jchunk.size() > kMaxPolicyHorizon) return fail("INVALID_PAYLOAD", "horizon_exceeds_max_64");
    if (expected_h > 0u && jchunk.size() != expected_h) return fail("INVALID_PAYLOAD", "mismatched_chunk_horizon");
    out_chunk.steps.clear();
    out_chunk.steps.reserve(jchunk.size());
    for (const auto& jstep : jchunk) {
        if (!jstep.is_array()) return fail("INVALID_PAYLOAD", "step_not_array");
        std::array<double, 16> step{};
        if (space == PolicyActionSpace::JOINT) {
            const std::size_t n = jstep.size();
            if (n != static_cast<std::size_t>(active_joints) && n != static_cast<std::size_t>(kMaxPolicyJoints))
                return fail("INVALID_PAYLOAD", "invalid_joint_step_length");
            for (std::size_t k = 0; k < n; ++k) {
                if (!jstep[k].is_number()) return fail("INVALID_PAYLOAD", "non_numeric_joint_value");
                const double v = jstep[k].get<double>();
                if (!std::isfinite(v) || std::fabs(v) > kMaxJointAbs)
                    return fail("INVALID_PAYLOAD", "non_finite_or_out_of_range_joint_value");
                if (k >= static_cast<std::size_t>(active_joints)) {
                    if (v != 0.0) return fail("INVALID_PAYLOAD", "non_zero_inactive_tail");
                } else {
                    step[k] = CleanZero(v);
                }
            }
        } else {
            if (jstep.size() != 16u) return fail("INVALID_PAYLOAD", "se3_step_requires_16_elements");
            for (std::size_t k = 0; k < 16u; ++k) {
                if (!jstep[k].is_number()) return fail("INVALID_PAYLOAD", "non_numeric_se3_element");
                const double v = jstep[k].get<double>();
                if (!std::isfinite(v)) return fail("INVALID_PAYLOAD", "non_finite_se3_element");
                step[k] = CleanZero(v);
            }
            std::array<double, 16> inv{}; double err = 0.0;
            if (!scene_graph::VerifyRigidTransformSE3(step, inv, err))
                return fail("INVALID_TRANSFORM", "step_not_proper_se3");
        }
        out_chunk.steps.push_back(step);
    }
    return true;
}

}  // namespace

const char* ToString(PolicyActionSpace space) noexcept {
    return (space == PolicyActionSpace::SE3) ? "se3" : "joint";
}
const char* ToString(PolicyScoreStatus status) noexcept {
    static const char* const kNames[] = {
        "OK", "INVALID_ARGUMENT", "INVALID_DIMENSIONS", "NON_FINITE",
        "NON_ZERO_TAIL", "INVALID_SE3", "TOO_LARGE"};
    return static_cast<unsigned>(status) < 7u ? kNames[static_cast<unsigned>(status)] : "UNKNOWN";
}

bool ValidatePolicyIdentity(const ShadowPolicyChunkJob& job) noexcept {
    return contracts::IsSafePerceptionId(job.policy_id) &&
           contracts::IsSafePerceptionId(job.policy_version) && job.policy_version.size() <= 64u &&
           ModelRegistry::IsValidSha256Hex(job.policy_sha256) &&
           contracts::IsSafePerceptionId(job.proposal_id) &&
           (job.session_id.empty() || contracts::IsSafePerceptionId(job.session_id)) &&
           contracts::IsSafePerceptionId(job.workpiece_frame_id);
}

PolicyScoreStatus ComputePolicyEnergyScore(const ShadowPolicyChunkJob& job,
                                           PolicyEnergyScoreResult& out) noexcept {
    out = PolicyEnergyScoreResult{};
    if (job.space != PolicyActionSpace::JOINT && job.space != PolicyActionSpace::SE3)
        return out.status = PolicyScoreStatus::INVALID_ARGUMENT;
    if (!std::isfinite(job.ood_energy_threshold) || job.ood_energy_threshold < 0.0 ||
        job.ood_energy_threshold > kMaxThreshold) return out.status = PolicyScoreStatus::INVALID_ARGUMENT;
    const std::size_t n = job.samples.size();
    if (n == 0u) return out.status = PolicyScoreStatus::INVALID_DIMENSIONS;
    if (n > kMaxPolicySamples) return out.status = PolicyScoreStatus::TOO_LARGE;
    const std::size_t h = job.samples[0].steps.size();
    if (h == 0u) return out.status = PolicyScoreStatus::INVALID_DIMENSIONS;
    if (h > kMaxPolicyHorizon) return out.status = PolicyScoreStatus::TOO_LARGE;

    if (job.space == PolicyActionSpace::JOINT) {
        if (job.active_joints < kMinPolicyJoints || job.active_joints > kMaxPolicyJoints)
            return out.status = PolicyScoreStatus::INVALID_DIMENSIONS;
        for (std::size_t k = 0; k < static_cast<std::size_t>(job.active_joints); ++k)
            if (!std::isfinite(job.joint_weights[k]) || job.joint_weights[k] <= 0.0 || job.joint_weights[k] > kMaxWeight)
                return out.status = PolicyScoreStatus::INVALID_ARGUMENT;
    } else if (!std::isfinite(job.rotation_weight) || job.rotation_weight <= 0.0 || job.rotation_weight > kMaxWeight) {
        return out.status = PolicyScoreStatus::INVALID_ARGUMENT;
    }

    for (const auto& s : job.samples)
        if (const auto vst = ValidateChunkData(s, job, h); vst != PolicyScoreStatus::OK) return out.status = vst;
    if (job.has_eval_chunk)
        if (const auto vst = ValidateChunkData(job.eval_chunk, job, h); vst != PolicyScoreStatus::OK) return out.status = vst;

    std::array<double, kMaxPairs> pair_rho{}, pair_mm{}, pair_deg{};
    std::size_t n_pairs = 0u;
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1u; j < n; ++j) {
            if (!ComputeChunkDistance(job.samples[i], job.samples[j], job,
                                      pair_rho[n_pairs], pair_mm[n_pairs], pair_deg[n_pairs]))
                return out.status = PolicyScoreStatus::NON_FINITE;
            ++n_pairs;
        }
    }
    const double mean_spread = (n_pairs > 0u) ? (SortedSum(pair_rho.data(), n_pairs) / static_cast<double>(n_pairs)) : 0.0;
    double mean_eval = 0.0, raw_es = 0.0, dmm = 0.0, ddeg = 0.0;
    if (job.has_eval_chunk) {
        std::array<double, kMaxPolicySamples> eval_rho{}, eval_mm{}, eval_deg{};
        for (std::size_t i = 0; i < n; ++i)
            if (!ComputeChunkDistance(job.eval_chunk, job.samples[i], job, eval_rho[i], eval_mm[i], eval_deg[i]))
                return out.status = PolicyScoreStatus::NON_FINITE;
        const double inv_n = 1.0 / static_cast<double>(n);
        mean_eval = SortedSum(eval_rho.data(), n) * inv_n;
        dmm = SortedSum(eval_mm.data(), n) * inv_n;
        ddeg = SortedSum(eval_deg.data(), n) * inv_n;
        raw_es = mean_eval - 0.5 * mean_spread;
    } else {
        raw_es = 0.5 * mean_spread;
        if (n_pairs > 0u) {
            const double inv_p = 1.0 / static_cast<double>(n_pairs);
            dmm = SortedSum(pair_mm.data(), n_pairs) * inv_p;
            ddeg = SortedSum(pair_deg.data(), n_pairs) * inv_p;
        }
    }
    if (!std::isfinite(mean_spread) || !std::isfinite(mean_eval) || !std::isfinite(raw_es) ||
        !std::isfinite(dmm) || !std::isfinite(ddeg)) return out.status = PolicyScoreStatus::NON_FINITE;
    const double es = CleanZero(raw_es > 0.0 ? raw_es : 0.0);
    out = {PolicyScoreStatus::OK, n, h, es, CleanZero(mean_eval), CleanZero(mean_spread),
           CleanZero(dmm), CleanZero(ddeg), es > job.ood_energy_threshold};
    return PolicyScoreStatus::OK;
}

void RunShadowPolicyChunkWork(const ShadowPolicyChunkJob& job, const ShadowCanaryTestHook& hook,
                              PolicyExecState& out_state) noexcept {
    out_state.ok = false; out_state.result = PolicyEnergyScoreResult{}; out_state.status = "OK";
    try {
        if (hook) {
            ModelCard mc{};
            mc.model_id = job.policy_id; mc.model_version = job.policy_version;
            mc.manifest_sha256 = job.policy_sha256; mc.lane = "shadow_canary";
            std::array<double, 16> pose{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            double conf = 1.0, inl = 1.0, rms = 0.0;
            if (!hook(job.proposal_id, mc, pose, conf, inl, rms)) { out_state.status = "HOOK_REJECTED"; return; }
        }
        if (!ValidatePolicyIdentity(job)) { out_state.status = "INVALID_IDENTITY"; return; }
        const auto st = ComputePolicyEnergyScore(job, out_state.result);
        out_state.ok = (st == PolicyScoreStatus::OK);
        out_state.status = out_state.ok ? "OK" : ToString(st);
    } catch (...) {
        out_state.ok = false; out_state.result = PolicyEnergyScoreResult{}; out_state.status = "EXCEPTION";
    }
}

std::string BuildShadowPolicyD9Line(const ShadowPolicyChunkJob& job, const PolicyEnergyScoreResult& res,
                                    double latency_ms, bool budget_exceeded, const char* status_str) {
    const double lat = (std::isfinite(latency_ms) && latency_ms >= 0.0) ? latency_ms : 0.0;
    const bool ok = (res.status == PolicyScoreStatus::OK) && !budget_exceeded;
    auto san = [&](double v) noexcept { return (ok && std::isfinite(v) && v >= 0.0) ? CleanZero(v) : 0.0; };
    const double es = san(res.ood_energy_score), dmm = san(res.delta_mm), ddeg = san(res.delta_deg);
    const double thr = (std::isfinite(job.ood_energy_threshold) && job.ood_energy_threshold >= 0.0 &&
                        job.ood_energy_threshold <= kMaxThreshold)
                           ? CleanZero(job.ood_energy_threshold) : kDefaultOodEnergyThreshold;
    const double conf = ok ? CleanZero(std::clamp(1.0 / (1.0 + es), 0.0, 1.0)) : 0.0;
    const double inl = ok ? (res.ood_triggered ? 0.0 : 1.0) : 0.0;
    nlohmann::json rec{
        {"schema_version", contracts::kAiPredictionSchema}, {"ts_ns", 1ULL},
        {"role", "shadow_canary"}, {"rollout_lane", "shadow_canary"}, {"job_kind", "shadow_policy_chunk"},
        {"model", job.policy_id}, {"model_version", job.policy_version}, {"model_sha256", job.policy_sha256},
        {"policy_id", job.policy_id}, {"policy_version", job.policy_version}, {"policy_sha256", job.policy_sha256},
        {"proposal_id", job.proposal_id}, {"workpiece_frame_id", job.workpiece_frame_id},
        {"scene_revision", job.scene_revision}, {"action_space", ToString(job.space)},
        {"active_joints", (job.space == PolicyActionSpace::JOINT) ? static_cast<unsigned>(job.active_joints) : 0u},
        {"horizon", ok ? res.horizon : (!job.samples.empty() ? job.samples[0].steps.size() : 0u)},
        {"sample_count", ok ? res.sample_count : job.samples.size()}, {"has_eval_chunk", job.has_eval_chunk},
        {"ood_energy_score", es}, {"ood_energy_threshold", thr}, {"ood_triggered", ok && res.ood_triggered},
        {"mean_eval_distance", san(res.mean_eval_distance)}, {"mean_pairwise_spread", san(res.mean_pairwise_spread)},
        {"delta_mm", dmm}, {"delta_deg", ddeg},
        {"canary_latency_ms", CleanZero(lat)}, {"latency_ms", CleanZero(lat)}, {"inference_ms", CleanZero(lat)},
        {"budget_exceeded", budget_exceeded},
        {"canary_status", (status_str != nullptr && status_str[0] != '\0') ? status_str : "UNKNOWN"},
        {"confidence", conf}, {"inlier_ratio", inl}, {"rms_residual_mm", dmm}, {"icp_rms_mm", dmm},
        {"seam_candidates", nlohmann::json::array()}};
    if (!job.session_id.empty()) rec["session_id"] = job.session_id;
    return rec.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace);
}

std::string HandleSubmitShadowPolicyChunkIpc(const std::string& payload_json_utf8, const std::string& cid,
                                             int64_t ts_ms, uint64_t scene_revision, const std::string& req_session_id,
                                             ShadowCanaryRunner& shadow_runner) {
    try {
        if (payload_json_utf8.empty() || payload_json_utf8.size() > kMaxPolicyIpcBytes ||
            !contracts::IsValidUtf8NoNul(payload_json_utf8))
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_policy_payload_size");
        if (!shadow_runner.IsEnabled())
            return MakeError(cid, ts_ms, "SHADOW_CANARY_DISABLED", "shadow_canary_mode_disabled");
        const auto pl = nlohmann::json::parse(payload_json_utf8, nullptr, false);
        if (pl.is_discarded() || !pl.is_object())
            return MakeError(cid, ts_ms, "MALFORMED_JSON", "policy_payload_not_object");

        ShadowPolicyChunkJob job{};
        job.scene_revision = scene_revision;
        if (!ReqStr(pl, "policy_id", job.policy_id) || !ReqStr(pl, "policy_version", job.policy_version) ||
            !ReqStr(pl, "policy_sha256", job.policy_sha256) || !ReqStr(pl, "proposal_id", job.proposal_id) ||
            !OptStr(pl, "workpiece_frame_id", "base", job.workpiece_frame_id))
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "missing_policy_identity_fields");
        if (!req_session_id.empty() && !contracts::IsSafePerceptionId(req_session_id))
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_session_id");
        if (pl.contains("session_id")) {
            if (!pl["session_id"].is_string() || !contracts::IsSafePerceptionId(job.session_id = pl["session_id"].get<std::string>()))
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_session_id");
            if (!req_session_id.empty() && job.session_id != req_session_id)
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "session_id_mismatch");
        } else if (!req_session_id.empty()) {
            job.session_id = req_session_id;
        }
        if (!ValidatePolicyIdentity(job)) return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_policy_identity_or_sha256");

        std::string space_s;
        if (!OptStr(pl, "action_space", "joint", space_s) || (space_s != "joint" && space_s != "se3"))
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_action_space");
        job.space = (space_s == "se3") ? PolicyActionSpace::SE3 : PolicyActionSpace::JOINT;
        if (!OptFinite(pl, "ood_energy_threshold", kDefaultOodEnergyThreshold, job.ood_energy_threshold) ||
            job.ood_energy_threshold < 0.0 || job.ood_energy_threshold > kMaxThreshold)
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_ood_energy_threshold");

        if (job.space == PolicyActionSpace::JOINT) {
            if (!ParseU8Range(pl, "active_joints", kMinPolicyJoints, kMaxPolicyJoints, job.active_joints))
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_active_joints");
            if (pl.contains("joint_weights")) {
                const auto& jw = pl["joint_weights"];
                if (!jw.is_array() ||
                    (jw.size() != static_cast<std::size_t>(job.active_joints) && jw.size() != static_cast<std::size_t>(kMaxPolicyJoints)))
                    return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_joint_weights_size");
                job.joint_weights.fill(0.0);
                for (std::size_t k = 0; k < jw.size(); ++k) {
                    if (!jw[k].is_number()) return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "non_numeric_joint_weight");
                    const double v = jw[k].get<double>();
                    if (!std::isfinite(v)) return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "non_finite_joint_weight");
                    if (k < static_cast<std::size_t>(job.active_joints)) {
                        if (v <= 0.0 || v > kMaxWeight) return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_joint_weight_value");
                        job.joint_weights[k] = v;
                    } else if (v != 0.0) {
                        return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "non_zero_joint_weights_tail");
                    }
                }
            }
        } else {
            uint8_t dummy_j = 0u;
            if (pl.contains("active_joints") && (!ParseU8Range(pl, "active_joints", 0u, kMaxPolicyJoints, dummy_j) ||
                                                 (dummy_j != 0u && dummy_j < kMinPolicyJoints)))
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_active_joints");
            job.active_joints = 0u;
            std::string unit_s;
            if (!OptStr(pl, "position_unit", "mm", unit_s) || (unit_s != "mm" && unit_s != "m"))
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_position_unit");
            job.position_unit_is_mm = (unit_s == "mm");
            if (!OptFinite(pl, "rotation_weight", 1.0, job.rotation_weight) ||
                job.rotation_weight <= 0.0 || job.rotation_weight > kMaxWeight)
                return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "invalid_rotation_weight");
        }

        const auto sit = pl.find("samples");
        if (sit == pl.end() || !sit->is_array() || sit->empty())
            return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "missing_or_empty_samples");
        if (sit->size() > kMaxPolicySamples) return MakeError(cid, ts_ms, "INVALID_PAYLOAD", "samples_exceeds_max_16");
        job.samples.reserve(sit->size());
        std::size_t expected_h = 0u;
        const char* ec = "INVALID_PAYLOAD"; std::string ed;
        for (const auto& jchunk : *sit) {
            PolicyActionChunk chunk{};
            if (!ParseChunkJson(jchunk, job.space, job.active_joints, expected_h, chunk, ec, ed))
                return MakeError(cid, ts_ms, ec, ed);
            if (expected_h == 0u) expected_h = chunk.steps.size();
            job.samples.push_back(std::move(chunk));
        }
        if (pl.contains("eval_chunk")) {
            if (!ParseChunkJson(pl["eval_chunk"], job.space, job.active_joints, expected_h, job.eval_chunk, ec, ed))
                return MakeError(cid, ts_ms, ec, ed);
            job.has_eval_chunk = true;
        }

        job.epoch = shadow_runner.CurrentEpoch();
        nlohmann::json ack{{"ok", true}, {"queued", true}, {"role", "shadow_canary"},
                           {"proposal_id", job.proposal_id}, {"policy_id", job.policy_id},
                           {"policy_version", job.policy_version}, {"policy_sha256", job.policy_sha256},
                           {"session_id", job.session_id}, {"action_space", ToString(job.space)},
                           {"sample_count", job.samples.size()}, {"horizon", expected_h},
                           {"has_eval_chunk", job.has_eval_chunk}, {"epoch", job.epoch}};
        if (!shadow_runner.SubmitPolicyChunk(std::move(job))) {
            return MakeError(cid, ts_ms,
                             shadow_runner.IsEnabled() ? "SHADOW_QUEUE_FULL" : "SHADOW_CANARY_DISABLED",
                             "shadow_policy_submit_rejected");
        }
        return MakeReply("SHADOW_POLICY_CHUNK_ACCEPTED", cid, ts_ms, std::move(ack));
    } catch (...) {
        return MakeError(cid, ts_ms, "MALFORMED_JSON", "policy_ipc_exception");
    }
}

}  // namespace robotperception::policy
