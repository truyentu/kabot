#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include "robotperception/policy/PolicyCanaryScorer.hpp"
#include "robotperception/policy/ShadowCanaryRunner.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// Compile-time isolation proof: repo-perception-ai MUST have 0 dependency on
// robotcontracts, robot_hardware_sim, or robotcore_kernel.
#if defined(__has_include)
#if __has_include("robotcontracts/abi_rt_v1.h")
#error "Forbidden dependency: robotcontracts/abi_rt_v1.h"
#endif
#if __has_include("robotcontracts/abi_vla_v1.h")
#error "Forbidden dependency: robotcontracts/abi_vla_v1.h"
#endif
#if __has_include("simulator/VlaRingBuffer.hpp")
#error "Forbidden dependency: simulator/VlaRingBuffer.hpp"
#endif
#if __has_include("robotcore/safety/SafetyShield.hpp")
#error "Forbidden dependency: robotcore/safety/SafetyShield.hpp"
#endif
#else
#error "__has_include required to prove compile-time isolation"
#endif

namespace {
using namespace robotperception::contracts;
using namespace robotperception::policy;
using namespace robotperception::scene_graph;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
const std::string kValidSha(64u, 'a');
const std::string kValidSha2 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

struct SplitMix64 {
    uint64_t state;
    explicit SplitMix64(uint64_t seed) : state(seed) {}
    uint64_t Next() noexcept {
        uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double Uniform(double lo, double hi) noexcept {
        const double u = static_cast<double>(Next() >> 11) * (1.0 / 9007199254740992.0);
        return lo + (hi - lo) * u;
    }
};

std::array<double, 16> MakeSe3Rpy(double x, double y, double z, double roll, double pitch, double yaw) noexcept {
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
            -sp,     cp * sr,                cp * cr,                z,
            0.0,     0.0,                    0.0,                    1.0};
}

PolicyActionChunk MakeConstJointChunk(std::size_t horizon, uint8_t dof, double val, double step_inc = 0.0) {
    PolicyActionChunk c{};
    c.steps.resize(horizon, std::array<double, 16>{});
    for (std::size_t t = 0; t < horizon; ++t) {
        for (uint8_t k = 0; k < dof; ++k) c.steps[t][k] = val + step_inc * static_cast<double>(t);
    }
    return c;
}

PolicyActionChunk MakeConstSe3Chunk(std::size_t horizon, const std::array<double, 16>& tf) {
    PolicyActionChunk c{};
    c.steps.assign(horizon, tf);
    return c;
}

ShadowPolicyChunkJob MakeBaseJob(const std::string& pid = "pol_prop_1", PolicyActionSpace sp = PolicyActionSpace::JOINT) {
    ShadowPolicyChunkJob j{};
    j.epoch = 1ULL;
    j.scene_revision = 1ULL;
    j.policy_id = "dp3_leaf_policy";
    j.policy_version = "v1_0_0";
    j.policy_sha256 = kValidSha;
    j.proposal_id = pid;
    j.session_id = "sess_v6u6b_01";
    j.workpiece_frame_id = "workpiece";
    j.space = sp;
    j.active_joints = (sp == PolicyActionSpace::JOINT) ? 6u : 0u;
    return j;
}

nlohmann::json SendPerc(zmq::socket_t& req, const std::string& type, const std::string& cid,
                        nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{
        {"schema_version", kPerceptionIpcSchema}, {"type", type}, {"correlation_id", cid},
        {"ts_ms", 100}, {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!req.recv(rep, zmq::recv_flags::none)) return nlohmann::json::object();
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}

std::vector<nlohmann::json> ReadD9Lines(const std::filesystem::path& data_dir) {
    std::vector<nlohmann::json> out;
    std::ifstream in(data_dir / "ai_predictions.jsonl", std::ios::binary);
    for (std::string line; std::getline(in, line);) {
        if (!line.empty()) out.push_back(nlohmann::json::parse(line));
    }
    return out;
}

std::filesystem::path MakeScratchDir(const std::string& tag) {
    const auto ts = std::chrono::steady_clock::now().time_since_epoch().count();
    return std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) / (tag + "_" + std::to_string(ts));
}

double Percentile(std::vector<double> vals, double q) {
    if (vals.empty()) return 0.0;
    std::sort(vals.begin(), vals.end());
    const std::size_t idx = std::min(vals.size() - 1u, static_cast<std::size_t>(q * static_cast<double>(vals.size() - 1u)));
    return vals[idx];
}

}  // namespace

// ============================================================================
// GROUP 1: UNIT TESTS (Joint 3..11-DOF zero-tail, SE(3), N=1, Wire-Cap, D7=A)
// ============================================================================

TEST(V6U6BPolicyEnergyScoreR3, Unit_Joint3To11DofZeroTailWeightedL2AndSingleSample) {
    // 1. Every active_joints in [3..11]: exact Energy Score with and without eval_chunk, including N=1.
    for (uint8_t dof = 3u; dof <= 11u; ++dof) {
        auto job = MakeBaseJob("j_dof_" + std::to_string(dof), PolicyActionSpace::JOINT);
        job.active_joints = dof;
        job.samples.push_back(MakeConstJointChunk(4u, dof, 0.0));
        // N=1 without eval -> E == 0.0
        PolicyEnergyScoreResult r1{};
        ASSERT_EQ(ComputePolicyEnergyScore(job, r1), PolicyScoreStatus::OK);
        EXPECT_DOUBLE_EQ(r1.ood_energy_score, 0.0);
        EXPECT_DOUBLE_EQ(r1.mean_pairwise_spread, 0.0);
        EXPECT_FALSE(r1.ood_triggered);

        // N=1 with eval -> spread == 0, E == rho(eval, s0) = sqrt(dof) * 2.0
        job.has_eval_chunk = true;
        job.eval_chunk = MakeConstJointChunk(4u, dof, 2.0);
        PolicyEnergyScoreResult r1e{};
        ASSERT_EQ(ComputePolicyEnergyScore(job, r1e), PolicyScoreStatus::OK);
        const double exp_d = 2.0 * std::sqrt(static_cast<double>(dof));
        EXPECT_NEAR(r1e.ood_energy_score, exp_d, 1.0e-12);
        EXPECT_NEAR(r1e.mean_eval_distance, exp_d, 1.0e-12);
        EXPECT_DOUBLE_EQ(r1e.mean_pairwise_spread, 0.0);

        // N=2 symmetric around eval: s0 = -1, s1 = +1, eval = 0 -> term1 = sqrt(dof), 0.5*spread = sqrt(dof) -> E = 0
        job.samples.clear();
        job.samples.push_back(MakeConstJointChunk(4u, dof, -1.0));
        job.samples.push_back(MakeConstJointChunk(4u, dof, +1.0));
        job.eval_chunk = MakeConstJointChunk(4u, dof, 0.0);
        PolicyEnergyScoreResult r2{};
        ASSERT_EQ(ComputePolicyEnergyScore(job, r2), PolicyScoreStatus::OK);
        EXPECT_NEAR(r2.ood_energy_score, 0.0, 1.0e-12);

        // N=2 without eval: E = 0.5 * rho(s0, s1) = sqrt(dof)
        job.has_eval_chunk = false;
        PolicyEnergyScoreResult r2_ens{};
        ASSERT_EQ(ComputePolicyEnergyScore(job, r2_ens), PolicyScoreStatus::OK);
        EXPECT_NEAR(r2_ens.ood_energy_score, std::sqrt(static_cast<double>(dof)), 1.0e-12);

        // Non-zero inactive tail [dof..10] MUST fail closed with NON_ZERO_TAIL (for dof < 11)
        if (dof < 11u) {
            auto bad_tail = job;
            bad_tail.samples[0].steps[2][dof] = 1.0e-12;
            PolicyEnergyScoreResult rb{};
            EXPECT_EQ(ComputePolicyEnergyScore(bad_tail, rb), PolicyScoreStatus::NON_ZERO_TAIL);
            EXPECT_EQ(rb.status, PolicyScoreStatus::NON_ZERO_TAIL);
            EXPECT_DOUBLE_EQ(rb.ood_energy_score, 0.0);
        }
    }

    // 2. Weighted L2 scaling check
    auto wjob = MakeBaseJob("j_weighted", PolicyActionSpace::JOINT);
    wjob.active_joints = 3u;
    wjob.joint_weights = {2.0, 3.0, 6.0, 1, 1, 1, 1, 1, 1, 1, 1};
    wjob.samples.push_back(MakeConstJointChunk(2u, 3u, 0.0));
    wjob.has_eval_chunk = true;
    wjob.eval_chunk = MakeConstJointChunk(2u, 3u, 1.0);
    PolicyEnergyScoreResult rw{};
    ASSERT_EQ(ComputePolicyEnergyScore(wjob, rw), PolicyScoreStatus::OK);
    // sqrt(2^2 + 3^2 + 6^2) = sqrt(49) = 7.0 > 5.0 -> ood_triggered
    EXPECT_NEAR(rw.ood_energy_score, 7.0, 1.0e-12);
    EXPECT_TRUE(rw.ood_triggered);

    // Invalid active_joints (2, 12) & invalid weights (0, -1, NaN, Inf) fail closed
    for (uint8_t bad_dof : {uint8_t{0}, uint8_t{2}, uint8_t{12}}) {
        auto bj = wjob; bj.active_joints = bad_dof;
        PolicyEnergyScoreResult r{};
        EXPECT_EQ(ComputePolicyEnergyScore(bj, r), PolicyScoreStatus::INVALID_DIMENSIONS);
    }
    for (double bad_w : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 2.0e6}) {
        auto bj = wjob; bj.joint_weights[1] = bad_w;
        PolicyEnergyScoreResult r{};
        EXPECT_EQ(ComputePolicyEnergyScore(bj, r), PolicyScoreStatus::INVALID_ARGUMENT);
    }
}

TEST(V6U6BPolicyEnergyScoreR3, Unit_Se3ExactMathUnitsAndVerifyRigidTransformFailClosed) {
    // 1. Pure translation in mm (default -> scaled by 1e-3 to m) vs m
    const auto t0 = MakeSe3Rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    const auto t_mm = MakeSe3Rpy(300.0, 400.0, 0.0, 0.0, 0.0, 0.0);  // 500 mm = 0.5 m
    auto j_mm = MakeBaseJob("se3_mm", PolicyActionSpace::SE3);
    j_mm.position_unit_is_mm = true;
    j_mm.rotation_weight = 1.0;
    j_mm.samples.push_back(MakeConstSe3Chunk(3u, t0));
    j_mm.has_eval_chunk = true;
    j_mm.eval_chunk = MakeConstSe3Chunk(3u, t_mm);
    PolicyEnergyScoreResult r_mm{};
    ASSERT_EQ(ComputePolicyEnergyScore(j_mm, r_mm), PolicyScoreStatus::OK);
    EXPECT_NEAR(r_mm.ood_energy_score, 0.5, 1.0e-12);
    EXPECT_NEAR(r_mm.delta_mm, 500.0, 1.0e-9);
    EXPECT_NEAR(r_mm.delta_deg, 0.0, 1.0e-9);

    auto j_m = MakeBaseJob("se3_m", PolicyActionSpace::SE3);
    j_m.position_unit_is_mm = false;
    j_m.samples.push_back(MakeConstSe3Chunk(3u, t0));
    j_m.has_eval_chunk = true;
    j_m.eval_chunk = MakeConstSe3Chunk(3u, MakeSe3Rpy(0.3, 0.4, 0.0, 0.0, 0.0, 0.0));
    PolicyEnergyScoreResult r_m{};
    ASSERT_EQ(ComputePolicyEnergyScore(j_m, r_m), PolicyScoreStatus::OK);
    EXPECT_NEAR(r_m.ood_energy_score, r_mm.ood_energy_score, 1.0e-12);
    EXPECT_NEAR(r_m.delta_mm, 500.0, 1.0e-9);

    // 2. Pure rotation 90 deg (pi/2 rad) with rotation_weight = 2.0 + translation 3.0 m -> hypot(3.0, pi)
    auto j_comb = MakeBaseJob("se3_comb", PolicyActionSpace::SE3);
    j_comb.position_unit_is_mm = false;
    j_comb.rotation_weight = 2.0;
    j_comb.samples.push_back(MakeConstSe3Chunk(5u, t0));
    j_comb.has_eval_chunk = true;
    j_comb.eval_chunk = MakeConstSe3Chunk(5u, MakeSe3Rpy(3.0, 0.0, 0.0, 0.0, 0.0, 90.0 * kDegToRad));
    PolicyEnergyScoreResult r_comb{};
    ASSERT_EQ(ComputePolicyEnergyScore(j_comb, r_comb), PolicyScoreStatus::OK);
    EXPECT_NEAR(r_comb.ood_energy_score, std::hypot(3.0, kPi), 1.0e-11);
    EXPECT_NEAR(r_comb.delta_mm, 3000.0, 1.0e-9);
    EXPECT_NEAR(r_comb.delta_deg, 90.0, 1.0e-9);

    // 3. Invalid SE(3): det=-1 reflection, shear, bad bottom row, NaN -> fail closed
    auto bad_refl = j_mm; bad_refl.samples[0].steps[0][0] = -1.0;
    PolicyEnergyScoreResult rb{};
    EXPECT_EQ(ComputePolicyEnergyScore(bad_refl, rb), PolicyScoreStatus::INVALID_SE3);

    auto bad_shear = j_mm; bad_shear.eval_chunk.steps[1][1] = 0.05;
    EXPECT_EQ(ComputePolicyEnergyScore(bad_shear, rb), PolicyScoreStatus::INVALID_SE3);

    auto bad_row = j_mm; bad_row.samples[0].steps[2][15] = 2.0;
    EXPECT_EQ(ComputePolicyEnergyScore(bad_row, rb), PolicyScoreStatus::INVALID_SE3);

    auto bad_nan = j_mm; bad_nan.samples[0].steps[0][3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(ComputePolicyEnergyScore(bad_nan, rb), PolicyScoreStatus::NON_FINITE);

    // 4. Regression: near-boundary valid SE(3) (s = 1 - 3e-7 passes VerifyRigidTransformSE3) MUST satisfy
    //    d(A, A) == 0.0 bit-exact (no acos O(sqrt(eps)) blow-up or false OOD trigger) & exact 180 deg!
    {
        const double s = 1.0 - 3.0e-7;
        const std::array<double, 16> m_eps{s, 0, 0, 0, 0, s, 0, 0, 0, 0, s, 0, 0, 0, 0, 1};
        const std::array<double, 16> m_pi{-s, 0, 0, 0, 0, -s, 0, 0, 0, 0, s, 0, 0, 0, 0, 1};
        auto j_id = MakeBaseJob("se3_id_eps", PolicyActionSpace::SE3);
        j_id.rotation_weight = 1.0e6;
        j_id.ood_energy_threshold = 0.0;
        j_id.samples.push_back(MakeConstSe3Chunk(4u, m_eps));
        j_id.samples.push_back(MakeConstSe3Chunk(4u, m_eps));
        j_id.has_eval_chunk = true;
        j_id.eval_chunk = MakeConstSe3Chunk(4u, m_eps);
        PolicyEnergyScoreResult rid{};
        ASSERT_EQ(ComputePolicyEnergyScore(j_id, rid), PolicyScoreStatus::OK);
        EXPECT_DOUBLE_EQ(rid.ood_energy_score, 0.0);
        EXPECT_DOUBLE_EQ(rid.mean_eval_distance, 0.0);
        EXPECT_DOUBLE_EQ(rid.mean_pairwise_spread, 0.0);
        EXPECT_DOUBLE_EQ(rid.delta_deg, 0.0);
        EXPECT_FALSE(rid.ood_triggered);

        auto j_pi = MakeBaseJob("se3_pi_eps", PolicyActionSpace::SE3);
        j_pi.rotation_weight = 1.0;
        j_pi.samples.push_back(MakeConstSe3Chunk(2u, t0));
        j_pi.has_eval_chunk = true;
        j_pi.eval_chunk = MakeConstSe3Chunk(2u, m_pi);
        PolicyEnergyScoreResult rpi{};
        ASSERT_EQ(ComputePolicyEnergyScore(j_pi, rpi), PolicyScoreStatus::OK);
        EXPECT_NEAR(rpi.ood_energy_score, kPi, 1.0e-12);
        EXPECT_NEAR(rpi.delta_deg, 180.0, 1.0e-10);
    }
}

TEST(V6U6BPolicyEnergyScoreR3, Unit_IpcD7ValidationDisabledFailClosedAnd16x64WireCap) {
    const auto scratch = MakeScratchDir("v6u6b_unit_ipc");
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);
    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());

    const auto reg_before = SendPerc(req, "GET_MODEL_REGISTRY", "reg0");
    ASSERT_EQ(reg_before.value("type", ""), "MODEL_REGISTRY");
    EXPECT_FALSE(reg_before["payload"].value("has_canary", true));

    auto make_valid_pl = [&](const std::string& pid) {
        return nlohmann::json{
            {"policy_id", "smolvla_450m_leaf"},
            {"policy_version", "v0_1_0"},
            {"policy_sha256", kValidSha2},
            {"proposal_id", pid},
            {"session_id", "sess_w2_unit"},
            {"action_space", "joint"},
            {"active_joints", 6},
            {"samples", nlohmann::json::array({
                nlohmann::json::array({{0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0}}),
                nlohmann::json::array({{0.2, 0.2, 0.3, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0}})
            })},
            {"eval_chunk", nlohmann::json::array({{0.15, 0.2, 0.3, 0.0, 0.0, 0.0}})}};
    };

    // 1. D7=A invalid identities, SHA-256, pipe '|', DOS names, non-zero tail, bad SE(3) -> ERROR
    {
        auto p = make_valid_pl("bad_id"); p["policy_id"] = "../escape";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e1", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_ver_pipe"); p["policy_version"] = "v1|bad";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e2", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_ver_dot"); p["policy_version"] = "0.1.0";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e3", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_sha_len"); p["policy_sha256"] = "abcd";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e4", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_sha_upper"); p["policy_sha256"] = std::string(64u, 'A');
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e5", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("CON");
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e6", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_sid_empty"); p["session_id"] = "";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e7", p).value("type", ""), "ERROR");
    }
    {
        // Regression: explicit empty workpiece_frame_id MUST fail closed (never write "" to D9)
        auto p = make_valid_pl("bad_wp_empty"); p["workpiece_frame_id"] = "";
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e7b", p).value("type", ""), "ERROR");
        auto jbad = MakeBaseJob("wp_empty_cpp"); jbad.workpiece_frame_id.clear();
        EXPECT_FALSE(ValidatePolicyIdentity(jbad));
    }
    {
        // Regression: conflicting or invalid req_session_id in HandleSubmitShadowPolicyChunkIpc MUST fail closed,
        // and BuildShadowPolicyD9Line sanitizes out-of-range threshold (> kMaxThreshold) back to default 5.0.
        ShadowCanaryRunner tmp_r;
        const std::string p_str = make_valid_pl("sid_conflict").dump();
        const auto r_mm = nlohmann::json::parse(HandleSubmitShadowPolicyChunkIpc(p_str, "sc1", 100, 1ULL, "other_sess", tmp_r));
        EXPECT_EQ(r_mm.value("type", ""), "ERROR");
        EXPECT_EQ(r_mm["payload"].value("detail", ""), "session_id_mismatch");
        const auto r_bad = nlohmann::json::parse(HandleSubmitShadowPolicyChunkIpc(p_str, "sc2", 100, 1ULL, "../evil", tmp_r));
        EXPECT_EQ(r_bad.value("type", ""), "ERROR");
        auto j_thr = MakeBaseJob("thr_cap"); j_thr.ood_energy_threshold = 1.0e100;
        const auto d9_thr = nlohmann::json::parse(BuildShadowPolicyD9Line(j_thr, PolicyEnergyScoreResult{}, 1.0, false, "INVALID_ARGUMENT"));
        EXPECT_DOUBLE_EQ(d9_thr.value("ood_energy_threshold", -1.0), kDefaultOodEnergyThreshold);
    }
    {
        auto p = make_valid_pl("bad_tail");
        p["samples"][0][0][7] = 0.001;  // non-zero inactive tail for 6-DOF!
        const auto r = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e8", p);
        EXPECT_EQ(r.value("type", ""), "ERROR");
        EXPECT_EQ(r["payload"].value("detail", ""), "non_zero_inactive_tail");
    }
    {
        auto p = make_valid_pl("bad_samples_17");
        p["samples"] = nlohmann::json::array();
        for (int i = 0; i < 17; ++i) p["samples"].push_back(nlohmann::json::array({{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}}));
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e9", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_h_65");
        nlohmann::json ch = nlohmann::json::array();
        for (int t = 0; t < 65; ++t) ch.push_back({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        p["samples"] = nlohmann::json::array({ch});
        p.erase("eval_chunk");
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e10", p).value("type", ""), "ERROR");
    }
    {
        auto p = make_valid_pl("bad_se3_ipc");
        p["action_space"] = "se3";
        p.erase("active_joints");
        p["samples"] = nlohmann::json::array({nlohmann::json::array({{-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}})});
        p.erase("eval_chunk");
        const auto r = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e11", p);
        EXPECT_EQ(r.value("type", ""), "ERROR");
        EXPECT_EQ(r["payload"].value("error_code", ""), "INVALID_TRANSFORM");
    }
    {
        // ParseU8Range & type confusion on active_joints: bool, float, null, string, negative/INT64_MIN, >255/UINT64_MAX on both joint and se3
        const std::vector<nlohmann::json> bad_aj_common{
            nlohmann::json(true), nlohmann::json(false), nlohmann::json(nullptr), nlohmann::json("6"),
            nlohmann::json(-1), nlohmann::json(std::numeric_limits<int64_t>::min()),
            nlohmann::json(0.0), nlohmann::json(6.0),
            nlohmann::json(1), nlohmann::json(2), nlohmann::json(12), nlohmann::json(256),
            nlohmann::json(std::numeric_limits<uint64_t>::max())};
        for (const nlohmann::json& bad_aj : bad_aj_common) {
            auto pj = make_valid_pl("bad_aj_j");
            pj["active_joints"] = bad_aj;
            const auto rj = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e12j", pj);
            EXPECT_EQ(rj.value("type", ""), "ERROR") << "joint bad_aj=" << bad_aj.dump();
            EXPECT_EQ(rj["payload"].value("detail", ""), "invalid_active_joints") << "joint bad_aj=" << bad_aj.dump();
        }
        {
            auto pj0 = make_valid_pl("bad_aj_j0");
            pj0["active_joints"] = 0;
            const auto rj0 = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e12j0", pj0);
            EXPECT_EQ(rj0.value("type", ""), "ERROR");
            EXPECT_EQ(rj0["payload"].value("detail", ""), "invalid_active_joints");
        }
        const nlohmann::json id_se3 = nlohmann::json::array({nlohmann::json::array({{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}})});
        for (const nlohmann::json& bad_aj : bad_aj_common) {
            auto ps = make_valid_pl("bad_aj_se3");
            ps["action_space"] = "se3";
            ps["active_joints"] = bad_aj;
            ps["samples"] = id_se3;
            ps.erase("eval_chunk");
            const auto rs = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e12s", ps);
            EXPECT_EQ(rs.value("type", ""), "ERROR") << "se3 bad_aj=" << bad_aj.dump();
            EXPECT_EQ(rs["payload"].value("detail", ""), "invalid_active_joints") << "se3 bad_aj=" << bad_aj.dump();
        }
        // Non-zero inactive tail in 11-element joint_weights MUST fail closed via IPC
        auto pw_tail = make_valid_pl("bad_jw_tail");
        pw_tail["joint_weights"] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.25, 0.0, 0.0, 0.0, 0.0};
        const auto rw_tail = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e13", pw_tail);
        EXPECT_EQ(rw_tail.value("type", ""), "ERROR");
        EXPECT_EQ(rw_tail["payload"].value("detail", ""), "non_zero_joint_weights_tail");
        // Invalid joint_weights size / type / value via IPC
        auto pw_len = make_valid_pl("bad_jw_len");
        pw_len["joint_weights"] = {1.0, 1.0, 1.0, 1.0, 1.0};
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e14", pw_len)["payload"].value("detail", ""), "invalid_joint_weights_size");
        auto pw_zero = make_valid_pl("bad_jw_zero");
        pw_zero["joint_weights"] = {1.0, 0.0, 1.0, 1.0, 1.0, 1.0};
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e15", pw_zero)["payload"].value("detail", ""), "invalid_joint_weight_value");
        auto pw_neg = make_valid_pl("bad_jw_neg");
        pw_neg["joint_weights"] = {1.0, -1.0, 1.0, 1.0, 1.0, 1.0};
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e16", pw_neg)["payload"].value("detail", ""), "invalid_joint_weight_value");
        auto pw_hi = make_valid_pl("bad_jw_hi");
        pw_hi["joint_weights"] = {1.0, 2.0e6, 1.0, 1.0, 1.0, 1.0};
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e17", pw_hi)["payload"].value("detail", ""), "invalid_joint_weight_value");
        auto pw_bool = make_valid_pl("bad_jw_bool");
        pw_bool["joint_weights"] = nlohmann::json::array({true, 1.0, 1.0, 1.0, 1.0, 1.0});
        EXPECT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "e18", pw_bool)["payload"].value("detail", ""), "non_numeric_joint_weight");
    }

    // 2. shadow_runner_.IsEnabled() == false -> fail-closed SHADOW_CANARY_DISABLED
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "off1", {{"enabled", false}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");
    const auto r_dis = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "dis1", make_valid_pl("pol_dis"));
    EXPECT_EQ(r_dis.value("type", ""), "ERROR");
    EXPECT_EQ(r_dis["payload"].value("error_code", ""), "SHADOW_CANARY_DISABLED");
    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "on1", {{"enabled", true}, {"budget_ms", 250}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    // 3. Valid 11-element zero-tail + max 16x64 wire-cap <= 256 KiB (both Joint 11-DOF and SE(3))
    const auto r_ok = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "ok1", make_valid_pl("pol_ok_1"));
    ASSERT_EQ(r_ok.value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED") << r_ok.dump();
    EXPECT_EQ(r_ok["payload"].value("role", ""), "shadow_canary");
    EXPECT_EQ(r_ok["payload"].value("policy_sha256", ""), kValidSha2);

    // Build max 16x64 11-DOF Joint payload -> verify envelope fits <= 262,144 B and succeeds
    {
        nlohmann::json samples = nlohmann::json::array();
        for (int i = 0; i < 16; ++i) {
            nlohmann::json ch = nlohmann::json::array();
            for (int t = 0; t < 64; ++t) {
                const double v = 0.01 * static_cast<double>(i);
                ch.push_back({v, 0.1, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
            }
            samples.push_back(std::move(ch));
        }
        nlohmann::json pl16{
            {"policy_id", "dp3_11dof"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha},
            {"proposal_id", "pol_16x64_j"}, {"session_id", "sess_w2_unit"},
            {"action_space", "joint"}, {"active_joints", 11}, {"samples", std::move(samples)}};
        const std::string raw = nlohmann::json{
            {"schema_version", kPerceptionIpcSchema}, {"type", "SUBMIT_SHADOW_POLICY_CHUNK"},
            {"correlation_id", "cap16j"}, {"ts_ms", 101}, {"payload", pl16}}.dump();
        ASSERT_LE(raw.size(), kMaxPolicyIpcBytes);
        const auto r16 = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "cap16j", std::move(pl16));
        ASSERT_EQ(r16.value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED") << r16.dump();
        EXPECT_EQ(r16["payload"].value("sample_count", 0u), 16u);
        EXPECT_EQ(r16["payload"].value("horizon", 0u), 64u);
    }

    // Build max 16x64 SE(3) payload -> verify envelope fits <= 262,144 B and succeeds
    {
        nlohmann::json samples = nlohmann::json::array();
        for (int i = 0; i < 16; ++i) {
            nlohmann::json ch = nlohmann::json::array();
            for (int t = 0; t < 64; ++t) {
                ch.push_back({1, 0, 0, 500 + i, 0, 1, 0, 10, 0, 0, 1, 200, 0, 0, 0, 1});
            }
            samples.push_back(std::move(ch));
        }
        nlohmann::json pl16s{
            {"policy_id", "dp3_se3"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha},
            {"proposal_id", "pol_16x64_se3"}, {"action_space", "se3"}, {"position_unit", "mm"},
            {"samples", std::move(samples)}};
        const std::string raw = nlohmann::json{
            {"schema_version", kPerceptionIpcSchema}, {"type", "SUBMIT_SHADOW_POLICY_CHUNK"},
            {"correlation_id", "cap16s"}, {"ts_ms", 102}, {"payload", pl16s}}.dump();
        ASSERT_LE(raw.size(), kMaxPolicyIpcBytes);
        const auto r16s = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "cap16s", std::move(pl16s));
        ASSERT_EQ(r16s.value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED") << r16s.dump();
    }

    // Drain first 3 jobs so queue capacity (4) never overflows before testing SE(3) active_joints & joint_weights IPC
    ASSERT_TRUE(host.DrainShadowCanary(3000u));

    // SE(3) explicit active_joints: 0 (D9 parity) and 6 (3..11) MUST be accepted and normalized to active_joints == 0 in D9
    {
        const nlohmann::json se3_id = nlohmann::json::array({nlohmann::json::array({{1, 0, 0, 100.0, 0, 1, 0, 0.0, 0, 0, 1, 200.0, 0, 0, 0, 1}})});
        nlohmann::json p_aj0{
            {"policy_id", "dp3_se3"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha},
            {"proposal_id", "pol_se3_aj0"}, {"action_space", "se3"}, {"active_joints", 0},
            {"samples", se3_id}};
        const auto r_aj0 = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "se3_aj0", std::move(p_aj0));
        ASSERT_EQ(r_aj0.value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED") << r_aj0.dump();

        nlohmann::json p_aj6{
            {"policy_id", "dp3_se3"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha},
            {"proposal_id", "pol_se3_aj6"}, {"action_space", "se3"}, {"active_joints", 6},
            {"samples", se3_id}};
        const auto r_aj6 = SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "se3_aj6", std::move(p_aj6));
        ASSERT_EQ(r_aj6.value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED") << r_aj6.dump();
    }

    // Valid joint_weights via IPC: both active_joints-length (6) and 11-element zero-tail produce exact weighted ES in D9
    {
        nlohmann::json p_jw6{
            {"policy_id", "dp3_jw"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha2},
            {"proposal_id", "pol_jw6"}, {"session_id", "sess_w2_unit"},
            {"action_space", "joint"}, {"active_joints", 6},
            {"joint_weights", {2.0, 3.0, 6.0, 1.0, 1.0, 1.0}},
            {"samples", nlohmann::json::array({nlohmann::json::array({{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}})})},
            {"eval_chunk", nlohmann::json::array({{1.0, 1.0, 1.0, 0.0, 0.0, 0.0}})}};
        ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "jw6", std::move(p_jw6)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");

        nlohmann::json p_jw11{
            {"policy_id", "dp3_jw"}, {"policy_version", "v2_0"}, {"policy_sha256", kValidSha2},
            {"proposal_id", "pol_jw11"}, {"session_id", "sess_w2_unit"},
            {"action_space", "joint"}, {"active_joints", 6},
            {"joint_weights", {2.0, 3.0, 6.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
            {"samples", nlohmann::json::array({nlohmann::json::array({{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0}})})},
            {"eval_chunk", nlohmann::json::array({{0.5, 0.5, 0.5, 0.0, 0.0, 0.0}})}};
        ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "jw11", std::move(p_jw11)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");
    }

    // Oversized raw envelope (> 262,144 B) rejected fail-closed by PerceptionDaemonHost:168
    {
        std::string huge = "{\"schema_version\":\"perception-ipc/0.1\",\"type\":\"SUBMIT_SHADOW_POLICY_CHUNK\",\"correlation_id\":\"big\",\"ts_ms\":1,\"payload\":{\"pad\":\"";
        huge.append(270000u, 'x');
        huge.append("\"}}");
        req.send(zmq::buffer(huge), zmq::send_flags::none);
        zmq::message_t rep;
        ASSERT_TRUE(req.recv(rep, zmq::recv_flags::none).has_value());
        const auto jrep = nlohmann::json::parse(rep.to_string(), nullptr, false);
        EXPECT_EQ(jrep.value("type", ""), "ERROR");
        EXPECT_EQ(jrep["payload"].value("error_code", ""), "MALFORMED_JSON");
    }

    ASSERT_TRUE(host.DrainShadowCanary(3000u));
    // ModelRegistry remained untouched (D7=A)
    const auto reg_after = SendPerc(req, "GET_MODEL_REGISTRY", "reg1");
    EXPECT_EQ(reg_after["payload"]["revision"], reg_before["payload"]["revision"]);
    EXPECT_FALSE(reg_after["payload"].value("has_canary", true));

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);

    // Verify D9 output rows: exactly 7 valid accepted jobs, strictly monotonic ts_ns, exact identity & weights
    const auto rows = ReadD9Lines(cfg.data_dir);
    ASSERT_EQ(rows.size(), 7u);
    uint64_t prev_ts = 0;
    for (const auto& r : rows) {
        EXPECT_EQ(r.value("schema_version", ""), "ai-d9/0.1");
        EXPECT_EQ(r.value("role", ""), "shadow_canary");
        EXPECT_EQ(r.value("canary_status", ""), "OK");
        const uint64_t ts = r.value("ts_ns", 0ULL);
        EXPECT_GT(ts, prev_ts);
        prev_ts = ts;
        EXPECT_GE(r.value("ood_energy_score", -1.0), 0.0);
        EXPECT_TRUE(r.contains("policy_id") && r.contains("policy_version") && r.contains("policy_sha256"));
    }
    EXPECT_EQ(rows[0].value("session_id", ""), "sess_w2_unit");
    EXPECT_EQ(rows[0].value("policy_sha256", ""), kValidSha2);
    EXPECT_EQ(rows[1].value("sample_count", 0u), 16u);
    EXPECT_EQ(rows[1].value("horizon", 0u), 64u);
    EXPECT_FALSE(rows[2].contains("session_id"));  // omitted session_id is not fabricated
    EXPECT_EQ(rows[3].value("proposal_id", ""), "pol_se3_aj0");
    EXPECT_EQ(rows[3].value("action_space", ""), "se3");
    EXPECT_EQ(rows[3].value("active_joints", 99u), 0u);
    EXPECT_EQ(rows[4].value("proposal_id", ""), "pol_se3_aj6");
    EXPECT_EQ(rows[4].value("action_space", ""), "se3");
    EXPECT_EQ(rows[4].value("active_joints", 99u), 0u);
    EXPECT_EQ(rows[5].value("proposal_id", ""), "pol_jw6");
    EXPECT_NEAR(rows[5].value("ood_energy_score", -1.0), 7.0, 1.0e-12);
    EXPECT_TRUE(rows[5].value("ood_triggered", false));
    EXPECT_EQ(rows[6].value("proposal_id", ""), "pol_jw11");
    EXPECT_NEAR(rows[6].value("ood_energy_score", -1.0), 3.5, 1.0e-12);
    EXPECT_FALSE(rows[6].value("ood_triggered", true));
}

// ============================================================================
// GROUP 2: PROPERTY TESTS (Permutation, SE(3) Invariance, Properness, Horizon)
// ============================================================================

TEST(V6U6BPolicyEnergyScoreR3, Property_PermutationSe3HorizonInvarianceAndProperness) {
    SplitMix64 rng(0x6B20261208ULL);
    std::mt19937 shuf(0x6B540F1EULL);

    // 1. Bit-exact permutation invariance on both Joint (9-DOF) and SE(3), with & without eval_chunk
    for (int mode = 0; mode < 4; ++mode) {
        const bool is_se3 = (mode >= 2);
        const bool has_eval = (mode % 2 == 1);
        auto job = MakeBaseJob("perm_" + std::to_string(mode), is_se3 ? PolicyActionSpace::SE3 : PolicyActionSpace::JOINT);
        job.active_joints = is_se3 ? 0u : 9u;
        job.has_eval_chunk = has_eval;
        const std::size_t n = 10u, h = 8u;
        for (std::size_t i = 0; i < n; ++i) {
            PolicyActionChunk ch{};
            ch.steps.resize(h, std::array<double, 16>{});
            for (std::size_t t = 0; t < h; ++t) {
                if (!is_se3) {
                    for (uint8_t k = 0; k < 9u; ++k) ch.steps[t][k] = rng.Uniform(-2.0, 2.0);
                } else {
                    ch.steps[t] = MakeSe3Rpy(rng.Uniform(-500.0, 500.0), rng.Uniform(-500.0, 500.0), rng.Uniform(0.0, 800.0),
                                             rng.Uniform(-1.5, 1.5), rng.Uniform(-1.2, 1.2), rng.Uniform(-3.0, 3.0));
                }
            }
            job.samples.push_back(std::move(ch));
        }
        if (has_eval) {
            job.eval_chunk.steps.resize(h, std::array<double, 16>{});
            for (std::size_t t = 0; t < h; ++t) {
                if (!is_se3) {
                    for (uint8_t k = 0; k < 9u; ++k) job.eval_chunk.steps[t][k] = rng.Uniform(-2.0, 2.0);
                } else {
                    job.eval_chunk.steps[t] = MakeSe3Rpy(rng.Uniform(-500.0, 500.0), rng.Uniform(-500.0, 500.0), rng.Uniform(0.0, 800.0),
                                                         rng.Uniform(-1.5, 1.5), rng.Uniform(-1.2, 1.2), rng.Uniform(-3.0, 3.0));
                }
            }
        }
        PolicyEnergyScoreResult base_r{};
        ASSERT_EQ(ComputePolicyEnergyScore(job, base_r), PolicyScoreStatus::OK);
        EXPECT_GE(base_r.ood_energy_score, 0.0);

        for (int p = 0; p < 25; ++p) {
            auto perm_job = job;
            std::shuffle(perm_job.samples.begin(), perm_job.samples.end(), shuf);
            PolicyEnergyScoreResult pr{};
            ASSERT_EQ(ComputePolicyEnergyScore(perm_job, pr), PolicyScoreStatus::OK);
            EXPECT_DOUBLE_EQ(pr.ood_energy_score, base_r.ood_energy_score);
            EXPECT_DOUBLE_EQ(pr.mean_eval_distance, base_r.mean_eval_distance);
            EXPECT_DOUBLE_EQ(pr.mean_pairwise_spread, base_r.mean_pairwise_spread);
        }
    }

    // 2. SE(3) rigid transform left-invariance: T -> G * T for 40 random rigid G in SE(3) (both mm and m)
    for (bool in_mm : {true, false}) {
        for (bool has_eval : {true, false}) {
            auto job = MakeBaseJob("se3_inv", PolicyActionSpace::SE3);
            job.position_unit_is_mm = in_mm;
            job.rotation_weight = 1.5;
            job.has_eval_chunk = has_eval;
            const double pos_rng = in_mm ? 400.0 : 0.4;
            for (std::size_t i = 0; i < 6u; ++i) {
                PolicyActionChunk ch{};
                for (std::size_t t = 0; t < 6u; ++t) {
                    ch.steps.push_back(MakeSe3Rpy(rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng),
                                                  rng.Uniform(-1.0, 1.0), rng.Uniform(-1.0, 1.0), rng.Uniform(-2.0, 2.0)));
                }
                job.samples.push_back(std::move(ch));
            }
            if (has_eval) {
                for (std::size_t t = 0; t < 6u; ++t) {
                    job.eval_chunk.steps.push_back(MakeSe3Rpy(rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng),
                                                              rng.Uniform(-1.0, 1.0), rng.Uniform(-1.0, 1.0), rng.Uniform(-2.0, 2.0)));
                }
            }
            PolicyEnergyScoreResult ref{};
            ASSERT_EQ(ComputePolicyEnergyScore(job, ref), PolicyScoreStatus::OK);

            for (int trial = 0; trial < 15; ++trial) {
                const auto G = MakeSe3Rpy(rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng), rng.Uniform(-pos_rng, pos_rng),
                                          rng.Uniform(-kPi, kPi), rng.Uniform(-1.3, 1.3), rng.Uniform(-kPi, kPi));
                auto moved = job;
                for (auto& ch : moved.samples) for (auto& tf : ch.steps) tf = MultiplySE3(G, tf);
                if (has_eval) for (auto& tf : moved.eval_chunk.steps) tf = MultiplySE3(G, tf);
                PolicyEnergyScoreResult mr{};
                ASSERT_EQ(ComputePolicyEnergyScore(moved, mr), PolicyScoreStatus::OK);
                EXPECT_NEAR(mr.ood_energy_score, ref.ood_energy_score, 1.0e-9);
                EXPECT_NEAR(mr.mean_eval_distance, ref.mean_eval_distance, 1.0e-9);
                EXPECT_NEAR(mr.mean_pairwise_spread, ref.mean_pairwise_spread, 1.0e-9);
            }
        }
    }

    // 3. Horizon invariance across H in {1, 4, 16, 32, 64} (threshold tau_P = 5.0 independent of H)
    {
        double ref_es_j = -1.0, ref_es_s = -1.0;
        for (std::size_t h : {std::size_t{1}, std::size_t{4}, std::size_t{16}, std::size_t{32}, std::size_t{64}}) {
            auto jj = MakeBaseJob("h_j", PolicyActionSpace::JOINT);
            jj.active_joints = 6u;
            jj.samples.push_back(MakeConstJointChunk(h, 6u, 0.1));
            jj.samples.push_back(MakeConstJointChunk(h, 6u, 0.2));
            jj.samples.push_back(MakeConstJointChunk(h, 6u, 0.3));
            jj.has_eval_chunk = true;
            jj.eval_chunk = MakeConstJointChunk(h, 6u, 2.5);
            PolicyEnergyScoreResult rj{};
            ASSERT_EQ(ComputePolicyEnergyScore(jj, rj), PolicyScoreStatus::OK);
            if (ref_es_j < 0.0) ref_es_j = rj.ood_energy_score;
            EXPECT_NEAR(rj.ood_energy_score, ref_es_j, 1.0e-12);

            auto js = MakeBaseJob("h_s", PolicyActionSpace::SE3);
            js.samples.push_back(MakeConstSe3Chunk(h, MakeSe3Rpy(100.0, 0.0, 200.0, 0.0, 0.0, 0.1)));
            js.samples.push_back(MakeConstSe3Chunk(h, MakeSe3Rpy(150.0, 20.0, 200.0, 0.0, 0.0, 0.2)));
            js.has_eval_chunk = true;
            js.eval_chunk = MakeConstSe3Chunk(h, MakeSe3Rpy(6000.0, 0.0, 200.0, 0.0, 0.0, 1.0));
            PolicyEnergyScoreResult rs{};
            ASSERT_EQ(ComputePolicyEnergyScore(js, rs), PolicyScoreStatus::OK);
            if (ref_es_s < 0.0) ref_es_s = rs.ood_energy_score;
            EXPECT_NEAR(rs.ood_energy_score, ref_es_s, 1.0e-12);
        }
    }

    // 4. Properness: ID vs OOD (both with eval_chunk and ensemble-only multimodal divergence)
    {
        auto id_job = MakeBaseJob("prop_id", PolicyActionSpace::JOINT);
        id_job.active_joints = 6u;
        for (int i = 0; i < 8; ++i) id_job.samples.push_back(MakeConstJointChunk(16u, 6u, 0.5 + 0.02 * static_cast<double>(i - 4)));
        id_job.has_eval_chunk = true;
        id_job.eval_chunk = MakeConstJointChunk(16u, 6u, 0.51);
        PolicyEnergyScoreResult r_id{};
        ASSERT_EQ(ComputePolicyEnergyScore(id_job, r_id), PolicyScoreStatus::OK);
        EXPECT_LT(r_id.ood_energy_score, 0.5);
        EXPECT_FALSE(r_id.ood_triggered);

        auto ood_job = id_job;
        ood_job.eval_chunk = MakeConstJointChunk(16u, 6u, 4.5);  // shifted by 4.0 rad across 6 joints -> ~9.8 >> 5.0
        PolicyEnergyScoreResult r_ood{};
        ASSERT_EQ(ComputePolicyEnergyScore(ood_job, r_ood), PolicyScoreStatus::OK);
        EXPECT_GT(r_ood.ood_energy_score, 8.0);
        EXPECT_TRUE(r_ood.ood_triggered);
        EXPECT_GT(r_ood.ood_energy_score, 10.0 * std::max(0.05, r_id.ood_energy_score));

        // Ensemble-only (no eval_chunk): tight unimodal ID vs bimodal divergent OOD
        id_job.has_eval_chunk = false;
        PolicyEnergyScoreResult r_ens_id{};
        ASSERT_EQ(ComputePolicyEnergyScore(id_job, r_ens_id), PolicyScoreStatus::OK);
        EXPECT_LT(r_ens_id.ood_energy_score, 0.5);
        EXPECT_FALSE(r_ens_id.ood_triggered);

        auto bimod = MakeBaseJob("prop_bimod", PolicyActionSpace::JOINT);
        bimod.active_joints = 6u;
        for (int i = 0; i < 4; ++i) bimod.samples.push_back(MakeConstJointChunk(16u, 6u, -4.5 + 0.01 * i));
        for (int i = 0; i < 4; ++i) bimod.samples.push_back(MakeConstJointChunk(16u, 6u, +4.5 + 0.01 * i));
        PolicyEnergyScoreResult r_ens_ood{};
        ASSERT_EQ(ComputePolicyEnergyScore(bimod, r_ens_ood), PolicyScoreStatus::OK);
        EXPECT_GT(r_ens_ood.ood_energy_score, 5.0);
        EXPECT_TRUE(r_ens_ood.ood_triggered);
        EXPECT_GT(r_ens_ood.ood_energy_score, 10.0 * std::max(0.05, r_ens_id.ood_energy_score));
    }

    // 5. Non-negativity across 300 randomized Joint & SE(3) ensembles
    for (int k = 0; k < 300; ++k) {
        const bool is_se3 = (k % 2 == 0);
        auto j = MakeBaseJob("nn_" + std::to_string(k), is_se3 ? PolicyActionSpace::SE3 : PolicyActionSpace::JOINT);
        const uint8_t dof = static_cast<uint8_t>(3u + (rng.Next() % 9u));
        j.active_joints = is_se3 ? 0u : dof;
        const std::size_t n = 1u + static_cast<std::size_t>(rng.Next() % 16u);
        const std::size_t h = 1u + static_cast<std::size_t>(rng.Next() % 8u);
        j.has_eval_chunk = ((rng.Next() & 1u) != 0u);
        for (std::size_t i = 0; i < n; ++i) {
            PolicyActionChunk ch{};
            ch.steps.resize(h, std::array<double, 16>{});
            for (std::size_t t = 0; t < h; ++t) {
                if (!is_se3) for (uint8_t d = 0; d < dof; ++d) ch.steps[t][d] = rng.Uniform(-10.0, 10.0);
                else ch.steps[t] = MakeSe3Rpy(rng.Uniform(-1000.0, 1000.0), rng.Uniform(-1000.0, 1000.0), rng.Uniform(-1000.0, 1000.0),
                                              rng.Uniform(-kPi, kPi), rng.Uniform(-1.4, 1.4), rng.Uniform(-kPi, kPi));
            }
            j.samples.push_back(std::move(ch));
        }
        if (j.has_eval_chunk) {
            j.eval_chunk.steps.resize(h, std::array<double, 16>{});
            for (std::size_t t = 0; t < h; ++t) {
                if (!is_se3) for (uint8_t d = 0; d < dof; ++d) j.eval_chunk.steps[t][d] = rng.Uniform(-10.0, 10.0);
                else j.eval_chunk.steps[t] = MakeSe3Rpy(rng.Uniform(-1000.0, 1000.0), rng.Uniform(-1000.0, 1000.0), rng.Uniform(-1000.0, 1000.0),
                                                        rng.Uniform(-kPi, kPi), rng.Uniform(-1.4, 1.4), rng.Uniform(-kPi, kPi));
            }
        }
        PolicyEnergyScoreResult res{};
        ASSERT_EQ(ComputePolicyEnergyScore(j, res), PolicyScoreStatus::OK);
        EXPECT_TRUE(std::isfinite(res.ood_energy_score));
        EXPECT_GE(res.ood_energy_score, 0.0);
    }
}

// ============================================================================
// GROUP 3: FUZZ TESTS (>= 10,000 PAYLOADS: C++ STRUCT + IPC JSON HANDLER)
// ============================================================================

TEST(V6U6BPolicyEnergyScoreR3, Fuzz_11000MalformedAndRandomPayloadsFailClosedZeroCrash) {
    SplitMix64 rng(0xF022B6B00ULL);
    uint64_t ok_struct = 0, rej_struct = 0;

    // 5,500 fuzzed C++ ComputePolicyEnergyScore calls
    for (int iter = 0; iter < 5500; ++iter) {
        ShadowPolicyChunkJob j = MakeBaseJob("fz_" + std::to_string(iter));
        const uint64_t mode = rng.Next() % 12u;
        if (mode == 0) j.space = static_cast<PolicyActionSpace>(2u + (rng.Next() % 200u));
        else if (mode == 1) j.space = PolicyActionSpace::SE3;
        else j.space = PolicyActionSpace::JOINT;

        j.active_joints = static_cast<uint8_t>(rng.Next() % 16u);
        j.ood_energy_threshold = (mode == 2) ? -rng.Uniform(0.1, 10.0)
                               : ((mode == 3) ? std::numeric_limits<double>::quiet_NaN() : rng.Uniform(0.0, 20.0));
        j.rotation_weight = (mode == 4) ? -1.0 : rng.Uniform(0.01, 5.0);
        if (mode == 5) j.joint_weights[rng.Next() % 11u] = std::numeric_limits<double>::infinity();

        const std::size_t n = static_cast<std::size_t>(rng.Next() % 19u);  // includes 0, 17, 18
        const std::size_t h = static_cast<std::size_t>(rng.Next() % 5u);   // includes 0
        for (std::size_t i = 0; i < n; ++i) {
            PolicyActionChunk ch{};
            const std::size_t hi = (mode == 6 && i > 0) ? (h + 1u) : h;
            ch.steps.resize(hi, std::array<double, 16>{});
            for (std::size_t t = 0; t < hi; ++t) {
                if (j.space == PolicyActionSpace::SE3) {
                    ch.steps[t] = MakeSe3Rpy(rng.Uniform(-500.0, 500.0), rng.Uniform(-500.0, 500.0), rng.Uniform(-500.0, 500.0),
                                             rng.Uniform(-1.0, 1.0), rng.Uniform(-1.0, 1.0), rng.Uniform(-1.0, 1.0));
                    if (mode == 7) ch.steps[t][rng.Next() % 16u] = rng.Uniform(-5.0, 5.0);  // corrupt SE(3)
                } else {
                    const uint8_t lim = std::min<uint8_t>(j.active_joints, 11u);
                    for (uint8_t d = 0; d < lim; ++d) ch.steps[t][d] = rng.Uniform(-5.0, 5.0);
                    if (mode == 8 && lim < 11u) ch.steps[t][lim] = 1.0e-5;  // non-zero tail
                    if (mode == 9) ch.steps[t][0] = std::numeric_limits<double>::quiet_NaN();
                    if (mode == 10) ch.steps[t][0] = 1.0e300;
                }
            }
            j.samples.push_back(std::move(ch));
        }
        PolicyEnergyScoreResult res{};
        const auto st = ComputePolicyEnergyScore(j, res);
        if (st == PolicyScoreStatus::OK) {
            ++ok_struct;
            EXPECT_TRUE(std::isfinite(res.ood_energy_score));
            EXPECT_GE(res.ood_energy_score, 0.0);
        } else {
            ++rej_struct;
            EXPECT_DOUBLE_EQ(res.ood_energy_score, 0.0);
        }
    }
    EXPECT_GT(ok_struct, 100ULL);
    EXPECT_GT(rej_struct, 1000ULL);

    // 5,500 fuzzed IPC JSON payloads fed directly into HandleSubmitShadowPolicyChunkIpc
    ShadowCanaryRunner runner;
    runner.Start(std::filesystem::path{});  // empty data_dir -> zero disk I/O during 5.5k fuzz
    uint64_t ipc_err = 0, ipc_acc = 0;
    for (int iter = 0; iter < 5500; ++iter) {
        std::string raw;
        const uint64_t kind = rng.Next() % 10u;
        if (kind == 0) {
            raw = "{not_json_" + std::to_string(iter);
        } else if (kind == 1) {
            raw = std::string("{\"a\":\"\0bad\"}", 12u);  // embedded NUL
        } else if (kind == 2) {
            raw = "[\xFF\xFE]";  // invalid UTF-8
        } else if (kind == 3) {
            raw = "[]";  // non-object JSON
        } else if (kind == 4) {
            // Bad identity / pipe / invalid SHA
            raw = nlohmann::json{
                {"policy_id", (iter % 2 == 0) ? "p|bad" : "ok_pol"},
                {"policy_version", (iter % 3 == 0) ? "1.0|x" : "v1"},
                {"policy_sha256", (iter % 4 == 0) ? "short" : kValidSha},
                {"proposal_id", (iter % 5 == 0) ? "NUL" : "prop_f"},
                {"active_joints", 6},
                {"samples", nlohmann::json::array({nlohmann::json::array({{0, 0, 0, 0, 0, 0}})})}}.dump();
        } else if (kind == 5) {
            // Non-zero tail or wrong types
            raw = nlohmann::json{
                {"policy_id", "ok_pol"}, {"policy_version", "v1"}, {"policy_sha256", kValidSha},
                {"proposal_id", "prop_f"}, {"active_joints", 5},
                {"samples", nlohmann::json::array({nlohmann::json::array({{0, 0, 0, 0, 0, 0.1, 0, 0, 0, 0, 0}})})}}.dump();
        } else if (kind == 6) {
            // Corrupt SE(3)
            raw = nlohmann::json{
                {"policy_id", "ok_pol"}, {"policy_version", "v1"}, {"policy_sha256", kValidSha},
                {"proposal_id", "prop_f"}, {"action_space", "se3"},
                {"samples", nlohmann::json::array({nlohmann::json::array({{2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}})})}}.dump();
        } else if (kind == 7) {
            // Bad active_joints or threshold or weights
            raw = nlohmann::json{
                {"policy_id", "ok_pol"}, {"policy_version", "v1"}, {"policy_sha256", kValidSha},
                {"proposal_id", "prop_f"}, {"active_joints", 6}, {"ood_energy_threshold", -2.0},
                {"joint_weights", {1, 0, 1, 1, 1, 1}},
                {"samples", nlohmann::json::array({nlohmann::json::array({{0, 0, 0, 0, 0, 0}})})}}.dump();
        } else if (kind == 8) {
            // Random ASCII garbage
            const std::size_t len = 1u + static_cast<std::size_t>(rng.Next() % 96u);
            raw.resize(len);
            for (std::size_t b = 0; b < len; ++b) raw[b] = static_cast<char>(0x20 + (rng.Next() % 95u));
        } else {
            // Valid small payload
            raw = nlohmann::json{
                {"policy_id", "ok_pol"}, {"policy_version", "v1"}, {"policy_sha256", kValidSha},
                {"proposal_id", "prop_ok_" + std::to_string(iter)}, {"active_joints", 4},
                {"samples", nlohmann::json::array({nlohmann::json::array({{0.1, 0.2, 0.3, 0.4}})})}}.dump();
        }
        const std::string reply = HandleSubmitShadowPolicyChunkIpc(raw, "fz", 100, 1ULL, "", runner);
        const auto jrep = nlohmann::json::parse(reply, nullptr, false);
        ASSERT_FALSE(jrep.is_discarded());
        const std::string rtype = jrep.value("type", "");
        if (rtype == "SHADOW_POLICY_CHUNK_ACCEPTED") ++ipc_acc;
        else { ASSERT_EQ(rtype, "ERROR"); ++ipc_err; }
    }
    EXPECT_GT(ipc_err, 4500ULL);
    EXPECT_GT(ipc_acc, 100ULL);
    EXPECT_TRUE(runner.DrainIdle(2000u));
    runner.Stop(100u);
}

// ============================================================================
// GROUP 4: TIMING, HARD-TIMEOUT ISOLATION (< 500 ms), SATURATION & STALE EPOCH
// ============================================================================

TEST(V6U6BPolicyEnergyScoreR3, TimingAndHardTimeoutIsolationActiveUnder500msAndSaturation) {
    // 1. CPU timing benchmark on max 16x64 Joint (11-DOF) and SE(3)
    {
        auto j16 = MakeBaseJob("bench_j", PolicyActionSpace::JOINT);
        j16.active_joints = 11u;
        for (int i = 0; i < 16; ++i) j16.samples.push_back(MakeConstJointChunk(64u, 11u, 0.05 * i, 0.001));
        j16.has_eval_chunk = true;
        j16.eval_chunk = MakeConstJointChunk(64u, 11u, 0.2, 0.001);

        auto s16 = MakeBaseJob("bench_s", PolicyActionSpace::SE3);
        for (int i = 0; i < 16; ++i) s16.samples.push_back(MakeConstSe3Chunk(64u, MakeSe3Rpy(10.0 * i, 5.0, 200.0, 0.0, 0.0, 0.05 * i)));
        s16.has_eval_chunk = true;
        s16.eval_chunk = MakeConstSe3Chunk(64u, MakeSe3Rpy(40.0, 5.0, 200.0, 0.0, 0.0, 0.1));

        std::vector<double> us_j, us_s;
        us_j.reserve(100u); us_s.reserve(100u);
        for (int it = 0; it < 100; ++it) {
            PolicyEnergyScoreResult rj{}, rs{};
            const auto t0 = std::chrono::steady_clock::now();
            ASSERT_EQ(ComputePolicyEnergyScore(j16, rj), PolicyScoreStatus::OK);
            const auto t1 = std::chrono::steady_clock::now();
            ASSERT_EQ(ComputePolicyEnergyScore(s16, rs), PolicyScoreStatus::OK);
            const auto t2 = std::chrono::steady_clock::now();
            us_j.push_back(static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()) * 1.0e-3);
            us_s.push_back(static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t2 - t1).count()) * 1.0e-3);
        }
        const double p99_j = Percentile(us_j, 0.99), p99_s = Percentile(us_s, 0.99);
        std::cout << "[V6_U6B_ES_16x64_US] joint_p99=" << p99_j << " se3_p99=" << p99_s << "\n";
        EXPECT_LT(p99_j, 15000.0);
        EXPECT_LT(p99_s, 25000.0);
    }

    // 2. Hard-timeout isolation (< 500 ms) on live PerceptionDaemonHost with slow/throwing/rejecting policy jobs
    const auto scratch = MakeScratchDir("v6u6b_iso");
    PerceptionDaemonConfig cfg{};
    cfg.rep_endpoint = "tcp://127.0.0.1:0";
    cfg.data_dir = scratch / "d9";
    PerceptionDaemonHost host(cfg);

    host.SetShadowCanaryTestHook([](const std::string& pid, const ModelCard&, std::array<double, 16>&, double&, double&, double&) -> bool {
        if (pid == "pol_slow") { std::this_thread::sleep_for(std::chrono::milliseconds(650)); return true; }
        if (pid == "pol_throw") throw std::runtime_error("simulated_policy_crash");
        if (pid == "pol_reject") return false;
        return true;
    });
    ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);

    zmq::context_t ctx(1);
    zmq::socket_t req(ctx, zmq::socket_type::req);
    req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000);
    req.connect(host.BoundRepEndpoint());

    ASSERT_EQ(SendPerc(req, "SET_CANARY_SHADOW_MODE", "b60", {{"enabled", true}, {"budget_ms", 60}}).value("type", ""), "CANARY_SHADOW_MODE_UPDATED");

    auto make_pl = [&](const std::string& pid, double eval_v) {
        return nlohmann::json{
            {"policy_id", "dp3_iso"}, {"policy_version", "v1_0"}, {"policy_sha256", kValidSha},
            {"proposal_id", pid}, {"session_id", "sess_iso_01"},
            {"action_space", "joint"}, {"active_joints", 6},
            {"samples", nlohmann::json::array({
                nlohmann::json::array({{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}}),
                nlohmann::json::array({{0.1, 0.0, 0.0, 0.0, 0.0, 0.0}})
            })},
            {"eval_chunk", nlohmann::json::array({{eval_v, 0.0, 0.0, 0.0, 0.0, 0.0}})}};
    };

    const auto t_start = std::chrono::steady_clock::now();
    ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "c1", make_pl("pol_slow", 0.05)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");
    // Active SCAN_EXTRACT_SEAM MUST finish far below 500 ms while pol_slow sleeps 650 ms!
    const auto r_act = SendPerc(req, "SCAN_EXTRACT_SEAM", "act1", {{"fixture_preset", "fillet_clean"}, {"session_id", "sess_iso_01"}});
    const double act_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    ASSERT_EQ(r_act.value("type", ""), "SEAM_PROPOSAL");
    EXPECT_LT(act_ms, 450.0);

    // Subsequent fast policy job finishes without waiting for the 650 ms wedged slow job!
    ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "c2", make_pl("pol_fast", 6.0)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");
    ASSERT_TRUE(host.DrainShadowCanary(2000u));
    const double fast_total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    EXPECT_LT(fast_total_ms, 500.0);

    // Throwing and hook-rejected policy jobs fail safely without affecting Active or daemon stability
    ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "c3", make_pl("pol_throw", 0.05)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");
    ASSERT_EQ(SendPerc(req, "SUBMIT_SHADOW_POLICY_CHUNK", "c4", make_pl("pol_reject", 0.05)).value("type", ""), "SHADOW_POLICY_CHUNK_ACCEPTED");
    ASSERT_TRUE(host.DrainShadowCanary(2000u));

    const auto st = host.ShadowStats();
    EXPECT_GE(st.timeout_count, 1ULL);
    EXPECT_GE(st.failure_count, 2ULL);
    EXPECT_GE(st.completed_count, 4ULL);

    req.close();
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);

    const auto rows = ReadD9Lines(cfg.data_dir);
    ASSERT_EQ(rows.size(), 5u);  // 1 Active seam + 4 shadow_canary policy rows
    uint64_t prev_ts = 0;
    bool saw_tmo = false, saw_exc = false, saw_rej = false, saw_ood_ok = false;
    for (const auto& r : rows) {
        const uint64_t ts = r.value("ts_ns", 0ULL);
        EXPECT_GT(ts, prev_ts);
        prev_ts = ts;
        EXPECT_EQ(r.value("session_id", ""), "sess_iso_01");
        if (r.value("role", "") == "shadow_canary") {
            const std::string cs = r.value("canary_status", "");
            if (cs == "TIMEOUT_BUDGET_EXCEEDED") { saw_tmo = true; EXPECT_TRUE(r.value("budget_exceeded", false)); EXPECT_DOUBLE_EQ(r.value("ood_energy_score", -1.0), 0.0); }
            if (cs == "EXCEPTION") saw_exc = true;
            if (cs == "HOOK_REJECTED") saw_rej = true;
            if (cs == "OK" && r.value("proposal_id", "") == "pol_fast") {
                saw_ood_ok = true;
                EXPECT_GT(r.value("ood_energy_score", 0.0), 5.0);
                EXPECT_TRUE(r.value("ood_triggered", false));
            }
        }
    }
    EXPECT_TRUE(saw_tmo);
    EXPECT_TRUE(saw_exc);
    EXPECT_TRUE(saw_rej);
    EXPECT_TRUE(saw_ood_ok);

    // 3. kMaxInFlight (4) saturation + stale-epoch isolation on ShadowCanaryRunner::SubmitPolicyChunk
    {
        ShadowCanaryRunner sat;
        ASSERT_TRUE(sat.SetMode(true, 15u));
        sat.SetTestHook([](const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(320));
            return true;
        });
        sat.Start(scratch / "d9_sat");
        for (int i = 0; i < 6; ++i) {
            auto j = MakeBaseJob("sat_pol_" + std::to_string(i));
            j.epoch = sat.CurrentEpoch();
            j.samples.push_back(MakeConstJointChunk(2u, 6u, 0.0));
            (void)sat.SubmitPolicyChunk(std::move(j));
            std::this_thread::sleep_for(std::chrono::milliseconds(22));
        }
        ASSERT_TRUE(sat.DrainIdle(1500u));
        EXPECT_GE(sat.Stats().timeout_count, 4ULL);
        EXPECT_GE(sat.Stats().dropped_count, 1ULL);
        sat.Stop(100u);
    }
    // 4. Verify IPC SHADOW_QUEUE_FULL backpressure when worker is busy within budget_ms and queue fills (>= 4)
    {
        ShadowCanaryRunner qfull;
        ASSERT_TRUE(qfull.SetMode(true, 200u));
        qfull.SetTestHook([](const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            return true;
        });
        qfull.Start(std::filesystem::path{});
        const std::string q_pl = nlohmann::json{
            {"policy_id", "dp3_q"}, {"policy_version", "v1"}, {"policy_sha256", kValidSha},
            {"proposal_id", "q_full_p"}, {"active_joints", 6},
            {"samples", nlohmann::json::array({nlohmann::json::array({{0, 0, 0, 0, 0, 0}})})}}.dump();
        bool saw_q_full = false;
        for (int k = 0; k < 10; ++k) {
            const auto rep = nlohmann::json::parse(HandleSubmitShadowPolicyChunkIpc(q_pl, "qf", 100, 1ULL, "", qfull));
            if (rep.value("type", "") == "ERROR" && rep["payload"].value("error_code", "") == "SHADOW_QUEUE_FULL") {
                saw_q_full = true;
                break;
            }
        }
        EXPECT_TRUE(saw_q_full);
        EXPECT_GE(qfull.Stats().dropped_count, 1ULL);
        qfull.Stop(0u);
    }
    {
        ShadowCanaryRunner stale;
        std::atomic<bool> entered{false};
        ASSERT_TRUE(stale.SetMode(true, 20u));
        stale.SetTestHook([&](const std::string&, const ModelCard&, std::array<double, 16>&, double&, double&, double&) {
            entered.store(true, std::memory_order_release);
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            return false;
        });
        const auto d9_stale = scratch / "d9_stale_pol";
        stale.Start(d9_stale);
        auto j = MakeBaseJob("stale_pol_1");
        j.epoch = stale.CurrentEpoch();
        j.samples.push_back(MakeConstJointChunk(2u, 6u, 0.0));
        ASSERT_TRUE(stale.SubmitPolicyChunk(std::move(j)));
        for (int w = 0; w < 200 && !entered.load(std::memory_order_acquire); ++w)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        ASSERT_TRUE(entered.load(std::memory_order_acquire));
        stale.BumpEpochAndDiscardPending();
        ASSERT_TRUE(stale.DrainIdle(1500u));
        const auto ss = stale.Stats();
        EXPECT_EQ(ss.timeout_count, 0ULL);
        EXPECT_EQ(ss.failure_count, 0ULL);
        EXPECT_EQ(ss.completed_count, 0ULL);
        EXPECT_TRUE(ReadD9Lines(d9_stale).empty());
        stale.Stop(100u);
    }
}
