#include "robotperception/policy/ModelRegistry.hpp"
#include "robotperception/policy/PerceptionDaemonHost.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
using namespace robotperception::contracts;
using namespace robotperception::policy;

nlohmann::json SendPercIpc(zmq::socket_t& req, const std::string& type, const std::string& cid,
                           nlohmann::json payload = nlohmann::json::object()) {
    const std::string raw = nlohmann::json{
        {"schema_version", kPerceptionIpcSchema}, {"type", type}, {"correlation_id", cid},
        {"ts_ms", 100}, {"payload", std::move(payload)}}.dump();
    req.send(zmq::buffer(raw), zmq::send_flags::none);
    zmq::message_t rep;
    if (!req.recv(rep, zmq::recv_flags::none)) return nlohmann::json::object();
    return nlohmann::json::parse(rep.to_string(), nullptr, false);
}
nlohmann::json MakeRegPayload(const ModelCard& c) {
    return {{"model_id", c.model_id}, {"model_version", c.model_version},
            {"params", {{"inlier_threshold_mm", c.params.inlier_threshold_mm}, {"min_dihedral_deg", c.params.min_dihedral_deg},
                        {"min_seam_length_mm", c.params.min_seam_length_mm}, {"min_plane_inliers", c.params.min_plane_inliers},
                        {"ransac_iterations", c.params.ransac_iterations}, {"rng_seed", c.params.rng_seed}}},
            {"manifest_sha256", c.manifest_sha256}, {"validation_report_sha256", c.validation_report_sha256},
            {"safety_regression_passed", c.safety_regression_passed}, {"holdout_rms_mm", c.holdout_rms_mm},
            {"holdout_intervention_rate", c.holdout_intervention_rate}};
}
}  // namespace

TEST(ModelRegistryRolloutTest, NistSha256StagedRegistryOrphanTmpBoundsTamperAndGates) {
    // FIPS 180-4 NIST vectors: 1-block & 2-block (56 bytes)
    EXPECT_EQ(ComputeSha256Hex(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    EXPECT_EQ(ComputeSha256Hex("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    EXPECT_EQ(ComputeSha256Hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
              "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");

    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("e6u2_reg_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(scratch);
    // Orphaned .tmp in slot 1: LoadOrInitDefault ignores it, PersistRevision skips to rev 2 (0 deletions)
    { std::ofstream o(scratch / "model_registry_rev_000001.json.tmp", std::ios::binary); o << "orphan"; }

    ModelRegistry reg(scratch);
    ASSERT_EQ(reg.LoadOrInitDefault(), RegistryStatus::OK);
    EXPECT_EQ(reg.ActiveModel().model_id, "ransac_fillet_v1");
    EXPECT_EQ(reg.ActiveModel().model_version, "0.1.0");
    EXPECT_EQ(reg.RollbackToPrevious(), RegistryStatus::NOT_FOUND);
    EXPECT_EQ(reg.PromoteCanary(), RegistryStatus::NOT_FOUND);

    // Physical bounds, missing report hash, unvalidated, ALREADY_EXISTS, hash mismatch
    ModelCard bad_b{}; bad_b.model_id = "m_bad"; bad_b.model_version = "0.2.0"; bad_b.params.inlier_threshold_mm = 0.01;
    bad_b.safety_regression_passed = true; bad_b.validation_report_sha256 = ComputeSha256Hex("r"); bad_b.manifest_sha256 = ComputeModelManifestSha256(bad_b);
    EXPECT_EQ(reg.RegisterCanary(bad_b), RegistryStatus::INVALID_ARGUMENT);
    bad_b.params.inlier_threshold_mm = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(reg.RegisterCanary(bad_b), RegistryStatus::INVALID_ARGUMENT);

    ModelCard cand{}; cand.model_id = "ransac_fillet_v2"; cand.model_version = "0.2.0";
    cand.params.inlier_threshold_mm = 1.25; cand.params.ransac_iterations = 640;
    cand.validation_report_sha256 = "NOT_A_VALID_SHA"; cand.safety_regression_passed = true;
    cand.manifest_sha256 = ComputeModelManifestSha256(cand); cand.holdout_rms_mm = 0.12; cand.holdout_intervention_rate = 0.15;
    EXPECT_EQ(reg.RegisterCanary(cand), RegistryStatus::UNVALIDATED_MODEL);
    cand.validation_report_sha256 = ComputeSha256Hex("val_report_v2"); cand.safety_regression_passed = false;
    EXPECT_EQ(reg.RegisterCanary(cand), RegistryStatus::UNVALIDATED_MODEL);
    cand.safety_regression_passed = true;
    cand.manifest_sha256[0] = (cand.manifest_sha256[0] == 'a') ? 'b' : 'a';
    EXPECT_EQ(reg.RegisterCanary(cand), RegistryStatus::HASH_MISMATCH);
    cand.manifest_sha256 = ComputeModelManifestSha256(cand);

    ModelCard dup = reg.ActiveModel();
    EXPECT_EQ(reg.RegisterCanary(dup), RegistryStatus::ALREADY_EXISTS);

    ASSERT_EQ(reg.RegisterCanary(cand), RegistryStatus::OK);
    EXPECT_EQ(reg.Revision(), 2ULL);  // Skipped orphaned rev 1 .tmp without deleting it
    EXPECT_TRUE(std::filesystem::exists(scratch / "model_registry_rev_000001.json.tmp"));
    EXPECT_TRUE(std::filesystem::exists(scratch / "model_registry_rev_000002.json"));
    EXPECT_EQ(reg.PromoteCanary(0.05, 0.20), RegistryStatus::UNVALIDATED_MODEL);  // RMS 0.12 > 0.05
    EXPECT_EQ(reg.PromoteCanary(0.50, 0.10), RegistryStatus::UNVALIDATED_MODEL);  // Interv 0.15 > 0.10
    ASSERT_EQ(reg.PromoteCanary(0.50, 0.20), RegistryStatus::OK);
    EXPECT_EQ(reg.ActiveModel().model_version, "0.2.0");
    EXPECT_EQ(reg.Revision(), 3ULL);

    ModelRegistry reloaded(scratch);
    ASSERT_EQ(reloaded.LoadOrInitDefault(), RegistryStatus::OK);
    EXPECT_EQ(reloaded.ActiveModel().manifest_sha256, cand.manifest_sha256);
    ASSERT_EQ(reloaded.RollbackToPrevious(), RegistryStatus::OK);
    EXPECT_EQ(reloaded.ActiveModel().model_version, "0.1.0");
    EXPECT_EQ(reloaded.Revision(), 4ULL);

    // Tamper checks on disk: (a) params tamper -> HASH_MISMATCH, (b) metadata tamper (holdout/safety) -> HASH_MISMATCH/UNVALIDATED_MODEL
    const auto td1 = scratch / "tamper_param", td2 = scratch / "tamper_meta";
    std::filesystem::create_directories(td1); std::filesystem::create_directories(td2);
    std::ifstream src(scratch / "model_registry_rev_000003.json", std::ios::binary);
    const auto base_doc = nlohmann::json::parse(src);
    auto d1 = base_doc; d1["active"]["params"]["inlier_threshold_mm"] = 2.5;
    { std::ofstream o(td1 / "model_registry_rev_000003.json", std::ios::binary); o << d1.dump(2); }
    EXPECT_EQ(ModelRegistry(td1).LoadOrInitDefault(), RegistryStatus::HASH_MISMATCH);
    auto d2 = base_doc; d2["active"]["holdout_rms_mm"] = 0.01;
    { std::ofstream o(td2 / "model_registry_rev_000003.json", std::ios::binary); o << d2.dump(2); }
    EXPECT_EQ(ModelRegistry(td2).LoadOrInitDefault(), RegistryStatus::HASH_MISMATCH);

    // Daemon startup fail-closed LOG_ERROR on tampered registry directory
    PerceptionDaemonConfig bad_cfg{}; bad_cfg.rep_endpoint = "tcp://127.0.0.1:0"; bad_cfg.registry_dir = td2;
    PerceptionDaemonHost bad_host(bad_cfg);
    EXPECT_EQ(bad_host.StartAsync(), PerceptionDaemonStatus::LOG_ERROR);
}

TEST(ModelRegistryRolloutTest, SubprocessAndInprocCanaryPromoteRollbackWithD9Audit) {
    const auto scratch = std::filesystem::path(ROBOTPERCEPTION_TEST_SCRATCH_DIR) /
                         ("e6u2_ipc_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ModelCard cand{}; cand.model_id = "ransac_fillet_v2"; cand.model_version = "0.2.1";
    cand.params.inlier_threshold_mm = 1.1; cand.params.ransac_iterations = 600;
    cand.validation_report_sha256 = ComputeSha256Hex("report_0_2_1");
    cand.manifest_sha256 = ComputeModelManifestSha256(cand);
    cand.safety_regression_passed = true; cand.holdout_rms_mm = 0.14; cand.holdout_intervention_rate = 0.04;

    auto run_flow = [&](const std::string& ep, const std::filesystem::path& data_dir) {
        zmq::context_t ctx(1); zmq::socket_t req(ctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 2000); req.connect(ep);
        const auto r0 = SendPercIpc(req, "GET_MODEL_REGISTRY", "m0");
        ASSERT_EQ(r0.value("type", ""), "MODEL_REGISTRY");
        const std::string base_sha = r0["payload"]["active"].value("manifest_sha256", "");
        EXPECT_EQ(SendPercIpc(req, "SCAN_EXTRACT_SEAM", "m-nocan", {{"use_canary", true}})["payload"].value("error_code", ""), "NOT_FOUND");
        ASSERT_EQ(SendPercIpc(req, "REGISTER_CANARY_MODEL", "m1", MakeRegPayload(cand)).value("type", ""), "CANARY_MODEL_REGISTERED");
        const auto sc_can = SendPercIpc(req, "SCAN_EXTRACT_SEAM", "m2", {{"workpiece_frame_id", "workpiece"}, {"use_canary", true}});
        ASSERT_EQ(sc_can.value("type", ""), "SEAM_PROPOSAL");
        EXPECT_EQ(sc_can["payload"]["seam_proposal"].value("review_status", ""), "proposal");
        EXPECT_EQ(sc_can["payload"]["seam_proposal"].value("model_sha256", ""), cand.manifest_sha256);
        EXPECT_EQ(sc_can["payload"]["seam_proposal"].value("rollout_lane", ""), "canary");
        ASSERT_EQ(SendPercIpc(req, "PROMOTE_CANARY_MODEL", "m3", {{"max_holdout_rms_mm", 0.5}, {"max_intervention_rate", 0.2}}).value("type", ""), "MODEL_PROMOTED");
        const auto sc_act = SendPercIpc(req, "SCAN_EXTRACT_SEAM", "m4", {{"workpiece_frame_id", "workpiece"}});
        ASSERT_EQ(sc_act.value("type", ""), "SEAM_PROPOSAL");
        EXPECT_EQ(sc_act["payload"]["seam_proposal"].value("model_version", ""), "0.2.1");
        ASSERT_EQ(SendPercIpc(req, "ROLLBACK_MODEL", "m5").value("type", ""), "MODEL_ROLLED_BACK");
        const auto sc_rb = SendPercIpc(req, "SCAN_EXTRACT_SEAM", "m6", {{"workpiece_frame_id", "workpiece"}});
        ASSERT_EQ(sc_rb.value("type", ""), "SEAM_PROPOSAL");
        EXPECT_EQ(sc_rb["payload"]["seam_proposal"].value("model_sha256", ""), base_sha);
        req.close();

        std::ifstream d9(data_dir / "ai_predictions.jsonl", std::ios::binary);
        std::vector<nlohmann::json> rows;
        for (std::string line; std::getline(d9, line);) if (!line.empty()) rows.push_back(nlohmann::json::parse(line));
        ASSERT_EQ(rows.size(), 3u);
        EXPECT_EQ(rows[0].value("rollout_lane", ""), "canary"); EXPECT_EQ(rows[0].value("model_sha256", ""), cand.manifest_sha256);
        EXPECT_EQ(rows[1].value("rollout_lane", ""), "active"); EXPECT_EQ(rows[1].value("model_version", ""), "0.2.1");
        EXPECT_EQ(rows[2].value("rollout_lane", ""), "active"); EXPECT_EQ(rows[2].value("model_sha256", ""), base_sha);
    };

    PerceptionDaemonConfig cfg{}; cfg.rep_endpoint = "tcp://127.0.0.1:0"; cfg.data_dir = scratch / "inproc_data";
    PerceptionDaemonHost host(cfg); ASSERT_EQ(host.StartAsync(), PerceptionDaemonStatus::OK);
    run_flow(host.BoundRepEndpoint(), cfg.data_dir);
    ASSERT_EQ(host.Stop(), PerceptionDaemonStatus::OK);
    EXPECT_TRUE(std::filesystem::exists(cfg.data_dir / "models" / "model_registry_rev_000003.json"));

#ifdef _WIN32
    const auto sp_dir = scratch / "subproc", sp_data = sp_dir / "data", sp_ready = sp_dir / "ready.json", sp_stop = sp_dir / "stop";
    std::filesystem::create_directories(sp_data);
    std::string cmd = "\"" + std::string(ROBOTPERCEPTION_DAEMON_EXE) + "\" --rep tcp://127.0.0.1:0 --data-dir \"" +
                      sp_data.string() + "\" --ready-file \"" + sp_ready.string() + "\" --stop-file \"" + sp_stop.string() + "\" --max-runtime-ms 15000";
    STARTUPINFOA si{}; si.cb = sizeof(si); PROCESS_INFORMATION pi{};
    ASSERT_TRUE(CreateProcessA(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi));
    struct SpGuard { PROCESS_INFORMATION p; std::filesystem::path sf; ~SpGuard() { { std::ofstream f(sf, std::ios::binary | std::ios::trunc); f << "1"; } if (WaitForSingleObject(p.hProcess, 4000) != WAIT_OBJECT_0) TerminateProcess(p.hProcess, 9); CloseHandle(p.hThread); CloseHandle(p.hProcess); } } spg{pi, sp_stop};
    std::string ep; std::error_code ec;
    for (int i = 0; i < 100 && ep.empty(); ++i) {
        if (std::filesystem::exists(sp_ready, ec)) { std::ifstream rf(sp_ready, std::ios::binary); const auto rj = nlohmann::json::parse(rf, nullptr, false); if (rj.is_object() && rj.contains("rep_endpoint")) ep = rj["rep_endpoint"].get<std::string>(); }
        if (ep.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_FALSE(ep.empty());
    run_flow(ep, sp_data);
    EXPECT_TRUE(std::filesystem::exists(sp_data / "models" / "model_registry_rev_000003.json"));
#endif
}

TEST(ModelRegistryRolloutTest, RejectsPipeCharacterInModelVersionForSha256Parity) {
    ModelCard bad{};
    bad.model_id = "ransac_fillet_v2";
    bad.model_version = "0.2|pipe";
    bad.validation_report_sha256 = ComputeSha256Hex("report_pipe");
    bad.manifest_sha256 = ComputeModelManifestSha256(bad);
    bad.safety_regression_passed = true;
    bad.holdout_rms_mm = 0.12;
    bad.holdout_intervention_rate = 0.02;
    EXPECT_FALSE(ValidateModelCardBounds(bad));
    ModelRegistry reg{};
    ASSERT_EQ(reg.LoadOrInitDefault(), RegistryStatus::OK);
    EXPECT_EQ(reg.RegisterCanary(bad), RegistryStatus::INVALID_ARGUMENT);
}
