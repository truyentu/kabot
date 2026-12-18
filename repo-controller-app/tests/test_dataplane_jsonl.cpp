#include "robotcontroller/dataplane/SessionEventLogger.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <robotcontracts/abi_rt_v1.h>
#include <robotcore/safety/SafetyShield.hpp>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace robotcontroller::dataplane;

std::atomic<uint64_t> g_fake_clock_ns{1000000000ULL};
std::atomic<uint64_t> g_sandbox_seq{1ULL};

uint64_t FakeClockNowNs() noexcept { return g_fake_clock_ns.fetch_add(1000000ULL); }

std::filesystem::path MakeUniqueSandboxDir(const std::string& tag) {
    const uint64_t id = g_sandbox_seq.fetch_add(1ULL);
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           (tag + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" + std::to_string(id));
}

TEST(DataPlaneJsonlTest, SessionLifecycleAndRoundTripJsonl) {
    g_fake_clock_ns.store(5000000000ULL);
    const auto root = MakeUniqueSandboxDir("roundtrip");
    SessionEventLogger logger(root, FakeClockNowNs);

    const SessionConfig cfg{"session_001", "generic_6axis", "welding_torch",
                            "welder_01", "job_alpha", 1700000000000000000LL, false};
    ASSERT_EQ(logger.OpenSession(cfg), LogStatus::OK);
    EXPECT_TRUE(logger.IsOpen());
    EXPECT_EQ(logger.OpenSession(cfg), LogStatus::ALREADY_OPEN);

    ASSERT_EQ(logger.LogOperatorEvent({0, "operator_intervention", "welder_01", "job_alpha",
                                       "jog_override", "seam_misaligned", "corr-op-1", 2, 0.05}),
              LogStatus::OK);
    ASSERT_EQ(logger.LogOperatorEvent({0, "waypoint_recorded", "welder_01", "job_alpha",
                                       "record_wp", "", "corr-op-2", -1, 0.0}),
              LogStatus::OK);
    ASSERT_EQ(logger.LogUiEvent({0, "ipc_request", "JOG_JOINT", "corr-ui-1", "ACCEPT",
                                 "j2 +0.05 rad \xFF\xFE"}),
              LogStatus::OK);
    ASSERT_EQ(logger.LogSafetyEvent({0, "CRITICAL",
                                     robotcore::safety::ToString(robotcore::safety::ViolationCode::E_STOP),
                                     "HOLD", "Release physical E-stop \xFF", "corr-safe-1",
                                     RT_V_ESTOP, -1, 0.0, 0.0}),
              LogStatus::OK);

    const auto session_dir = logger.SessionDir();
    SessionSummary summary{};
    ASSERT_EQ(logger.CloseSession(&summary), LogStatus::OK);
    EXPECT_FALSE(logger.IsOpen());
    EXPECT_EQ(summary.operator_events, 2u);
    EXPECT_EQ(summary.interventions, 1u);
    EXPECT_EQ(summary.ui_events, 1u);
    EXPECT_EQ(summary.safety_events, 1u);
    EXPECT_GT(summary.ended_ts_ns, summary.started_ts_ns);

    // Re-opening a previously used session_id must fail closed (prevent overwrite).
    EXPECT_EQ(logger.OpenSession(cfg), LogStatus::INVALID_ARGUMENT);

    const auto meta = nlohmann::json::parse(std::ifstream(session_dir / "meta.json"));
    EXPECT_EQ(meta.at("schema_version").get<std::string>(), "session/1.0");
    EXPECT_EQ(meta.at("session_id").get<std::string>(), "session_001");
    EXPECT_EQ(meta.at("wall_clock_offset_ns").get<int64_t>(), 1700000000000000000LL);
    EXPECT_EQ(meta.at("intervention_count").get<std::size_t>(), 1u);

    const auto sum_json = nlohmann::json::parse(std::ifstream(session_dir / "summary.json"));
    EXPECT_EQ(sum_json.at("schema_version").get<std::string>(), "summary/1.0");
    EXPECT_EQ(sum_json.at("totals").at("safety_events").get<std::size_t>(), 1u);

    std::vector<OperatorEvent> parsed_ops;
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(
                  session_dir / "operator_events.jsonl", parsed_ops), LogStatus::OK);
    ASSERT_EQ(parsed_ops.size(), 2u);
    EXPECT_EQ(parsed_ops[0].joint_idx, 2);
    EXPECT_NEAR(parsed_ops[0].delta_rad, 0.05, 1e-12);
    EXPECT_LE(parsed_ops[0].ts_ns, parsed_ops[1].ts_ns);

    std::vector<UiEvent> parsed_ui;
    ASSERT_EQ(SessionEventLogger::ReadUiEventsJsonl(session_dir / "ui_events.jsonl", parsed_ui),
              LogStatus::OK);
    ASSERT_EQ(parsed_ui.size(), 1u);
    EXPECT_EQ(parsed_ui[0].type, "JOG_JOINT");
    EXPECT_EQ(parsed_ui[0].correlation_id, "corr-ui-1");
    EXPECT_EQ(parsed_ui[0].outcome, "ACCEPT");

    std::vector<SafetyEventRecord> session_safety, critical_safety;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(
                  session_dir / "safety_events.jsonl", session_safety), LogStatus::OK);
    ASSERT_EQ(session_safety.size(), 1u);
    EXPECT_EQ(session_safety[0].violation_code, RT_V_ESTOP);

    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(
                  logger.CriticalSafetyLogPath(), critical_safety), LogStatus::OK);
    ASSERT_EQ(critical_safety.size(), 1u);
    EXPECT_EQ(critical_safety[0].correlation_id, "corr-safe-1");
}

TEST(DataPlaneJsonlTest, RejectsNonMonotonicNonFinitePathTraversalAndBadTypedJson) {
    g_fake_clock_ns.store(2000000000ULL);
    const auto root = MakeUniqueSandboxDir("monotonic");
    SessionEventLogger logger(root, FakeClockNowNs);

    EXPECT_EQ(logger.OpenSession({"../escape", "", "", "", "", 0, true}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.OpenSession({"", "", "", "", "", 0, true}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.OpenSession({"bad/slash", "", "", "", "", 0, true}), LogStatus::INVALID_ARGUMENT);
    ASSERT_EQ(logger.OpenSession({"session_mono", "generic_6axis", "", "", "", 0, true}), LogStatus::OK);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_EQ(logger.LogOperatorEvent({0, "bad_nan", "", "", "", "", "", 0, nan}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.LogSafetyEvent({0, "ERROR", "JOINT_POS_LIMIT", "REJECT", "", "", 1, 0, inf, 0.0}),
              LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.LogSafetyEvent({0, "ERROR", "JOINT_POS_LIMIT", "REJECT", "", "", 1, 0, 0.0, -inf}),
              LogStatus::INVALID_ARGUMENT);

    ASSERT_EQ(logger.LogOperatorEvent({3000000000ULL, "step_1", "", "", "", "", "", -1, 0.0}), LogStatus::OK);
    EXPECT_EQ(logger.LogOperatorEvent({2999999999ULL, "step_back", "", "", "", "", "", -1, 0.0}),
              LogStatus::NON_MONOTONIC_TIMESTAMP);
    EXPECT_EQ(logger.LogSafetyEvent({2500000000ULL, "ERROR", "JOINT_POS_LIMIT", "REJECT", "", "", 0, -1, 0, 0}),
              LogStatus::NON_MONOTONIC_TIMESTAMP);

    EXPECT_EQ(logger.CloseSession(), LogStatus::NON_MONOTONIC_TIMESTAMP);
    EXPECT_TRUE(logger.IsOpen());
    g_fake_clock_ns.store(3100000000ULL);
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);

    // Wrong-type / overflow JSON lines must return PARSE_ERROR without throwing exceptions.
    const char* bad_lines[] = {
        "{not valid json",
        R"({"ts_ns":1,"severity":"ERROR","violation":"V","action":"HOLD","limit_val":null})",
        R"({"ts_ns":1,"severity":"ERROR","violation":"V","action":"HOLD","violation_code":"bad"})",
        R"({"ts_ns":1,"severity":"ERROR","violation":"V","action":"HOLD","violation_code":70000})",
        R"({"ts_ns":1,"severity":"ERROR","violation":"V","action":"HOLD","joint_idx":"x"})"};
    for (int i = 0; i < 5; ++i) {
        const auto p = root / ("bad_" + std::to_string(i) + ".jsonl");
        { std::ofstream f(p); f << bad_lines[i] << '\n'; }
        std::vector<SafetyEventRecord> out;
        EXPECT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(p, out), LogStatus::PARSE_ERROR);
    }
}

TEST(DataPlaneJsonlTest, SafetyEventsWithoutSessionAndIoFailuresFailClosed) {
    const auto root = MakeUniqueSandboxDir("nosession");
    SessionEventLogger logger(root, FakeClockNowNs);
    EXPECT_EQ(logger.LogOperatorEvent({0, "orphan", "", "", "", "", "", -1, 0.0}), LogStatus::NOT_OPEN);

    const SafetyEventRecord pre_safe{0, "CRITICAL", "E_STOP", "REJECT", "", "", RT_V_ESTOP, -1, 0, 0};
    ASSERT_EQ(logger.LogSafetyEvent(pre_safe), LogStatus::OK);

    const auto blocked_file = root / "not_a_directory.bin";
    { std::ofstream f(blocked_file); f << "block"; }
    SessionEventLogger bad_logger(blocked_file, FakeClockNowNs);
    RetentionReport rep{};
    EXPECT_EQ(bad_logger.OpenSession({"s1", "", "", "", "", 0, true}), LogStatus::IO_ERROR);
    EXPECT_EQ(bad_logger.LogSafetyEvent(pre_safe), LogStatus::IO_ERROR);
    EXPECT_EQ(bad_logger.ApplyRetention({1u, 1ULL}, 100ULL, rep), LogStatus::IO_ERROR);
}

TEST(DataPlaneJsonlTest, RetentionIdempotentNoOverwriteAndPreservesSafetyEvents) {
    const auto root = MakeUniqueSandboxDir("retention");
    SessionEventLogger logger(root, FakeClockNowNs);

    for (int i = 1; i <= 3; ++i) {
        g_fake_clock_ns.store(static_cast<uint64_t>(i) * 100000000000ULL);
        ASSERT_EQ(logger.OpenSession({"sess_0" + std::to_string(i), "generic_6axis", "", "", "", 0, true}),
                  LogStatus::OK);
        ASSERT_EQ(logger.LogOperatorEvent({0, "operator_intervention", "", "", "jog", "", "", -1, 0.0}),
                  LogStatus::OK);
        ASSERT_EQ(logger.LogUiEvent({0, "ui_click", "GET_STATUS", "", "", ""}), LogStatus::OK);
        ASSERT_EQ(logger.LogSafetyEvent({0, "WARNING", "JOINT_VEL_LIMIT", "CLAMP", "", "", RT_V_VELOCITY, 0, 0, 0}),
                  LogStatus::OK);
        ASSERT_EQ(logger.CloseSession(), LogStatus::OK);
    }

    RetentionReport r1{}, r2{};
    ASSERT_EQ(logger.ApplyRetention({1u, 150000000000ULL}, 350000000000ULL, r1), LogStatus::OK);
    EXPECT_EQ(r1.archived_files, 4u);
    EXPECT_GE(r1.preserved_safety_files, 4u);

    // Second run must be idempotent (0 newly archived files) and disallow archived session_id reuse.
    ASSERT_EQ(logger.ApplyRetention({1u, 150000000000ULL}, 350000000000ULL, r2), LogStatus::OK);
    EXPECT_EQ(r2.archived_files, 0u);
    EXPECT_EQ(logger.OpenSession({"sess_01", "generic_6axis", "", "", "", 0, true}),
              LogStatus::INVALID_ARGUMENT);

    // Verify retention_manifest.jsonl has 4 valid records with safety_logs_untouched=true.
    std::ifstream mf(root / "cold_archive" / "retention_manifest.jsonl");
    ASSERT_TRUE(mf.is_open());
    std::size_t mf_lines = 0;
    for (std::string ln; std::getline(mf, ln);) {
        if (ln.empty()) continue;
        const auto mj = nlohmann::json::parse(ln);
        EXPECT_TRUE(mj.at("safety_logs_untouched").get<bool>());
        ++mf_lines;
    }
    EXPECT_EQ(mf_lines, 4u);

    for (int i = 1; i <= 3; ++i) {
        const auto sdir = root / "sessions" / ("sess_0" + std::to_string(i));
        EXPECT_TRUE(std::filesystem::exists(sdir / "safety_events.jsonl"));
        std::vector<SafetyEventRecord> s_recs;
        ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(sdir / "safety_events.jsonl", s_recs), LogStatus::OK);
        EXPECT_EQ(s_recs.size(), 1u);
    }

    // Pre-existing file at cold_archive destination must refuse overwrite (IO_ERROR).
    std::filesystem::create_directories(root / "cold_archive" / "sess_03");
    { std::ofstream pre(root / "cold_archive" / "sess_03" / "operator_events.jsonl"); pre << "keep\n"; }
    EXPECT_EQ(logger.ApplyRetention({0u, 1ULL}, 900000000000ULL, r2), LogStatus::IO_ERROR);

    // Tampered meta.json with path traversal session_id must fail closed with PARSE_ERROR.
    {
        std::ofstream tf(root / "sessions" / "sess_03" / "meta.json", std::ios::trunc);
        tf << R"({"status":"closed","session_id":"../escape","started_ts_ns":1})";
    }
    EXPECT_EQ(logger.ApplyRetention({0u, 1ULL}, 900000000000ULL, r2), LogStatus::PARSE_ERROR);
}

}  // namespace
