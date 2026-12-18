#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;

std::atomic<uint64_t> g_fake_cap{1000000000ULL};
std::atomic<uint64_t> g_fake_avail{500000000ULL};
std::atomic<bool> g_fake_valid{true};

DiskSpaceSample FakeDiskProbe(const std::filesystem::path&) noexcept {
    return {g_fake_cap.load(std::memory_order_acquire),
            g_fake_avail.load(std::memory_order_acquire),
            g_fake_valid.load(std::memory_order_acquire)};
}

std::atomic<uint64_t> g_clock_ns{1000000000ULL};
uint64_t FakeClock() noexcept { return g_clock_ns.load(std::memory_order_acquire); }

JointStateRecord MakeJointRec(uint64_t ts, uint32_t seq, double q0) {
    JointStateRecord r{};
    r.ts_ns = ts; r.seq = seq;
    r.q_rad = {q0, -0.2, 0.3, -0.0, 0.5, 0.1};
    r.qd_rad_s = {0.1, -0.0, -0.05, 0.0, 0.02, 0.0};
    r.cmd_q_rad = {q0 + 0.001, -0.2, 0.3, 0.0, 0.5, 0.1};
    r.safety_verdict = 0; r.violation_code = 0;
    return r;
}

uint64_t AbsDiffU64(uint64_t a, uint64_t b) noexcept { return (a >= b) ? (a - b) : (b - a); }
}  // namespace

TEST(DataPlaneD1DiskGuardTest, D1RoundtripMonotonicAndTimeSyncAcrossD1D3D7UnderOneMs) {
    const auto root = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                      ("e6u1_d1_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    g_clock_ns.store(5000000000ULL);
    g_fake_cap.store(1000000000ULL); g_fake_avail.store(500000000ULL); g_fake_valid.store(true);

    // DefaultDiskSpaceProbe: existing dir, nested nonexistent multi-level path, and empty path
    const auto sp_nested = DefaultDiskSpaceProbe(root / "nested_a" / "nested_b" / "sess_new");
    EXPECT_TRUE(sp_nested.valid);
    EXPECT_GT(sp_nested.capacity_bytes, 0ULL);
    EXPECT_LE(sp_nested.available_bytes, sp_nested.capacity_bytes);
    EXPECT_FALSE(DefaultDiskSpaceProbe({}).valid);

    SessionEventLogger sess(root, FakeClock);
    ASSERT_EQ(sess.OpenSession({"sess_d1_sync", "ma2010", "welding_torch", "welder_01", "job_d1", 0, false}), LogStatus::OK);
    EXPECT_TRUE(DefaultDiskSpaceProbe(sess.SessionDir()).valid);

    DiskGuardConfig cfg{80.0, 90.0, 1u, 1u};
    JointStateLogger d1(sess.SessionDir(), cfg, FakeDiskProbe);
    WeldProcessLogger d3(sess.SessionDir());

    for (uint32_t i = 0; i < 20; ++i) {
        const uint64_t ts = 5000000000ULL + static_cast<uint64_t>(i) * 1000000ULL;
        g_clock_ns.store(ts);
        ASSERT_EQ(d1.AppendSample(MakeJointRec(ts, i + 1u, 0.01 * i)), LogStatus::OK);
        if (i % 10u == 0u) {
            WeldProcessRecord w{}; w.ts_ns = ts + 250000ULL; w.seq = i + 1u; w.arc_on = true;
            ASSERT_EQ(d3.AppendRecord(w), LogStatus::OK);
            ASSERT_EQ(sess.LogOperatorEvent({ts + 400000ULL, "operator_intervention", "welder_01", "job_d1", "override", "sync_test", "cid", -1, 0.0}), LogStatus::OK);
        }
    }
    EXPECT_EQ(d1.AppendSample(MakeJointRec(5000000000ULL, 99u, 0.1)), LogStatus::NON_MONOTONIC_TIMESTAMP);
    EXPECT_EQ(d1.AppendSample(MakeJointRec(5030000000ULL, 100u, std::numeric_limits<double>::quiet_NaN())), LogStatus::INVALID_ARGUMENT);
    auto bad_verdict = MakeJointRec(5030000000ULL, 101u, 0.1); bad_verdict.safety_verdict = 9;
    EXPECT_EQ(d1.AppendSample(bad_verdict), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(d1.AppendSample(MakeJointRec(0ULL, 102u, 0.1)), LogStatus::INVALID_ARGUMENT);

    ASSERT_EQ(d1.WriteHealthReport("sess_d1_sync"), LogStatus::OK);
    EXPECT_EQ(d1.WriteHealthReport("sess_d1_sync"), LogStatus::IO_ERROR);
    d1.Close();

    std::vector<JointStateRecord> read_d1;
    ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(d1.JsonlPath(), read_d1), LogStatus::OK);
    ASSERT_EQ(read_d1.size(), 20u);
    EXPECT_EQ(read_d1.front().seq, 1u);
    EXPECT_FALSE(std::signbit(read_d1.front().q_rad[3]));
    EXPECT_NEAR(read_d1.back().q_rad[0], 0.19, 1e-12);

    std::vector<WeldProcessRecord> read_d3;
    std::vector<OperatorEvent> read_d7;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(d3.JsonlPath(), read_d3), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadOperatorEventsJsonl(sess.SessionDir() / "operator_events.jsonl", read_d7), LogStatus::OK);
    ASSERT_EQ(read_d3.size(), 2u);
    ASSERT_EQ(read_d7.size(), 2u);
    EXPECT_LT(AbsDiffU64(read_d3[0].ts_ns, read_d1[0].ts_ns), 1000000ULL);
    EXPECT_LT(AbsDiffU64(read_d7[0].ts_ns, read_d1[0].ts_ns), 1000000ULL);
    EXPECT_LT(AbsDiffU64(read_d7[0].ts_ns, read_d3[0].ts_ns), 1000000ULL);

    std::ifstream hin(d1.HealthReportPath(), std::ios::binary);
    const auto hj = nlohmann::json::parse(hin);
    EXPECT_EQ(hj.value("schema_version", ""), "dataplane-health/0.1");
    EXPECT_EQ(hj.value("d1_records_written", 0ULL), 20ULL);
    EXPECT_EQ(hj.value("dropped_d1_records", 99ULL), 0ULL);
    EXPECT_EQ(hj.value("disk_alert", ""), "OK");
    EXPECT_TRUE(hj.value("safety_logging_protected", false));
    EXPECT_EQ(hj["missing_streams"], nlohmann::json::array({"force_d2", "camera_d4", "imu_d5", "audio_d6"}));

    g_clock_ns.store(5050000000ULL);
    ASSERT_EQ(sess.CloseSession(), LogStatus::OK);
}

TEST(DataPlaneD1DiskGuardTest, DiskThresholdsFailClosedProbeRetentionAndParserNegatives) {
    const auto root = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                      ("e6u1_disk_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    g_clock_ns.store(1000000000ULL);
    g_fake_cap.store(1000ULL); g_fake_valid.store(true);

    SessionEventLogger sess(root, FakeClock);
    ASSERT_EQ(sess.OpenSession({"sess_disk_01", "ma2010", "welding_torch", "welder_01", "job_disk", 0, false}), LogStatus::OK);

    DiskGuardConfig cfg{80.0, 90.0, 2u, 1u};
    JointStateLogger d1(sess.SessionDir(), cfg, FakeDiskProbe);
    WeldProcessLogger d3(sess.SessionDir());

    // Exact 80.0% (avail=200/1000) -> strict '>' means NOT warning yet; stride=2 writes 1 & decimates 1
    g_fake_avail.store(200ULL);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1001000000ULL, 1u, 0.1)), LogStatus::OK);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1002000000ULL, 2u, 0.2)), LogStatus::OK);
    auto h = d1.Health();
    EXPECT_FALSE(h.disk_warning_active);
    EXPECT_EQ(h.disk_alert, "OK");
    EXPECT_EQ(h.d1_records_written, 1ULL);
    EXPECT_EQ(h.d1_records_decimated, 1ULL);

    // 81% (> 80%) -> DISK_WARNING emitted, still writes D1 (exact 90% also not shedding yet)
    g_fake_avail.store(190ULL);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1003000000ULL, 3u, 0.3)), LogStatus::OK);
    h = d1.Health();
    EXPECT_TRUE(h.disk_warning_active);
    EXPECT_EQ(h.disk_alert, "DISK_WARNING");
    EXPECT_EQ(d1.Monitor().AlertCode(), "DISK_WARNING");
    EXPECT_FALSE(h.d1_shedding_active);
    EXPECT_EQ(h.d1_records_written, 2ULL);

    // 91% (> 90%) -> shed D1 (stride=2: sample 4 decimated, sample 5 dropped), NEVER drop D10
    g_fake_avail.store(90ULL);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1004000000ULL, 4u, 0.4)), LogStatus::OK);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1005000000ULL, 5u, 0.5)), LogStatus::OK);
    h = d1.Health();
    EXPECT_TRUE(h.disk_warning_active);
    EXPECT_TRUE(h.d1_shedding_active);
    EXPECT_EQ(h.dropped_d1_records, 1ULL);

    // Transition 91% -> probe invalid (or impossible avail > cap): MUST fail-closed (keep shedding D1!)
    g_fake_valid.store(false);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1006000000ULL, 6u, 0.6)), LogStatus::OK);
    ASSERT_EQ(d1.AppendSample(MakeJointRec(1007000000ULL, 7u, 0.7)), LogStatus::OK);
    h = d1.Health();
    EXPECT_FALSE(h.disk_probe_valid);
    EXPECT_TRUE(h.disk_warning_active);
    EXPECT_TRUE(h.d1_shedding_active);
    EXPECT_EQ(h.disk_alert, "DISK_WARNING");
    EXPECT_EQ(h.dropped_d1_records, 2ULL);

    g_fake_valid.store(true); g_fake_avail.store(2000ULL);  // Impossible avail > capacity -> fail-closed
    const auto h_imp = d1.RefreshDiskHealth();
    EXPECT_FALSE(h_imp.disk_probe_valid);
    EXPECT_TRUE(h_imp.d1_shedding_active);

    ASSERT_EQ(d1.WriteHealthReport("sess_disk_01"), LogStatus::OK);
    std::ifstream hin(d1.HealthReportPath(), std::ios::binary);
    const auto hj = nlohmann::json::parse(hin);
    EXPECT_EQ(hj.value("disk_alert", ""), "DISK_WARNING");
    EXPECT_TRUE(hj.value("d1_shedding_active", false));
    EXPECT_EQ(hj.value("dropped_d1_records", 0ULL), 2ULL);

    g_clock_ns.store(1008000000ULL);
    ASSERT_EQ(sess.LogSafetyEvent({0, "CRITICAL", "E_STOP", "HOLD", "verify", "cid-estop", 101u, -1, 0.0, 1.0}), LogStatus::OK);
    WeldProcessRecord wr{}; wr.ts_ns = 1008000000ULL; wr.seq = 1u;
    ASSERT_EQ(d3.AppendRecord(wr), LogStatus::OK);
    d1.Close();
    d3.Close();

    std::vector<JointStateRecord> pre_ret_d1;
    ASSERT_EQ(JointStateLogger::ReadRecordsJsonl(d1.JsonlPath(), pre_ret_d1), LogStatus::OK);
    EXPECT_EQ(pre_ret_d1.size(), 2u);  // Shed samples never written

    g_clock_ns.store(1009000000ULL);
    ASSERT_EQ(sess.CloseSession(), LogStatus::OK);
    RetentionPolicy pol{0u, 1ULL};
    RetentionReport rep{};
    ASSERT_EQ(sess.ApplyRetention(pol, 2000000000ULL, rep), LogStatus::OK);
    EXPECT_EQ(rep.archived_files, 4u);
    EXPECT_GE(rep.preserved_safety_files, 2u);
    EXPECT_TRUE(std::filesystem::exists(root / "cold_archive" / "sess_disk_01" / "joint_states.jsonl"));
    EXPECT_TRUE(std::filesystem::exists(root / "cold_archive" / "sess_disk_01" / "weld_process.jsonl"));
    std::vector<SafetyEventRecord> sess_safe, crit;
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(root / "sessions" / "sess_disk_01" / "safety_events.jsonl", sess_safe), LogStatus::OK);
    ASSERT_EQ(SessionEventLogger::ReadSafetyEventsJsonl(sess.CriticalSafetyLogPath(), crit), LogStatus::OK);
    ASSERT_EQ(sess_safe.size(), 1u);
    ASSERT_EQ(crit.size(), 1u);

    // Negative config, staging .tmp collision, oversized & malformed D1 parser checks (out preserved)
    JointStateLogger bad_logger(root / "bad_cfg", {90.0, 80.0, 1u, 1u}, FakeDiskProbe);
    EXPECT_EQ(bad_logger.AppendSample(MakeJointRec(1000ULL, 1u, 0.0)), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(bad_logger.WriteHealthReport("bad"), LogStatus::INVALID_ARGUMENT);

    std::filesystem::create_directories(root / "tmp_col");
    { std::ofstream t(root / "tmp_col" / "dataplane_health.json.tmp", std::ios::binary); t << "hold"; }
    JointStateLogger col_log(root / "tmp_col", {80.0, 90.0, 1u, 1u}, FakeDiskProbe);
    EXPECT_EQ(col_log.WriteHealthReport("col"), LogStatus::IO_ERROR);
    EXPECT_TRUE(std::filesystem::exists(root / "tmp_col" / "dataplane_health.json.tmp"));

    std::vector<JointStateRecord> out_keep{MakeJointRec(777ULL, 7u, 0.5)};
    const std::vector<std::string> bad_lines = {
        "{\"schema_version\":\"joint-state-d1/9.9\",\"ts_ns\":1,\"seq\":1,\"num_joints\":6,\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n",
        "{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":1.5,\"seq\":1,\"num_joints\":6,\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n",
        "{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":1,\"seq\":9999999999,\"num_joints\":6,\"q\":[0,0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n",
        "{\"schema_version\":\"joint-state-d1/0.1\",\"ts_ns\":1,\"seq\":1,\"num_joints\":6,\"q\":[0,0,0,0,0],\"qd\":[0,0,0,0,0,0],\"cmd_q\":[0,0,0,0,0,0],\"safety_verdict\":0,\"violation_code\":0}\n",
        std::string(20000u, 'x') + "\n"};
    for (std::size_t k = 0; k < bad_lines.size(); ++k) {
        const auto p = root / ("bad_" + std::to_string(k) + ".jsonl");
        { std::ofstream o(p, std::ios::binary); o << bad_lines[k]; }
        EXPECT_EQ(JointStateLogger::ReadRecordsJsonl(p, out_keep), LogStatus::PARSE_ERROR);
        ASSERT_EQ(out_keep.size(), 1u);
        EXPECT_EQ(out_keep[0].seq, 7u);
    }
}
