#include "robotcontroller/dataplane/ForceTorqueLogger.hpp"
#include "robotcontroller/dataplane/JointStateLogger.hpp"
#include "robotcontroller/dataplane/SessionEventLogger.hpp"
#include "robotcontroller/exec/VlaServoStreamEngine.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/jobs/MotionSimRunner.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace {
namespace fs = std::filesystem;
using namespace robotcontroller::dataplane;
using namespace robotcontroller::exec;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;

std::string FixturePath(const char* name) {
    return (fs::path(ROBOTCONTROLLER_FIXTURE_DIR) / name).string();
}

fs::path MakeScratch(const std::string& tag) {
    static std::atomic<uint64_t> seq{0ULL};
    const auto ts = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    const fs::path p = fs::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                       ("v6_u6c_" + tag + "_" + std::to_string(ts) + "_" + std::to_string(++seq));
    fs::create_directories(p);
    return p;
}

DiskSpaceSample HealthyDiskProbe(const fs::path&) noexcept {
    return {100ULL * 1024ULL * 1024ULL * 1024ULL, 80ULL * 1024ULL * 1024ULL * 1024ULL, true};
}

DiskSpaceSample Full95PctDiskProbe(const fs::path&) noexcept {
    return {100ULL * 1024ULL * 1024ULL * 1024ULL, 5ULL * 1024ULL * 1024ULL * 1024ULL, true};
}

DiskSpaceSample InvalidDiskProbe(const fs::path&) noexcept {
    return {0ULL, 0ULL, false};
}

std::atomic<int> g_dyn_disk_phase{0};
DiskSpaceSample DynamicPhaseDiskProbe(const fs::path&) noexcept {
    if (g_dyn_disk_phase.load(std::memory_order_acquire) == 1) {
        return {100ULL * 1024ULL * 1024ULL * 1024ULL, 5ULL * 1024ULL * 1024ULL * 1024ULL, true};
    }
    return {100ULL * 1024ULL * 1024ULL * 1024ULL, 80ULL * 1024ULL * 1024ULL * 1024ULL, true};
}

VlaChunkPacketV1 MakeChunk(uint64_t epoch, uint64_t chunk_id, uint64_t obs_ns, uint8_t nj,
                           const std::array<double, 11>& q_base, double step_j0, uint8_t auth_pct,
                           bool with_wrench, float fz_des_n = 0.0f) noexcept {
    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(pkt)), 0u};
    pkt.meta.session_epoch = epoch;
    pkt.meta.chunk_id = chunk_id;
    pkt.meta.t_obs_ns = obs_ns;
    pkt.meta.t_publish_ns = obs_ns;
    pkt.meta.lease_expiry_ns = obs_ns + 350000000ULL;
    pkt.meta.action_dt_ns = 20000000u;
    pkt.meta.horizon = 20u;
    pkt.meta.execute_horizon_s = 12u;
    pkt.meta.est_delay_d = 1u;
    pkt.meta.active_joints = nj;
    pkt.meta.coord_mode = with_wrench ? VLA_COORD_HYBRID_COMPLIANCE : VLA_COORD_JOINT_POS;
    pkt.meta.authority_pct = auth_pct;
    for (uint16_t k = 0; k < 20u; ++k) {
        for (int j = 0; j < static_cast<int>(nj); ++j) {
            pkt.wp[k].q[j] = q_base[static_cast<std::size_t>(j)] +
                             ((j == 0) ? (step_j0 * static_cast<double>(k + 1u)) : 0.0);
        }
        if (with_wrench) {
            pkt.wp[k].flags = VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN;
            pkt.wp[k].wrench_d_n_nm[2] = fz_des_n;
            pkt.wp[k].force_axis_mask = 0x04u;
            pkt.wp[k].wrench_frame = VLA_FRAME_BASE;
        }
    }
    pkt.meta.crc32 = simulator::ComputeVlaChunkCrc32c(pkt);
    return pkt;
}

nlohmann::json SendReq(zmq::socket_t& req, const std::string& type,
                       const nlohmann::json& payload = nlohmann::json::object(),
                       const std::string& cid = "c1") {
    const std::string raw = nlohmann::json{
        {"schema_version", "ipc/1.1"}, {"type", type}, {"correlation_id", cid},
        {"ts_ms", 100}, {"payload", payload}}.dump();
    EXPECT_TRUE(req.send(zmq::buffer(raw), zmq::send_flags::none).has_value());
    zmq::message_t rep;
    const auto r = req.recv(rep, zmq::recv_flags::none);
    EXPECT_TRUE(r.has_value());
    if (!r.has_value()) return {};
    return nlohmann::json::parse(std::string(static_cast<const char*>(rep.data()), rep.size()), nullptr, false);
}

bool RecvObs(zmq::socket_t& sub, uint64_t expected_epoch, nlohmann::json& out_obs) {
    const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
    bool got = false;
    while (std::chrono::steady_clock::now() < dl) {
        zmq::message_t m;
        if (sub.recv(m, zmq::recv_flags::dontwait).has_value()) {
            auto j = nlohmann::json::parse(std::string(static_cast<const char*>(m.data()), m.size()), nullptr, false);
            if (!j.is_discarded() && j.value("type", "") == "VLA_OBSERVATION" &&
                j.value("session_epoch", 0ULL) == expected_epoch) {
                out_obs = std::move(j);
                got = true;
            }
        } else if (got) {
            return true;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    return got;
}

void HomeAndSetAuto(zmq::socket_t& req) {
    ASSERT_EQ(SendReq(req, "START_HOMING", nlohmann::json::object(), "hm")["type"], "HOMING_STATE");
    const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(4000);
    nlohmann::json st{};
    while (std::chrono::steady_clock::now() < dl) {
        st = SendReq(req, "GET_STATUS", nlohmann::json::object(), "hm-st");
        if (st["payload"].value("is_homed", false) && st["payload"].value("runner_state", "") == "IDLE") break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(st["payload"].value("is_homed", false)) << st.dump();
    ASSERT_EQ(SendReq(req, "SET_OPERATION_MODE", {{"mode", "AUTO"}}, "auto")["type"], "OPERATION_MODE_CHANGED");
}

}  // namespace

TEST(V6U6CD2FtLoggerAndCmdQ, ForceTorqueLogger_SchemaRoundtrip_StatusBitmasks_AndFailClosedEdges) {
    // Exhaustive bitmask parity across 0..31 + unknown high bits matching abi_vla_v1.h
    for (uint32_t sf = 0u; sf <= 32u; ++sf) {
        const bool expected_healthy = (sf == FT_STATUS_VALID) || (sf == (FT_STATUS_VALID | FT_STATUS_TARE_ACTIVE));
        EXPECT_EQ(IsFtStatusFaultFlags(sf), !expected_healthy) << "sf=" << sf;
    }
    EXPECT_TRUE(IsFtStatusFaultFlags(0x100u));
    EXPECT_TRUE(IsFtStatusFaultFlags(std::numeric_limits<uint32_t>::max()));
    EXPECT_EQ(FormatFtStatusFlags(0u), "INVALID");
    EXPECT_EQ(FormatFtStatusFlags(32u), "INVALID");
    EXPECT_EQ(FormatFtStatusFlags(FT_STATUS_VALID), "VALID");
    EXPECT_EQ(FormatFtStatusFlags(FT_STATUS_VALID | FT_STATUS_TARE_ACTIVE), "VALID|TARE_ACTIVE");
    EXPECT_EQ(FormatFtStatusFlags(FT_STATUS_VALID | FT_STATUS_SATURATED | FT_STATUS_OVERLOAD), "VALID|SATURATED|OVERLOAD");
    EXPECT_EQ(FormatFtStatusFlags(FT_STATUS_FAULT), "FAULT");

    const fs::path sdir = MakeScratch("ft_logger") / "sess_d2";
    ForceTorqueLogger logger(sdir);
    // Lazy open: file must NOT exist before first valid AppendSample
    EXPECT_FALSE(fs::exists(logger.JsonlPath()));

    // Valid records via FromAbiFeedback and direct struct across frames & bitmasks (-0.0 normalized)
    FtWrenchFeedbackV1 fb{};
    fb.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(fb), 0u};
    fb.seq = 1u;
    fb.status_flags = FT_STATUS_VALID;
    fb.ts_ns = 1000000ULL;
    fb.wrench_tcp_comp_n_nm[0] = -0.0;
    fb.wrench_tcp_comp_n_nm[2] = 11.25;
    fb.wrench_sensor_n_nm[2] = 11.5;
    const auto r1 = ForceTorqueLogger::FromAbiFeedback(fb, 50000000000ULL, "tcp");
    ASSERT_EQ(logger.AppendSample(r1), LogStatus::OK);

    ForceTorqueRecord r2{};
    r2.ts_ns = 50001000000ULL;
    r2.seq = 2u;
    r2.status_flags = FT_STATUS_VALID | FT_STATUS_TARE_ACTIVE;
    r2.wrench_tcp_comp_n_nm = {0.5, -0.5, 12.0, 0.01, -0.02, 0.03};
    r2.wrench_sensor_n_nm = {0.5, -0.5, 12.0, 0.01, -0.02, 0.03};
    r2.frame = "workpiece";
    ASSERT_EQ(logger.AppendSample(r2), LogStatus::OK);

    ForceTorqueRecord r3 = r2;
    r3.ts_ns = 50002000000ULL;
    r3.seq = 3u;
    r3.status_flags = FT_STATUS_VALID | FT_STATUS_SATURATED | FT_STATUS_OVERLOAD;
    r3.frame = "base";
    ASSERT_EQ(logger.AppendSample(r3), LogStatus::OK);

    // Fail-closed invalid writes must NOT alter stats or write lines
    EXPECT_EQ(logger.AppendSample({0ULL, 4u, FT_STATUS_VALID, {}, {}, "tcp"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + 1ULL, 4u, FT_STATUS_VALID, {}, {}, "tcp"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({50001500000ULL, 4u, FT_STATUS_VALID, {}, {}, "tcp"}), LogStatus::NON_MONOTONIC_TIMESTAMP);
    EXPECT_EQ(logger.AppendSample({50003000000ULL, 4u, 0u, {}, {}, "tcp"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({50003000000ULL, 4u, 32u, {}, {}, "tcp"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({50003000000ULL, 4u, FT_STATUS_VALID, {}, {}, "invalid_frame"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({50003000000ULL, 4u, FT_STATUS_VALID, {std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 0}, {}, "tcp"}), LogStatus::INVALID_ARGUMENT);
    EXPECT_EQ(logger.AppendSample({50003000000ULL, 4u, FT_STATUS_VALID, {}, {0, 0, 1.0e7, 0, 0, 0}, "tcp"}), LogStatus::INVALID_ARGUMENT);

    ForceTorqueLogger empty_dir_logger({});
    EXPECT_EQ(empty_dir_logger.AppendSample(r1), LogStatus::INVALID_ARGUMENT);

    const auto st = logger.Stats();
    EXPECT_EQ(st.records_written, 3ULL);
    EXPECT_EQ(st.fault_records, 1ULL);
    EXPECT_EQ(st.first_ts_ns, 50000000000ULL);
    EXPECT_EQ(st.last_ts_ns, 50002000000ULL);
    logger.Close();

    // Verify raw JSON schema & -0.0 cleanup
    {
        std::ifstream in(logger.JsonlPath(), std::ios::binary);
        ASSERT_TRUE(in.is_open());
        std::string ln;
        ASSERT_TRUE(static_cast<bool>(std::getline(in, ln)));
        const auto j = nlohmann::json::parse(ln);
        EXPECT_EQ(j["schema_version"], "ft-wrench-d2/0.1");
        EXPECT_EQ(j["status"], "VALID");
        EXPECT_EQ(j["status_flags"], 1u);
        EXPECT_EQ(j["frame"], "tcp");
        EXPECT_FALSE(std::signbit(j["wrench_tcp_comp_n_nm"][0].get<double>()));
        EXPECT_DOUBLE_EQ(j["wrench_tcp_comp_n_nm"][2].get<double>(), 11.25);
    }

    // Roundtrip read
    std::vector<ForceTorqueRecord> parsed;
    ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(logger.JsonlPath(), parsed), LogStatus::OK);
    ASSERT_EQ(parsed.size(), 3u);
    EXPECT_EQ(parsed[0].status_flags, FT_STATUS_VALID);
    EXPECT_EQ(parsed[1].status_flags, FT_STATUS_VALID | FT_STATUS_TARE_ACTIVE);
    EXPECT_EQ(parsed[1].frame, "workpiece");
    EXPECT_EQ(parsed[2].status_flags, FT_STATUS_VALID | FT_STATUS_SATURATED | FT_STATUS_OVERLOAD);
    EXPECT_DOUBLE_EQ(parsed[2].wrench_tcp_comp_n_nm[2], 12.0);

    // Corrupt reads must fail closed and preserve caller's output vector
    const fs::path bad_p = sdir / "bad_d2.jsonl";
    auto check_bad = [&](const std::string& content) {
        { std::ofstream out(bad_p, std::ios::binary | std::ios::trunc); out << content << '\n'; }
        std::vector<ForceTorqueRecord> sentinel = parsed;
        EXPECT_EQ(ForceTorqueLogger::ReadRecordsJsonl(bad_p, sentinel), LogStatus::PARSE_ERROR);
        EXPECT_EQ(sentinel.size(), parsed.size());
    };
    check_bad("{not_json");
    check_bad(R"({"schema_version":"wrong/0.1","ts_ns":1,"seq":1,"frame":"tcp","status":"VALID","status_flags":1,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})");
    check_bad(R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":1,"seq":1,"frame":"tcp","status":"VALID","status_flags":0,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})");
    check_bad(R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":1,"seq":1,"frame":"tcp","status":"VALID","status_flags":32,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})");
    check_bad(R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":1,"seq":1,"frame":"tcp","status":"OVERLOAD","status_flags":1,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})");
    check_bad(R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":1,"seq":1,"frame":"tcp","status":"VALID","status_flags":1,"wrench_tcp_comp_n_nm":[0,0,0,0,0]})");
    check_bad(R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":20,"seq":1,"frame":"tcp","status":"VALID","status_flags":1,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})" "\n"
              R"({"schema_version":"ft-wrench-d2/0.1","ts_ns":10,"seq":2,"frame":"tcp","status":"VALID","status_flags":1,"wrench_tcp_comp_n_nm":[0,0,0,0,0,0]})");
    check_bad(std::string(17000u, 'a'));
    // Fail-closed FromAbiFeedback: corrupt header, invalid/unknown flags, NaN/Inf/>1e6 wrench -> FT_STATUS_FAULT (VALID cleared)
    {
        FtWrenchFeedbackV1 bad_hdr{};
        bad_hdr.header = {0u, VLA_ABI_VERSION_V1, sizeof(bad_hdr), 0u};
        bad_hdr.seq = 10u;
        bad_hdr.status_flags = FT_STATUS_VALID;
        bad_hdr.wrench_tcp_comp_n_nm[2] = 15.0;
        const auto rh = ForceTorqueLogger::FromAbiFeedback(bad_hdr, 50003000000ULL);
        EXPECT_EQ(rh.status_flags, FT_STATUS_FAULT);
        EXPECT_EQ(FormatFtStatusFlags(rh.status_flags), "FAULT");
        EXPECT_TRUE(IsFtStatusFaultFlags(rh.status_flags));
        EXPECT_DOUBLE_EQ(rh.wrench_tcp_comp_n_nm[2], 0.0);

        FtWrenchFeedbackV1 bad_flags{};
        bad_flags.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(bad_flags), 0u};
        bad_flags.seq = 11u;
        bad_flags.status_flags = 0u;
        EXPECT_EQ(ForceTorqueLogger::FromAbiFeedback(bad_flags, 50003100000ULL).status_flags, FT_STATUS_FAULT);
        bad_flags.status_flags = 0x20u | FT_STATUS_VALID;
        EXPECT_EQ(ForceTorqueLogger::FromAbiFeedback(bad_flags, 50003200000ULL).status_flags, FT_STATUS_FAULT);
        bad_flags.status_flags = 0x20u | FT_STATUS_OVERLOAD;
        EXPECT_EQ(ForceTorqueLogger::FromAbiFeedback(bad_flags, 50003300000ULL).status_flags,
                  static_cast<uint32_t>(FT_STATUS_OVERLOAD | FT_STATUS_FAULT));

        FtWrenchFeedbackV1 bad_val{};
        bad_val.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(bad_val), 0u};
        bad_val.seq = 12u;
        bad_val.status_flags = FT_STATUS_VALID;
        bad_val.wrench_tcp_comp_n_nm[0] = -0.0;
        bad_val.wrench_tcp_comp_n_nm[1] = 1.0;
        bad_val.wrench_tcp_comp_n_nm[2] = std::numeric_limits<double>::quiet_NaN();
        bad_val.wrench_sensor_n_nm[0] = 2.0e6;
        const auto rv = ForceTorqueLogger::FromAbiFeedback(bad_val, 50003400000ULL);
        EXPECT_EQ(rv.status_flags, FT_STATUS_FAULT);  // FT_STATUS_VALID cleared on corrupt data!
        EXPECT_FALSE(std::signbit(rv.wrench_tcp_comp_n_nm[0]));
        EXPECT_DOUBLE_EQ(rv.wrench_tcp_comp_n_nm[1], 1.0);
        EXPECT_DOUBLE_EQ(rv.wrench_tcp_comp_n_nm[2], 0.0);
        EXPECT_DOUBLE_EQ(rv.wrench_sensor_n_nm[0], 0.0);

        const fs::path san_dir = MakeScratch("ft_san") / "sess";
        ForceTorqueLogger san_log(san_dir);
        ASSERT_EQ(san_log.AppendSample(rh), LogStatus::OK);
        ASSERT_EQ(san_log.AppendSample(rv), LogStatus::OK);
        EXPECT_EQ(san_log.Stats().records_written, 2ULL);
        EXPECT_EQ(san_log.Stats().fault_records, 2ULL);
        san_log.Close();
        std::vector<ForceTorqueRecord> san_rows;
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(san_log.JsonlPath(), san_rows), LogStatus::OK);
        ASSERT_EQ(san_rows.size(), 2u);
        EXPECT_EQ(san_rows[0].status_flags, FT_STATUS_FAULT);
        EXPECT_EQ(san_rows[1].status_flags, FT_STATUS_FAULT);
    }

    // VlaServoStreamEngine external F/T fault (NaN, stale, bad header with status_flags=VALID) MUST propagate FAULT into LastFtFeedback
    {
        SimulatedFeedbackPort sfb;
        MotionSimRunner srun(sfb);
        ASSERT_EQ(srun.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(srun.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = srun.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig vcfg{};
        vcfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        for (int kind = 0; kind < 3; ++kind) {
            ASSERT_TRUE(eng->Arm(srun.Package(), vcfg, q0));
            ASSERT_EQ(srun.StartVlaStream(*eng, "ft-fault-prop"), MotionStatus::OK);
            FtWrenchFeedbackV1 ext{};
            ext.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ext), 0u};
            ext.seq = static_cast<uint32_t>(kind + 1);
            ext.status_flags = FT_STATUS_VALID;
            ext.ts_ns = srun.CurrentTimeNs() + 1000000ULL;
            if (kind == 0) ext.wrench_tcp_comp_n_nm[2] = std::numeric_limits<double>::quiet_NaN();
            else if (kind == 1) ext.ts_ns = 1ULL;
            else ext.header.magic = 0u;
            eng->InjectExternalFt(ext);
            const uint64_t cnt_before = eng->FtSampleCount();
            ASSERT_EQ(srun.StepCycle(), MotionStatus::OK);
            EXPECT_EQ(eng->FtSampleCount(), cnt_before + 1ULL);
            const auto& lft = eng->LastFtFeedback();
            EXPECT_TRUE(IsFtStatusFaultFlags(lft.status_flags)) << "kind=" << kind;
            EXPECT_EQ(lft.status_flags & FT_STATUS_VALID, 0u) << "kind=" << kind;
            EXPECT_NE(lft.status_flags & FT_STATUS_FAULT, 0u) << "kind=" << kind;
            const auto rec = ForceTorqueLogger::FromAbiFeedback(lft, 60000000000ULL + static_cast<uint64_t>(kind) * 1000ULL);
            EXPECT_EQ(rec.status_flags, FT_STATUS_FAULT) << "kind=" << kind;
            EXPECT_EQ(FormatFtStatusFlags(rec.status_flags), "FAULT") << "kind=" << kind;
            eng->ClearExternalFt();
            ASSERT_EQ(srun.RunUntilSettled(200ULL), MotionStatus::OK);
        }
    }

    EXPECT_EQ(ForceTorqueLogger::ReadRecordsJsonl(sdir / "does_not_exist.jsonl", parsed), LogStatus::IO_ERROR);

    // MINOR-4: Trailing slash/dot ('/', '\\', '//', '/.', '/./') on session_dir_ must normalize cleanly before symlink_status
    for (const char* suffix : {"/", "\\", "//", "/.", "/./"}) {
        const fs::path tr_base = MakeScratch("ft_trail") / "sub_a" / "sess_tr";
        const fs::path tr_with_sep(tr_base.string() + suffix);
        ForceTorqueLogger tr_logger(tr_with_sep);
        ForceTorqueRecord tr_rec = r1;
        tr_rec.frame = "base";
        ASSERT_EQ(tr_logger.AppendSample(tr_rec), LogStatus::OK) << "suffix=" << suffix;
        tr_logger.Close();
        std::vector<ForceTorqueRecord> tr_rows;
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(tr_base / "force_d2.jsonl", tr_rows), LogStatus::OK) << "suffix=" << suffix;
        ASSERT_EQ(tr_rows.size(), 1u);
        EXPECT_EQ(tr_rows[0].frame, "base");
        EXPECT_EQ(tr_rows[0].status_flags, FT_STATUS_VALID);
    }

    // Real NTFS directory junction (Windows, no Admin required) / symlink (POSIX): live & dangling, with/without trailing slashes -> IO_ERROR
    {
        const fs::path j_root = MakeScratch("ft_junc");
        const fs::path live_target = j_root / "live_target";
        const fs::path dangling_target = j_root / "dangling_target_must_not_exist";
        const fs::path live_link = j_root / "live_link";
        const fs::path dangling_link = j_root / "dangling_link";
        fs::create_directories(live_target);
        bool links_ready = false;
#ifdef _WIN32
        const std::string cmd_live = "cmd /c \"mklink /J \"" + fs::path(live_link).make_preferred().string() +
                                     "\" \"" + fs::path(live_target).make_preferred().string() + "\" >NUL 2>&1\"";
        const std::string cmd_dang = "cmd /c \"mklink /J \"" + fs::path(dangling_link).make_preferred().string() +
                                     "\" \"" + fs::path(dangling_target).make_preferred().string() + "\" >NUL 2>&1\"";
        links_ready = (std::system(cmd_live.c_str()) == 0) && (std::system(cmd_dang.c_str()) == 0);
#else
        std::error_code lec1, lec2;
        fs::create_directory_symlink(live_target, live_link, lec1);
        fs::create_directory_symlink(dangling_target, dangling_link, lec2);
        links_ready = (!lec1 && !lec2);
#endif
        ASSERT_TRUE(links_ready);
        std::error_code sec;
        const auto live_st = fs::symlink_status(live_link, sec);
        ASSERT_FALSE(sec);
        ASSERT_NE(live_st.type(), fs::file_type::directory);
        ASSERT_NE(live_st.type(), fs::file_type::not_found);
        for (const char* sfx : {"", "/", "\\", "/."}) {
            ForceTorqueLogger l_live(fs::path(live_link.string() + sfx));
            EXPECT_EQ(l_live.AppendSample(r1), LogStatus::IO_ERROR) << "live sfx=" << sfx;
            ForceTorqueLogger l_dang(fs::path(dangling_link.string() + sfx));
            EXPECT_EQ(l_dang.AppendSample(r1), LogStatus::IO_ERROR) << "dangling sfx=" << sfx;
        }
        EXPECT_FALSE(fs::exists(live_target / "force_d2.jsonl"));
        EXPECT_FALSE(fs::exists(dangling_target));
    }
}

TEST(V6U6CD2FtLoggerAndCmdQ, VlaServoStreamEngine_FtWrenchFrameName_StatefulFdccFault_And_OverloadNan) {
    // MAJOR-1: FtWrenchFrameName() covers ContactWallBench -> "base", external TCP -> "tcp",
    // external BASE -> "base", external WORKPIECE (!use_wp -> "workpiece"; 9-DOF use_wp -> "base").
    {
        SimulatedFeedbackPort fb6;
        MotionSimRunner run6(fb6);
        ASSERT_EQ(run6.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        const auto q6 = run6.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();

        // 1) ContactWallBench -> always "base" (even if custom fdcc_cfg sets VLA_FRAME_TCP)
        VlaStreamConfig c_cw{};
        c_cw.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        c_cw.enable_contact_wall = true;
        c_cw.use_custom_fdcc = true;
        c_cw.fdcc_cfg.working_frame = VLA_FRAME_BASE;
        c_cw.fdcc_cfg.ft_wrench_frame = VLA_FRAME_TCP;
        ASSERT_TRUE(eng->Arm(run6.Package(), c_cw, q6));
        EXPECT_STREQ(eng->FtWrenchFrameName(), "base");
        eng->Disarm();

        // 2) External FT with VLA_FRAME_TCP -> "tcp"
        FtWrenchFeedbackV1 ext_ok{};
        ext_ok.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ext_ok), 0u};
        ext_ok.seq = 1u;
        ext_ok.status_flags = FT_STATUS_VALID;
        VlaStreamConfig c_tcp{};
        c_tcp.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        c_tcp.use_custom_fdcc = true;
        c_tcp.fdcc_cfg.working_frame = VLA_FRAME_BASE;
        c_tcp.fdcc_cfg.ft_wrench_frame = VLA_FRAME_TCP;
        ASSERT_TRUE(eng->Arm(run6.Package(), c_tcp, q6));
        eng->InjectExternalFt(ext_ok);
        EXPECT_STREQ(eng->FtWrenchFrameName(), "tcp");
        eng->ClearExternalFt();
        EXPECT_STREQ(eng->FtWrenchFrameName(), "base");
        eng->Disarm();

        // 3) External FT with VLA_FRAME_BASE -> "base"
        VlaStreamConfig c_base{};
        c_base.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        c_base.use_custom_fdcc = true;
        c_base.fdcc_cfg.working_frame = VLA_FRAME_BASE;
        c_base.fdcc_cfg.ft_wrench_frame = VLA_FRAME_BASE;
        ASSERT_TRUE(eng->Arm(run6.Package(), c_base, q6));
        eng->InjectExternalFt(ext_ok);
        EXPECT_STREQ(eng->FtWrenchFrameName(), "base");
        eng->Disarm();

        // 4) External FT with VLA_FRAME_WORKPIECE on 6R (!use_wp) -> "workpiece"
        VlaStreamConfig c_wp{};
        c_wp.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        c_wp.use_custom_fdcc = true;
        c_wp.fdcc_cfg.working_frame = VLA_FRAME_WORKPIECE;
        c_wp.fdcc_cfg.ft_wrench_frame = VLA_FRAME_WORKPIECE;
        ASSERT_TRUE(eng->Arm(run6.Package(), c_wp, q6));
        eng->InjectExternalFt(ext_ok);
        EXPECT_STREQ(eng->FtWrenchFrameName(), "workpiece");
        eng->Disarm();

        // 5) External FT with VLA_FRAME_WORKPIECE on 9-DOF (use_wp == true, pre-L245 base frame) -> "base",
        //    and custom VLA_FRAME_TCP on 9-DOF -> "tcp"
        SimulatedFeedbackPort fb9;
        MotionSimRunner run9(fb9);
        ASSERT_EQ(run9.LoadRobotPackageFromFile(FixturePath("ndof_workcell_6r_track_pos_9dof.yaml")), MotionStatus::OK);
        const auto q9 = run9.CurrentAllJointPositions();
        VlaStreamConfig c_wp9{};
        c_wp9.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        ASSERT_TRUE(eng->Arm(run9.Package(), c_wp9, q9));
        eng->InjectExternalFt(ext_ok);
        EXPECT_STREQ(eng->FtWrenchFrameName(), "base");
        eng->Disarm();

        VlaStreamConfig c_tcp9{};
        c_tcp9.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        c_tcp9.use_custom_fdcc = true;
        c_tcp9.fdcc_cfg.working_frame = VLA_FRAME_WORKPIECE;
        c_tcp9.fdcc_cfg.ft_wrench_frame = VLA_FRAME_TCP;
        ASSERT_TRUE(eng->Arm(run9.Package(), c_tcp9, q9));
        eng->InjectExternalFt(ext_ok);
        EXPECT_STREQ(eng->FtWrenchFrameName(), "tcp");
        eng->Disarm();
    }

    // MAJOR-3 (i): Stateful FdccAdmittance FT_STALE (repeated seq dseq==0 with changing wrench) in STREAMING
    // MUST clear FT_STATUS_VALID and set FT_STATUS_FAULT on LastFtFeedback() for both BRANCH_5A and BRANCH_5B.
    for (VlaControlBranch br : {VlaControlBranch::BRANCH_5A_CARTESIAN_FDCC_CBF, VlaControlBranch::BRANCH_5B_JOINT_FDCC_OSCBF}) {
        SCOPED_TRACE(ToString(br));
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        cfg.branch = br;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        const uint64_t ep = eng->Telemetry().session_epoch;
        ASSERT_EQ(runner.StartVlaStream(*eng, "fdcc-stale-prop"), MotionStatus::OK);

        const auto pkt = MakeChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, 0.0005, 20u, false, 0.0f);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(pkt));

        // Tick 1: valid FT packet seq=10, fz=2.0 N -> enters STREAMING & seeds FdccAdmittance last_ft state
        FtWrenchFeedbackV1 ext{};
        ext.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ext), 0u};
        ext.seq = 10u;
        ext.status_flags = FT_STATUS_VALID;
        ext.ts_ns = runner.CurrentTimeNs() + runner.Package().safety.cycle_ns;
        ext.wrench_tcp_comp_n_nm[2] = 2.0;
        ext.wrench_sensor_n_nm[2] = 2.0;
        eng->InjectExternalFt(ext);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        ASSERT_EQ(eng->Phase(), VlaStreamPhase::STREAMING);
        EXPECT_EQ(eng->LastFtFeedback().status_flags, FT_STATUS_VALID);

        // Tick 2: SAME seq=10 (dseq==0) with CHANGED wrench fz=7.5 N -> stateless validator passes, FDCC catches FT_STALE!
        ext.ts_ns = runner.CurrentTimeNs() + runner.Package().safety.cycle_ns;
        ext.wrench_tcp_comp_n_nm[2] = 7.5;
        ext.wrench_sensor_n_nm[2] = 7.5;
        eng->InjectExternalFt(ext);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STOPPING_STOP2);
        EXPECT_EQ(eng->Telemetry().last_reject_reason, simulator::VlaRejectReason::FtStaleOrFuture);
        const auto& lft = eng->LastFtFeedback();
        EXPECT_EQ(lft.status_flags & FT_STATUS_VALID, 0u);
        EXPECT_NE(lft.status_flags & FT_STATUS_FAULT, 0u);
        EXPECT_TRUE(IsFtStatusFaultFlags(lft.status_flags));
        const auto rec = ForceTorqueLogger::FromAbiFeedback(lft, 70000000000ULL, eng->FtWrenchFrameName());
        EXPECT_EQ(rec.status_flags, FT_STATUS_FAULT);
        EXPECT_EQ(FormatFtStatusFlags(rec.status_flags), "FAULT");

        eng->ClearExternalFt();
        ASSERT_EQ(runner.RunUntilSettled(200ULL), MotionStatus::OK);
    }

    // MAJOR-3 (i-b): Stateful FdccAdmittance FT_STALE on backwards seq (10 -> 9) and backwards ts_ns (still within max_ft_age_ns)
    for (int stale_mode = 0; stale_mode < 2; ++stale_mode) {
        SCOPED_TRACE(stale_mode == 0 ? "backwards_seq" : "backwards_ts_ns");
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        const uint64_t ep = eng->Telemetry().session_epoch;
        ASSERT_EQ(runner.StartVlaStream(*eng, "fdcc-backwards-stale"), MotionStatus::OK);
        ASSERT_TRUE(eng->WriterGate().TryWriteChunk(MakeChunk(ep, 1ULL, runner.CurrentTimeNs(), 6u, q0, 0.0005, 20u, false, 0.0f)));
        const uint64_t t1 = runner.CurrentTimeNs() + runner.Package().safety.cycle_ns;
        FtWrenchFeedbackV1 ext{};
        ext.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ext), 0u};
        ext.seq = 10u;
        ext.status_flags = FT_STATUS_VALID;
        ext.ts_ns = t1;
        ext.wrench_tcp_comp_n_nm[2] = 2.0;
        eng->InjectExternalFt(ext);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        ASSERT_EQ(eng->Phase(), VlaStreamPhase::STREAMING);
        if (stale_mode == 0) {
            ext.seq = 9u;
            ext.ts_ns = runner.CurrentTimeNs() + runner.Package().safety.cycle_ns;
        } else {
            ext.seq = 11u;
            ext.ts_ns = t1 - 1000ULL;
        }
        eng->InjectExternalFt(ext);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STOPPING_STOP2);
        EXPECT_EQ(eng->LastFtFeedback().status_flags & FT_STATUS_VALID, 0u);
        EXPECT_NE(eng->LastFtFeedback().status_flags & FT_STATUS_FAULT, 0u);
        EXPECT_TRUE(IsFtStatusFaultFlags(eng->LastFtFeedback().status_flags));
        eng->ClearExternalFt();
        ASSERT_EQ(runner.RunUntilSettled(200ULL), MotionStatus::OK);
    }

    // MAJOR-3 (ii): External FT with (FT_STATUS_VALID | FT_STATUS_OVERLOAD) + NaN/Inf, stale/future ts_ns,
    // and (FT_STATUS_VALID | FT_STATUS_FAULT) MUST clear FT_STATUS_VALID, set FT_STATUS_FAULT, and preserve OVERLOAD.
    for (int subcase = 0; subcase < 4; ++subcase) {
        SCOPED_TRACE(subcase);
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        const auto q0 = runner.CurrentAllJointPositions();
        auto eng = std::make_unique<VlaServoStreamEngine>();
        VlaStreamConfig cfg{};
        cfg.lane = VlaExecutionLane::ACTIVE_LEAF_SKILL;
        ASSERT_TRUE(eng->Arm(runner.Package(), cfg, q0));
        ASSERT_EQ(runner.StartVlaStream(*eng, "ovl-combo-prop"), MotionStatus::OK);

        FtWrenchFeedbackV1 ext{};
        ext.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(ext), 0u};
        ext.seq = 1u;
        ext.ts_ns = runner.CurrentTimeNs() + runner.Package().safety.cycle_ns;
        if (subcase == 0) {
            ext.status_flags = FT_STATUS_VALID | FT_STATUS_OVERLOAD;
            ext.wrench_tcp_comp_n_nm[2] = std::numeric_limits<double>::quiet_NaN();
            ext.wrench_sensor_n_nm[1] = std::numeric_limits<double>::infinity();
        } else if (subcase == 1) {
            ext.status_flags = FT_STATUS_VALID | FT_STATUS_OVERLOAD;
            ext.ts_ns = 1ULL;  // stale timestamp combined with VALID|OVERLOAD
        } else if (subcase == 2) {
            ext.status_flags = FT_STATUS_VALID | FT_STATUS_OVERLOAD;
            ext.ts_ns = runner.CurrentTimeNs() + 50000000ULL;  // future timestamp combined with VALID|OVERLOAD
        } else {
            ext.status_flags = FT_STATUS_VALID | FT_STATUS_FAULT;
        }
        eng->InjectExternalFt(ext);
        ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        EXPECT_EQ(eng->Phase(), VlaStreamPhase::STANDSTILL);
        EXPECT_EQ(eng->Telemetry().last_reject_reason, simulator::VlaRejectReason::FtFaultOrOverload);
        const auto& lft = eng->LastFtFeedback();
        if (subcase == 0) {
            EXPECT_DOUBLE_EQ(lft.wrench_tcp_comp_n_nm[2], 0.0);
            EXPECT_DOUBLE_EQ(lft.wrench_sensor_n_nm[1], 0.0);
        }
        EXPECT_EQ(lft.status_flags & FT_STATUS_VALID, 0u);
        EXPECT_NE(lft.status_flags & FT_STATUS_FAULT, 0u);
        const uint32_t expected_flags = (subcase == 3)
                                            ? static_cast<uint32_t>(FT_STATUS_FAULT)
                                            : static_cast<uint32_t>(FT_STATUS_OVERLOAD | FT_STATUS_FAULT);
        EXPECT_EQ(lft.status_flags, expected_flags);
        EXPECT_TRUE(IsFtStatusFaultFlags(lft.status_flags));
        const auto rec = ForceTorqueLogger::FromAbiFeedback(lft, 71000000000ULL, eng->FtWrenchFrameName());
        EXPECT_EQ(rec.status_flags, expected_flags);
        EXPECT_EQ(FormatFtStatusFlags(rec.status_flags), (subcase == 3) ? "FAULT" : "OVERLOAD|FAULT");

        eng->ClearExternalFt();
        ASSERT_EQ(runner.RunUntilSettled(200ULL), MotionStatus::OK);
    }
}

TEST(V6U6CD2FtLoggerAndCmdQ, MotionSimRunner_LastCommandedJointPositions11_AcrossMorphologiesAndFaults) {
    struct Case { const char* yaml; int nj; };
    const Case cases[] = {
        {"robot_package_e2_valid.yaml", 6},
        {"ndof_gantry_ppprr_5dof.yaml", 5},
        {"ndof_cobot_7r.yaml", 7},
    };
    for (const auto& c : cases) {
        SimulatedFeedbackPort fb;
        MotionSimRunner runner(fb);
        ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath(c.yaml)), MotionStatus::OK) << c.yaml;
        const auto q_init = runner.CurrentAllJointPositions();
        const auto cmd_init = runner.LastCommandedJointPositions11();
        EXPECT_EQ(cmd_init, q_init) << c.yaml;
        for (int i = c.nj; i < 11; ++i) EXPECT_DOUBLE_EQ(cmd_init[static_cast<std::size_t>(i)], 0.0);

        ASSERT_EQ(runner.StartJogJoint(0, 0.05, 0.2, "jog-cmd"), MotionStatus::OK) << c.yaml;
        bool moved = false;
        for (int k = 0; k < 10000 && runner.State() != RunnerState::IDLE; ++k) {
            if ((k % 50) == 0) ASSERT_EQ(runner.RefreshJogKeepalive(), MotionStatus::OK);
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
            const auto cmd_now = runner.LastCommandedJointPositions11();
            if (std::fabs(cmd_now[0] - q_init[0]) > 1e-4) moved = true;
            for (int i = c.nj; i < 11; ++i) EXPECT_DOUBLE_EQ(cmd_now[static_cast<std::size_t>(i)], 0.0);
        }
        EXPECT_EQ(runner.State(), RunnerState::IDLE) << c.yaml;
        EXPECT_TRUE(moved) << c.yaml;
        const auto cmd_after_jog = runner.LastCommandedJointPositions11();
        EXPECT_NEAR(cmd_after_jog[0], q_init[0] + 0.05, 1e-4);

        // Stale feedback -> !prep.publish -> LastCommandedJointPositions11 must NOT zero out!
        fb.SetStaleFeedbackLagNs(100000000ULL);
        EXPECT_EQ(runner.StepCycle(), MotionStatus::SAFETY_REJECTED);
        EXPECT_EQ(runner.State(), RunnerState::FAULT_LATCHED);
        EXPECT_EQ(runner.LastCommandedJointPositions11(), cmd_after_jog);

        // Recover via ResetFaultWhenHardwareSafe
        fb.SetStaleFeedbackLagNs(0ULL);
        ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        const auto cmd_recovered = runner.LastCommandedJointPositions11();
        EXPECT_NEAR(cmd_recovered[0], cmd_after_jog[0], 1e-4);
        for (int i = c.nj; i < 11; ++i) EXPECT_DOUBLE_EQ(cmd_recovered[static_cast<std::size_t>(i)], 0.0);
    }
}

TEST(V6U6CD2FtLoggerAndCmdQ, SessionEventLogger_RetentionArchivesForceD2AndPreservesSafety) {
    const fs::path data_root = MakeScratch("ret_d2") / "data";
    static uint64_t g_clk = 60000000000ULL;
    auto clk = []() noexcept -> uint64_t { return g_clk += 1000000ULL; };

    SessionEventLogger logger(data_root, clk);
    SessionConfig sc{};
    sc.session_id = "sess_d2_retention";
    sc.robot_package = "r6";
    sc.compute_wall_offset = false;
    ASSERT_EQ(logger.OpenSession(sc), LogStatus::OK);
    ASSERT_EQ(logger.LogSafetyEvent({0, "CRITICAL", "ESTOP", "HOLD", "reset", "c1", 1, -1, 0.0, 1.0}), LogStatus::OK);

    ForceTorqueLogger d2(logger.SessionDir());
    ForceTorqueRecord rec{};
    rec.ts_ns = clk();
    rec.seq = 1u;
    rec.status_flags = FT_STATUS_VALID;
    rec.wrench_tcp_comp_n_nm = {0.0, 0.0, 9.5, 0.0, 0.0, 0.0};
    ASSERT_EQ(d2.AppendSample(rec), LogStatus::OK);
    d2.Close();
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);

    RetentionPolicy pol{};
    pol.max_hot_sessions = 0u;
    RetentionReport rep{};
    ASSERT_EQ(logger.ApplyRetention(pol, clk(), rep), LogStatus::OK);

    const fs::path arch_d2 = data_root / "cold_archive" / "sess_d2_retention" / "force_d2.jsonl";
    EXPECT_TRUE(fs::exists(arch_d2));
    EXPECT_FALSE(fs::exists(logger.SessionDir() / "force_d2.jsonl"));
    EXPECT_TRUE(fs::exists(logger.SessionDir() / "safety_events.jsonl"));
    EXPECT_TRUE(fs::exists(logger.CriticalSafetyLogPath()));
    EXPECT_GE(rep.preserved_safety_files, 2u);
    EXPECT_GE(rep.archived_files, 3u);  // operator + ui + force_d2

    std::vector<ForceTorqueRecord> arch_rows;
    ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(arch_d2, arch_rows), LogStatus::OK);
    ASSERT_EQ(arch_rows.size(), 1u);
    EXPECT_DOUBLE_EQ(arch_rows[0].wrench_tcp_comp_n_nm[2], 9.5);

    std::ifstream min(data_root / "cold_archive" / "retention_manifest.jsonl", std::ios::binary);
    ASSERT_TRUE(min.is_open());
    bool saw_d2_manifest = false;
    for (std::string ln; std::getline(min, ln);) {
        if (ln.empty()) continue;
        const auto j = nlohmann::json::parse(ln);
        if (j.value("archived_file", "") == "force_d2.jsonl") {
            EXPECT_TRUE(j.value("safety_logs_untouched", false));
            saw_d2_manifest = true;
        }
    }
    EXPECT_TRUE(saw_d2_manifest);

    // Fail-closed: non-regular force_d2.jsonl (directory) causes ApplyRetention -> IO_ERROR
    SessionConfig sc2{};
    sc2.session_id = "sess_d2_bad_dir";
    sc2.robot_package = "r6";
    sc2.compute_wall_offset = false;
    ASSERT_EQ(logger.OpenSession(sc2), LogStatus::OK);
    fs::create_directories(logger.SessionDir() / "force_d2.jsonl");
    ASSERT_EQ(logger.CloseSession(), LogStatus::OK);
    RetentionReport rep2{};
    EXPECT_EQ(logger.ApplyRetention(pol, clk(), rep2), LogStatus::IO_ERROR);
}

TEST(V6U6CD2FtLoggerAndCmdQ, ControllerDaemonHost_LiveContactWallD2Sync_Overload_NoFabrication_AndLogErr) {
    auto run_session = [&](const std::string& tag, const std::string& sid, bool enable_cw,
                           double wall_off_z_mm, bool inject_bad_d2_dir) -> std::pair<fs::path, DaemonStatus> {
        const fs::path scratch = MakeScratch(tag);
        const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
        fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
        fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");

        ControllerDaemonConfig dcfg{};
        dcfg.rep_endpoint = "tcp://127.0.0.1:0";
        dcfg.pub_endpoint = "tcp://127.0.0.1:0";
        dcfg.packages_dir = pkgs;
        dcfg.jobs_dir = jobs_dir;
        dcfg.tools_dir = tools_dir;
        dcfg.data_root = data_root;
        dcfg.session_id = sid;
        dcfg.operator_id = "op_u6c";
        dcfg.initial_model_id = "r6";
        dcfg.cycle_sleep_us = 1000u;
        dcfg.d1_decimation_stride = 1u;
        dcfg.disk_probe_fn = &HealthyDiskProbe;

        ControllerDaemonHost daemon(dcfg);
        EXPECT_EQ(daemon.StartAsync(), DaemonStatus::OK);
        const fs::path sdir = data_root / "sessions" / sid;

        if (inject_bad_d2_dir) {
            fs::create_directories(sdir / "force_d2.jsonl");
        }

        zmq::context_t cctx(1);
        zmq::socket_t req(cctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0);
        req.set(zmq::sockopt::rcvtimeo, 3000);
        req.set(zmq::sockopt::sndtimeo, 3000);
        req.connect(daemon.BoundRepEndpoint());

        HomeAndSetAuto(req);

        nlohmann::json arm_pl{
            {"lane", "ACTIVE_LEAF_SKILL"}, {"branch", "BRANCH_5A"},
            {"operator_confirmed", true}, {"weld_arc_locked_off", true},
            {"trusted_authority_cap_pct", 80}, {"max_lease_ms", 350},
            {"max_silence_ms", 250}, {"max_obs_age_ms", 400},
            {"enable_contact_wall", enable_cw}};
        if (enable_cw) {
            arm_pl["contact_wall_preset"] = "HARD_STEEL";
            arm_pl["wall_offset_z_mm"] = wall_off_z_mm;
        }
        const auto r_arm = SendReq(req, "ARM_VLA_STREAM", arm_pl, "arm");
        EXPECT_EQ(r_arm["type"], "VLA_STREAM_ARMED") << r_arm.dump();

        if (inject_bad_d2_dir) {
            // Daemon must fail-closed quickly on D2 IO_ERROR and exit with DaemonStatus::LOG_ERROR
            const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
            while (daemon.IsRunning() && std::chrono::steady_clock::now() < dl) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT_FALSE(daemon.IsRunning());
            req.close();
            return {sdir, daemon.Stop()};
        }

        const uint64_t ep = r_arm["payload"]["session_epoch"].get<uint64_t>();
        zmq::socket_t sub(cctx, zmq::socket_type::sub);
        zmq::socket_t push(cctx, zmq::socket_type::push);
        sub.set(zmq::sockopt::linger, 0); sub.set(zmq::sockopt::subscribe, ""); sub.set(zmq::sockopt::rcvtimeo, 2000);
        push.set(zmq::sockopt::linger, 0); push.set(zmq::sockopt::sndtimeo, 2000);
        sub.connect(r_arm["payload"]["vla_pub_endpoint"].get<std::string>());
        push.connect(r_arm["payload"]["vla_pull_endpoint"].get<std::string>());

        if (enable_cw && wall_off_z_mm > 1.0) {
            // Immediate overload (> 300 N on HARD_STEEL) -> fail-closed STOP 2 -> IDLE
            const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
            nlohmann::json st{};
            while (std::chrono::steady_clock::now() < dl) {
                st = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "ov-st");
                if (st["payload"].value("runner_state", "") == "IDLE") break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT_EQ(st["payload"].value("runner_state", ""), "IDLE");
            EXPECT_EQ(st["payload"].value("last_reject_reason", ""), "FT_FAULT_OR_OVERLOAD");
            EXPECT_EQ(st["payload"].value("reject_ticks", 99ULL), 0ULL);
        } else {
            nlohmann::json obs{};
            EXPECT_TRUE(RecvObs(sub, ep, obs));
            std::array<double, 11> q_start{};
            for (std::size_t i = 0; i < 11u; ++i) q_start[i] = obs["q11"][i].get<double>();
            for (uint64_t cid = 1; cid <= 12; ++cid) {
                if (!RecvObs(sub, ep, obs)) break;
                std::array<double, 11> q_ref = enable_cw ? q_start : std::array<double, 11>{};
                if (enable_cw) q_ref[0] = obs["q11"][0].get<double>();
                else for (std::size_t i = 0; i < 11u; ++i) q_ref[i] = obs["q11"][i].get<double>();
                const auto pkt = MakeChunk(ep, cid, obs["obs_ts_ns"].get<uint64_t>(), 6u, q_ref, 0.004, 80u, enable_cw, enable_cw ? 12.0f : 0.0f);
                EXPECT_TRUE(push.send(zmq::buffer(&pkt, sizeof(pkt)), zmq::send_flags::none).has_value());
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
            EXPECT_EQ(SendReq(req, "DISARM_VLA_STREAM", nlohmann::json::object(), "dis")["type"], "VLA_STREAM_DISARMED");
            const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(3000);
            nlohmann::json st{};
            while (std::chrono::steady_clock::now() < dl) {
                st = SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "idle-st");
                if (st["payload"].value("runner_state", "") == "IDLE") break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            EXPECT_EQ(st["payload"].value("runner_state", ""), "IDLE");
            EXPECT_EQ(st["payload"].value("reject_ticks", 99ULL), 0ULL);
        }
        push.close(); sub.close(); req.close();
        return {sdir, daemon.Stop()};
    };

    // (a) No F/T source (enable_contact_wall=false) -> ZERO force_d2.jsonl fabrication!
    {
        const auto [sdir, st] = run_session("no_ft", "sess_no_ft", false, 0.0, false);
        ASSERT_EQ(st, DaemonStatus::OK);
        EXPECT_FALSE(fs::exists(sdir / "force_d2.jsonl"));
        std::vector<JointStateRecord> d1_rows;
        ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(sdir, d1_rows), LogStatus::OK);
        ASSERT_GE(d1_rows.size(), 20u);
        EXPECT_GT(std::fabs(d1_rows.back().cmd_q11[0] - d1_rows.front().cmd_q11[0]), 0.005);
    }

    // (b) Live ContactWallBench (HARD_STEEL, wall_offset_z_mm=-0.10, +12 N desired) -> genuine synced D2!
    {
        const auto [sdir, st] = run_session("cw_clean", "sess_cw_clean", true, -0.10, false);
        ASSERT_EQ(st, DaemonStatus::OK);
        ASSERT_TRUE(fs::exists(sdir / "force_d2.jsonl"));

        std::vector<JointStateRecord> d1_rows;
        std::vector<ForceTorqueRecord> d2_rows;
        ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(sdir, d1_rows), LogStatus::OK);
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(sdir / "force_d2.jsonl", d2_rows), LogStatus::OK);
        ASSERT_GE(d2_rows.size(), 20u);

        std::vector<uint64_t> d1_ts;
        d1_ts.reserve(d1_rows.size());
        for (const auto& r : d1_rows) d1_ts.push_back(r.ts_ns);

        double max_fz = 0.0;
        uint64_t max_skew_ns = 0ULL;
        for (const auto& r : d2_rows) {
            EXPECT_EQ(r.frame, "base");
            EXPECT_EQ(r.status_flags, FT_STATUS_VALID);
            EXPECT_FALSE(IsFtStatusFaultFlags(r.status_flags));
            max_fz = std::max(max_fz, r.wrench_tcp_comp_n_nm[2]);
            auto it = std::lower_bound(d1_ts.begin(), d1_ts.end(), r.ts_ns);
            uint64_t best = std::numeric_limits<uint64_t>::max();
            if (it != d1_ts.end()) best = std::min(best, (*it >= r.ts_ns) ? (*it - r.ts_ns) : (r.ts_ns - *it));
            if (it != d1_ts.begin()) {
                const uint64_t pv = *std::prev(it);
                best = std::min(best, (r.ts_ns >= pv) ? (r.ts_ns - pv) : (pv - r.ts_ns));
            }
            max_skew_ns = std::max(max_skew_ns, best);
        }
        EXPECT_GT(max_fz, 3.0);
        EXPECT_EQ(max_skew_ns, 0ULL);  // Exact 0 ns D1<->D2 monotonic timestamp sync!
    }

    // (c) Live ContactWallBench Overload (HARD_STEEL, wall_offset_z_mm=+5.0 -> 500 N >= 300 N) -> FT_STATUS_OVERLOAD logged!
    {
        const auto [sdir, st] = run_session("cw_ovl", "sess_cw_ovl", true, 5.0, false);
        ASSERT_EQ(st, DaemonStatus::OK);
        ASSERT_TRUE(fs::exists(sdir / "force_d2.jsonl"));
        std::vector<ForceTorqueRecord> d2_rows;
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(sdir / "force_d2.jsonl", d2_rows), LogStatus::OK);
        ASSERT_GE(d2_rows.size(), 1u);
        bool saw_overload = false;
        for (const auto& r : d2_rows) {
            EXPECT_EQ(r.frame, "base");
            if ((r.status_flags & FT_STATUS_OVERLOAD) != 0u) {
                EXPECT_TRUE(IsFtStatusFaultFlags(r.status_flags));
                saw_overload = true;
            }
        }
        EXPECT_TRUE(saw_overload);
    }

    // (d) Fail-closed D2 IO_ERROR when force_d2.jsonl path is blocked by directory
    {
        const auto [sdir, st] = run_session("cw_ioerr", "sess_cw_ioerr", true, -0.10, true);
        EXPECT_EQ(st, DaemonStatus::LOG_ERROR);
    }

    // (e) Regression: arm non-contact VLA #1 -> finish -> arm contact-wall VLA #2 in SAME session -> 0 false FT_STATUS_FAULT!
    {
        const fs::path scratch = MakeScratch("rearm_no_to_cw");
        const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
        fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
        fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");
        ControllerDaemonConfig dcfg{};
        dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.pub_endpoint = "tcp://127.0.0.1:0";
        dcfg.packages_dir = pkgs; dcfg.jobs_dir = jobs_dir; dcfg.tools_dir = tools_dir; dcfg.data_root = data_root;
        dcfg.session_id = "sess_rearm_ft"; dcfg.operator_id = "op_u6c"; dcfg.initial_model_id = "r6";
        dcfg.cycle_sleep_us = 1000u; dcfg.d1_decimation_stride = 1u; dcfg.disk_probe_fn = &HealthyDiskProbe;
        ControllerDaemonHost daemon(dcfg);
        ASSERT_EQ(daemon.StartAsync(), DaemonStatus::OK);
        zmq::context_t cctx(1); zmq::socket_t req(cctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.set(zmq::sockopt::sndtimeo, 3000);
        req.connect(daemon.BoundRepEndpoint());
        HomeAndSetAuto(req);
        // Arm #1: no contact wall -> disarm cleanly -> no force_d2.jsonl yet
        ASSERT_EQ(SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"enable_contact_wall", false}}, "a1")["type"], "VLA_STREAM_ARMED");
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        ASSERT_EQ(SendReq(req, "DISARM_VLA_STREAM", nlohmann::json::object(), "d1")["type"], "VLA_STREAM_DISARMED");
        const auto dl1 = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (std::chrono::steady_clock::now() < dl1 && SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "s1")["payload"].value("runner_state", "") != "IDLE")
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ASSERT_EQ(SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "s1_chk")["payload"].value("runner_state", ""), "IDLE");
        EXPECT_FALSE(fs::exists(data_root / "sessions/sess_rearm_ft/force_d2.jsonl"));
        // Arm #2: contact wall enabled -> disarm -> every logged D2 record MUST be FT_STATUS_VALID (0 false FT_STATUS_FAULT!)
        ASSERT_EQ(SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"enable_contact_wall", true}, {"contact_wall_preset", "COMPLIANT_PAD"}, {"wall_offset_z_mm", -0.2}}, "a2")["type"], "VLA_STREAM_ARMED");
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
        ASSERT_EQ(SendReq(req, "DISARM_VLA_STREAM", nlohmann::json::object(), "d2")["type"], "VLA_STREAM_DISARMED");
        const auto dl2 = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (std::chrono::steady_clock::now() < dl2 && SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "s2")["payload"].value("runner_state", "") != "IDLE")
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ASSERT_EQ(SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "s2_chk")["payload"].value("runner_state", ""), "IDLE");
        req.close();
        ASSERT_EQ(daemon.Stop(), DaemonStatus::OK);
        std::vector<ForceTorqueRecord> rows;
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(data_root / "sessions/sess_rearm_ft/force_d2.jsonl", rows), LogStatus::OK);
        ASSERT_GE(rows.size(), 5u);
        for (const auto& r : rows) {
            EXPECT_EQ(r.frame, "base");
            EXPECT_EQ(r.status_flags, FT_STATUS_VALID);
            EXPECT_FALSE(IsFtStatusFaultFlags(r.status_flags));
        }
    }

    // (f) MAJOR-2: Disk > 90% (95% full) and invalid disk probe MUST shed D2 cleanly (preserving D10 headroom, DaemonStatus::OK, 0 force_d2.jsonl)
    struct ShedCase { const char* tag; DiskSpaceProbeFn probe; };
    const ShedCase shed_cases[] = {
        {"shed_95pct", &Full95PctDiskProbe},
        {"shed_badprobe", &InvalidDiskProbe},
    };
    for (const auto& sc : shed_cases) {
        SCOPED_TRACE(sc.tag);
        const fs::path scratch = MakeScratch(sc.tag);
        const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
        fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
        fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");
        ControllerDaemonConfig dcfg{};
        dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.pub_endpoint = "tcp://127.0.0.1:0";
        dcfg.packages_dir = pkgs; dcfg.jobs_dir = jobs_dir; dcfg.tools_dir = tools_dir; dcfg.data_root = data_root;
        dcfg.session_id = std::string("sess_") + sc.tag; dcfg.operator_id = "op_u6c"; dcfg.initial_model_id = "r6";
        dcfg.cycle_sleep_us = 1000u; dcfg.d1_decimation_stride = 1u; dcfg.disk_probe_fn = sc.probe;
        ControllerDaemonHost daemon(dcfg);
        ASSERT_EQ(daemon.StartAsync(), DaemonStatus::OK);
        zmq::context_t cctx(1); zmq::socket_t req(cctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.set(zmq::sockopt::sndtimeo, 3000);
        req.connect(daemon.BoundRepEndpoint());
        HomeAndSetAuto(req);
        ASSERT_EQ(SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"enable_contact_wall", true}, {"contact_wall_preset", "COMPLIANT_PAD"}, {"wall_offset_z_mm", -0.2}}, "sh_arm")["type"], "VLA_STREAM_ARMED");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        ASSERT_EQ(SendReq(req, "DISARM_VLA_STREAM", nlohmann::json::object(), "sh_dis")["type"], "VLA_STREAM_DISARMED");
        const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (std::chrono::steady_clock::now() < dl && SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "sh_s")["payload"].value("runner_state", "") != "IDLE")
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ASSERT_EQ(SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "sh_chk")["payload"].value("runner_state", ""), "IDLE");
        req.close();
        ASSERT_EQ(daemon.Stop(), DaemonStatus::OK);
        const fs::path sdir = data_root / "sessions" / dcfg.session_id;
        EXPECT_FALSE(fs::exists(sdir / "force_d2.jsonl"));
        std::ifstream hin(sdir / "dataplane_health.json", std::ios::binary);
        ASSERT_TRUE(hin.is_open());
        const auto hdoc = nlohmann::json::parse(hin);
        EXPECT_TRUE(hdoc.value("d1_shedding_active", false));
        EXPECT_GT(hdoc.value("dropped_d1_records", 0ULL), 0ULL);
    }

    // (g) Dynamic disk-shedding transition (80% -> 95% -> 80%): D2 sheds during >90%, resumes on recovery, 0 ns skew vs D1
    {
        g_dyn_disk_phase.store(0, std::memory_order_release);
        const fs::path scratch = MakeScratch("shed_dynamic");
        const fs::path pkgs = scratch / "pkgs", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools", data_root = scratch / "data";
        fs::create_directories(pkgs); fs::create_directories(jobs_dir); fs::create_directories(tools_dir); fs::create_directories(data_root);
        fs::copy_file(FixturePath("robot_package_e2_valid.yaml"), pkgs / "r6.yaml");
        ControllerDaemonConfig dcfg{};
        dcfg.rep_endpoint = "tcp://127.0.0.1:0"; dcfg.pub_endpoint = "tcp://127.0.0.1:0";
        dcfg.packages_dir = pkgs; dcfg.jobs_dir = jobs_dir; dcfg.tools_dir = tools_dir; dcfg.data_root = data_root;
        dcfg.session_id = "sess_shed_dynamic"; dcfg.operator_id = "op_u6c"; dcfg.initial_model_id = "r6";
        dcfg.cycle_sleep_us = 1000u; dcfg.d1_decimation_stride = 1u; dcfg.disk_probe_fn = &DynamicPhaseDiskProbe;
        ControllerDaemonHost daemon(dcfg);
        ASSERT_EQ(daemon.StartAsync(), DaemonStatus::OK);
        zmq::context_t cctx(1); zmq::socket_t req(cctx, zmq::socket_type::req);
        req.set(zmq::sockopt::linger, 0); req.set(zmq::sockopt::rcvtimeo, 3000); req.set(zmq::sockopt::sndtimeo, 3000);
        req.connect(daemon.BoundRepEndpoint());
        HomeAndSetAuto(req);
        ASSERT_EQ(SendReq(req, "ARM_VLA_STREAM", {{"lane", "ACTIVE_LEAF_SKILL"}, {"operator_confirmed", true}, {"enable_contact_wall", true}, {"contact_wall_preset", "COMPLIANT_PAD"}, {"wall_offset_z_mm", -0.2}}, "dyn_arm")["type"], "VLA_STREAM_ARMED");
        std::this_thread::sleep_for(std::chrono::milliseconds(55));
        g_dyn_disk_phase.store(1, std::memory_order_release);  // >90% full -> trigger shedding
        std::this_thread::sleep_for(std::chrono::milliseconds(90));
        g_dyn_disk_phase.store(0, std::memory_order_release);  // recover <90% -> resume logging
        std::this_thread::sleep_for(std::chrono::milliseconds(90));
        ASSERT_EQ(SendReq(req, "DISARM_VLA_STREAM", nlohmann::json::object(), "dyn_dis")["type"], "VLA_STREAM_DISARMED");
        const auto dl = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
        while (std::chrono::steady_clock::now() < dl && SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "dyn_s")["payload"].value("runner_state", "") != "IDLE")
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        ASSERT_EQ(SendReq(req, "GET_VLA_STREAM_STATE", nlohmann::json::object(), "dyn_chk")["payload"].value("runner_state", ""), "IDLE");
        req.close();
        ASSERT_EQ(daemon.Stop(), DaemonStatus::OK);

        const fs::path sdir = data_root / "sessions" / dcfg.session_id;
        std::ifstream hin(sdir / "dataplane_health.json", std::ios::binary);
        ASSERT_TRUE(hin.is_open());
        const auto hdoc = nlohmann::json::parse(hin);
        EXPECT_GT(hdoc.value("dropped_d1_records", 0ULL), 0ULL);
        EXPECT_FALSE(hdoc.value("d1_shedding_active", true));

        std::vector<JointStateRecord> d1_rows;
        std::vector<ForceTorqueRecord> d2_rows;
        ASSERT_EQ(JointStateLogger::ReadSessionRecordsJsonl(sdir, d1_rows), LogStatus::OK);
        ASSERT_EQ(ForceTorqueLogger::ReadRecordsJsonl(sdir / "force_d2.jsonl", d2_rows), LogStatus::OK);
        ASSERT_GE(d2_rows.size(), 10u);
        std::vector<uint64_t> d1_ts;
        d1_ts.reserve(d1_rows.size());
        for (const auto& r : d1_rows) d1_ts.push_back(r.ts_ns);
        // Every logged D2 timestamp MUST match a non-shed D1 timestamp (0 ns skew; 0 D2 writes during >90% shedding!)
        for (const auto& r : d2_rows) {
            EXPECT_EQ(r.frame, "base");
            EXPECT_TRUE(std::binary_search(d1_ts.begin(), d1_ts.end(), r.ts_ns));
        }
    }
}
