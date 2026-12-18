#include "robotcontroller/planning/CellSafetyPayloadAndBundle.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;

std::filesystem::path MakeScratchDir(const std::string& sub) {
    const auto tag = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    auto p = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) / (sub + "_" + tag);
    std::filesystem::create_directories(p);
    return p;
}

robotcore::safety::RatedPayloadEnvelopePod DefaultEnv() {
    return {10.0, 25.0, 35.0, 35.0, 0.80, 0.25};
}
}  // namespace

TEST(CellSafetyPayloadBundleUnit, StagedToolPayloadRegistryOverloadUnverifiedAndCorruptFailClosed) {
    const auto dir = MakeScratchDir("u4_payload_reg");
    planning::ToolPayloadRegistry reg(dir);
    const auto env = DefaultEnv();

    planning::ToolPayloadRecord rec{"torch_mig_500a", {}};
    rec.payload.mass_kg = 6.5;
    rec.payload.cog_xyz_mm = {30.0, -20.0, 140.0};
    rec.payload.principal_inertia_kgm2 = {0.06, 0.06, 0.03};
    rec.payload.load_verified = false;

    robotcore::safety::PayloadEvaluationPod ev{}; uint64_t rev = 0;
    EXPECT_EQ(reg.UpsertToolPayload("ma2010", env, rec, ev, &rev), planning::PayloadRegistryStatus::UNVERIFIED_LOAD);
    EXPECT_EQ(rev, 1ULL);
    EXPECT_TRUE(std::filesystem::exists(dir / "ma2010" / "payload_rev_000001.json"));

    robotcore::safety::RatedPayloadEnvelopePod disk_env{}; planning::ToolPayloadRecord disk_rec{};
    robotcore::safety::PayloadEvaluationPod disk_ev{}; uint64_t disk_rev = 0;
    EXPECT_EQ(reg.EvaluateToolFromDisk("ma2010", "torch_mig_500a", disk_env, disk_rec, disk_ev, &disk_rev),
              planning::PayloadRegistryStatus::UNVERIFIED_LOAD);
    EXPECT_EQ(disk_rev, 1ULL);

    rec.payload.load_verified = true;
    ASSERT_EQ(reg.UpsertToolPayload("ma2010", env, rec, ev, &rev), planning::PayloadRegistryStatus::OK);
    EXPECT_EQ(rev, 2ULL);
    EXPECT_TRUE(std::filesystem::exists(dir / "ma2010" / "payload_rev_000001.json"));
    EXPECT_TRUE(std::filesystem::exists(dir / "ma2010" / "payload_rev_000002.json"));
    ASSERT_EQ(reg.EvaluateToolFromDisk("ma2010", "torch_mig_500a", disk_env, disk_rec, disk_ev, &disk_rev),
              planning::PayloadRegistryStatus::OK);
    EXPECT_EQ(disk_rev, 2ULL);
    EXPECT_EQ(disk_ev.verdict, robotcore::safety::PayloadVerdict::VALID);
    EXPECT_GT(disk_ev.velocity_scale, 0.25);

    auto over = rec; over.tcp_id = "heavy_servo_gun"; over.payload.mass_kg = 14.5;
    EXPECT_EQ(reg.UpsertToolPayload("ma2010", env, over, ev, &rev), planning::PayloadRegistryStatus::PAYLOAD_OVERLOAD);
    EXPECT_FALSE(std::filesystem::exists(dir / "ma2010" / "payload_rev_000003.json"));

    { std::ofstream bad(dir / "ma2010" / "payload_rev_000003.json", std::ios::binary); bad << "{corrupt_json"; }
    EXPECT_EQ(reg.EvaluateToolFromDisk("ma2010", "torch_mig_500a", disk_env, disk_rec, disk_ev, &disk_rev),
              planning::PayloadRegistryStatus::CORRUPT_REGISTRY);
}

TEST(CellSafetyPayloadBundleUnit, FourModeFenceMatrixAndAutExtKss617HandshakeShipping1025AndPgnoModes) {
    planning::CellModeAndAutExtEngine eng;
    planning::CellSafetyInputs safe{false, true, false, true, 240.0};

    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::MANUAL_T1, safe), planning::CellGateVerdict::PERMITTED);
    safe.commanded_tcp_speed_mm_s = 250.5;
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::MANUAL_T1, safe), planning::CellGateVerdict::T1_SPEED_EXCEEDED);
    safe.commanded_tcp_speed_mm_s = 120.0; safe.deadman_pressed = false;
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::MANUAL_T1, safe), planning::CellGateVerdict::DEADMAN_RELEASED);

    safe.deadman_pressed = true;
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::MANUAL_T2, safe), planning::CellGateVerdict::USER_SAF_OPEN);
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::AUTO, safe), planning::CellGateVerdict::USER_SAF_OPEN);
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::EXT, safe), planning::CellGateVerdict::USER_SAF_OPEN);

    safe.user_saf_closed = true;
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::AUTO, safe), planning::CellGateVerdict::PERMITTED);
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::EXT, safe), planning::CellGateVerdict::AUT_EXT_NOT_READY);

    planning::AutExtConfig cfg{1025, true, planning::PgnoType::BCD, 8, planning::PgnoParityMode::EVEN, {{23, "weld_pipe_23"}, {7, "weld_flange_07"}}};
    EXPECT_EQ(eng.Configure(cfg), planning::AutExtFaultCode::SHIPPING_1025_MOVE_ENABLE_BLOCKED);

    cfg.move_enable_input_index = 15;
    ASSERT_EQ(eng.Configure(cfg), planning::AutExtFaultCode::NONE);

    uint16_t pg = 0; std::string jid;
    EXPECT_EQ(eng.DecodeAndValidatePgno(0x23u, false, pg, jid), planning::AutExtFaultCode::PGNO_PARITY_ERROR);
    EXPECT_EQ(eng.DecodeAndValidatePgno(0x2Au, true, pg, jid), planning::AutExtFaultCode::PGNO_DECODE_ERROR);
    EXPECT_EQ(eng.DecodeAndValidatePgno(0x19u, true, pg, jid), planning::AutExtFaultCode::PGNO_NOT_ALLOWLISTED);
    ASSERT_EQ(eng.DecodeAndValidatePgno(0x23u, true, pg, jid), planning::AutExtFaultCode::NONE);
    EXPECT_EQ(pg, 23u); EXPECT_EQ(jid, "weld_pipe_23");

    planning::CellModeAndAutExtEngine one_eng;
    auto one_cfg = cfg; one_cfg.pgno_type = planning::PgnoType::ONE_OF_N; one_cfg.pgno_parity = planning::PgnoParityMode::ODD; one_cfg.allowlist = {{3, "slot_three"}};
    ASSERT_EQ(one_eng.Configure(one_cfg), planning::AutExtFaultCode::NONE);
    EXPECT_EQ(one_eng.DecodeAndValidatePgno(0x06u, true, pg, jid), planning::AutExtFaultCode::PGNO_DECODE_ERROR);
    ASSERT_EQ(one_eng.DecodeAndValidatePgno(0x04u, false, pg, jid), planning::AutExtFaultCode::NONE);
    EXPECT_EQ(pg, 3u);

    planning::AutExtPlcInputs plc{}; plc.move_enable = true; plc.drives_off_n = false;
    EXPECT_EQ(eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc).fault_code, planning::AutExtFaultCode::DRIVES_OFF_ACTIVE);
    plc.drives_off_n = true; plc.drives_on = true;
    EXPECT_TRUE(eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc).peri_rdy);
    plc.drives_on = false; plc.conf_mess = true;
    const auto s_rdy = eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc);
    EXPECT_FALSE(s_rdy.stopmess); EXPECT_TRUE(s_rdy.pgno_req);
    EXPECT_EQ(eng.EvaluateMotionGate(jobs::OperationMode::EXT, safe), planning::CellGateVerdict::PERMITTED);

    plc.conf_mess = false; plc.pgno_bits = 0x23u; plc.pgno_parity_bit = true; plc.pgno_valid = true;
    (void)eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc);
    plc.ext_start = true;
    const auto s_go = eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc);
    EXPECT_TRUE(s_go.start_triggered); EXPECT_TRUE(s_go.pro_act); EXPECT_EQ(s_go.selected_job_id, "weld_pipe_23");
    EXPECT_FALSE(eng.StepPlcHandshake(jobs::OperationMode::EXT, safe, plc, true).start_triggered);
}

TEST(CellSafetyPayloadBundleUnit, SupportBundleAtomicSha256ManifestTamperDetectionAndSafetyLogImmutability) {
    EXPECT_EQ(planning::ComputeSha256Hex("abc", 3), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    const auto root = MakeScratchDir("u4_bundle"), data_root = root / "data", sess_dir = data_root / "sessions" / "sess_01", bundle_dir = root / "export_01";
    std::filesystem::create_directories(sess_dir);
    const std::string crit_txt = "{\"violation\":\"ESTOP\"}\n", sess_txt = "{\"violation\":\"VEL_CLAMP\"}\n";
    { std::ofstream f(data_root / "critical_safety.jsonl", std::ios::binary); f << crit_txt; }
    { std::ofstream f(sess_dir / "safety_events.jsonl", std::ios::binary); f << sess_txt; }

    planning::SupportBundleInput in{};
    in.bundle_id = "diag_20261127"; in.robot_model_id = "ma2010"; in.active_tcp_id = "torch_default";
    in.exported_ts_ns = 123456789ULL; in.payload_revision = 2ULL; in.data_root = data_root; in.session_dir = sess_dir;
    in.timing_stats.valid = true; in.timing_stats.p99_jitter_ns = 18000ULL;

    ASSERT_EQ(planning::SupportBundleExporter::ExportBundle(bundle_dir, in), planning::PayloadRegistryStatus::OK);
    ASSERT_EQ(planning::SupportBundleExporter::VerifyBundleManifest(bundle_dir), planning::PayloadRegistryStatus::OK);

    std::ifstream c_in(data_root / "critical_safety.jsonl", std::ios::binary);
    std::string c_after((std::istreambuf_iterator<char>(c_in)), std::istreambuf_iterator<char>());
    EXPECT_EQ(c_after, crit_txt);

    { std::ofstream tam(bundle_dir / "cycle_timing.json", std::ios::binary | std::ios::app); tam << " "; }
    EXPECT_EQ(planning::SupportBundleExporter::VerifyBundleManifest(bundle_dir), planning::PayloadRegistryStatus::CORRUPT_REGISTRY);
}

TEST(CellSafetyPayloadBundlePropertyFuzzAndTiming, SafetyInvariants5kFuzzAndSub150UsTiming) {
    planning::CellModeAndAutExtEngine eng;
    planning::AutExtConfig cfg{12, true, planning::PgnoType::BINARY, 8, planning::PgnoParityMode::EVEN, {{1, "job_a"}, {5, "job_b"}, {42, "job_c"}}};
    ASSERT_EQ(eng.Configure(cfg), planning::AutExtFaultCode::NONE);

    std::mt19937_64 rng(20261127ULL);
    std::vector<double> lat_us; lat_us.reserve(5000);
    for (std::size_t i = 0; i < 5000u; ++i) {
        const uint64_t r = rng();
        const auto mode = static_cast<jobs::OperationMode>(r & 0x3u);
        planning::CellSafetyInputs sin{((r >> 2) & 1u) != 0u, ((r >> 3) & 1u) != 0u, ((r >> 4) & 7u) == 0u, ((r >> 7) & 7u) != 0u,
                                       (i % 97u == 0u) ? std::numeric_limits<double>::quiet_NaN() : static_cast<double>((r >> 10) % 600u)};
        planning::AutExtPlcInputs pin{((r >> 20) & 1u) != 0u, ((r >> 21) & 1u) != 0u, ((r >> 22) & 1u) != 0u, ((r >> 23) & 1u) != 0u,
                                      ((r >> 24) & 1u) != 0u, ((r >> 25) & 1u) != 0u, ((r >> 26) & 1u) != 0u, static_cast<uint16_t>((r >> 32) & 0x1FFu)};

        const auto t0 = std::chrono::steady_clock::now();
        const auto snap = eng.StepPlcHandshake(mode, sin, pin, ((r >> 27) & 1u) != 0u);
        const auto gv = eng.EvaluateMotionGate(mode, sin);
        const auto t1 = std::chrono::steady_clock::now();
        lat_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());

        if (!std::isfinite(sin.commanded_tcp_speed_mm_s) || sin.estop_active || !sin.payload_gate_ok)
            EXPECT_NE(gv, planning::CellGateVerdict::PERMITTED);
        if (mode != jobs::OperationMode::MANUAL_T1 && !sin.user_saf_closed) {
            EXPECT_NE(gv, planning::CellGateVerdict::PERMITTED);
            EXPECT_FALSE(snap.start_triggered);
        }
        if (mode == jobs::OperationMode::MANUAL_T1 && (sin.commanded_tcp_speed_mm_s > 250.0 || !sin.deadman_pressed))
            EXPECT_NE(gv, planning::CellGateVerdict::PERMITTED);
        if (snap.start_triggered) {
            EXPECT_EQ(mode, jobs::OperationMode::EXT);
            EXPECT_TRUE(sin.user_saf_closed && !sin.estop_active && sin.payload_gate_ok);
            EXPECT_TRUE(pin.move_enable && pin.drives_off_n && pin.ext_start);
            EXPECT_TRUE(snap.selected_job_id == "job_a" || snap.selected_job_id == "job_b" || snap.selected_job_id == "job_c");
        }
    }
    std::sort(lat_us.begin(), lat_us.end());
    EXPECT_LT(lat_us[static_cast<std::size_t>(0.99 * static_cast<double>(lat_us.size()))], 150.0);
}
