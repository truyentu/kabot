#include "robotcontroller/adapters/MailboxFeedbackPort.hpp"
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include "robotcontroller/welding/WeldProcessController.hpp"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <vector>

namespace {
using namespace robotcontroller::dataplane;
using namespace robotcontroller::jobs;
using namespace robotcontroller::welding;

std::atomic<uint64_t> g_u3_seq{1ULL};
std::filesystem::path MakeScratch(const char* tag) {
    return std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
           ("e4u3_" + std::string(tag) + "_" + std::to_string(DefaultMonotonicNowNs()) + "_" + std::to_string(g_u3_seq.fetch_add(1ULL)));
}
robotcore::config::RobotPackage LoadValidPkg() {
    robotcore::config::RobotPackage pkg{};
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    EXPECT_TRUE(robotcore::config::LoadRobotPackage(std::string(yaml.begin(), yaml.end()), pkg).ok);
    return pkg;
}
WeldRecipe MakeValidRecipe() {
    WeldRecipe r{}; r.recipe_id = "mig_er70s6_4mm";
    r.wire_feed_mm_min = 6500.0; r.voltage_v = 21.5; r.current_a = 185.0; r.travel_speed_mm_s = 12.0;
    r.crater_wire_feed_mm_min = 4200.0; r.crater_voltage_v = 18.0;
    r.preflow_ns = 3000000ULL; r.ignition_timeout_ns = 15000000ULL;
    r.crater_fill_ns = 4000000ULL; r.postflow_ns = 5000000ULL; r.stale_feedback_ns = 6000000ULL;
    return r;
}
class FuzzFeedbackPort final : public IWeldProcessPort {
public:
    WeldProcessFeedback fb{}; WeldCommandOutput last_cmd{};
    WeldProcessFeedback ReadProcessFeedback(uint64_t) noexcept override { return fb; }
    void ApplyWeldCommand(const WeldCommandOutput& cmd, uint64_t) noexcept override { last_cmd = cmd; }
};

TEST(WeldProcessControllerR3Test, UnitLifecycleDryRunFaultCutoffsWeaveAndD3Logger) {
    const auto pkg = LoadValidPkg();
    SimulatedWeldProcessPort port; port.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController ctrl(port);

    WeldRecipe bad = MakeValidRecipe(); bad.wire_feed_mm_min = pkg.safety.wire_feed_max_mm_min + 10.0;
    EXPECT_EQ(ctrl.ConfigureRecipe(bad, pkg.safety), WeldStatus::SAFETY_LIMIT_EXCEEDED);
    bad = MakeValidRecipe(); bad.travel_speed_mm_s = pkg.safety.travel_speed_max_mm_s + 5.0;
    EXPECT_EQ(ctrl.ConfigureRecipe(bad, pkg.safety), WeldStatus::SAFETY_LIMIT_EXCEEDED);
    bad = MakeValidRecipe(); bad.crater_voltage_v = 0.0;
    EXPECT_EQ(ctrl.ConfigureRecipe(bad, pkg.safety), WeldStatus::INVALID_RECIPE);

    const WeldRecipe rec = MakeValidRecipe();
    ASSERT_EQ(ctrl.ConfigureRecipe(rec, pkg.safety), WeldStatus::OK);
    ASSERT_EQ(ctrl.ConfigureWeave({WeavePattern::SINUSOIDAL, 10.0, 4.0, {1.0, 0.0, 0.0}}, pkg.safety), WeldStatus::OK);
    bad = rec; bad.travel_speed_mm_s = 90.0;
    EXPECT_EQ(ctrl.ConfigureRecipe(bad, pkg.safety), WeldStatus::SAFETY_LIMIT_EXCEEDED);
    ASSERT_EQ(ctrl.ConfigureWeave({WeavePattern::NONE, 0.0, 10.0, {0.0, 1.0, 0.0}}, pkg.safety), WeldStatus::OK);

    WeldMotionContext t1_ctx{OperationMode::MANUAL_T1, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false};
    EXPECT_EQ(ctrl.RequestArcStart(10000000ULL, t1_ctx), WeldStatus::MODE_FORBIDDEN);
    t1_ctx.dry_run = true; ASSERT_EQ(ctrl.RequestArcStart(10000000ULL, t1_ctx), WeldStatus::OK);
    for (uint64_t k = 1; k <= 8; ++k) {
        ASSERT_EQ(ctrl.StepCycle(10000000ULL + k * 1000000ULL, t1_ctx), WeldStatus::OK);
        EXPECT_FALSE(ctrl.LastCommand().arc_enable_cmd || ctrl.LastFeedback().arc_established);
    }
    ASSERT_EQ(ctrl.RequestArcStop(19000000ULL), WeldStatus::OK);
    EXPECT_EQ(ctrl.State(), WeldState::IDLE);

    WeldProcessLogger d3(MakeScratch("d3_unit"));
    const WeldMotionContext auto_ctx{OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false};
    const WeldMotionContext idle_safe{OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false};
    uint64_t now = 20000000ULL;
    ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    bool saw_ign = false, saw_arc = false, saw_crater = false, saw_post = false;
    for (int step = 0; step < 22; ++step) {
        now += 1000000ULL;
        if (step == 11) ASSERT_EQ(ctrl.RequestArcStop(now), WeldStatus::OK);
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
        saw_ign |= (ctrl.State() == WeldState::IGNITING);
        if (ctrl.State() == WeldState::ARC_ACTIVE) { saw_arc = true; EXPECT_NE(ctrl.LastCommand().requested_current_a, ctrl.LastFeedback().measured_current_a); }
        if (ctrl.State() == WeldState::POSTFLOW) { saw_post = true; EXPECT_EQ(ctrl.ClearFaultWhenSafe(now, idle_safe), WeldStatus::BUSY); }
        saw_crater |= (ctrl.State() == WeldState::CRATER_FILL);
        const auto& c = ctrl.LastCommand(); const auto& f = ctrl.LastFeedback();
        ASSERT_EQ(d3.AppendRecord({now, c.seq, ctrl.State(), ctrl.LastFaultCode(), f.arc_established, c.gas_valve_cmd, false, c.dry_run_active,
                                   c.requested_wire_feed_mm_min, f.measured_wire_feed_mm_min, c.requested_voltage_v, f.measured_voltage_v,
                                   c.requested_current_a, f.measured_current_a, c.requested_travel_speed_mm_s, 0.0}), LogStatus::OK);
    }
    EXPECT_TRUE(saw_ign && saw_arc && saw_crater && saw_post && ctrl.State() == WeldState::IDLE);
    EXPECT_EQ(d3.AppendRecord({now - 1ULL, 99u}), LogStatus::NON_MONOTONIC_TIMESTAMP);
    WeldProcessRecord bad_rec{now + 1ULL, 100u}; bad_rec.state = static_cast<WeldState>(99u);
    EXPECT_EQ(d3.AppendRecord(bad_rec), LogStatus::INVALID_ARGUMENT);
    ASSERT_EQ(d3.WriteSessionReport("sess_w1", rec.recipe_id, "job_w1", "sha256:abc"), LogStatus::OK);
    EXPECT_EQ(d3.WriteSessionReport("sess_w1", rec.recipe_id, "job_w1", "sha256:abc"), LogStatus::IO_ERROR);
    std::vector<WeldProcessRecord> read_back;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(d3.JsonlPath(), read_back), LogStatus::OK);
    EXPECT_EQ(read_back.size(), 22u);
    std::ifstream rep_in(d3.ReportPath(), std::ios::binary);
    const auto rep_json = nlohmann::json::parse(rep_in, nullptr, false);
    ASSERT_TRUE(rep_json.is_object() && rep_json.value("arc_on_time_s", 0.0) > 0.0 && !rep_json["missing_streams"].empty());
    const auto bad_jsonl = MakeScratch("bad_d3") / "bad.jsonl"; std::filesystem::create_directories(bad_jsonl.parent_path());
    { std::ofstream bo(bad_jsonl, std::ios::binary); bo << "{\"schema_version\":123,\"seq\":999999999999}\n"; }
    EXPECT_EQ(WeldProcessLogger::ReadRecordsJsonl(bad_jsonl, read_back), LogStatus::PARSE_ERROR);
    EXPECT_EQ(read_back.size(), 22u);

    auto reachArcActive = [&]() {
        now += 10000000ULL; ASSERT_EQ(ctrl.ClearFaultWhenSafe(now, idle_safe), WeldStatus::OK);
        ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
        for (int i = 0; i < 8 && ctrl.State() != WeldState::ARC_ACTIVE; ++i) { now += 1000000ULL; ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK); }
        ASSERT_EQ(ctrl.State(), WeldState::ARC_ACTIVE);
    };
    auto expectCut = [&](WeldFaultCode fc) {
        EXPECT_EQ(ctrl.State(), WeldState::FAULT_LATCHED); EXPECT_EQ(ctrl.LastFaultCode(), fc);
        EXPECT_FALSE(ctrl.LastCommand().arc_enable_cmd || ctrl.LastCommand().gas_valve_cmd);
    };
    reachArcActive();
    WeldMotionContext hold_ctx = auto_ctx; hold_ctx.speed_override = 0.0; now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, hold_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::FEED_HOLD_ABORT);
    EXPECT_EQ(ctrl.ClearFaultWhenSafe(now + 1000ULL, auto_ctx), WeldStatus::NOT_READY);
    WeldMotionContext flt_idle = idle_safe; flt_idle.estop_active = true;
    EXPECT_EQ(ctrl.ClearFaultWhenSafe(now + 2000ULL, flt_idle), WeldStatus::NOT_READY);
    port.SetForceArcContactorWelded(true); EXPECT_EQ(ctrl.ClearFaultWhenSafe(now + 3000ULL, idle_safe), WeldStatus::NOT_READY); port.SetForceArcContactorWelded(false);

    reachArcActive(); port.SetSimulatedArcLoss(true); now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::ARC_LOSS); port.SetSimulatedArcLoss(false);
    reachArcActive(); now += 1000000ULL; ASSERT_EQ(ctrl.RequestArcStop(now), WeldStatus::OK); ASSERT_EQ(ctrl.State(), WeldState::CRATER_FILL);
    port.SetSimulatedArcLoss(true); now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::ARC_LOSS); port.SetSimulatedArcLoss(false);
    reachArcActive(); port.SetGasPressureOk(false); now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::GAS_LOSS);
    EXPECT_EQ(ctrl.ClearFaultWhenSafe(now + 1000ULL, idle_safe), WeldStatus::NOT_READY); port.SetGasPressureOk(true);
    reachArcActive(); port.SetPowerSourceFault(true); now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::POWER_SOURCE_FAULT); port.SetPowerSourceFault(false);
    reachArcActive(); port.SetStaleFeedbackLagNs(rec.stale_feedback_ns + 1000000ULL); now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::STALE_FEEDBACK); port.SetStaleFeedbackLagNs(0);
    reachArcActive(); EXPECT_EQ(ctrl.StepCycle(now - 1ULL, auto_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::STALE_FEEDBACK);
    reachArcActive(); WeldMotionContext estop_ctx = auto_ctx; estop_ctx.estop_active = true; now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, estop_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::MOTION_SAFETY_FAULT);
    reachArcActive(); WeldMotionContext mode_ctx = auto_ctx; mode_ctx.mode = OperationMode::MANUAL_T1; now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, mode_ctx), WeldStatus::FAULT_LATCHED); expectCut(WeldFaultCode::MODE_VIOLATION);
    now += 10000000ULL; ASSERT_EQ(ctrl.ClearFaultWhenSafe(now, idle_safe), WeldStatus::OK);
    port.SetIgnitionDelayNs(100000000ULL); ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    for (int i = 0; i < 25 && ctrl.State() != WeldState::FAULT_LATCHED; ++i) { now += 1000000ULL; (void)ctrl.StepCycle(now, auto_ctx); }
    expectCut(WeldFaultCode::ARC_IGNITION_TIMEOUT); port.SetIgnitionDelayNs(2000000ULL);

    robotcontroller::adapters::MailboxFeedbackPort fb_port; MotionSimRunner runner(fb_port);
    const auto yaml = (std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR) / "robot_package_e2_valid.yaml").u8string();
    ASSERT_EQ(runner.LoadRobotPackageFromFile(std::string(yaml.begin(), yaml.end())), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(), MotionStatus::OK); ASSERT_EQ(runner.RunUntilSettled(), MotionStatus::OK);
    JobManager jm(runner);
    ASSERT_EQ(jm.SetActiveToolSnapshot({"welding_torch", "base", pkg.safety.tcp_xyz_mm, pkg.safety.tcp_rpy_rad}), JobStatus::OK);
    ASSERT_EQ(jm.RecordCurrentWaypoint(WaypointKind::CARTESIAN, 0.25), JobStatus::OK);
    const auto teach_path = MakeScratch("weave_seed") / "seed.json";
    ASSERT_EQ(jm.SaveRecordedTeachJob("seed_job", teach_path), JobStatus::OK);
    WaypointJob seed_job{}; ASSERT_EQ(JobManager::ReadJobFromFile(teach_path, seed_job), JobStatus::OK);
    WaypointSpec s0 = seed_job.waypoints.front(), s1 = s0; s1.pos_mm[1] += 24.0;
    for (double& q : s1.quat_wxyz) q = -q;
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    for (WeavePattern pat : {WeavePattern::SINUSOIDAL, WeavePattern::TRIANGULAR}) {
        std::vector<WaypointSpec> wps;
        ASSERT_EQ(GenerateWeaveWaypoints(s0, s1, {pat, 2.0, 12.0, {1.0, 0.0, 0.0}}, pkg.safety, 10.0, false, wps), WeldStatus::OK);
        ASSERT_GE(wps.size(), 4u);
        for (std::size_t a = 0; a < 3; ++a) EXPECT_DOUBLE_EQ(wps.back().pos_mm[a], s1.pos_mm[a]);
        WaypointJob job{"weave_job", pkg.kinematics.name, "welding_torch", "base", {s0}};
        job.waypoints.insert(job.waypoints.end(), wps.begin(), wps.end());
        EXPECT_EQ(jm.LoadAndPreflightJob(job), JobStatus::OK);
    }
    std::vector<WaypointSpec> bad_wps;
    EXPECT_EQ(GenerateWeaveWaypoints(s0, s1, {WeavePattern::SINUSOIDAL, 2.0, 12.0, {0.0, 1000.0, 1e-5}}, pkg.safety, 10.0, false, bad_wps), WeldStatus::INVALID_WEAVE);
    WaypointSpec huge = s1; huge.pos_mm[1] = 1e25;
    EXPECT_EQ(GenerateWeaveWaypoints(s0, huge, {WeavePattern::SINUSOIDAL, 2.0, 12.0, {1.0, 0.0, 0.0}}, pkg.safety, 10.0, false, bad_wps), WeldStatus::INVALID_WEAVE);
    EXPECT_EQ(GenerateWeaveWaypoints(s0, s1, {WeavePattern::SINUSOIDAL, 5.0, 15.0, {1.0, 0.0, 0.0}}, pkg.safety, 200.0, true, bad_wps), WeldStatus::SAFETY_LIMIT_EXCEEDED);
}

TEST(WeldProcessControllerR3Test, Property5000CyclesFuzz2000AndTiming50000) {
    const auto pkg = LoadValidPkg();
    SimulatedWeldProcessPort port; port.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController ctrl(port);
    WeldRecipe rec = MakeValidRecipe(); rec.preflow_ns = 2000000ULL;
    ASSERT_EQ(ctrl.ConfigureRecipe(rec, pkg.safety), WeldStatus::OK);

    std::mt19937 rng(0xE4035AFEu);
    uint64_t now = 100000000ULL;
    std::size_t arc_cmd_hits = 0, arc_est_hits = 0;
    WeldMotionContext ep_ctx{OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 0.9, false, false, false};
    bool ep_gas = true, ep_pflt = false;
    WeldProcessLogger prop_d3(MakeScratch("d3_prop"));
    for (int i = 0; i < 5000; ++i) {
        now += 1000000ULL;
        if ((i % 12) == 0) {
            const uint32_t r = rng();
            if ((r % 2u) == 0u) {
                ep_gas = true; ep_pflt = false; ep_ctx = {OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 0.85, false, false, false};
            } else {
                ep_gas = (r & 3u) != 0u; ep_pflt = (r & 7u) == 0u;
                ep_ctx = {(r & 8u) ? OperationMode::AUTO : OperationMode::MANUAL_T1, (r & 16u) ? RunnerState::TRAJECTORY_ACTIVE : RunnerState::IDLE,
                          (r & 32u) ? 0.0 : ((r & 512u) ? 1.5 : 0.8), (r & 64u) != 0u, (r & 128u) != 0u, (r & 256u) != 0u};
            }
            if (ctrl.State() == WeldState::FAULT_LATCHED) {
                port.SetGasPressureOk(true); port.SetPowerSourceFault(false);
                (void)ctrl.ClearFaultWhenSafe(now, {OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false});
            }
            port.SetGasPressureOk(ep_gas); port.SetPowerSourceFault(ep_pflt);
            if (ctrl.State() == WeldState::IDLE) (void)ctrl.RequestArcStart(now, ep_ctx);
        }
        (void)ctrl.StepCycle(now, ep_ctx);
        const auto& c = ctrl.LastCommand(); const auto& f = ctrl.LastFeedback();
        if (c.arc_enable_cmd) {
            ++arc_cmd_hits;
            EXPECT_TRUE(ep_ctx.mode == OperationMode::AUTO && ep_ctx.runner_state == RunnerState::TRAJECTORY_ACTIVE && ep_ctx.speed_override > 0.0 && ep_ctx.speed_override <= 1.0);
            EXPECT_FALSE(ep_ctx.estop_active || ep_ctx.drive_fault_active || ep_ctx.dry_run || !ep_gas || ep_pflt);
        }
        if (!f.arc_established) EXPECT_DOUBLE_EQ(f.measured_current_a, 0.0);
        else {
            ++arc_est_hits; EXPECT_NE(c.requested_current_a, f.measured_current_a);
            if (arc_est_hits <= 20u) {
                ASSERT_EQ(prop_d3.AppendRecord({now, c.seq, ctrl.State(), ctrl.LastFaultCode(), true, c.gas_valve_cmd, false, false,
                                                c.requested_wire_feed_mm_min, f.measured_wire_feed_mm_min, c.requested_voltage_v,
                                                f.measured_voltage_v, c.requested_current_a, f.measured_current_a, c.requested_travel_speed_mm_s, 0.0}), LogStatus::OK);
            }
        }
    }
    ASSERT_GT(arc_cmd_hits, 1000u); ASSERT_GT(arc_est_hits, 500u);
    std::vector<WeldProcessRecord> prop_recs;
    ASSERT_EQ(WeldProcessLogger::ReadRecordsJsonl(prop_d3.JsonlPath(), prop_recs), LogStatus::OK);
    for (const auto& pr : prop_recs) EXPECT_NE(pr.requested_current_a, pr.measured_current_a);

    const double badVals[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                              -std::numeric_limits<double>::infinity(), -50.0, 0.0, 1e200};
    FuzzFeedbackPort fz_port; WeldProcessController fz_ctrl(fz_port);
    ASSERT_EQ(fz_ctrl.ConfigureRecipe(rec, pkg.safety), WeldStatus::OK);
    const WeldMotionContext auto_ctx{OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false};
    std::vector<WaypointSpec> fz_wps;
    for (int i = 0; i < 2000; ++i) {
        WeldRecipe fzr = rec; fzr.wire_feed_mm_min = badVals[rng() % 6u]; fzr.voltage_v = badVals[rng() % 6u];
        EXPECT_NE(ValidateWeldRecipe(fzr, pkg.safety), WeldStatus::OK);
        EXPECT_NE(ValidateWeaveConfig({WeavePattern::TRIANGULAR, badVals[rng() % 6u], badVals[rng() % 6u], {badVals[rng() % 6u], 1e200, 0.0}}, 12.0, pkg.safety), WeldStatus::OK);
        const double badCoord[] = {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), 1e25, -1e25, 1e200};
        const WaypointSpec p0{WaypointKind::CARTESIAN, {}, {400.0, 0.0, 300.0}, {1, 0, 0, 0}, 0.25};
        const WaypointSpec p1{WaypointKind::CARTESIAN, {}, {badCoord[rng() % 6u], 20.0, 300.0}, {1, 0, 0, 0}, 0.25};
        EXPECT_NE(GenerateWeaveWaypoints(p0, p1, {WeavePattern::SINUSOIDAL, 2.0, 10.0, {1, 0, 0}}, pkg.safety, 12.0, false, fz_wps), WeldStatus::OK);
        now += 1000000ULL; fz_port.fb = {now, 1u, true, false, false, 0.0, 0.0, 0.0};
        ASSERT_EQ(fz_ctrl.ClearFaultWhenSafe(now, {OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false}), WeldStatus::OK);
        ASSERT_EQ(fz_ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
        now += 1000000ULL; fz_port.fb = {(i % 4 == 0) ? 0ULL : now, 2u, true, false, true, badVals[i % 3], 21.0, 6000.0};
        EXPECT_EQ(fz_ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED);
        EXPECT_FALSE(fz_port.last_cmd.arc_enable_cmd);
    }

    port.SetGasPressureOk(true); port.SetPowerSourceFault(false); port.SetSimulatedArcLoss(false);
    now += 10000000ULL;
    if (ctrl.State() != WeldState::IDLE && ctrl.State() != WeldState::FAULT_LATCHED) ctrl.AbortArcImmediately(WeldFaultCode::FEED_HOLD_ABORT, now);
    now += 1000000ULL;
    ASSERT_EQ(ctrl.ClearFaultWhenSafe(now, {OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false}), WeldStatus::OK);
    ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    std::vector<double> step_us(50000);
    for (double& s : step_us) {
        now += 1000000ULL; const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
        s = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    }
    std::sort(step_us.begin(), step_us.end());
    std::printf("[WELD_CTRL_STEP_US] count=%zu p50_us=%.3f p99_us=%.3f arc_cmd_hits=%zu arc_est_hits=%zu\n",
                step_us.size(), step_us[25000], step_us[49500], arc_cmd_hits, arc_est_hits);
    EXPECT_LT(step_us[49500], 20.0);
}
}  // namespace
