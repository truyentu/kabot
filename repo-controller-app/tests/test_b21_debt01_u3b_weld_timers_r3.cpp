#include <gtest/gtest.h>
#include "robotcontroller/dataplane/WeldProcessLogger.hpp"
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/ipc/CellSharedContext.hpp"
#include "robotcontroller/ipc/ControllerDaemonHost.hpp"
#include "robotcontroller/ipc/PositionerRtcpCoordinator.hpp"
#include "robotcontroller/ipc/WeldWorkflowCoordinator.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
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
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;
using namespace robotcontroller::ipc;
using namespace robotcontroller::jobs;
using namespace robotcontroller::welding;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
std::atomic<uint64_t> g_u3b_seq{1ULL};

std::string FixturePath(const char* file) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + file;
}

std::filesystem::path MakeScratch(const char* tag) {
    const auto p = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                   ("u3b_" + std::string(tag) + "_" + std::to_string(dataplane::DefaultMonotonicNowNs()) + "_" +
                    std::to_string(g_u3b_seq.fetch_add(1ULL)));
    std::filesystem::create_directories(p);
    return p;
}

double MaxJointDiff(const std::array<double, 11>& a, const std::array<double, 11>& b, int nj = 6) noexcept {
    double m = 0.0;
    for (int j = 0; j < nj && j < 11; ++j) m = std::max(m, std::fabs(a[static_cast<std::size_t>(j)] - b[static_cast<std::size_t>(j)]));
    return m;
}

WeldRecipe MakeTimedRecipe(const std::string& id = "mig_u3b") {
    WeldRecipe r{};
    r.recipe_id = id;
    r.wire_feed_mm_min = 6000.0;
    r.voltage_v = 21.0;
    r.current_a = 180.0;
    r.travel_speed_mm_s = 16.0;
    r.crater_wire_feed_mm_min = 3600.0;
    r.crater_voltage_v = 17.5;
    r.preflow_ns = 12000000ULL;
    r.ignition_timeout_ns = 25000000ULL;
    r.crater_fill_ns = 10000000ULL;
    r.postflow_ns = 15000000ULL;
    r.arc_loss_timeout_ns = 0ULL;
    r.stale_feedback_ns = 8000000ULL;
    return r;
}

class ProgrammableWeldPort final : public IWeldProcessPort {
public:
    WeldProcessFeedback ReadProcessFeedback(uint64_t now_ns) noexcept override {
        if (custom_fb_enabled) {
            WeldProcessFeedback fb = custom_fb;
            fb.seq = ++fb_seq;
            return fb;
        }
        WeldProcessFeedback fb{};
        fb.ts_ns = (now_ns > stale_lag_ns) ? (now_ns - stale_lag_ns) : 0ULL;
        fb.seq = ++fb_seq;
        fb.gas_pressure_ok = gas_ok;
        fb.power_source_fault = power_fault;
        fb.arc_established = arc_was_enabled && gas_ok && !power_fault && !force_arc_loss &&
                             now_ns >= arc_enable_since_ns && (now_ns - arc_enable_since_ns) >= ignition_delay_ns;
        if (fb.arc_established) {
            fb.measured_wire_feed_mm_min = last_cmd.requested_wire_feed_mm_min * 0.99;
            fb.measured_voltage_v = last_cmd.requested_voltage_v * 0.99 + 0.1;
            fb.measured_current_a = last_cmd.requested_current_a * 0.98 + 1.0;
        }
        return fb;
    }

    void ApplyWeldCommand(const WeldCommandOutput& cmd, uint64_t now_ns) noexcept override {
        last_cmd = cmd;
        history.push_back(cmd);
        if (cmd.arc_enable_cmd && !cmd.dry_run_active) {
            if (!arc_was_enabled) {
                arc_enable_since_ns = now_ns;
                arc_was_enabled = true;
            }
        } else {
            arc_was_enabled = false;
            arc_enable_since_ns = 0ULL;
        }
    }

    WeldCommandOutput last_cmd{};
    std::vector<WeldCommandOutput> history;
    uint64_t ignition_delay_ns = 4000000ULL;
    uint64_t stale_lag_ns = 0ULL;
    uint64_t arc_enable_since_ns = 0ULL;
    uint32_t fb_seq = 0u;
    bool gas_ok = true;
    bool power_fault = false;
    bool force_arc_loss = false;
    bool arc_was_enabled = false;
    bool custom_fb_enabled = false;
    WeldProcessFeedback custom_fb{};
};

BurstProgramIr MakeWeldSeamIr(MotionSimRunner& runner, const ToolFrameSnapshot& tool, const WeldRecipe& rec,
                              bool with_switch = false, const std::string& sw_id = "r_fill", bool with_isr = false) {
    const auto q0 = runner.CurrentAllJointPositions();
    auto qm = q0;
    qm[0] += 0.04;
    qm[1] -= 0.02;
    auto qe = q0;
    qe[0] += 0.08;
    qe[1] -= 0.04;
    std::array<double, 3> xm{}, rm{}, xe{}, re{};
    EXPECT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, qm, xm, rm));
    EXPECT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, qe, xe, re));

    char buf[2048]{};
    if (with_isr) {
        std::snprintf(buf, sizeof(buf),
                      "DEF SEAM_ISR()\n"
                      "  INTERRUPT DECL 10 WHEN $IN[7]==TRUE DO BRAKE_ISR()\n"
                      "  INTERRUPT ON 10\n"
                      "  $VEL.CP = 0.080\n"
                      "  ArcStart(\"%s\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "  ArcEnd()\n"
                      "END\n"
                      "DEF BRAKE_ISR()\n"
                      "  INTERRUPT OFF 10\n"
                      "  BRAKE\n"
                      "  LIN_REL {X 0.0, Y 0.0, Z 6.0, A 0.0, B 0.0, C 0.0}\n"
                      "  RESUME\n"
                      "END\n",
                      rec.recipe_id.c_str(), xe[0], xe[1], xe[2], re[2] / kDegToRad, re[1] / kDegToRad, re[0] / kDegToRad);
    } else if (with_switch) {
        std::snprintf(buf, sizeof(buf),
                      "DEF SEAM_SW()\n"
                      "  $VEL.CP = 0.080\n"
                      "  ArcStart(\"%s\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "  ArcSwitch(\"%s\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "  ArcEnd()\n"
                      "END\n",
                      rec.recipe_id.c_str(), xm[0], xm[1], xm[2], rm[2] / kDegToRad, rm[1] / kDegToRad, rm[0] / kDegToRad,
                      sw_id.c_str(), xe[0], xe[1], xe[2], re[2] / kDegToRad, re[1] / kDegToRad, re[0] / kDegToRad);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "DEF SEAM_SIMPLE()\n"
                      "  $VEL.CP = 0.080\n"
                      "  ArcStart(\"%s\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "  ArcEnd()\n"
                      "END\n",
                      rec.recipe_id.c_str(), xe[0], xe[1], xe[2], re[2] / kDegToRad, re[1] / kDegToRad, re[0] / kDegToRad);
    }
    BurstProgramIr ir{};
    CompileDiagnostic diag{};
    EXPECT_EQ(CompileKrlToBurstIr({"u3b_seam", "SEAM", "", buf, 0}, ir, &diag), CompileStatus::OK) << diag.message;
    for (auto& blk : ir.blocks) {
        if (blk.kind == IrBlockKind::WELD_BARRIER && blk.weld.op == WeldBarrierOpKind::ARC_START) {
            blk.weld.has_inline_recipe = true;
            blk.weld.inline_recipe = rec;
        }
    }
    return ir;
}

std::string MakeIpcEnv(const char* ver, const std::string& type, int64_t& ts, nlohmann::json pl = nlohmann::json::object()) {
    ++ts;
    return nlohmann::json{{"schema_version", ver}, {"type", type}, {"correlation_id", "u3b-" + std::to_string(ts)},
                          {"ts_ms", ts}, {"payload", std::move(pl)}}.dump();
}

struct OpenedSessionLog {
    dataplane::SessionEventLogger ev_log;
    OpenedSessionLog(const std::filesystem::path& dp_dir, const std::string& tag) : ev_log(dp_dir) {
        dataplane::SessionConfig sc{"sess_" + tag, "robot_package_e2_valid", "welding_torch", "op", "j1", 0, false};
        EXPECT_EQ(ev_log.OpenSession(sc), dataplane::LogStatus::OK);
    }
};

struct U3bIpcHarness {
    std::filesystem::path base;
    OpenedSessionLog log_holder;
    dataplane::SessionEventLogger& ev_log;
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner{fb, &ev_log};
    JobManager jobs{runner};
    ProgrammableWeldPort wport{};
    IpcWorkspaceConfig ws{};
    WeldWorkflowCoordinator weld;
    CellSharedContext ctx;
    IpcDispatcher disp;
    int64_t ts = 1000;

    explicit U3bIpcHarness(const char* tag)
        : base(MakeScratch(tag)),
          log_holder(base / "dp", tag),
          ev_log(log_holder.ev_log),
          ws{std::filesystem::path(ROBOTCONTROLLER_FIXTURE_DIR), base / "jobs", base / "tools"},
          weld(runner, jobs, wport, ws, &ev_log),
          ctx(runner, jobs, &weld, ws, "", &ev_log, 150u, nullptr, "sess_u3b", true, &wport),
          disp(runner, jobs, ws) {
        std::filesystem::create_directories(ws.jobs_dir);
        std::filesystem::create_directories(ws.tools_dir);
        wport.ignition_delay_ns = 3000000ULL;
        disp.SetWeldCoordinator(&weld);
        disp.SetCellContext(&ctx);
    }

    nlohmann::json Call(const std::string& type, nlohmann::json pl = nlohmann::json::object(), const char* ver = "ipc/1.1") {
        return nlohmann::json::parse(disp.HandleRawRequest(MakeIpcEnv(ver, type, ts, std::move(pl))), nullptr, false);
    }

    void SelectAndHome(const char* model_id) {
        ASSERT_EQ(Call("SELECT_ROBOT_MODEL", {{"model_id", model_id}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_TRUE(runner.IsHomed());
    }
};

// ============================================================================
// GROUP 1: UNIT TESTS (WeldProcessController arc_loss_timeout_ns, Burst Timers,
//          Fail-Closed Faults, Emergency Cuts, D3/STATUS/GET_WELD_STATE, D4 IPC)
// ============================================================================

TEST(B21Debt01U3bWeldTimersR3, UnitWeldProcessControllerArcLossDebounceAndBackwardCompat) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
    SimulatedWeldProcessPort port{};
    port.SetIgnitionDelayNs(2000000ULL);
    WeldProcessController ctrl(port);

    const WeldMotionContext auto_ctx{OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false};
    const WeldMotionContext idle_ctx{OperationMode::AUTO, RunnerState::IDLE, 1.0, false, false, false};
    uint64_t now = 100000000ULL;

    // 1. arc_loss_timeout_ns == 0 -> immediate 1-tick trip in ARC_ACTIVE & CRATER_FILL (100% backward compatible)
    WeldRecipe r0 = MakeTimedRecipe("r_zero_debounce");
    r0.preflow_ns = 2000000ULL;
    r0.crater_fill_ns = 6000000ULL;
    r0.arc_loss_timeout_ns = 0ULL;
    ASSERT_EQ(ctrl.ConfigureRecipe(r0, pkg.safety), WeldStatus::OK);
    ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    for (int i = 0; i < 8 && ctrl.State() != WeldState::ARC_ACTIVE; ++i) {
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
    }
    ASSERT_EQ(ctrl.State(), WeldState::ARC_ACTIVE);
    port.SetSimulatedArcLoss(true);
    now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED);
    EXPECT_EQ(ctrl.LastFaultCode(), WeldFaultCode::ARC_LOSS);
    EXPECT_FALSE(ctrl.LastCommand().arc_enable_cmd || ctrl.LastCommand().gas_valve_cmd);
    port.SetSimulatedArcLoss(false);

    // 2. arc_loss_timeout_ns == 5 ms -> transient 4 ms drop recovers & resets debounce; persistent 5 ms trips ARC_LOSS
    now += 10000000ULL;
    ASSERT_EQ(ctrl.ClearFaultWhenSafe(now, idle_ctx), WeldStatus::OK);
    WeldRecipe r5 = r0;
    r5.recipe_id = "r_5ms_debounce";
    r5.arc_loss_timeout_ns = 5000000ULL;
    ASSERT_EQ(ctrl.ConfigureRecipe(r5, pkg.safety), WeldStatus::OK);
    ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    for (int i = 0; i < 8 && ctrl.State() != WeldState::ARC_ACTIVE; ++i) {
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
    }
    ASSERT_EQ(ctrl.State(), WeldState::ARC_ACTIVE);

    // Two separate 4 ms glitches (elapsed 0,1,2,3,4 ms < 5 ms) MUST recover without tripping!
    for (int glitch = 0; glitch < 2; ++glitch) {
        port.SetSimulatedArcLoss(true);
        for (int k = 0; k < 5; ++k) {
            now += 1000000ULL;
            ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK) << "glitch=" << glitch << " k=" << k;
            EXPECT_EQ(ctrl.State(), WeldState::ARC_ACTIVE);
        }
        port.SetSimulatedArcLoss(false);
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
        EXPECT_EQ(ctrl.State(), WeldState::ARC_ACTIVE);
    }

    // Persistent 5 ms loss (t0 + 5 ms >= 5 ms) MUST trip on the 6th loss tick (elapsed == 5 ms)!
    port.SetSimulatedArcLoss(true);
    for (int k = 0; k < 5; ++k) {
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
    }
    now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED);
    EXPECT_EQ(ctrl.LastFaultCode(), WeldFaultCode::ARC_LOSS);
    EXPECT_FALSE(ctrl.LastCommand().arc_enable_cmd || ctrl.LastCommand().gas_valve_cmd);
    port.SetSimulatedArcLoss(false);

    // 3. Same arc_loss_timeout_ns debounce honored in CRATER_FILL!
    now += 10000000ULL;
    ASSERT_EQ(ctrl.ClearFaultWhenSafe(now, idle_ctx), WeldStatus::OK);
    r5.crater_fill_ns = 12000000ULL;
    ASSERT_EQ(ctrl.ConfigureRecipe(r5, pkg.safety), WeldStatus::OK);
    ASSERT_EQ(ctrl.RequestArcStart(now, auto_ctx), WeldStatus::OK);
    for (int i = 0; i < 8 && ctrl.State() != WeldState::ARC_ACTIVE; ++i) {
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
    }
    now += 1000000ULL;
    ASSERT_EQ(ctrl.RequestArcStop(now), WeldStatus::OK);
    ASSERT_EQ(ctrl.State(), WeldState::CRATER_FILL);
    port.SetSimulatedArcLoss(true);
    for (int k = 0; k < 5; ++k) {
        now += 1000000ULL;
        ASSERT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::OK);
        EXPECT_EQ(ctrl.State(), WeldState::CRATER_FILL);
    }
    now += 1000000ULL;
    EXPECT_EQ(ctrl.StepCycle(now, auto_ctx), WeldStatus::FAULT_LATCHED);
    EXPECT_EQ(ctrl.LastFaultCode(), WeldFaultCode::ARC_LOSS);
    port.SetSimulatedArcLoss(false);
}

TEST(B21Debt01U3bWeldTimersR3, UnitBurstPreflowIgnitingActiveCraterPostflowZeroMotionAndDryRun) {
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "home"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    ProgrammableWeldPort wport{};
    wport.ignition_delay_ns = 4000000ULL;  // 4 ms ignition delay
    WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    const ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    orch.SetToolSnapshot(tool);

    const WeldRecipe r_root = MakeTimedRecipe("r_root");
    WeldRecipe r_fill = MakeTimedRecipe("r_fill");
    r_fill.wire_feed_mm_min = 7200.0;
    r_fill.voltage_v = 23.5;
    r_fill.current_a = 210.0;
    r_fill.crater_wire_feed_mm_min = 3400.0;
    r_fill.crater_voltage_v = 16.5;
    r_fill.crater_fill_ns = 10000000ULL;
    r_fill.postflow_ns = 15000000ULL;
    orch.SetRecipeResolver([&](const std::string& id, WeldRecipe& out) {
        out = (id == "r_fill") ? r_fill : r_root;
        return true;
    });

    const auto q_start = runner.CurrentAllJointPositions();
    const auto ir = MakeWeldSeamIr(runner, tool, r_root, true, "r_fill", false);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_GT(orch.LastPreflight().samples.size(), 100u);
    EXPECT_EQ(orch.Snapshot().weld_state, WeldState::PREFLOW);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_TRUE(wport.last_cmd.gas_valve_cmd);
    EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);

    int preflow_ticks = 0, igniting_ticks = 0, active_ticks = 0, crater_ticks = 0, postflow_ticks = 0;
    bool saw_arc_switch = false;
    bool saw_crater_setpoints = false;
    std::array<double, 11> q_crater_entry{};
    bool captured_crater_entry = false;

    for (int t = 0; t < 15000; ++t) {
        const auto sn_before = orch.Snapshot();
        if (sn_before.state == OrchestratorState::COMPLETED && !sn_before.postflow_gas_active && sn_before.weld_state == WeldState::IDLE) break;
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code << ":" << orch.Snapshot().fault_detail;
        const auto sn = orch.Snapshot();
        const auto q_now = runner.CurrentAllJointPositions();

        if (sn.weld_state == WeldState::PREFLOW) {
            ++preflow_ticks;
            EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
            EXPECT_FALSE(sn.arc_enable_cmd);
            EXPECT_TRUE(wport.last_cmd.gas_valve_cmd);
            EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q_now, q_start), 0.0);  // ZERO motion during PREFLOW!
        } else if (sn.weld_state == WeldState::IGNITING) {
            ++igniting_ticks;
            EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
            EXPECT_TRUE(sn.arc_enable_cmd);
            EXPECT_TRUE(wport.last_cmd.gas_valve_cmd);
            EXPECT_TRUE(wport.last_cmd.arc_enable_cmd);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q_now, q_start), 0.0);  // ZERO motion during IGNITING!
        } else if (sn.weld_state == WeldState::ARC_ACTIVE) {
            ++active_ticks;
            EXPECT_TRUE(sn.arc_enable_cmd);
            EXPECT_TRUE(wport.last_cmd.arc_enable_cmd);
            if (std::fabs(wport.last_cmd.requested_wire_feed_mm_min - 7200.0) < 1.0 &&
                std::fabs(wport.last_cmd.requested_voltage_v - 23.5) < 0.1) {
                saw_arc_switch = true;
            }
        } else if (sn.weld_state == WeldState::CRATER_FILL) {
            ++crater_ticks;
            EXPECT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
            if (!captured_crater_entry) {
                q_crater_entry = q_now;
                captured_crater_entry = true;
            }
            EXPECT_TRUE(sn.arc_enable_cmd);
            EXPECT_TRUE(wport.last_cmd.arc_enable_cmd);
            EXPECT_TRUE(wport.last_cmd.gas_valve_cmd);
            EXPECT_DOUBLE_EQ(MaxJointDiff(q_now, q_crater_entry), 0.0);  // ZERO motion during CRATER_FILL!
            if (std::fabs(wport.last_cmd.requested_wire_feed_mm_min - r_fill.crater_wire_feed_mm_min) < 1.0 &&
                std::fabs(wport.last_cmd.requested_voltage_v - r_fill.crater_voltage_v) < 0.1 &&
                std::fabs(wport.last_cmd.requested_current_a - r_fill.current_a * 0.7) < 0.1) {
                saw_crater_setpoints = true;
            }
        } else if (sn.weld_state == WeldState::POSTFLOW) {
            ++postflow_ticks;
            EXPECT_FALSE(sn.arc_enable_cmd);
            EXPECT_TRUE(sn.postflow_gas_active);
            EXPECT_TRUE(wport.last_cmd.gas_valve_cmd);
            EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
        }
    }

    EXPECT_GE(preflow_ticks, 11);
    EXPECT_LE(preflow_ticks, 13);
    EXPECT_GE(igniting_ticks, 4);
    EXPECT_LE(igniting_ticks, 6);
    EXPECT_GT(active_ticks, 100);
    EXPECT_GE(crater_ticks, 9);
    EXPECT_LE(crater_ticks, 11);
    EXPECT_GE(postflow_ticks, 14);
    EXPECT_LE(postflow_ticks, 16);
    EXPECT_TRUE(saw_arc_switch);
    EXPECT_TRUE(saw_crater_setpoints);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_FALSE(orch.Snapshot().postflow_gas_active);
    EXPECT_FALSE(wport.last_cmd.gas_valve_cmd);
    EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);

    // DRY_RUN: zero gas, zero arc, zero dwell, power_source_locked_off=true, weld_state=IDLE
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "h_dry"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
    wport.history.clear();
    orch.SetDryRun(true);
    ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);
    EXPECT_TRUE(orch.Snapshot().power_source_locked_off);
    ASSERT_EQ(orch.RunUntilBlockedOrDone(15000ULL), OrchestratorStatus::OK);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);
    for (const auto& cmd : wport.history) {
        EXPECT_FALSE(cmd.arc_enable_cmd);
        EXPECT_FALSE(cmd.gas_valve_cmd);
    }
    orch.SetDryRun(false);
}

TEST(B21Debt01U3bWeldTimersR3, UnitBurstIgnitionTimeoutArcLossStaleAndZeroLeakEmergencyCuts) {
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    const ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    auto rehome_auto = [&]() {
        fb.SetHardwareEstop(false);
        (void)runner.RunUntilSettled(2000ULL);
        if (runner.State() == RunnerState::FAULT_LATCHED) ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_EQ(runner.SetSpeedOverride(1.0), MotionStatus::OK);
    };
    rehome_auto();

    ProgrammableWeldPort wport{};
    WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    orch.SetToolSnapshot(tool);

    // 1. ARC_IGNITION_TIMEOUT -> FAULTED (WELD_IGNITION_TIMEOUT), gas=false, arc=false, 0 mm motion!
    {
        WeldRecipe r = MakeTimedRecipe("r_tmo");
        r.preflow_ns = 5000000ULL;
        r.ignition_timeout_ns = 10000000ULL;
        wport.ignition_delay_ns = 50000000ULL;  // Never establishes within 10 ms
        const auto q0 = runner.CurrentAllJointPositions();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.RunUntilBlockedOrDone(100ULL), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.Snapshot().fault_code, "WELD_IGNITION_TIMEOUT");
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::FAULT_LATCHED);
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::ARC_IGNITION_TIMEOUT);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd || wport.last_cmd.gas_valve_cmd);
        EXPECT_DOUBLE_EQ(MaxJointDiff(runner.CurrentAllJointPositions(), q0), 0.0);
        wport.ignition_delay_ns = 3000000ULL;
    }

    // 2. ARC_LOSS in Burst: arc_loss_timeout_ns == 0 (1-tick cutoff) & arc_loss_timeout_ns == 6 ms (glitch recovers, 6 ms trips)
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_al0");
        r.preflow_ns = 4000000ULL;
        r.arc_loss_timeout_ns = 0ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 20 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
        wport.force_arc_loss = true;
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().fault_code, "WELD_ARC_LOSS");
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::ARC_LOSS);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd || wport.last_cmd.gas_valve_cmd);
        wport.force_arc_loss = false;

        // With 6 ms debounce: 4 ms drop recovers; persistent 6 ms drop trips!
        rehome_auto();
        r.recipe_id = "r_al6";
        r.arc_loss_timeout_ns = 6000000ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 20 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
        wport.force_arc_loss = true;
        for (int k = 0; k < 5; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);  // 4 ms elapsed < 6 ms
        wport.force_arc_loss = false;
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
        wport.force_arc_loss = true;
        for (int k = 0; k < 6; ++k) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);  // 5 ms elapsed < 6 ms
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);            // 6 ms elapsed >= 6 ms
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::ARC_LOSS);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd || wport.last_cmd.gas_valve_cmd);
        wport.force_arc_loss = false;
    }

    // 3. STALE_FEEDBACK at ARC_START, PREFLOW, and CRATER_FILL -> fail-closed WELD_STALE_FEEDBACK!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_stale");
        r.preflow_ns = 8000000ULL;
        r.stale_feedback_ns = 5000000ULL;
        r.crater_fill_ns = 12000000ULL;
        wport.stale_lag_ns = 10000000ULL;
        wport.history.clear();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().fault_code, "WELD_STALE_FEEDBACK");
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::STALE_FEEDBACK);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);

        // Stale during PREFLOW
        wport.stale_lag_ns = 0ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::PREFLOW);
        wport.stale_lag_ns = 10000000ULL;
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::STALE_FEEDBACK);
        EXPECT_FALSE(wport.last_cmd.gas_valve_cmd || wport.last_cmd.arc_enable_cmd);

        // Stale during CRATER_FILL
        wport.stale_lag_ns = 0ULL;
        rehome_auto();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 12000 && orch.Snapshot().weld_state != WeldState::CRATER_FILL; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::CRATER_FILL);
        wport.stale_lag_ns = 10000000ULL;
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().weld_fault_code, WeldFaultCode::STALE_FEEDBACK);
        EXPECT_FALSE(wport.last_cmd.gas_valve_cmd || wport.last_cmd.arc_enable_cmd);
        wport.stale_lag_ns = 0ULL;
    }

    // 4. Pause during PREFLOW & IGNITING + ISR BRAKE during CRATER_FILL (0 tick leak, skips crater) + off-path bridge -> PREFLOW at $POS_RET
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_cut");
        r.preflow_ns = 10000000ULL;
        r.crater_fill_ns = 20000000ULL;
        r.postflow_ns = 12000000ULL;
        const auto q0 = runner.CurrentAllJointPositions();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r, false, "", true), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::PREFLOW);
        // Pause during PREFLOW -> immediate PAUSED, 0 motion, 0 arc, paused_in_seam=true
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_TRUE(orch.Snapshot().paused_in_seam);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_FALSE(wport.last_cmd.gas_valve_cmd || wport.last_cmd.arc_enable_cmd);
        EXPECT_DOUBLE_EQ(MaxJointDiff(runner.CurrentAllJointPositions(), q0), 0.0);

        // Jog off-path in T1, return to AUTO, dual-gate ack, resume -> bridge stays arc=false & gas=false until $POS_RET, then PREFLOW->IGNITING->ARC_ACTIVE!
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, -0.06, 0.25, "clean"), MotionStatus::OK);
        for (int t = 0; t < 1500 && runner.State() == RunnerState::JOGGING; ++t) {
            if ((t % 100) == 0) (void)runner.RefreshJogKeepalive();
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        }
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);

        bool saw_preflow_at_ret = false;
        int premature_air = 0;
        for (int t = 0; t < 12000 && orch.Snapshot().weld_state != WeldState::CRATER_FILL; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
            const double d_ret = MaxJointDiff(runner.CurrentAllJointPositions(), q0);
            if ((orch.Snapshot().weld_state == WeldState::PREFLOW || orch.Snapshot().arc_enable_cmd) && !saw_preflow_at_ret) {
                if (d_ret > 0.002) ++premature_air;
                if (orch.Snapshot().weld_state == WeldState::PREFLOW) saw_preflow_at_ret = true;
            }
        }
        EXPECT_EQ(premature_air, 0);
        EXPECT_TRUE(saw_preflow_at_ret);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::CRATER_FILL);

        // Fire ISR BRAKE during CRATER_FILL -> immediate 0-tick arc kill at exact t_irq (before runner settles), postflow active!
        const std::size_t hist_irq = wport.history.size();
        const uint64_t t_irq = runner.CurrentTimeNs();
        orch.SetDigitalInMask64(1ULL << 6);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_NE(orch.Snapshot().weld_state, WeldState::CRATER_FILL);
        EXPECT_TRUE(orch.Snapshot().postflow_gas_active);
        ASSERT_GT(wport.history.size(), hist_irq);
        EXPECT_EQ(wport.history[hist_irq].ts_ns, t_irq);
        EXPECT_FALSE(wport.history[hist_irq].arc_enable_cmd);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(6000ULL), OrchestratorStatus::OK);
        for (std::size_t k = hist_irq; k < wport.history.size(); ++k) EXPECT_FALSE(wport.history[k].arc_enable_cmd);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_FALSE(orch.Snapshot().postflow_gas_active);
    }

    // 5. SpeedOverride = 0 during IGNITING & RequestArcStopSafe during CRATER_FILL -> immediate 0-leak cut!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_ov0");
        r.preflow_ns = 3000000ULL;
        r.crater_fill_ns = 15000000ULL;
        r.postflow_ns = 10000000ULL;
        wport.ignition_delay_ns = 10000000ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 10 && orch.Snapshot().weld_state != WeldState::IGNITING; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::IGNITING);
        ASSERT_EQ(runner.SetSpeedOverride(0.0), MotionStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
        wport.ignition_delay_ns = 3000000ULL;

        // RequestArcStopSafe(false) during CRATER_FILL -> exact 0-tick cut, skips remaining crater, enters POSTFLOW/PAUSED!
        rehome_auto();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 12000 && orch.Snapshot().weld_state != WeldState::CRATER_FILL; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::CRATER_FILL);
        const std::size_t h_cut = wport.history.size();
        const uint64_t t_cut = runner.CurrentTimeNs();
        ASSERT_EQ(orch.RequestArcStopSafe(false), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::POSTFLOW);
        EXPECT_TRUE(orch.Snapshot().postflow_gas_active);
        ASSERT_GT(wport.history.size(), h_cut);
        EXPECT_EQ(wport.history[h_cut].ts_ns, t_cut);
        EXPECT_FALSE(wport.history[h_cut].arc_enable_cmd);
        EXPECT_TRUE(wport.history[h_cut].gas_valve_cmd);
    }
}

TEST(B21Debt01U3bWeldTimersR3, UnitRound1ReviewSafetyRegressions) {
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    const ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    auto rehome_auto = [&]() {
        fb.SetHardwareEstop(false);
        (void)runner.RunUntilSettled(2000ULL);
        if (runner.State() == RunnerState::FAULT_LATCHED) ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "r1_home"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_EQ(runner.SetSpeedOverride(1.0), MotionStatus::OK);
    };
    rehome_auto();

    ProgrammableWeldPort wport{};
    WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    orch.SetToolSnapshot(tool);

    // (a) Residual POSTFLOW gas MUST be cut (gas=false, arc=false) across EVERY tick of off-path return bridge!
    {
        WeldRecipe r = MakeTimedRecipe("r_bridge_pf");
        r.preflow_ns = 5000000ULL;
        r.postflow_ns = 80000000ULL;  // Long 80 ms postflow that outlasts pause+jog!
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 40 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
        for (int i = 0; i < 20; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        for (int i = 0; i < 1500 && orch.Snapshot().state != OrchestratorState::PAUSED; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        ASSERT_TRUE(orch.Snapshot().postflow_gas_active);
        const auto q_ret = orch.Snapshot().pos_ret.q_rad;

        // Jog off-path in T1 (do NOT step orch so postflow remains armed in burst_weld_)
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, -0.05, 0.25, "off_pf"), MotionStatus::OK);
        for (int t = 0; t < 1500 && runner.State() == RunnerState::JOGGING; ++t) {
            if ((t % 100) == 0) (void)runner.RefreshJogKeepalive();
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        }
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().postflow_gas_active);
        EXPECT_FALSE(wport.last_cmd.gas_valve_cmd);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);

        bool saw_preflow_at_ret = false;
        int bridge_ticks = 0;
        for (int t = 0; t < 12000 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
            const double d_ret = MaxJointDiff(runner.CurrentAllJointPositions(), q_ret);
            if (!saw_preflow_at_ret && d_ret > 0.002) {
                ++bridge_ticks;
                EXPECT_FALSE(wport.last_cmd.gas_valve_cmd) << "Gas leaked on off-path return bridge tick=" << t;
                EXPECT_FALSE(wport.last_cmd.arc_enable_cmd) << "Arc leaked on off-path return bridge tick=" << t;
            }
            if (orch.Snapshot().weld_state == WeldState::PREFLOW) saw_preflow_at_ret = true;
        }
        EXPECT_GT(bridge_ticks, 5);
        EXPECT_TRUE(saw_preflow_at_ret);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
    }

    // (b) External RequestHoldStop (STOPPING_HOLD & premature IDLE) + E-STOP during ARC_ACTIVE -> 0-tick cut, NO CRATER_FILL!
    {
        WeldRecipe r = MakeTimedRecipe("r_ext_hold");
        r.preflow_ns = 3000000ULL;
        r.crater_fill_ns = 15000000ULL;
        for (int mode = 0; mode < 3; ++mode) {
            rehome_auto();
            ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
            ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
            for (int i = 0; i < 40 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
            ASSERT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
            for (int i = 0; i < 15; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);

            if (mode == 0) {
                ASSERT_EQ(runner.RequestHoldStop("ext_hold_mid"), MotionStatus::OK);
                ASSERT_EQ(runner.State(), RunnerState::STOPPING_HOLD);
            } else if (mode == 1) {
                ASSERT_EQ(runner.RequestHoldStop("ext_hold_settled"), MotionStatus::OK);
                ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
                ASSERT_EQ(runner.State(), RunnerState::IDLE);
            } else {
                fb.SetHardwareEstop(true);
            }
            EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT) << "mode=" << mode;
            EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
            EXPECT_EQ(orch.Snapshot().weld_state, WeldState::FAULT_LATCHED);
            EXPECT_EQ(orch.Snapshot().weld_fault_code,
                      mode == 2 ? WeldFaultCode::MOTION_SAFETY_FAULT : WeldFaultCode::FEED_HOLD_ABORT);
            EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
            EXPECT_FALSE(wport.last_cmd.arc_enable_cmd || wport.last_cmd.gas_valve_cmd);
            fb.SetHardwareEstop(false);
        }
    }

    // (c) BlockSelectLine from FAULTED rejected + no auto-restart from WeldState::FAULT_LATCHED!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_latch");
        r.preflow_ns = 2000000ULL;
        r.ignition_timeout_ns = 5000000ULL;
        wport.ignition_delay_ns = 50000000ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.RunUntilBlockedOrDone(50ULL), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::FAULT_LATCHED);
        EXPECT_EQ(orch.BlockSelectLine(0u, 1u, true), OrchestratorStatus::INVALID_STATE);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::FAULT_LATCHED);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::INVALID_STATE);
        wport.ignition_delay_ns = 3000000ULL;
    }

    // (d) ISR BRAKE during IGNITING cuts arc at exact t_irq (0 tick leak BEFORE runner settles)!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_isr_ign");
        r.preflow_ns = 3000000ULL;
        wport.ignition_delay_ns = 20000000ULL;
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r, false, "", true), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 10 && orch.Snapshot().weld_state != WeldState::IGNITING; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::IGNITING);
        const std::size_t h_irq = wport.history.size();
        const uint64_t t_irq = runner.CurrentTimeNs();
        orch.SetDigitalInMask64(1ULL << 6);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_GT(wport.history.size(), h_irq);
        EXPECT_EQ(wport.history[h_irq].ts_ns, t_irq);
        EXPECT_FALSE(wport.history[h_irq].arc_enable_cmd);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        orch.SetDigitalInMask64(0ULL);
        wport.ignition_delay_ns = 3000000ULL;
    }

    // (e) ARC_END inside ISR during ARC_ACTIVE with crater_fill_ns > 0 cuts immediately (NEVER stuck in CRATER_FILL)!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_isr_arcend");
        r.preflow_ns = 3000000ULL;
        r.crater_fill_ns = 15000000ULL;
        r.postflow_ns = 6000000ULL;
        BurstProgramIr ir = MakeWeldSeamIr(runner, tool, r);
        IrBlock decl{}; decl.kind = IrBlockKind::INTERRUPT_CONTROL; decl.interrupt = {InterruptOpKind::DECL, 1u, 9u, true, "ISR_END"};
        IrBlock on{}; on.kind = IrBlockKind::INTERRUPT_CONTROL; on.interrupt = {InterruptOpKind::ON, 1u, 9u, true, ""};
        ir.blocks.insert(ir.blocks.begin(), {decl, on});
        IsrSubroutineIr sub{}; sub.name = "ISR_END";
        IrBlock ae{}; ae.kind = IrBlockKind::WELD_BARRIER; ae.weld.op = WeldBarrierOpKind::ARC_END;
        sub.blocks.push_back(ae);
        ir.isr_subroutines.push_back(sub);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int i = 0; i < 40 && orch.Snapshot().weld_state != WeldState::ARC_ACTIVE; ++i) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::ARC_ACTIVE);
        orch.SetDigitalInMask64(1ULL << 8);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_NE(orch.Snapshot().weld_state, WeldState::CRATER_FILL);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(12000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        orch.SetDigitalInMask64(0ULL);
    }

    // (f) ISR MOTION_BURST without BRAKE during return bridge clears bridge_to_seam_active_ -> resume still runs PREFLOW!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_isr_br");
        r.preflow_ns = 5000000ULL;
        r.crater_fill_ns = 0ULL;
        r.postflow_ns = 5000000ULL;
        BurstProgramIr ir = MakeWeldSeamIr(runner, tool, r);
        const auto q0 = runner.CurrentAllJointPositions();
        IrBlock decl{}; decl.kind = IrBlockKind::INTERRUPT_CONTROL; decl.interrupt = {InterruptOpKind::DECL, 1u, 10u, true, "ISR_MV"};
        IrBlock on{}; on.kind = IrBlockKind::INTERRUPT_CONTROL; on.interrupt = {InterruptOpKind::ON, 1u, 10u, true, ""};
        ir.blocks.insert(ir.blocks.begin(), {decl, on});
        IsrSubroutineIr sub{}; sub.name = "ISR_MV";
        IrBlock mv{}; mv.kind = IrBlockKind::MOTION_BURST;
        MotionSegmentIr seg{}; seg.kind = MotionPrimitiveKind::PTP; seg.space = TargetSpaceKind::JOINT_RAD; seg.vel_scale = 0.25;
        seg.target_q_rad = q0;
        mv.motion_segments.push_back(seg);
        sub.blocks.push_back(mv);
        ir.isr_subroutines.push_back(sub);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().weld_state, WeldState::PREFLOW);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);

        // Jog off-path so IpcResumeJob launches a return bridge back to q0
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, -0.04, 0.25, "off_br"), MotionStatus::OK);
        for (int t = 0; t < 1500 && runner.State() == RunnerState::JOGGING; ++t) {
            if ((t % 100) == 0) (void)runner.RefreshJogKeepalive();
            ASSERT_EQ(runner.StepCycle(), MotionStatus::OK);
        }
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        // Fire ISR MOTION_BURST (without BRAKE) while on the return bridge; ISR returns robot to q0 and pauses!
        orch.SetDigitalInMask64(1ULL << 9);
        for (int t = 0; t < 4000 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        }
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        orch.SetDigitalInMask64(0ULL);
        // Now robot is already at q0 ($POS_RET, bridge.empty() == true); resume MUST still run PREFLOW -> IGNITING -> ARC_ACTIVE!
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::PREFLOW);
        bool saw_arc = false;
        for (int t = 0; t < 12000; ++t) {
            if (orch.Snapshot().state == OrchestratorState::COMPLETED && !orch.Snapshot().postflow_gas_active) break;
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
            if (orch.Snapshot().weld_state == WeldState::ARC_ACTIVE) saw_arc = true;
        }
        EXPECT_TRUE(saw_arc);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // (g) R2-MAJOR-1: RequestArcStopSafe & ISTEP during/after live-seam WAITING_IO settle runner cleanly to IDLE!
    {
        rehome_auto();
        WeldRecipe r = MakeTimedRecipe("r_wait_stop");
        r.preflow_ns = 3000000ULL;
        r.crater_fill_ns = 0ULL;
        r.postflow_ns = 6000000ULL;
        BurstProgramIr ir = MakeWeldSeamIr(runner, tool, r);
        IrBlock wblk{}; wblk.kind = IrBlockKind::IO_SYNC_BARRIER;
        wblk.io_sync = {IoSyncOpKind::WAIT_SEC, 0u, false, 0.050, 0.0};
        // Insert WAIT_SEC right between MOTION_BURST and ARC_END (inside live seam!)
        ir.blocks.insert(ir.blocks.end() - 1, wblk);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 12000 && orch.Snapshot().state != OrchestratorState::WAITING_IO; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        }
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        ASSERT_EQ(runner.State(), RunnerState::TRAJECTORY_ACTIVE);
        const std::size_t h0 = wport.history.size();
        const uint64_t t0 = runner.CurrentTimeNs();
        ASSERT_EQ(orch.RequestArcStopSafe(false), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        ASSERT_GT(wport.history.size(), h0);
        EXPECT_EQ(wport.history[h0].ts_ns, t0);
        EXPECT_FALSE(wport.history[h0].arc_enable_cmd);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);

        // Also verify ISTEP pause immediately after live-seam WAITING_IO -> ARC_END(crater=0) leaves runner IDLE!
        rehome_auto();
        wblk.io_sync.wait_sec = 0.004;
        BurstProgramIr ir2 = MakeWeldSeamIr(runner, tool, r);
        ir2.blocks.insert(ir2.blocks.end() - 1, wblk);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir2, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 12000 && orch.Snapshot().state != OrchestratorState::WAITING_IO; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        }
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::ISTEP), OrchestratorStatus::OK);
        for (int t = 0; t < 30 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        }
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_EQ(runner.State(), RunnerState::IDLE);
        EXPECT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::GO), OrchestratorStatus::OK);
    }
}

TEST(B21Debt01U3bWeldTimersR3, UnitD3StatusGetWeldStateAndIpcCalibGuards) {
    // 1. D3 + STATUS + GET_WELD_STATE parity on 6R cell through PREFLOW -> IGNITING -> ARC_ACTIVE -> CRATER_FILL -> POSTFLOW -> IDLE
    {
        U3bIpcHarness h("d3_status");
        h.SelectAndHome("robot_package_e2_valid");

        // Register Nabot recipe with crater_fill_ns via direct orchestrator recipe resolver fallback via SET_WELD_RECIPE
        ASSERT_EQ(h.Call("SET_WELD_RECIPE", {
            {"recipe_id", "mig_u3b_d3"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0},
            {"travel_speed_mm_s", 20.0}, {"crater_wire_feed_mm_min", 3500.0}, {"crater_voltage_v", 17.0},
            {"preflow_ms", 6.0}, {"crater_fill_ms", 8.0}, {"postflow_ms", 10.0}
        }, "ipc/1.0")["type"], "WELD_RECIPE_ACK");

        const auto q0 = h.runner.CurrentAllJointPositions();
        auto qe = q0;
        qe[0] += 0.06;
        qe[1] -= 0.03;
        std::array<double, 3> xe{}, re{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(h.runner.Package(), h.jobs.ActiveToolSnapshot(), qe, xe, re));
        char src[512]{};
        std::snprintf(src, sizeof(src),
                      "DEF D3_SEAM()\n  $VEL.CP = 0.080\n  ArcStart(\"mig_u3b_d3\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xe[0], xe[1], xe[2], re[2] / kDegToRad, re[1] / kDegToRad, re[0] / kDegToRad);

        ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "d3_seam"}, {"src_source", src}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}, "ipc/1.0")["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call("START_JOB")["type"], "JOB_STARTED");

        bool st_preflow = false, st_igniting = false, st_active = false, st_crater = false, st_post = false;
        bool ws_preflow = false, ws_igniting = false, ws_active = false, ws_crater = false, ws_post = false;
        uint64_t hint_ns = 1000000000ULL;
        auto sample_d3 = [&](bool force) {
            const auto sn = h.ctx.Orchestrator().Snapshot();
            const auto wfb = h.wport.ReadProcessFeedback(h.runner.CurrentTimeNs());
            EXPECT_EQ(h.weld.RecordBurstWeldSample(sn, h.ctx.Orchestrator().ActiveRecipe(), wfb, h.runner.CurrentTimeNs(), force, hint_ns),
                      dataplane::LogStatus::OK);
            hint_ns += 1000000ULL;
        };
        sample_d3(true);

        for (int i = 0; i < 12000; ++i) {
            const auto st = h.Call("GET_STATUS")["payload"];
            const std::string bws = st.value("burst_weld_state", "");
            st_preflow |= (bws == "PREFLOW");
            st_igniting |= (bws == "IGNITING");
            st_active |= (bws == "ARC_ACTIVE");
            st_crater |= (bws == "CRATER_FILL");
            st_post |= (bws == "POSTFLOW");
            if (bws != "IDLE") {
                const auto ws = h.Call("GET_WELD_STATE")["payload"];
                const std::string wss = ws.value("weld_state", "");
                ws_preflow |= (wss == "PREFLOW");
                ws_igniting |= (wss == "IGNITING");
                ws_active |= (wss == "ARC_ACTIVE");
                ws_crater |= (wss == "CRATER_FILL");
                ws_post |= (wss == "POSTFLOW");
                if (wss == "CRATER_FILL") {
                    EXPECT_NEAR(ws["requested"].value("wire_feed_mm_min", 0.0), 3500.0, 1.0);
                    EXPECT_NEAR(ws["requested"].value("voltage_v", 0.0), 17.0, 0.1);
                } else if (wss == "POSTFLOW") {
                    EXPECT_DOUBLE_EQ(ws["requested"].value("wire_feed_mm_min", -1.0), 0.0);
                    EXPECT_DOUBLE_EQ(ws["requested"].value("current_a", -1.0), 0.0);
                }
            }
            if (st.value("orchestrator_state", "") == "COMPLETED" && !st.value("postflow_gas_active", false) && bws == "IDLE") break;
            ASSERT_TRUE(h.ctx.StepOrchestratorCycle());
            sample_d3(false);
        }
        sample_d3(true);
        EXPECT_TRUE(st_preflow && st_igniting && st_active && st_crater && st_post);
        EXPECT_TRUE(ws_preflow && ws_igniting && ws_active && ws_crater && ws_post);
        EXPECT_EQ(h.Call("GET_STATUS")["payload"].value("burst_weld_fault_code", ""), "NONE");

        std::vector<dataplane::WeldProcessRecord> recs;
        ASSERT_EQ(dataplane::WeldProcessLogger::ReadRecordsJsonl(h.ev_log.SessionDir() / "weld_process.jsonl", recs), dataplane::LogStatus::OK);
        bool d3_pre = false, d3_ign = false, d3_act = false, d3_cr = false, d3_post = false;
        for (const auto& rec : recs) {
            d3_pre |= (rec.state == WeldState::PREFLOW && rec.gas_valve_on && !rec.arc_on);
            d3_ign |= (rec.state == WeldState::IGNITING && rec.gas_valve_on);
            d3_act |= (rec.state == WeldState::ARC_ACTIVE && rec.arc_on);
            d3_cr |= (rec.state == WeldState::CRATER_FILL && std::fabs(rec.requested_wire_feed_mm_min - 3500.0) < 1.0);
            d3_post |= (rec.state == WeldState::POSTFLOW && rec.gas_valve_on && !rec.arc_on);
        }
        EXPECT_TRUE(d3_pre && d3_ign && d3_act && d3_cr && d3_post);
        EXPECT_EQ(recs.back().state, WeldState::IDLE);

        // Also verify ARC_IGNITION_TIMEOUT is logged to D3 and reflected in STATUS & GET_WELD_STATE!
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "MANUAL_T1"}}, "ipc/1.0")["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h.Call("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(h.runner.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(h.Call("SET_WELD_RECIPE", {
            {"recipe_id", "mig_u3b_tmo"}, {"wire_feed_mm_min", 6000.0}, {"voltage_v", 21.0}, {"current_a", 180.0},
            {"travel_speed_mm_s", 20.0}, {"preflow_ms", 2.0}, {"ignition_timeout_ms", 8.0}, {"postflow_ms", 5.0}
        }, "ipc/1.0")["type"], "WELD_RECIPE_ACK");
        char src_tmo[512]{};
        std::snprintf(src_tmo, sizeof(src_tmo),
                      "DEF D3_TMO()\n  $VEL.CP = 0.080\n  ArcStart(\"mig_u3b_tmo\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xe[0], xe[1], xe[2], re[2] / kDegToRad, re[1] / kDegToRad, re[0] / kDegToRad);
        ASSERT_EQ(h.Call("SELECT_PROGRAM_BCO", {{"program_id", "d3_tmo"}, {"src_source", src_tmo}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}, "ipc/1.0")["type"], "OPERATION_MODE_CHANGED");
        h.wport.ignition_delay_ns = 50000000ULL;
        ASSERT_EQ(h.Call("START_JOB")["type"], "JOB_STARTED");
        for (int i = 0; i < 40; ++i) {
            ASSERT_TRUE(h.ctx.StepOrchestratorCycle());
            sample_d3(false);
            if (h.ctx.Orchestrator().Snapshot().state == OrchestratorState::FAULTED) break;
        }
        sample_d3(true);
        const auto st_flt = h.Call("GET_STATUS")["payload"];
        EXPECT_EQ(st_flt.value("burst_weld_state", ""), "FAULT_LATCHED");
        EXPECT_EQ(st_flt.value("burst_weld_fault_code", ""), "ARC_IGNITION_TIMEOUT");
        const auto ws_flt = h.Call("GET_WELD_STATE")["payload"];
        EXPECT_EQ(ws_flt.value("weld_state", ""), "FAULT_LATCHED");
        EXPECT_EQ(ws_flt.value("fault_code", ""), "ARC_IGNITION_TIMEOUT");
        recs.clear();
        ASSERT_EQ(dataplane::WeldProcessLogger::ReadRecordsJsonl(h.ev_log.SessionDir() / "weld_process.jsonl", recs), dataplane::LogStatus::OK);
        bool d3_saw_tmo = false;
        for (const auto& rec : recs) {
            if (rec.state == WeldState::FAULT_LATCHED && rec.fault_code == WeldFaultCode::ARC_IGNITION_TIMEOUT) d3_saw_tmo = true;
        }
        EXPECT_TRUE(d3_saw_tmo);
        h.wport.ignition_delay_ns = 3000000ULL;
    }

    // 2. D4=A (B21-DEBT01-U3A-DEBT-01 #1) + A3: CalibCorrupt() blocks START/RESUME/BSTEP on 8-axis cell, NOT 6-axis;
    //    6 real mutator IPC commands blocked BUSY during RUNNING_BURST, WAITING_IO, PAUSED, and postflow_gas_active!
    {
        U3bIpcHarness h8("ipc_d4_8ax");
        h8.SelectAndHome("ndof_workcell_6r_track_pos_9dof");
        ASSERT_TRUE(h8.ctx.Positioner()->HasExtAxes());

        // Select a short valid 8-axis KRL burst program with WAIT FOR + motion
        const char* kP = "DEF P8()\n  PTP_REL {A1 3.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\n  WAIT FOR $IN[11]==TRUE\n  PTP_REL {A1 2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n";
        ASSERT_EQ(h8.Call("SELECT_PROGRAM_BCO", {{"program_id", "p8_calib"}, {"src_source", kP}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");

        // Flip CalibCorrupt() = true -> START_JOB MUST fail-closed IO_ERROR / "corrupt_positioner_calib_registry" with 0 motion!
        const auto q_before = h8.runner.CurrentAllJointPositions();
        h8.ctx.Positioner()->CalibCorrupt() = true;
        const auto r_st_bad = h8.Call("START_JOB", {{"allow_t1_dry_run", true}});
        EXPECT_EQ(r_st_bad["type"], "ERROR");
        EXPECT_EQ(r_st_bad["payload"]["error_code"], "IO_ERROR");
        EXPECT_EQ(r_st_bad["payload"]["detail"], "corrupt_positioner_calib_registry");
        EXPECT_DOUBLE_EQ(MaxJointDiff(h8.runner.CurrentAllJointPositions(), q_before, 8), 0.0);

        // Clear CalibCorrupt() -> START_JOB succeeds!
        h8.ctx.Positioner()->CalibCorrupt() = false;
        ASSERT_EQ(h8.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
        for (int i = 0; i < 15; ++i) ASSERT_TRUE(h8.ctx.StepOrchestratorCycle());
        ASSERT_EQ(h8.Call("GET_STATUS")["payload"]["orchestrator_state"], "RUNNING_BURST");

        auto assert_6_mutators_busy = [&](const char* expected_detail) {
            const std::pair<const char*, nlohmann::json> muts[] = {
                {"START_POSITIONER_CALIB", {{"phase", "POSITIONER_BASE"}}},
                {"RECORD_POSITIONER_POINT", {{"tcp_base_mm", {100.0, 0.0, 100.0}}}},
                {"FINISH_POSITIONER_CALIB", nlohmann::json::object()},
                {"CALIBRATE_EXTERNAL_ROOT_4PIN", nlohmann::json::object()},
                {"CONFIGURE_WORKSPACE_ZONES", {{"cartesian_zones", nlohmann::json::array()}}},
                {"CONFIGURE_TOOL_PAYLOAD", {{"mass_kg", 2.0}, {"cog_xyz_mm", {0, 0, 50}}, {"principal_inertia_kgm2", {0.01, 0.01, 0.01}}, {"load_verified", true}}}
            };
            for (const auto& [cmd, pl] : muts) {
                const auto rep = h8.Call(cmd, pl);
                EXPECT_EQ(rep["type"], "ERROR") << cmd << " expected_detail=" << expected_detail;
                EXPECT_EQ(rep["payload"]["error_code"], "BUSY") << cmd << " resp=" << rep.dump();
                EXPECT_EQ(rep["payload"]["detail"], expected_detail) << cmd << " resp=" << rep.dump();
            }
        };

        // (a) During RUNNING_BURST
        assert_6_mutators_busy("burst_program_active");

        // (b) Advance to WAITING_IO -> all 6 still BUSY ("burst_program_active")
        for (int i = 0; i < 5000 && h8.Call("GET_STATUS")["payload"]["orchestrator_state"] != "WAITING_IO"; ++i) {
            ASSERT_TRUE(h8.ctx.StepOrchestratorCycle());
        }
        ASSERT_EQ(h8.Call("GET_STATUS")["payload"]["orchestrator_state"], "WAITING_IO");
        assert_6_mutators_busy("burst_program_active");

        // (c) Pause -> PAUSED -> all 6 still BUSY ("burst_program_paused")!
        ASSERT_EQ(h8.Call("PAUSE_JOB")["type"], "JOB_PAUSED");
        ASSERT_EQ(h8.Call("GET_STATUS")["payload"]["orchestrator_state"], "PAUSED");
        assert_6_mutators_busy("burst_program_paused");

        // Also verify CalibCorrupt() blocks RESUME_JOB and STEP_BACKWARD_HOLD_LEASE fail-closed!
        h8.ctx.Positioner()->CalibCorrupt() = true;
        const auto r_res_bad = h8.Call("RESUME_JOB");
        EXPECT_EQ(r_res_bad["payload"]["error_code"], "IO_ERROR");
        EXPECT_EQ(r_res_bad["payload"]["detail"], "corrupt_positioner_calib_registry");
        ASSERT_EQ(h8.Call("ACK_BACKWARD_WARNING", {{"operator_confirmed", true}})["type"], "BACKWARD_WARNING_ACKED");
        const auto r_bs_bad = h8.Call("STEP_BACKWARD_HOLD_LEASE", {{"lease_ms", 100}, {"speed_mm_s", 40.0}});
        EXPECT_EQ(r_bs_bad["payload"]["error_code"], "IO_ERROR");
        EXPECT_EQ(r_bs_bad["payload"]["detail"], "corrupt_positioner_calib_registry");
        h8.ctx.Positioner()->CalibCorrupt() = false;
        ASSERT_EQ(h8.Call("STOP_JOB")["type"], "JOB_STOPPED");

        // (d) During postflow_gas_active (after COMPLETED) -> all 6 still BUSY ("burst_program_paused")!
        ASSERT_EQ(h8.Call("WELD_SET_DRY_RUN", {{"dry_run", false}})["type"], "WELD_DRY_RUN_UPDATED");
        ASSERT_EQ(h8.Call("SET_WELD_RECIPE", {
            {"recipe_id", "mig_pf"}, {"wire_feed_mm_min", 5500.0}, {"voltage_v", 20.0}, {"current_a", 160.0},
            {"travel_speed_mm_s", 25.0}, {"preflow_ms", 3.0}, {"postflow_ms", 200.0}
        }, "ipc/1.0")["type"], "WELD_RECIPE_ACK");
        const char* kPf = "DEF PF8()\n  ArcStart(\"mig_pf\")\n  PTP_REL {A1 2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\n  ArcEnd()\nEND\n";
        ASSERT_EQ(h8.Call("SELECT_PROGRAM_BCO", {{"program_id", "pf8"}, {"src_source", kPf}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        ASSERT_EQ(h8.Call("SET_OPERATION_MODE", {{"mode", "AUTO"}}, "ipc/1.0")["type"], "OPERATION_MODE_CHANGED");
        ASSERT_EQ(h8.Call("START_JOB")["type"], "JOB_STARTED");
        for (int i = 0; i < 5000 && !h8.Call("GET_STATUS")["payload"].value("postflow_gas_active", false); ++i) {
            ASSERT_TRUE(h8.ctx.StepOrchestratorCycle());
        }
        ASSERT_TRUE(h8.Call("GET_STATUS")["payload"].value("postflow_gas_active", false));
        assert_6_mutators_busy("burst_program_paused");
        ASSERT_EQ(h8.Call("STOP_JOB")["type"], "JOB_STOPPED");
    }

    // 3. 6-axis cell (!HasExtAxes) unaffected by CalibCorrupt() flag
    {
        U3bIpcHarness h6("ipc_d4_6ax");
        h6.SelectAndHome("robot_package_e2_valid");
        ASSERT_FALSE(h6.ctx.Positioner()->HasExtAxes());
        h6.ctx.Positioner()->CalibCorrupt() = true;
        ASSERT_EQ(h6.Call("SELECT_PROGRAM_BCO", {{"program_id", "p6"}, {"src_source", "DEF P6()\n  PTP_REL {A1 2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        EXPECT_EQ(h6.Call("START_JOB", {{"allow_t1_dry_run", true}})["type"], "JOB_STARTED");
    }

    // 4. Real on-disk corrupt positioner calibration file on 8-axis legacy 6R+2 cell via SyncPackageCalibrationState!
    {
        const auto scratch = MakeScratch("ipc_d4_disk8");
        const auto pkg_dir = scratch / "packages", jobs_dir = scratch / "jobs", tools_dir = scratch / "tools";
        std::filesystem::create_directories(pkg_dir);
        std::filesystem::create_directories(jobs_dir);
        std::filesystem::create_directories(tools_dir / "positioner" / "ma2010_d500_8axis");
        {
            std::ofstream o8(pkg_dir / "ma2010_d500_8axis.yaml", std::ios::binary | std::ios::trunc);
            const char* k6 = "kinematics: {convention: standard_dh, ik_solver: auto, wrist_type: spherical, tcp_xyz_mm: [0, 0, 100], tcp_rpy_deg: [0, 0, 0], home_position_deg: [0, -20, 35, 0, -75, 0], joints: [{name: j1, revolute: true, dh: {a_mm: 150, alpha_deg: -90, d_mm: 505, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 180, max_acceleration_deg_s2: 360, max_jerk_deg_s3: 1800}},{name: j2, revolute: true, dh: {a_mm: 760, alpha_deg: 0, d_mm: 0, theta_offset_deg: -90, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j3, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -150, q_max_deg: 150, max_velocity_deg_s: 150, max_acceleration_deg_s2: 300, max_jerk_deg_s3: 1500}},{name: j4, revolute: true, dh: {a_mm: 0, alpha_deg: -90, d_mm: 900, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -180, q_max_deg: 180, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j5, revolute: true, dh: {a_mm: 0, alpha_deg: 90, d_mm: 0, theta_offset_deg: 0, sign: 1}, limits: {q_min_deg: -120, q_max_deg: 120, max_velocity_deg_s: 240, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}},{name: j6, revolute: true, dh: {a_mm: 0, alpha_deg: 0, d_mm: 100, theta_offset_deg: 0, sign: -1}, limits: {q_min_deg: -360, q_max_deg: 360, max_velocity_deg_s: 300, max_acceleration_deg_s2: 600, max_jerk_deg_s3: 3000}}]}\n";
            const char* s6 = "safety: {cycle_ns: 1000000, stale_feedback_ns: 5000000, stale_command_ns: 2000000, strictness: hard_reject, check_velocity: true, check_acceleration: true, check_cartesian: true, check_singularity: true, check_process: true, workspace_x_min: -3000, workspace_x_max: 3000, workspace_y_min: -3000, workspace_y_max: 3000, workspace_z_min: -3000, workspace_z_max: 3000, sigma_min_threshold: 0.001, jacobian_linear_scale_mm: 1000, torch_angle_max_deg: 150, travel_speed_max_mm_s: 1500, wire_feed_max_mm_min: 12000, work_normal: [0, 0, -1]}\n";
            o8 << "name: ma2010_d500_8axis\n" << k6 << "external_axes: {base_xyz_mm: [-980, 0, 840], base_rpy_deg: [0, 0, 0], faceplate_xyz_mm: [0, 0, 120], faceplate_rpy_deg: [0, 0, 0], joints: [{name: E1, type: rotary, origin_xyz_mm: [0, 0, 260], origin_rpy_deg: [0, 0, 0], axis: [0, -1, 0], home_deg: 0, limits: {q_min_deg: -135, q_max_deg: 135, max_velocity_deg_s: 80, max_acceleration_deg_s2: 240, max_jerk_deg_s3: 1200}},{name: E2, type: rotary, origin_xyz_mm: [0, 0, 0], origin_rpy_deg: [0, 0, 0], axis: [0, 0, -1], home_deg: 0, limits: {q_min_deg: -200, q_max_deg: 200, max_velocity_deg_s: 160, max_acceleration_deg_s2: 480, max_jerk_deg_s3: 2400}}]}\n" << s6;
        }
        { std::ofstream bad(tools_dir / "positioner" / "ma2010_d500_8axis" / "positioner_calib_rev_1.json", std::ios::binary); bad << "{corrupt_calib_json"; }
        OpenedSessionLog log_h(scratch / "dp", "disk8");
        SimulatedFeedbackPort fb8{}; MotionSimRunner r8(fb8, &log_h.ev_log); JobManager jm8(r8);
        ProgrammableWeldPort wp8{}; IpcWorkspaceConfig ws8{pkg_dir, jobs_dir, tools_dir};
        WeldWorkflowCoordinator wc8(r8, jm8, wp8, ws8, &log_h.ev_log);
        CellSharedContext ctx8(r8, jm8, &wc8, ws8, "", &log_h.ev_log, 150u, nullptr, "sess_disk8", true, &wp8);
        IpcDispatcher disp8(r8, jm8, ws8); disp8.SetWeldCoordinator(&wc8); disp8.SetCellContext(&ctx8);
        int64_t ts8 = 2000;
        auto call8 = [&](const std::string& tp, nlohmann::json pl = nlohmann::json::object()) {
            return nlohmann::json::parse(disp8.HandleRawRequest(MakeIpcEnv("ipc/1.1", tp, ts8, std::move(pl))), nullptr, false);
        };
        ASSERT_EQ(call8("SELECT_ROBOT_MODEL", {{"model_id", "ma2010_d500_8axis"}})["type"], "SELECT_ROBOT_MODEL_ACK");
        ASSERT_EQ(call8("START_HOMING", {{"speed_scale", 0.25}})["type"], "HOMING_STATE");
        ASSERT_EQ(r8.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(call8("SELECT_PROGRAM_BCO", {{"program_id", "p8d"}, {"src_source", "DEF P8D()\n  PTP_REL {A1 2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n"}, {"bco_confirmed", true}})["type"], "PROGRAM_BCO_SELECTED");
        // Without manually toggling CalibCorrupt(), PreflightRtcpJobGate MUST call SyncPackageCalibrationState and reject the corrupt disk file!
        const auto rep = call8("START_JOB", {{"allow_t1_dry_run", true}});
        EXPECT_EQ(rep["type"], "ERROR");
        EXPECT_EQ(rep["payload"]["error_code"], "IO_ERROR");
        EXPECT_EQ(rep["payload"]["detail"], "corrupt_positioner_calib_registry");
        EXPECT_TRUE(ctx8.Positioner()->CalibCorrupt());
    }
}

// ============================================================================
// GROUP 2: PROPERTY TEST (Randomized timer configs -> monotonic phases, 0 motion in dwell)
// ============================================================================

TEST(B21Debt01U3bWeldTimersR3, PropertyRandomizedWeldTimersMonotonicPhasesAndZeroDwellMotion) {
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    const ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    ProgrammableWeldPort wport{};
    WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    orch.SetToolSnapshot(tool);

    std::mt19937 rng(0xB213B02u);
    auto phase_rank = [](WeldState s) -> int {
        switch (s) {
            case WeldState::PREFLOW: return 1;
            case WeldState::IGNITING: return 2;
            case WeldState::ARC_ACTIVE: return 3;
            case WeldState::CRATER_FILL: return 4;
            case WeldState::POSTFLOW: return 5;
            case WeldState::IDLE: return 6;
            default: return 99;
        }
    };

    for (int trial = 0; trial < 24; ++trial) {
        ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "hp"), MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

        WeldRecipe r = MakeTimedRecipe("prop_" + std::to_string(trial));
        r.preflow_ns = static_cast<uint64_t>(rng() % 10u) * 1000000ULL;
        const uint64_t ign_delay_ms = rng() % 5u;
        r.ignition_timeout_ns = (ign_delay_ms + 8ULL) * 1000000ULL;
        r.crater_fill_ns = static_cast<uint64_t>(rng() % 8u) * 1000000ULL;
        r.postflow_ns = static_cast<uint64_t>(rng() % 9u) * 1000000ULL;
        r.arc_loss_timeout_ns = static_cast<uint64_t>(rng() % 4u) * 1000000ULL;
        wport.ignition_delay_ns = ign_delay_ms * 1000000ULL;
        const bool dry = (trial % 6 == 0);
        orch.SetDryRun(dry);
        wport.history.clear();

        const auto q_start = runner.CurrentAllJointPositions();
        ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);

        int max_rank = 0;
        bool saw_non_idle = false;
        std::array<double, 11> q_crater{};
        bool have_q_crater = false;
        for (int t = 0; t < 15000; ++t) {
            const auto sn = orch.Snapshot();
            if (sn.state == OrchestratorState::COMPLETED && !sn.postflow_gas_active && sn.weld_state == WeldState::IDLE) break;
            if (dry) {
                ASSERT_EQ(sn.weld_state, WeldState::IDLE);
                ASSERT_FALSE(sn.arc_enable_cmd);
            } else if (sn.weld_state != WeldState::IDLE) {
                saw_non_idle = true;
                const int rk = phase_rank(sn.weld_state);
                ASSERT_GE(rk, max_rank) << "Non-monotonic weld phase transition on trial " << trial;
                max_rank = rk;
                if (sn.weld_state == WeldState::PREFLOW || sn.weld_state == WeldState::IGNITING) {
                    ASSERT_DOUBLE_EQ(MaxJointDiff(runner.CurrentAllJointPositions(), q_start), 0.0);
                }
                if (sn.weld_state == WeldState::PREFLOW || sn.weld_state == WeldState::POSTFLOW) {
                    ASSERT_FALSE(sn.arc_enable_cmd);
                }
                if (sn.weld_state == WeldState::CRATER_FILL) {
                    if (!have_q_crater) { q_crater = runner.CurrentAllJointPositions(); have_q_crater = true; }
                    ASSERT_DOUBLE_EQ(MaxJointDiff(runner.CurrentAllJointPositions(), q_crater), 0.0);
                }
            }
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << "trial=" << trial << " fc=" << orch.Snapshot().fault_code;
        }
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(orch.Snapshot().weld_state, WeldState::IDLE);
        if (dry) {
            for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd || cmd.gas_valve_cmd);
        } else {
            EXPECT_TRUE(saw_non_idle);
        }
    }
    orch.SetDryRun(false);
}

// ============================================================================
// GROUP 3: FUZZ TEST (>= 10,000 adversarial fault & timer injections)
// ============================================================================

TEST(B21Debt01U3bWeldTimersR3, FuzzTenThousandAdversarialWeldTimerAndFeedbackFaults) {
    robotcore::config::RobotPackage pkg{};
    ASSERT_TRUE(robotcore::config::LoadRobotPackage(FixturePath("robot_package_e2_valid.yaml"), pkg).ok);
    ProgrammableWeldPort wport{};
    WeldProcessController ctrl(wport);
    WeldRecipe rec = MakeTimedRecipe("fuzz_rec");
    rec.preflow_ns = 3000000ULL;
    rec.ignition_timeout_ns = 8000000ULL;
    rec.crater_fill_ns = 4000000ULL;
    rec.postflow_ns = 4000000ULL;
    rec.arc_loss_timeout_ns = 3000000ULL;
    rec.stale_feedback_ns = 5000000ULL;
    ASSERT_EQ(ctrl.ConfigureRecipe(rec, pkg.safety), WeldStatus::OK);

    const double weird[] = {0.0, 1.0, -0.5, 2.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
    const OperationMode modes[] = {OperationMode::MANUAL_T1, OperationMode::MANUAL_T2, OperationMode::AUTO, OperationMode::EXT};
    std::mt19937 rng(0xB213BF0u);
    uint64_t now = 500000000ULL;
    uint64_t arc_hits = 0ULL, fault_hits = 0ULL;

    OperationMode md = OperationMode::AUTO;
    bool dry = false, estop = false, dflt = false;
    double ov = 0.85;
    RunnerState rst = RunnerState::TRAJECTORY_ACTIVE;
    for (int i = 0; i < 10500; ++i) {
        now += 1000000ULL;
        const uint32_t r = rng();
        if ((i % 15) == 0) {
            if ((r & 1u) == 0u) {
                wport.custom_fb_enabled = false;
                wport.gas_ok = true;
                wport.power_fault = false;
                wport.force_arc_loss = false;
                wport.stale_lag_ns = 0ULL;
                wport.ignition_delay_ns = 1000000ULL;
                md = ((r >> 1) & 1u) ? OperationMode::AUTO : OperationMode::EXT;
                dry = false; estop = false; dflt = false; ov = 0.9; rst = RunnerState::TRAJECTORY_ACTIVE;
                if (ctrl.State() == WeldState::FAULT_LATCHED) {
                    (void)ctrl.ClearFaultWhenSafe(now, {md, RunnerState::IDLE, 1.0, false, false, false});
                    now += 1000000ULL;
                }
                if (ctrl.State() == WeldState::IDLE) {
                    (void)ctrl.RequestArcStart(now, {md, rst, ov, estop, dflt, dry});
                    now += 1000000ULL;
                }
            } else {
                const bool custom_bad = (r % 5u == 0u);
                wport.custom_fb_enabled = custom_bad;
                if (custom_bad) {
                    wport.custom_fb = {(r & 2u) ? 0ULL : (now - ((r & 4u) ? 20000000ULL : 0ULL)), 0u,
                                       (r & 8u) != 0u, (r & 16u) != 0u, (r & 32u) != 0u,
                                       weird[(r >> 6) % 6u], weird[(r >> 9) % 6u], weird[(r >> 12) % 6u]};
                } else {
                    wport.gas_ok = (r % 3u != 0u);
                    wport.power_fault = (r % 7u == 0u);
                    wport.force_arc_loss = (r % 3u == 0u);
                    wport.stale_lag_ns = (r % 5u == 0u) ? 12000000ULL : 0ULL;
                    wport.ignition_delay_ns = static_cast<uint64_t>(r % 12u) * 1000000ULL;
                }
                md = modes[(r >> 2) % 4u];
                dry = ((r >> 14) & 1u) != 0u;
                estop = ((r >> 15) % 5u) == 0u;
                dflt = ((r >> 19) % 7u) == 0u;
                ov = ((r >> 23) % 4u == 0u) ? weird[(r >> 26) % 6u] : 0.85;
                rst = ((r >> 4) % 3u == 0u) ? RunnerState::IDLE : RunnerState::TRAJECTORY_ACTIVE;
            }
        }
        const WeldMotionContext ctx{md, rst, ov, estop, dflt, dry};
        if ((i % 15) == 10 && ctrl.State() == WeldState::ARC_ACTIVE && (r % 3u == 0u)) {
            (void)ctrl.RequestArcStop(now);
            now += 1000000ULL;
        }
        (void)ctrl.StepCycle(now, ctx);

        const auto& cmd = ctrl.LastCommand();
        if (ctrl.State() == WeldState::FAULT_LATCHED) {
            ++fault_hits;
            ASSERT_FALSE(cmd.arc_enable_cmd);
            ASSERT_FALSE(cmd.gas_valve_cmd);
        }
        if (cmd.arc_enable_cmd) {
            ++arc_hits;
            ASSERT_FALSE(cmd.dry_run_active);
            ASSERT_TRUE(AllowsLiveWeldArc(md));
            ASSERT_FALSE(estop || dflt);
        }
    }
    EXPECT_GT(fault_hits, 500ULL);
    EXPECT_GE(arc_hits, 10ULL);

    // Direct HybridBurstOrchestrator / BurstWeldStateMachine adversarial feedback fuzz (>= 1,200 ticks across 80 episodes)
    SimulatedFeedbackPort fb_o{};
    MotionSimRunner r_o(fb_o);
    ASSERT_EQ(r_o.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    const ToolFrameSnapshot tool_o{"torch", "base", r_o.Package().safety.tcp_xyz_mm, r_o.Package().safety.tcp_rpy_rad};
    ProgrammableWeldPort wp_o{};
    WeldProcessController wc_o(wp_o);
    HybridBurstOrchestrator orch_o(r_o, &wc_o, &wp_o);
    orch_o.SetToolSnapshot(tool_o);
    uint64_t orch_faults = 0ULL, orch_arcs = 0ULL;
    for (int ep = 0; ep < 80; ++ep) {
        orch_o.ResetProgram();
        fb_o.SetHardwareEstop(false);
        (void)r_o.RunUntilSettled(2000ULL);
        if (r_o.State() == RunnerState::FAULT_LATCHED) ASSERT_EQ(r_o.ResetFaultWhenHardwareSafe(), MotionStatus::OK);
        ASSERT_EQ(r_o.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
        ASSERT_EQ(r_o.StartHoming(0.25, "fh"), MotionStatus::OK);
        ASSERT_EQ(r_o.RunUntilSettled(30000ULL), MotionStatus::OK);
        ASSERT_EQ(r_o.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);
        ASSERT_EQ(r_o.SetSpeedOverride(1.0), MotionStatus::OK);
        wp_o.custom_fb_enabled = false; wp_o.gas_ok = true; wp_o.power_fault = false; wp_o.force_arc_loss = false; wp_o.stale_lag_ns = 0ULL; wp_o.ignition_delay_ns = 2000000ULL;
        WeldRecipe ro = MakeTimedRecipe("fo_" + std::to_string(ep));
        ro.preflow_ns = 2000000ULL; ro.crater_fill_ns = 3000000ULL; ro.postflow_ns = 3000000ULL; ro.arc_loss_timeout_ns = 2000000ULL;
        ASSERT_EQ(orch_o.LoadAndSelectProgram(MakeWeldSeamIr(r_o, tool_o, ro), true), OrchestratorStatus::OK);
        ASSERT_EQ(orch_o.StartProgram(), OrchestratorStatus::OK);
        const uint32_t atk = rng() % 8u;
        const int inject_at = 1 + static_cast<int>(rng() % 12u);
        for (int t = 0; t < 25; ++t) {
            if (t == inject_at) {
                if (atk == 0u) wp_o.gas_ok = false;
                else if (atk == 1u) wp_o.power_fault = true;
                else if (atk == 2u) wp_o.force_arc_loss = true;
                else if (atk == 3u) wp_o.stale_lag_ns = 15000000ULL;
                else if (atk == 4u) { wp_o.custom_fb_enabled = true; wp_o.custom_fb = {r_o.CurrentTimeNs(), 0u, true, false, true, std::numeric_limits<double>::quiet_NaN(), 20.0, 150.0}; }
                else if (atk == 5u) (void)r_o.RequestHoldStop("fuzz_ext_hold");
                else if (atk == 6u) fb_o.SetHardwareEstop(true);
            }
            const auto st = orch_o.StepTick1ms();
            const auto sn = orch_o.Snapshot();
            if (sn.state == OrchestratorState::FAULTED) {
                ++orch_faults;
                ASSERT_FALSE(sn.arc_enable_cmd);
                ASSERT_FALSE(wp_o.last_cmd.arc_enable_cmd || wp_o.last_cmd.gas_valve_cmd);
                break;
            }
            if (sn.arc_enable_cmd) {
                ++orch_arcs;
                ASSERT_EQ(r_o.State(), RunnerState::TRAJECTORY_ACTIVE);
                ASSERT_TRUE(AllowsLiveWeldArc(r_o.Mode()));
            }
            if (st != OrchestratorStatus::OK) break;
        }
    }
    EXPECT_GT(orch_faults, 30ULL);
    EXPECT_GT(orch_arcs, 20ULL);
}

// ============================================================================
// GROUP 4: TIMING BENCHMARKS (1 kHz Orchestrator & noexcept WeldProcessController)
// ============================================================================

TEST(B21Debt01U3bWeldTimersR3, TimingBurstWeldTimers1kHzBudgetAndMicrobenchmark) {
    static_assert(noexcept(std::declval<WeldProcessController&>().StepCycle(
        uint64_t{}, std::declval<const WeldMotionContext&>())));

    // 1. Full Burst PREFLOW -> IGNITING -> ARC_ACTIVE -> CRATER_FILL -> POSTFLOW StepTick1ms() latency
    SimulatedFeedbackPort fb{};
    MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::MANUAL_T1), MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "ht"), MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(30000ULL), MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(OperationMode::AUTO), MotionStatus::OK);

    ProgrammableWeldPort wport{};
    wport.ignition_delay_ns = 3000000ULL;
    WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    const ToolFrameSnapshot tool{"torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    orch.SetToolSnapshot(tool);

    const WeldRecipe r = MakeTimedRecipe("tm_rec");
    ASSERT_EQ(orch.LoadAndSelectProgram(MakeWeldSeamIr(runner, tool, r), true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);

    std::vector<double> tick_us;
    tick_us.reserve(1024u);
    for (int t = 0; t < 10000; ++t) {
        if (orch.Snapshot().state == OrchestratorState::COMPLETED && !orch.Snapshot().postflow_gas_active) break;
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        tick_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    ASSERT_GT(tick_us.size(), 100u);
    std::sort(tick_us.begin(), tick_us.end());
    const double orch_p50 = tick_us[tick_us.size() / 2u];
    const double orch_p99 = tick_us[(tick_us.size() * 99u) / 100u];

    // 2. WeldProcessController::StepCycle microbenchmark (50,000 ticks with arc_loss_timeout_ns active)
    SimulatedWeldProcessPort sp{};
    sp.SetIgnitionDelayNs(1000000ULL);
    WeldProcessController mc(sp);
    WeldRecipe mr = MakeTimedRecipe("mc_rec");
    mr.preflow_ns = 1000000ULL;
    mr.arc_loss_timeout_ns = 5000000ULL;
    ASSERT_EQ(mc.ConfigureRecipe(mr, runner.Package().safety), WeldStatus::OK);
    const WeldMotionContext ctx{OperationMode::AUTO, RunnerState::TRAJECTORY_ACTIVE, 1.0, false, false, false};
    uint64_t now = 100000000ULL;
    ASSERT_EQ(mc.RequestArcStart(now, ctx), WeldStatus::OK);
    for (int w = 0; w < 6; ++w) { now += 1000000ULL; ASSERT_EQ(mc.StepCycle(now, ctx), WeldStatus::OK); }
    ASSERT_EQ(mc.State(), WeldState::ARC_ACTIVE);

    std::vector<double> wc_us;
    wc_us.reserve(50000u);
    for (int k = 0; k < 50000; ++k) {
        now += 1000000ULL;
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(mc.StepCycle(now, ctx), WeldStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        wc_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(wc_us.begin(), wc_us.end());
    const double wc_p50 = wc_us[25000u];
    const double wc_p99 = wc_us[49500u];
    std::printf("[U3B_TIMING_US] orch_p50=%.2f orch_p99=%.2f wctrl_p50=%.2f wctrl_p99=%.2f\n",
                orch_p50, orch_p99, wc_p50, wc_p99);
    EXPECT_LT(orch_p50, 150.0);
    EXPECT_LT(orch_p99, 800.0);
    EXPECT_LT(wc_p50, 5.0);
    EXPECT_LT(wc_p99, 25.0);
}
}  // namespace
