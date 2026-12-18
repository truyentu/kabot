#include <gtest/gtest.h>
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include "robotcontroller/exec/HybridBurstOrchestrator.hpp"
#include "robotcontroller/planning/ApprovedSkillTemplateRegistry.hpp"
#include "robotcontroller/planning/NdofCellSupport.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

class RecordingWeldPort final : public welding::IWeldProcessPort {
public:
    welding::WeldProcessFeedback ReadProcessFeedback(uint64_t now_ns) noexcept override {
        return {now_ns, ++seq_, gas_ok, power_fault, last_cmd.arc_enable_cmd && !last_cmd.dry_run_active && gas_ok && !power_fault,
                last_cmd.requested_wire_feed_mm_min, last_cmd.requested_voltage_v, last_cmd.requested_current_a};
    }
    void ApplyWeldCommand(const welding::WeldCommandOutput& cmd, uint64_t) noexcept override {
        last_cmd = cmd;
        history.push_back(cmd);
    }
    welding::WeldCommandOutput last_cmd{};
    std::vector<welding::WeldCommandOutput> history;
    bool gas_ok = true, power_fault = false;
private:
    uint32_t seq_ = 0;
};

std::string FixturePath(const char* file) {
    return std::string(ROBOTCONTROLLER_FIXTURE_DIR) + "/" + file;
}

MotionSegmentIr MakeJointSeg(MotionPrimitiveKind kind, const std::array<double, 11>& q_tgt, uint32_t line_no, const char* nid, double vel_scale = 0.22) {
    MotionSegmentIr s{};
    s.kind = kind;
    s.space = TargetSpaceKind::JOINT_RAD;
    s.target_q_rad = q_tgt;
    s.vel_scale = vel_scale;
    s.speed_mm_s = 120.0;
    s.span.line_no = line_no;
    std::snprintf(s.span.node_id, sizeof(s.span.node_id), "%s", nid);
    return s;
}

TEST(HybridBurstOrchestratorIsrR3, UnitWholeBurstPreflightSixStagesZeroMotionAndCornerBlend) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    jobs::ToolFrameSnapshot tool{};
    tool.tcp_id = "torch_std";
    tool.tcp_xyz_mm = runner.Package().safety.tcp_xyz_mm;
    tool.tcp_rpy_rad = runner.Package().safety.tcp_rpy_rad;

    const auto q_home = runner.CurrentAllJointPositions();
    auto q1 = q_home, q2 = q_home, q3 = q_home;
    q1[0] += 0.08; q1[1] -= 0.04;
    q2[0] += 0.16; q2[1] -= 0.08;
    q3[0] += 0.24; q3[1] -= 0.10;

    std::array<double, 3> xyz1{}, rpy1{}, xyz2{}, rpy2{}, xyz3{}, rpy3{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q1, xyz1, rpy1));
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q2, xyz2, rpy2));
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q3, xyz3, rpy3));

    auto assert_zero_motion_reject = [&](HybridBurstOrchestrator& orch, BurstProgramIr ir, OrchestratorStatus exp_st,
                                         BurstPreflightStage exp_stage, uint32_t exp_line) {
        const auto q_before = runner.CurrentAllJointPositions();
        const uint32_t seq_before = runner.ReadIoState().last_cmd_seq;
        ASSERT_EQ(orch.LoadAndSelectProgram(std::move(ir), true), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), exp_st);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.LastPreflight().failed_stage, exp_stage);
        EXPECT_TRUE(orch.LastPreflight().samples.empty());
        EXPECT_EQ(orch.Snapshot().active_span.line_no, exp_line);
        EXPECT_EQ(runner.CurrentAllJointPositions(), q_before);
        EXPECT_EQ(runner.ReadIoState().last_cmd_seq, seq_before);
    };

    HybridBurstOrchestrator orch(runner);
    orch.SetToolSnapshot(tool);

    // P1a: Weave forbidden on PTP / SPLINE / RTCP -> 0 motion
    {
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        auto s1 = MakeJointSeg(MotionPrimitiveKind::PTP, q1, 11u, "n1");
        auto s2 = MakeJointSeg(MotionPrimitiveKind::SLIN, q2, 12u, "n2");
        s2.has_weave = true; s2.weave.pattern = welding::WeavePattern::TRIANGULAR; s2.weave.amplitude_mm = 2.0; s2.weave.wavelength_mm = 10.0;
        ir.blocks[0].motion_segments = {s1, s2};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P1_IK_AND_WEAVE, 12u);
    }

    // P1b: Final segment IK / joint limit failure -> entire 3-segment burst rejected with 0 motion
    {
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        auto q_bad = q3; q_bad[0] = 9.5;  // Exceeds [-pi, pi] on final segment only
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 21u, "s1"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q2, 22u, "s2"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q_bad, 23u, "s3")};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P1_IK_AND_WEAVE, 23u);
    }

    // P1c: CIRC with valid end pose but unreachable aux pose -> rejected at P1 with 0 motion
    {
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        MotionSegmentIr cseg{}; cseg.kind = MotionPrimitiveKind::CIRC; cseg.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        cseg.aux_xyz_rpy_mm_rad = {99000.0, 0.0, 99000.0, rpy2[0], rpy2[1], rpy2[2]};
        cseg.target_xyz_rpy_mm_rad = {xyz2[0], xyz2[1], xyz2[2], rpy2[0], rpy2[1], rpy2[2]};
        cseg.speed_mm_s = 120.0; cseg.span.line_no = 27u;
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 26u, "s1"), cseg};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P1_IK_AND_WEAVE, 27u);
    }

    // P2: T1 speed exceeded on final segment -> 0 motion
    {
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        MotionSegmentIr s_fast{}; s_fast.kind = MotionPrimitiveKind::LIN; s_fast.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        s_fast.target_xyz_rpy_mm_rad = {xyz3[0], xyz3[1], xyz3[2], rpy3[0], rpy3[1], rpy3[2]};
        s_fast.speed_mm_s = 285.0; s_fast.span.line_no = 33u;
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 31u, "s1"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q2, 32u, "s2"), s_fast};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P2_VELOCITY_AND_T1, 33u);
    }

    // P3: SPS.SUB $OUT[12] conflict on final segment TRIGGER -> 0 motion
    {
        planning::SubmitIoRule rule{}; rule.rule_id = "r12"; rule.op = planning::SubmitRuleOp::SET_CONST; rule.target_out_pin = 12; rule.const_val = true;
        orch.SetSubmitRules({rule});
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        auto s3 = MakeJointSeg(MotionPrimitiveKind::PTP, q3, 43u, "s3");
        TriggerActionIr tr{}; tr.out_pin = 12u; tr.out_val = true; tr.at_end = true; tr.span.line_no = 44u;
        s3.triggers.push_back(tr);
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 41u, "s1"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q2, 42u, "s2"), s3};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::SUBMIT_IO_CONFLICT, BurstPreflightStage::P3_SUBMIT_IO_CONFLICT, 44u);
        EXPECT_EQ(orch.LastPreflight().conflict_out_mask64, (1ULL << 11));
        orch.SetSubmitRules({});
    }

    // P4: Capsule-OBB collision exclusively on final segment -> 0 motion
    {
        planning::ValidatedSceneView scene{}; scene.valid = true; scene.ts_ns = 1000000000ULL;
        planning::SceneObbInBase obb{}; obb.obstacle_id = "end_fixture"; obb.kind = "fixture";
        obb.center_base_mm = xyz3; obb.half_extents_mm = {6.0, 6.0, 6.0};
        scene.obstacles_base.push_back(obb);
        orch.SetSceneAndZones(&scene, 1000000000ULL, nullptr);
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 51u, "s1"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q2, 52u, "s2"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q3, 53u, "s3")};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P4_COLLISION, 53u);
        orch.SetSceneAndZones(nullptr, 0ULL, nullptr);
    }

    // P5: WorkspaceZoneMonitor INSIDE_STOP exclusively at final waypoint -> 0 motion
    {
        robotcore::safety::WorkspaceZoneSetPod zones{}; zones.cartesian_count = 1u;
        zones.cartesian[0].id = 1u; zones.cartesian[0].mode = robotcore::safety::ZoneMode::INSIDE_STOP;
        zones.cartesian[0].min_xyz_mm = {xyz3[0] - 25.0, xyz3[1] - 25.0, xyz3[2] - 25.0};
        zones.cartesian[0].max_xyz_mm = {xyz3[0] + 25.0, xyz3[1] + 25.0, xyz3[2] + 25.0};
        orch.SetSceneAndZones(nullptr, 0ULL, &zones);
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 61u, "s1"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q2, 62u, "s2"),
                                        MakeJointSeg(MotionPrimitiveKind::PTP, q3, 63u, "s3")};
        assert_zero_motion_reject(orch, ir, OrchestratorStatus::PREFLIGHT_REJECTED, BurstPreflightStage::P5_WORKSPACE_ZONES, 63u);
        orch.SetSceneAndZones(nullptr, 0ULL, nullptr);
    }

    // P6: SafetyShield Cartesian AABB violation exclusively near final sample -> 0 samples emitted
    {
        robotcore::config::RobotPackage custom_pkg = runner.Package();
        const double y_mid = 0.5 * (xyz2[1] + xyz3[1]);
        if (xyz3[1] > xyz2[1]) custom_pkg.safety.workspace_y_max = y_mid;
        else custom_pkg.safety.workspace_y_min = y_mid;
        BurstPreflightContext pctx{custom_pkg, tool, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr};
        BurstPreflightResult res{};
        const std::vector<MotionSegmentIr> segs{MakeJointSeg(MotionPrimitiveKind::PTP, q1, 71u, "s1"),
                                                MakeJointSeg(MotionPrimitiveKind::PTP, q2, 72u, "s2"),
                                                MakeJointSeg(MotionPrimitiveKind::PTP, q3, 73u, "s3")};
        EXPECT_EQ(RunBurstPreflightPipeline(pctx, segs, res), BurstPreflightStatus::SAFETY_SHIELD_REJECTED);
        EXPECT_EQ(res.failed_stage, BurstPreflightStage::P6_SAFETY_SHIELD_DRY_RUN);
        EXPECT_NE(res.shield_violation_code, 0u);
        EXPECT_EQ(res.offending_span.line_no, 73u);
        EXPECT_TRUE(res.samples.empty());
    }

    // C_DIS corner blending vs WEAVE_CDIS_SUPPRESSED_EXACT_STOP verification
    {
        MotionSegmentIr a{}, b{};
        a.kind = b.kind = MotionPrimitiveKind::LIN; a.space = b.space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
        a.target_xyz_rpy_mm_rad = {xyz1[0], xyz1[1], xyz1[2], rpy1[0], rpy1[1], rpy1[2]};
        b.target_xyz_rpy_mm_rad = {xyz2[0], xyz2[1], xyz2[2], rpy2[0], rpy2[1], rpy2[2]};
        a.speed_mm_s = b.speed_mm_s = 90.0; a.c_dis_mm = 15.0;
        BurstPreflightContext pctx{runner.Package(), tool, q_home, true, 1.0, 1.0, nullptr, nullptr, 0ULL, {}, nullptr};
        BurstPreflightResult blend_res{}, weave_res{};
        ASSERT_EQ(RunBurstPreflightPipeline(pctx, {a, b}, blend_res), BurstPreflightStatus::OK);
        EXPECT_FALSE(blend_res.weave_cdis_suppressed_exact_stop);

        a.has_weave = true; a.weave.pattern = welding::WeavePattern::SINUSOIDAL; a.weave.amplitude_mm = 1.5; a.weave.wavelength_mm = 10.0;
        ASSERT_EQ(RunBurstPreflightPipeline(pctx, {a, b}, weave_res), BurstPreflightStatus::OK);
        EXPECT_TRUE(weave_res.weave_cdis_suppressed_exact_stop);
        EXPECT_EQ(weave_res.diagnostic_code, "WEAVE_CDIS_SUPPRESSED_EXACT_STOP");
        EXPECT_LT(blend_res.samples.size(), weave_res.samples.size());  // Blended trajectory overlaps corner steps!

        // Spec [M-01]: Verify LIN Cartesian straightness (<1.0 mm chord deviation) & actual lateral Weave oscillation (>=1.0 mm)
        std::array<double, 3> p0{}, r0{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_home, p0, r0));
        auto max_perp_mm = [&](const std::vector<BurstTrajectorySamplePod>& smps, const std::array<double, 3>& pa, const std::array<double, 3>& pb) {
            const double dx = pb[0] - pa[0], dy = pb[1] - pa[1], dz = pb[2] - pa[2];
            const double len = std::hypot(dx, std::hypot(dy, dz));
            double best = 0.0;
            for (const auto& s : smps) {
                std::array<double, 11> q11{}; for (int j = 0; j < 11; ++j) q11[static_cast<std::size_t>(j)] = s.q_rad[j];
                std::array<double, 3> pt{}, rt{};
                if (!planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q11, pt, rt)) continue;
                const double vx = pt[0] - pa[0], vy = pt[1] - pa[1], vz = pt[2] - pa[2];
                const double proj = (vx * dx + vy * dy + vz * dz) / std::max(1.0e-6, len);
                const double px = vx - (proj / std::max(1.0e-6, len)) * dx;
                const double py = vy - (proj / std::max(1.0e-6, len)) * dy;
                const double pz = vz - (proj / std::max(1.0e-6, len)) * dz;
                best = std::max(best, std::hypot(px, std::hypot(py, pz)));
            }
            return best;
        };
        BurstPreflightResult lin_only{}, weave_only{};
        MotionSegmentIr lin_seg = a; lin_seg.has_weave = false; lin_seg.c_dis_mm = 0.0;
        ASSERT_EQ(RunBurstPreflightPipeline(pctx, {lin_seg}, lin_only), BurstPreflightStatus::OK);
        EXPECT_LT(max_perp_mm(lin_only.samples, p0, xyz1), 1.0);
        MotionSegmentIr wv_seg = a; wv_seg.c_dis_mm = 0.0;
        ASSERT_EQ(RunBurstPreflightPipeline(pctx, {wv_seg}, weave_only), BurstPreflightStatus::OK);
        EXPECT_GT(max_perp_mm(weave_only.samples, p0, xyz1), 1.0);
        EXPECT_LT(max_perp_mm(weave_only.samples, p0, xyz1), 2.5);
    }
}

TEST(HybridBurstOrchestratorIsrR3, UnitIsrBrakePosRetZeroArcLeakUnwindVsNormalReturnAndDualResumeGate) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);

    RecordingWeldPort weld_port{};
    welding::WeldProcessController weld_ctrl(weld_port);
    HybridBurstOrchestrator orch(runner, &weld_ctrl, &weld_port);
    jobs::ToolFrameSnapshot tool{}; tool.tcp_id = "torch_std";
    tool.tcp_xyz_mm = runner.Package().safety.tcp_xyz_mm; tool.tcp_rpy_rad = runner.Package().safety.tcp_rpy_rad;
    orch.SetToolSnapshot(tool);

    const auto q_home = runner.CurrentAllJointPositions();
    auto q_end = q_home; q_end[0] += 0.08; q_end[1] -= 0.04;
    std::array<double, 3> xyz_home{}, rpy_home{}, xyz_end{}, rpy_end{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_home, xyz_home, rpy_home));
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_end, xyz_end, rpy_end));

    // 1. Live weld seam interrupted by $IN[7] -> TOUCH_ISR -> BRAKE -> LIN_REL(+Z 12 mm) -> KRL_ISR_RESUME unwind:
    //    Verify 0 ticks of arc_enable_cmd leak after BRAKE, PostFlow gas maintained, no false WELD_UNCLOSED_ARC!
    KrlCompileInput krl{};
    krl.program_id = "isr_arc_kill_test"; krl.module_name = "WELD_MAIN";
    char src_buf[1536]{};
    std::snprintf(src_buf, sizeof(src_buf),
                  "DEF WELD_MAIN()\n"
                  "  INTERRUPT DECL 10 WHEN $IN[7]==TRUE DO TOUCH_ISR()\n"
                  "  INTERRUPT ON 10\n"
                  "  $VEL.CP = 0.080\n"
                  "  ArcStart(\"mig_root\", 5800.0, 21.0, 175.0)\n"
                  "  TRIGGER WHEN PATH=2.0 DELAY=0 DO $OUT[5]=TRUE\n"
                  "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                  "  ArcEnd()\n"
                  "  $OUT[8] = TRUE\n"
                  "  INTERRUPT OFF 10\n"
                  "END\n"
                  "DEF TOUCH_ISR()\n"
                  "  INTERRUPT OFF 10\n"
                  "  BRAKE\n"
                  "  LIN_REL {X 0.0, Y 0.0, Z 12.0, A 0.0, B 0.0, C 0.0}\n"
                  "  RESUME\n"
                  "END\n",
                  xyz_end[0], xyz_end[1], xyz_end[2], rpy_end[2] / kDegToRad, rpy_end[1] / kDegToRad, rpy_end[0] / kDegToRad);
    krl.src_source = src_buf;
    BurstProgramIr ir{}; CompileDiagnostic diag{};
    ASSERT_EQ(CompileKrlToBurstIr(krl, ir, &diag), CompileStatus::OK) << diag.message;
    ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    EXPECT_GT(orch.LastPreflight().samples.size(), kBurstWindowCapacity);  // >256 samples sliding window!

    for (int t = 0; t < 600; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    EXPECT_TRUE(orch.Snapshot().arc_enable_cmd);
    EXPECT_TRUE(weld_port.last_cmd.arc_enable_cmd);

    // Fire $IN[7] rising edge mid-seam!
    const std::size_t hist_at_irq = weld_port.history.size();
    orch.SetDigitalInMask64(1ULL << 6);
    ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    // BRAKE executed on this exact tick -> arc MUST already be locked OFF with PostFlow gas ON!
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_TRUE(orch.Snapshot().power_source_locked_off);
    EXPECT_TRUE(orch.Snapshot().postflow_gas_active);
    EXPECT_FALSE(weld_port.last_cmd.arc_enable_cmd);
    EXPECT_TRUE(weld_port.last_cmd.gas_valve_cmd);

    int arc_leak_ticks = 0;
    bool saw_isr_braking_or_pos_ret = false;
    for (int t = 0; t < 4000; ++t) {
        if (orch.Snapshot().state == OrchestratorState::COMPLETED && !orch.Snapshot().postflow_gas_active) break;
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        if (orch.Snapshot().arc_enable_cmd || weld_port.last_cmd.arc_enable_cmd) ++arc_leak_ticks;
        if (orch.Snapshot().pos_ret.valid) saw_isr_braking_or_pos_ret = true;
    }
    for (std::size_t k = hist_at_irq; k < weld_port.history.size(); ++k) {
        if (weld_port.history[k].arc_enable_cmd) ++arc_leak_ticks;
    }
    EXPECT_EQ(arc_leak_ticks, 0);
    EXPECT_TRUE(saw_isr_braking_or_pos_ret);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    EXPECT_FALSE(orch.Snapshot().postflow_gas_active);
    EXPECT_NE(orch.DigitalOutMask64() & (1ULL << 7), 0ULL);  // Post-seam $OUT[8]=TRUE executed after unwind!
    EXPECT_GT(std::fabs(runner.CurrentAllJointPositions()[0] - q_home[0]), 0.003);
    EXPECT_GT(std::fabs(runner.CurrentAllJointPositions()[0] - q_end[0]), 0.02);  // Did NOT finish aborted seam!

    // 2. Normal ISR return WITHOUT KRL_ISR_RESUME on non-weld burst -> resumes from $POS_RET to exact target!
    {
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        KrlCompileInput krl_norm{};
        krl_norm.program_id = "isr_normal_ret"; krl_norm.module_name = "NORM_MAIN";
        std::snprintf(src_buf, sizeof(src_buf),
                      "DEF NORM_MAIN()\n"
                      "  INTERRUPT DECL 5 WHEN $IN[2]==TRUE DO LOG_ISR()\n"
                      "  INTERRUPT ON 5\n"
                      "  $VEL.CP = 0.090\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "END\n"
                      "DEF LOG_ISR()\n"
                      "  INTERRUPT OFF 5\n"
                      "  BRAKE\n"
                      "  $OUT[9] = TRUE\n"
                      "  LIN_REL {X 0.0, Y 0.0, Z 8.0, A 0.0, B 0.0, C 0.0}\n"
                      "END\n",
                      xyz_end[0], xyz_end[1], xyz_end[2], rpy_end[2] / kDegToRad, rpy_end[1] / kDegToRad, rpy_end[0] / kDegToRad);
        krl_norm.src_source = src_buf;
        BurstProgramIr ir_norm{};
        ASSERT_EQ(CompileKrlToBurstIr(krl_norm, ir_norm, &diag), CompileStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_norm, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 50; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        orch.SetDigitalInMask64(1ULL << 1);  // Trigger $IN[2]
        ASSERT_EQ(orch.RunUntilBlockedOrDone(12000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_NE(orch.DigitalOutMask64() & (1ULL << 8), 0ULL);
        std::array<double, 3> fin_xyz{}, fin_rpy{};
        ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, runner.CurrentAllJointPositions(), fin_xyz, fin_rpy));
        EXPECT_NEAR(fin_xyz[0], xyz_end[0], 0.5);
        EXPECT_NEAR(fin_xyz[1], xyz_end[1], 0.5);
        EXPECT_NEAR(fin_xyz[2], xyz_end[2], 0.5);
    }

    // 3. IPC_RESUME_JOB Dual Gate when paused mid-seam + WAIT FOR $IN <= 5ms fault scan + #BSTEP BCO gate
    {
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home2"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 40; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);  // Cut immediately on IpcPauseJob
        for (int t = 0; t < 300 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t)
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_TRUE(orch.Snapshot().paused_in_seam);

        // Dual gate rejection checks
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::WELD_INTERRUPT_ACK_REQUIRED);
        orch.AcknowledgeWeldInterrupt(false);
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::SEAM_OVERLAP_RESTART_REQUIRED);
        orch.AcknowledgeWeldInterrupt(true);  // Seam overlap restart ready!
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);

        // #BSTEP Hold Lease in T1 across PTP_REL -> Deadman > 250ms stop & forward BCO lock
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        KrlCompileInput krl_rel{};
        krl_rel.src_source = "DEF M()\n$OUT[4] = TRUE\nPTP_REL {A1 -4.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n";
        BurstProgramIr ir_rel{};
        ASSERT_EQ(CompileKrlToBurstIr(krl_rel, ir_rel, &diag), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_rel, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        const uint64_t out_before_bstep = orch.DigitalOutMask64();
        ASSERT_EQ(orch.SetStepMode(StepExecMode::BSTEP), OrchestratorStatus::OK);
        orch.BstepRing().AcknowledgeBackwardWarning(true);
        EXPECT_EQ(orch.StepBackwardHoldLease(300000000ULL, 80.0), BstepStatus::INVALID_ARGUMENT);  // > 250ms rejected!
        ASSERT_EQ(orch.StepBackwardHoldLease(250000000ULL, 80.0), BstepStatus::OK);
        for (int t = 0; t < 270; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).lease_active);  // Expired > 250ms -> auto-stopped!
        EXPECT_EQ(orch.DigitalOutMask64(), out_before_bstep);  // $OUT never inverted by #BSTEP!
        EXPECT_EQ(orch.BstepRing().Snapshot().arrow_state, BstepArrowState::BLOCKED_BCO_REQUIRED);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::GO), OrchestratorStatus::OK);
        ASSERT_EQ(orch.BlockSelectLine(0u, 2u, false), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::BCO_REQUIRED);
        ASSERT_EQ(orch.ConfirmBco(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::READY);

        // WAIT FOR $IN fault scan latency <= 5 ms (verified in 1 ms == 1 tick!)
        KrlCompileInput krl_wait{};
        krl_wait.src_source = "DEF W()\nWAIT FOR $IN[11]==TRUE\nEND\n";
        BurstProgramIr ir_wait{};
        ASSERT_EQ(CompileKrlToBurstIr(krl_wait, ir_wait, &diag), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_wait, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        const uint64_t t_fault_inject_ns = runner.CurrentTimeNs();
        fb.SetHardwareEstop(true);
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_LE(runner.CurrentTimeNs() - t_fault_inject_ns, 5000000ULL);  // 1 ms <= 5 ms!
    }
}

TEST(HybridBurstOrchestratorIsrR3, PropertyZeroMotionOnAnyPreflightRejectAndSkillFlowParity) {
    // 1. KRL vs SkillFlow execution parity on N-DOF Gantry PPPRR (5-DOF) & 6R
    {
        jobs::SimulatedFeedbackPort fb_k{}, fb_s{};
        jobs::MotionSimRunner run_k(fb_k), run_s(fb_s);
        ASSERT_EQ(run_k.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        ASSERT_EQ(run_s.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
        HybridBurstOrchestrator orch_k(run_k), orch_s(run_s);
        KrlCompileInput krl{};
        krl.src_source = "DEF P()\nWHILE $IN[1]==FALSE ; @MAX_ITER=3\n  WAIT SEC 0.002\nENDWHILE\nEND\n";
        BurstProgramIr ir_w{};
        ASSERT_EQ(CompileKrlToBurstIr(krl, ir_w), CompileStatus::OK);
        ASSERT_EQ(orch_k.LoadAndSelectProgram(ir_w, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch_k.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch_k.RunUntilBlockedOrDone(100ULL), OrchestratorStatus::LOOP_LIMIT_EXCEEDED);

        const nlohmann::json sf = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "p"},
            {"nodes", nlohmann::json::array({
                {{"node_id", "n1"}, {"type", "ptp_rel"}, {"vel_scale", 0.2}, {"target_q_deg", {6.0, -3.0, 2.0, 0.0, 0.0, 0.0}}},
                {{"node_id", "n2"}, {"type", "if"}, {"cond", {{"in_pin", 2}, {"expected_val", true}}},
                 {"then_nodes", nlohmann::json::array({{{"node_id", "n3"}, {"type", "set_out"}, {"pin", 6}, {"val", true}}})}}
            })}
        };
        BurstProgramIr ir_sf{}, ir_kr{};
        ASSERT_EQ(CompileSkillFlowToBurstIr(sf.dump(), ir_sf), CompileStatus::OK);
        ASSERT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nPTP_REL {A1 6.0, A2 -3.0, A3 2.0, A4 0.0, A5 0.0, A6 0.0}\nIF $IN[2]==TRUE THEN\n  $OUT[6] = TRUE\nENDIF\nEND\n", 0}, ir_kr), CompileStatus::OK);
        orch_k.SetDigitalInMask64(1ULL << 1); orch_s.SetDigitalInMask64(1ULL << 1);
        ASSERT_EQ(orch_k.LoadAndSelectProgram(ir_kr, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch_s.LoadAndSelectProgram(ir_sf, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch_k.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch_s.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch_k.RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        ASSERT_EQ(orch_s.RunUntilBlockedOrDone(5000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch_k.DigitalOutMask64(), orch_s.DigitalOutMask64());
        for (int j = 0; j < 6; ++j) EXPECT_NEAR(run_k.CurrentAllJointPositions()[j], run_s.CurrentAllJointPositions()[j], 1e-4);
    }

    // 2. Property: 60 randomized preflight fault injections -> 100% zero joint motion
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("ndof_gantry_ppprr_5dof.yaml")), jobs::MotionStatus::OK);
    HybridBurstOrchestrator orch(runner);
    std::mt19937 rng(0xB210401u);
    for (int trial = 0; trial < 60; ++trial) {
        const auto q0 = runner.CurrentAllJointPositions();
        const uint32_t seq0 = runner.ReadIoState().last_cmd_seq;
        BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
        const int nseg = 2 + static_cast<int>(rng() % 3u);
        for (int k = 0; k < nseg; ++k) {
            auto q = q0; q[0] += 0.02 * (k + 1);
            ir.blocks[0].motion_segments.push_back(MakeJointSeg(MotionPrimitiveKind::PTP, q, static_cast<uint32_t>(k + 1), "g"));
        }
        auto& bad = ir.blocks[0].motion_segments.back();
        if (trial % 3 == 0) bad.target_q_rad[0] = 99.0;          // Joint / prismatic limit
        else if (trial % 3 == 1) bad.vel_scale = 0.65;           // Exceeds T1 0.25 cap
        else bad.target_q_rad[7] = 0.05;                         // Inactive slot nj..10 nonzero (M2-DEBT-02)
        ASSERT_EQ(orch.LoadAndSelectProgram(std::move(ir), true), OrchestratorStatus::OK);
        EXPECT_NE(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(runner.CurrentAllJointPositions(), q0);
        EXPECT_EQ(runner.ReadIoState().last_cmd_seq, seq0);
    }
}

TEST(HybridBurstOrchestratorIsrR3, FuzzTenThousandAdversarialIrAndPreflightInputsZeroCrashZeroThrow) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    RecordingWeldPort wport{};
    HybridBurstOrchestrator orch(runner, nullptr, &wport);
    std::mt19937 rng(0xB2104F2u);
    const double weird_vals[] = {0.0, 0.05, -0.05, 500.0, -9999.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};

    for (int iter = 0; iter < 10200; ++iter) {
        BurstProgramIr ir{};
        ir.schema_version = (iter % 97 == 0) ? "bad/0.0" : "burst-ir/1.0";
        ir.program_id = "fz";
        const int nb = 1 + static_cast<int>(rng() % 4u);
        for (int b = 0; b < nb; ++b) {
            IrBlock blk{};
            blk.span.line_no = static_cast<uint32_t>(b + 1);
            blk.kind = static_cast<IrBlockKind>(rng() % 6u);
            if (blk.kind == IrBlockKind::MOTION_BURST) {
                MotionSegmentIr s{};
                s.kind = static_cast<MotionPrimitiveKind>(rng() % 8u);
                s.space = (rng() % 2u == 0u) ? TargetSpaceKind::JOINT_RAD : TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
                s.target_q_rad[0] = weird_vals[rng() % 7u];
                s.target_xyz_rpy_mm_rad[0] = weird_vals[rng() % 7u];
                s.vel_scale = weird_vals[rng() % 7u];
                s.speed_mm_s = weird_vals[rng() % 7u];
                s.has_weave = (rng() % 3u == 0u);
                blk.motion_segments.push_back(s);
            } else if (blk.kind == IrBlockKind::FLOW_BRANCH) {
                blk.branch.op = static_cast<BranchOpKind>(rng() % 4u);
                blk.branch.max_loop_iterations = static_cast<uint32_t>(rng() % 3u);
                blk.branch.target_block = static_cast<uint32_t>(rng() % 5u);
                blk.branch.false_block = static_cast<uint32_t>(rng() % 5u);
                if (blk.branch.op == BranchOpKind::SWITCH_DISPATCH) {
                    blk.branch.switch_symbol = "FZ_SW";
                    blk.branch.switch_cases.push_back({static_cast<int64_t>(rng() % 3u), static_cast<uint32_t>(rng() % 6u)});
                }
            } else if (blk.kind == IrBlockKind::IO_SYNC_BARRIER) {
                blk.io_sync.op = static_cast<IoSyncOpKind>(rng() % 3u);
                blk.io_sync.pin = static_cast<uint16_t>(rng() % 70u);
                const double wait_pool[] = {0.001, 0.0, -1.0, 1.0e20, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()};
                blk.io_sync.wait_sec = wait_pool[rng() % 6u];
                blk.io_sync.timeout_sec = wait_pool[rng() % 6u];
            } else if (blk.kind == IrBlockKind::WELD_BARRIER) {
                blk.weld.op = static_cast<WeldBarrierOpKind>(rng() % 2u);
            } else if (blk.kind == IrBlockKind::INTERRUPT_CONTROL) {
                blk.interrupt.op = static_cast<InterruptOpKind>(rng() % 6u);
                blk.interrupt.priority = static_cast<uint8_t>(1u + rng() % 8u);
            }
            ir.blocks.push_back(std::move(blk));
        }
        orch.SetDigitalInMask64(rng());
        if (orch.LoadAndSelectProgram(std::move(ir), true) == OrchestratorStatus::OK &&
            orch.StartProgram() == OrchestratorStatus::OK) {
            (void)orch.StepTick1ms();
            (void)orch.StepTick1ms();
        }
        (void)orch.SetDigitalOutputSafe(static_cast<uint16_t>(rng() % 70u), (rng() & 1u) != 0u);
    }
    SUCCEED();
}

TEST(HybridBurstOrchestratorIsrR3, TimingStepTick1msAndPreflightWithinCycleBudget) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    HybridBurstOrchestrator orch(runner);
    const auto q0 = runner.CurrentAllJointPositions();
    auto q1 = q0; q1[0] += 0.35; q1[1] -= 0.15;

    BurstProgramIr ir{}; ir.blocks.resize(1); ir.blocks[0].kind = IrBlockKind::MOTION_BURST;
    ir.blocks[0].motion_segments = {MakeJointSeg(MotionPrimitiveKind::PTP, q1, 10u, "t1", 0.22)};
    ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);

    std::vector<double> step_us;
    step_us.reserve(600);
    for (int k = 0; k < 600 && orch.Snapshot().state == OrchestratorState::RUNNING_BURST; ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        const auto t1 = std::chrono::steady_clock::now();
        step_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    ASSERT_GT(step_us.size(), 50u);
    std::sort(step_us.begin(), step_us.end());
    const double p50_us = step_us[step_us.size() / 2u];
    const double p99_us = step_us[(step_us.size() * 99u) / 100u];
    EXPECT_LT(p50_us, 150.0);
    EXPECT_LT(p99_us, 800.0);  // Strictly inside 1000 us 1 kHz cycle on Non-RT Windows host
}

TEST(HybridBurstOrchestratorIsrR3, UnitRound1SafetyRegressionsDeferredBridgeArcSwitchLessThanAndWaitUb) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
    RecordingWeldPort wport{};
    welding::WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    jobs::ToolFrameSnapshot tool{"torch_std", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    orch.SetToolSnapshot(tool);
    orch.SetRecipeResolver([&](const std::string& id, welding::WeldRecipe& out) {
        out = {}; out.recipe_id = id; out.preflow_ns = 10000000ULL; out.postflow_ns = 20000000ULL;
        if (id == "r_fill") { out.wire_feed_mm_min = 6800.0; out.voltage_v = 23.5; out.current_a = 205.0; out.travel_speed_mm_s = 16.0; }
        else { out.wire_feed_mm_min = 5200.0; out.voltage_v = 19.5; out.current_a = 155.0; out.travel_speed_mm_s = 14.0; }
        return true;
    });

    const auto q_home = runner.CurrentAllJointPositions();
    auto q_mid = q_home, q_end = q_home;
    q_mid[0] += 0.05; q_mid[1] -= 0.02; q_end[0] += 0.10; q_end[1] -= 0.04;
    std::array<double, 3> xyz_m{}, rpy_m{}, xyz_e{}, rpy_e{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_mid, xyz_m, rpy_m));
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_end, xyz_e, rpy_e));

    // 1. Code [B-1]: Off-path PTP BCO return bridge MUST keep arc_enable_cmd == false until robot reaches $POS_RET!
    //    Also tests RequestArcStopSafe() mid-seam & Spec [M-05] runtime ARC_SWITCH recipe update!
    char src[1536]{};
    std::snprintf(src, sizeof(src),
                  "DEF SEAM_SW()\n"
                  "  $VEL.CP = 0.080\n"
                  "  ArcStart(\"r_root\")\n"
                  "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                  "  ArcSwitch(\"r_fill\")\n"
                  "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                  "  ArcEnd()\n"
                  "END\n",
                  xyz_m[0], xyz_m[1], xyz_m[2], rpy_m[2] / kDegToRad, rpy_m[1] / kDegToRad, rpy_m[0] / kDegToRad,
                  xyz_e[0], xyz_e[1], xyz_e[2], rpy_e[2] / kDegToRad, rpy_e[1] / kDegToRad, rpy_e[0] / kDegToRad);
    BurstProgramIr ir{}; CompileDiagnostic diag{};
    ASSERT_EQ(CompileKrlToBurstIr({"sw_p", "SEAM_SW", "", src, 0}, ir, &diag), CompileStatus::OK) << diag.message;
    ASSERT_EQ(orch.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
    ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
    for (int t = 0; t < 150; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_TRUE(orch.Snapshot().arc_enable_cmd);

    // Emergency RequestArcStopSafe cuts arc immediately & pauses motion
    ASSERT_EQ(orch.RequestArcStopSafe(false), OrchestratorStatus::OK);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
    for (int t = 0; t < 400 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
    ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
    const auto q_pos_ret = orch.Snapshot().pos_ret.q_rad;

    // Jog off-path in MANUAL_T1 away from $POS_RET (e.g. nozzle clean)
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.StartJogJoint(0, -0.08, 0.25, "clean"), jobs::MotionStatus::OK);
    for (int t = 0; t < 1500 && runner.State() == jobs::RunnerState::JOGGING; ++t) {
        if ((t % 100) == 0) (void)runner.RefreshJogKeepalive();
        ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK);
    }
    ASSERT_EQ(runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
    const double off_err0 = std::fabs(runner.CurrentAllJointPositions()[0] - q_pos_ret[0]);
    ASSERT_GT(off_err0, 0.015);

    // Return to AUTO, ack dual gate, and call IpcResumeJob() -> MUST NOT ignite arc in air on PTP bridge!
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
    orch.AcknowledgeWeldInterrupt(true);
    ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
    EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
    EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);

    int premature_air_arc = 0; bool saw_reignited_on_seam = false, saw_arc_switch_recipe = false;
    for (int t = 0; t < 10000 && orch.Snapshot().state != OrchestratorState::COMPLETED; ++t) {
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
        const auto cur_q = runner.CurrentAllJointPositions();
        double dist_ret = 0.0; for (int j = 0; j < 6; ++j) dist_ret = std::max(dist_ret, std::fabs(cur_q[j] - q_pos_ret[j]));
        if (orch.Snapshot().arc_enable_cmd) {
            if (!saw_reignited_on_seam && dist_ret > 0.003) ++premature_air_arc;
            saw_reignited_on_seam = true;
        }
        if (wport.last_cmd.arc_enable_cmd && std::fabs(wport.last_cmd.requested_wire_feed_mm_min - 6800.0) < 1.0)
            saw_arc_switch_recipe = true;
    }
    EXPECT_EQ(premature_air_arc, 0);
    EXPECT_TRUE(saw_reignited_on_seam);
    EXPECT_TRUE(saw_arc_switch_recipe);
    EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);

    // 2. Spec [M-04]: '<' comparator in KRL IF X < 5 must be strict less-than, NOT '=='
    {
        BurstProgramIr ir_lt{};
        ASSERT_EQ(CompileKrlToBurstIr({"lt_p", "M", "", "DEF M()\nIF X < 5 THEN\n  $OUT[14] = TRUE\nENDIF\nEND\n", 0}, ir_lt), CompileStatus::OK);
        orch.SetSymbolInt("X", 2);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_lt, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_NE(orch.DigitalOutMask64() & (1ULL << 13), 0ULL);

        BurstProgramIr ir_eq{};
        ASSERT_EQ(CompileKrlToBurstIr({"lt_p2", "M", "", "DEF M()\nIF X < 5 THEN\n  $OUT[15] = TRUE\nENDIF\nEND\n", 0}, ir_eq), CompileStatus::OK);
        orch.SetSymbolInt("X", 5);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_eq, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.DigitalOutMask64() & (1ULL << 14), 0ULL);
    }

    // 3. Code [M-2]: ISR launching MOTION_BURST without BRAKE MUST cut live arc immediately (0 arc drag ticks)
    {
        std::snprintf(src, sizeof(src),
                      "DEF NO_BRK()\n"
                      "  INTERRUPT DECL 6 WHEN $IN[3]==TRUE DO MOVE_ISR()\n"
                      "  INTERRUPT ON 6\n"
                      "  $VEL.CP = 0.080\n"
                      "  ArcStart(\"r_root\")\n"
                      "  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n"
                      "  ArcEnd()\n"
                      "END\n"
                      "DEF MOVE_ISR()\n"
                      "  INTERRUPT OFF 6\n"
                      "  LIN_REL {X 0.0, Y 0.0, Z 5.0, A 0.0, B 0.0, C 0.0}\n"
                      "END\n",
                      xyz_m[0], xyz_m[1], xyz_m[2], rpy_m[2] / kDegToRad, rpy_m[1] / kDegToRad, rpy_m[0] / kDegToRad);
        BurstProgramIr ir_nb{};
        ASSERT_EQ(CompileKrlToBurstIr({"nb_p", "NO_BRK", "", src, 0}, ir_nb, &diag), CompileStatus::OK) << diag.message;
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_nb, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 40; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_TRUE(orch.Snapshot().arc_enable_cmd);
        orch.SetDigitalInMask64(1ULL << 2);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
        int isr_arc_ticks = 0;
        for (int t = 0; t < 4000 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
            if (orch.Snapshot().arc_enable_cmd || wport.last_cmd.arc_enable_cmd) ++isr_arc_ticks;
        }
        EXPECT_EQ(isr_arc_ticks, 0);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_TRUE(orch.Snapshot().paused_in_seam);
        // 944c7261 [BLOCKER-1]: Resume after no-BRAKE ISR that moved torch +5mm Z MUST NOT ignite arc in air!
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        EXPECT_FALSE(wport.last_cmd.arc_enable_cmd);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // 4. Code [M-3]: Non-finite / overflow wait_sec & timeout_sec fail-closed without UB
    for (double bad_s : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0, 1.0e20}) {
        BurstProgramIr ir_bad{}; ir_bad.blocks.resize(1);
        ir_bad.blocks[0].kind = IrBlockKind::IO_SYNC_BARRIER;
        ir_bad.blocks[0].io_sync.op = IoSyncOpKind::WAIT_SEC;
        ir_bad.blocks[0].io_sync.wait_sec = bad_s;
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_bad, true), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::INVALID_ARGUMENT);
        EXPECT_EQ(orch.Snapshot().fault_code, "INVALID_WAIT_DURATION");
    }
}

TEST(HybridBurstOrchestratorIsrR3, UnitRound2SafetyRegressionsBstepFaultBridgePauseGasAndIstep) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    RecordingWeldPort wport{};
    welding::WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    jobs::ToolFrameSnapshot tool{"torch_std", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    orch.SetToolSnapshot(tool);

    const auto q_home = runner.CurrentAllJointPositions();
    auto q_end = q_home; q_end[0] += 0.10; q_end[1] -= 0.04;
    std::array<double, 3> xyz_e{}, rpy_e{};
    ASSERT_TRUE(planning::ComputeAuthoritativeTcpPose11(runner.Package(), tool, q_end, xyz_e, rpy_e));

    // 1. Spec [R2-B1] / Code [R2-M1]: E-stop & ext_stop_latched_ during #BSTEP MUST fault immediately & release lease!
    {
        BurstProgramIr ir_m{};
        ASSERT_EQ(CompileKrlToBurstIr({"bs_f", "M", "", "DEF M()\nPTP_REL {A1 6.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n", 0}, ir_m), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_m, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(6000ULL), OrchestratorStatus::OK);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::BSTEP), OrchestratorStatus::OK);
        orch.BstepRing().AcknowledgeBackwardWarning(true);
        // Reject StepBackwardHoldLease when ext_stop_latched_ is active
        orch.SetExternalStopLatch(true);
        EXPECT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::INVALID_ARGUMENT);
        orch.SetExternalStopLatch(false);
        // Start #BSTEP then fire hardware E-stop mid-stream
        ASSERT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::OK);
        ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        fb.SetHardwareEstop(true);
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_FALSE(orch.BstepRing().Snapshot(runner.CurrentTimeNs()).lease_active);
        fb.SetHardwareEstop(false);
        (void)runner.RunUntilSettled(1000ULL);
        if (runner.State() == jobs::RunnerState::FAULT_LATCHED) ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), jobs::MotionStatus::OK);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::GO), OrchestratorStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "h1"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
    }

    // 2. 944c7261 [MAJOR-2]: Gas loss & power fault at ARC_START emit ZERO arc_enable_cmd == true commands!
    {
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        char src[1024]{};
        std::snprintf(src, sizeof(src),
                      "DEF GAS_CHK()\n  $VEL.CP = 0.080\n  ArcStart(\"r1\")\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz_e[0], xyz_e[1], xyz_e[2], rpy_e[2] / kDegToRad, rpy_e[1] / kDegToRad, rpy_e[0] / kDegToRad);
        BurstProgramIr ir_g{};
        ASSERT_EQ(CompileKrlToBurstIr({"g1", "GAS_CHK", "", src, 0}, ir_g), CompileStatus::OK);
        wport.history.clear(); wport.gas_ok = false; wport.power_fault = false;
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_g, true), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        EXPECT_EQ(orch.Snapshot().fault_code, "WELD_PROCESS_FAULT");
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);

        wport.history.clear(); wport.gas_ok = true; wport.power_fault = true;
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_g, true), OrchestratorStatus::OK);
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);
        wport.power_fault = false;
    }

    // 3. 944c7261 [BLOCKER-1]: Nested Pause-on-Bridge + kSpanFlagInsideSeam cleared on bridge + gas fault on deferred re-ignite
    {
        char src[1024]{};
        std::snprintf(src, sizeof(src),
                      "DEF BR_PAUSE()\n  $VEL.CP = 0.080\n  ArcStart(\"r1\")\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz_e[0], xyz_e[1], xyz_e[2], rpy_e[2] / kDegToRad, rpy_e[1] / kDegToRad, rpy_e[0] / kDegToRad);
        BurstProgramIr ir_bp{};
        ASSERT_EQ(CompileKrlToBurstIr({"bp1", "BR_PAUSE", "", src, 0}, ir_bp), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_bp, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 120; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        for (int t = 0; t < 400 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        const auto q_ret = orch.Snapshot().pos_ret.q_rad;

        // Jog off-path in T1
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartJogJoint(0, -0.09, 0.25, "off1"), jobs::MotionStatus::OK);
        for (int t = 0; t < 1500 && runner.State() == jobs::RunnerState::JOGGING; ++t) {
            if ((t % 100) == 0) (void)runner.RefreshJogKeepalive();
            ASSERT_EQ(runner.StepCycle(), jobs::MotionStatus::OK);
        }
        ASSERT_EQ(runner.RunUntilSettled(1000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);

        // Resume #1 -> pause AGAIN mid-bridge while far from $POS_RET!
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        for (int t = 0; t < 25; ++t) { ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK); EXPECT_FALSE(orch.Snapshot().arc_enable_cmd); }
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        for (int t = 0; t < 400 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) { ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK); EXPECT_FALSE(orch.Snapshot().arc_enable_cmd); }
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        ASSERT_GT(std::fabs(runner.CurrentAllJointPositions()[0] - q_ret[0]), 0.01);

        // Resume #2 from mid-bridge pause MUST STILL keep arc OFF until arrival at $POS_RET!
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        int air_arc_ticks = 0; bool saw_seam_arc = false;
        for (int t = 0; t < 10000 && orch.Snapshot().state != OrchestratorState::COMPLETED; ++t) {
            ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK) << orch.Snapshot().fault_code;
            double d = 0.0; for (int j = 0; j < 6; ++j) d = std::max(d, std::fabs(runner.CurrentAllJointPositions()[j] - q_ret[j]));
            if (orch.Snapshot().arc_enable_cmd) { if (!saw_seam_arc && d > 0.004) ++air_arc_ticks; saw_seam_arc = true; }
        }
        EXPECT_EQ(air_arc_ticks, 0);
        EXPECT_TRUE(saw_seam_arc);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // 4. Spec [R2-M1]: #ISTEP ArcStart MUST NOT leave live arc on while PAUSED; 0% override Resume rejected; empty-saved Resume into WAIT_FOR_IN emits 0 arc!
    {
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "h2"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);

        char src[1024]{};
        std::snprintf(src, sizeof(src),
                      "DEF ISTEP_W()\n  $VEL.CP = 0.080\n  ArcStart(\"r1\")\n  WAIT FOR $IN[11]==TRUE\n  LIN {X %.3f, Y %.3f, Z %.3f, A %.3f, B %.3f, C %.3f}\n  ArcEnd()\nEND\n",
                      xyz_e[0], xyz_e[1], xyz_e[2], rpy_e[2] / kDegToRad, rpy_e[1] / kDegToRad, rpy_e[0] / kDegToRad);
        BurstProgramIr ir_i{};
        ASSERT_EQ(CompileKrlToBurstIr({"is1", "ISTEP_W", "", src, 0}, ir_i), CompileStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::ISTEP), OrchestratorStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_i, true), OrchestratorStatus::OK);
        wport.history.clear();
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);  // NO live stationary arc while PAUSED in #ISTEP!
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);

        // 0% speed override MUST reject IpcResumeJob fail-closed with 0 arc!
        ASSERT_EQ(runner.SetSpeedOverride(0.0), jobs::MotionStatus::OK);
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::INVALID_STATE);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        ASSERT_EQ(runner.SetSpeedOverride(1.0), jobs::MotionStatus::OK);

        // Resume into WAIT FOR $IN[11]==TRUE -> MUST stay arc_enable_cmd == false while WAITING_IO!
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);
        ASSERT_EQ(orch.SetStepMode(StepExecMode::GO), OrchestratorStatus::OK);
        orch.SetDigitalInMask64(1ULL << 10);
        ASSERT_EQ(orch.RunUntilBlockedOrDone(12000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
    }

    // 5. Multi-burst SCENE_STALE after WAIT SEC 2.5 (> 2.0 s default max_scene_age_ns) -> 0 motion on burst 2!
    {
        planning::ValidatedSceneView sc{}; sc.valid = true; sc.ts_ns = 1000000000ULL;
        orch.SetSceneAndZones(&sc, 1000000000ULL, nullptr);
        BurstProgramIr ir_st{};
        ASSERT_EQ(CompileKrlToBurstIr({"st1", "ST", "", "DEF ST()\nPTP_REL {A1 -2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nWAIT SEC 2.5\nPTP_REL {A1 -2.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n", 0}, ir_st), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_st, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.RunUntilBlockedOrDone(8000ULL), OrchestratorStatus::PREFLIGHT_REJECTED);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(orch.LastPreflight().failed_stage, BurstPreflightStage::P4_COLLISION);
        EXPECT_EQ(orch.LastPreflight().detail, "SCENE_STALE");
        orch.SetSceneAndZones(nullptr, 0ULL, nullptr);
    }
}

TEST(HybridBurstOrchestratorIsrR3, UnitRound3SafetyRegressionsBstepWaitingIsrNoSkipAndEstopArcLock) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    RecordingWeldPort wport{};
    welding::WeldProcessController wctrl(wport);
    HybridBurstOrchestrator orch(runner, &wctrl, &wport);
    jobs::ToolFrameSnapshot tool{"torch_std", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
    orch.SetToolSnapshot(tool);

    // 1. [R3-M1]: #BSTEP MUST be rejected during WAITING_IO and FAULTED
    {
        BurstProgramIr ir_w{};
        ASSERT_EQ(CompileKrlToBurstIr({"r3_m1", "M", "", "DEF M()\nPTP_REL {A1 5.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nWAIT FOR $IN[11]==TRUE\nPTP_REL {A1 3.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nEND\n", 0}, ir_w), CompileStatus::OK);
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_w, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 4000 && orch.Snapshot().state != OrchestratorState::WAITING_IO; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        orch.BstepRing().AcknowledgeBackwardWarning(true);
        EXPECT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::INVALID_ARGUMENT);

        // Also rejected in FAULTED state (even while runner is IDLE)
        fb.SetHardwareEstop(true);
        EXPECT_EQ(orch.StepTick1ms(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::FAULTED);
        fb.SetHardwareEstop(false);
        ASSERT_EQ(runner.ResetFaultWhenHardwareSafe(), jobs::MotionStatus::OK);
        EXPECT_EQ(orch.StepBackwardHoldLease(200000000ULL, 60.0), BstepStatus::INVALID_ARGUMENT);
    }

    // 2. [R3-M2]: Non-BRAKE ISR firing during WAITING_IO inside seam MUST NOT skip WAIT FOR $IN[11]==TRUE!
    {
        ASSERT_EQ(runner.StartHoming(0.25, "h_r3"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        const char* kSrc =
            "DEF W_ISR()\n"
            "  INTERRUPT DECL 6 WHEN $IN[3]==TRUE DO LIFT_ISR()\n"
            "  INTERRUPT ON 6\n"
            "  ArcStart(\"r1\")\n"
            "  PTP_REL {A1 4.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\n"
            "  WAIT FOR $IN[11]==TRUE\n"
            "  $OUT[12] = TRUE\n"
            "  ArcEnd()\n"
            "END\n"
            "DEF LIFT_ISR()\n"
            "  INTERRUPT OFF 6\n"
            "  LIN_REL {X 0.0, Y 0.0, Z 5.0, A 0.0, B 0.0, C 0.0}\n"
            "END\n";
        BurstProgramIr ir_wi{}; CompileDiagnostic diag{};
        ASSERT_EQ(CompileKrlToBurstIr({"r3_m2", "W_ISR", "", kSrc, 0}, ir_wi, &diag), CompileStatus::OK) << diag.message;
        orch.SetDigitalInMask64(0ULL);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_wi, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 4000 && orch.Snapshot().state != OrchestratorState::WAITING_IO; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);

        // Fire $IN[3] during WAITING_IO -> LIFT_ISR moves +5mm without BRAKE -> returns PAUSED
        orch.SetDigitalInMask64(1ULL << 2);
        for (int t = 0; t < 4000 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);

        // Resume with $IN[11] STILL FALSE -> MUST return to WAITING_IO and NEVER execute $OUT[12]=TRUE!
        orch.AcknowledgeWeldInterrupt(true);
        ASSERT_EQ(orch.IpcResumeJob(), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::WAITING_IO);
        EXPECT_EQ(orch.DigitalOutMask64() & (1ULL << 11), 0ULL);
        EXPECT_FALSE(orch.Snapshot().arc_enable_cmd);

        // Only after $IN[11] becomes TRUE does $OUT[12] set and program complete!
        orch.SetDigitalInMask64((1ULL << 2) | (1ULL << 10));
        ASSERT_EQ(orch.RunUntilBlockedOrDone(4000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(orch.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_NE(orch.DigitalOutMask64() & (1ULL << 11), 0ULL);
    }

    // 3. [R3-M3]: StartProgram() & IpcResumeJob() under live E-stop or ext_stop_latched_ emit ZERO arc_enable_cmd!
    {
        BurstProgramIr ir_es{};
        ASSERT_EQ(CompileKrlToBurstIr({"r3_m3", "E", "", "DEF E()\nArcStart(\"r1\")\nPTP_REL {A1 4.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}\nArcEnd()\nEND\n", 0}, ir_es), CompileStatus::OK);
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_es, true), OrchestratorStatus::OK);
        wport.history.clear();
        fb.SetHardwareEstop(true);  // Runner still IDLE prior to StepCycle!
        EXPECT_EQ(orch.StartProgram(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);
        fb.SetHardwareEstop(false);

        // Now start cleanly, pause mid-seam, ack dual gate, then assert ext_stop_latched_ AND E-stop before IpcResumeJob()
        ASSERT_EQ(orch.LoadAndSelectProgram(ir_es, true), OrchestratorStatus::OK);
        ASSERT_EQ(orch.StartProgram(), OrchestratorStatus::OK);
        for (int t = 0; t < 40; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.IpcPauseJob(), OrchestratorStatus::OK);
        for (int t = 0; t < 400 && orch.Snapshot().state != OrchestratorState::PAUSED; ++t) ASSERT_EQ(orch.StepTick1ms(), OrchestratorStatus::OK);
        ASSERT_EQ(orch.Snapshot().state, OrchestratorState::PAUSED);
        orch.AcknowledgeWeldInterrupt(true);

        wport.history.clear();
        orch.SetExternalStopLatch(true);
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);
        orch.SetExternalStopLatch(false);

        wport.history.clear();
        fb.SetHardwareEstop(true);
        EXPECT_EQ(orch.IpcResumeJob(), OrchestratorStatus::MOTION_OR_WELD_FAULT);
        for (const auto& cmd : wport.history) EXPECT_FALSE(cmd.arc_enable_cmd);
        fb.SetHardwareEstop(false);
    }
}

TEST(HybridBurstOrchestratorIsrR3, UnitB21Debt01U2SwitchRuntimeDispatchNoFallthroughIstepAndBstep) {
    jobs::SimulatedFeedbackPort fb{};
    jobs::MotionSimRunner runner(fb);
    ASSERT_EQ(runner.LoadRobotPackageFromFile(FixturePath("robot_package_e2_valid.yaml")), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.StartHoming(0.25, "home"), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
    ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);

    RecordingWeldPort wport{};
    HybridBurstOrchestrator orch(runner, nullptr, &wport);
    const std::string krl_src = R"(
DEF SW_RUN()
  SWITCH PART_TYPE
    CASE -5, 1
      $OUT[1] = TRUE
      PTP_REL {A1 3.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}
    CASE 2
      $OUT[2] = TRUE
      SWITCH SUB_MODE
        CASE 10
          $OUT[4] = TRUE
        DEFAULT
          $OUT[5] = TRUE
      ENDSWITCH
    DEFAULT
      $OUT[3] = TRUE
  ENDSWITCH
  $OUT[6] = TRUE
END
)";
    BurstProgramIr ir{}; CompileDiagnostic diag{};
    ASSERT_EQ(CompileKrlToBurstIr({"sw_run", "SW_RUN", "", krl_src, 0}, ir, &diag), CompileStatus::OK) << diag.code << ": " << diag.message;

    auto run_case = [&](bool set_pt, int64_t pt, bool set_sub, int64_t sub, uint64_t expected_mask) {
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        HybridBurstOrchestrator lo(runner, nullptr, &wport);
        if (set_pt) lo.SetSymbolInt("part_type", pt);  // Case-insensitive lookup parity with IF/WHILE
        if (set_sub) lo.SetSymbolInt("SUB_MODE", sub);
        ASSERT_EQ(lo.LoadAndSelectProgram(ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo.RunUntilBlockedOrDone(15000ULL), OrchestratorStatus::OK) << lo.Snapshot().fault_code;
        EXPECT_EQ(lo.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo.DigitalOutMask64(), expected_mask);
    };

    const uint64_t bit1 = 1ULL << 0, bit2 = 1ULL << 1, bit3 = 1ULL << 2, bit4 = 1ULL << 3, bit5 = 1ULL << 4, bit6 = 1ULL << 5;
    run_case(true, -5, false, 0, bit1 | bit6);    // Multi-value negative case, ZERO fall-through into CASE 2 / DEFAULT
    run_case(true, 1, false, 0, bit1 | bit6);     // Multi-value positive case
    run_case(true, 2, true, 10, bit2 | bit4 | bit6);   // Nested CASE match
    run_case(true, 2, false, 0, bit2 | bit5 | bit6);   // Nested unset symbol defaults to 0 -> nested DEFAULT
    run_case(true, 99, false, 0, bit3 | bit6);    // Unmatched -> outer DEFAULT
    run_case(false, 0, false, 0, bit3 | bit6);    // Unset outer symbol defaults to 0 -> outer DEFAULT

    // Unset symbol defaulting to 0 explicitly hits CASE 0 when present; SWITCH without DEFAULT skips cleanly when unmatched
    {
        BurstProgramIr ir0{};
        ASSERT_EQ(CompileKrlToBurstIr({"sw0", "M", "",
            "DEF M()\nSWITCH ZERO_SYM\nCASE 0\n$OUT[7]=TRUE\nCASE 1\n$OUT[8]=TRUE\nENDSWITCH\n$OUT[9]=TRUE\nEND\n", 0}, ir0, &diag), CompileStatus::OK);
        HybridBurstOrchestrator lo(runner, nullptr, &wport);
        ASSERT_EQ(lo.LoadAndSelectProgram(ir0, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo.RunUntilBlockedOrDone(4000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(lo.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo.DigitalOutMask64(), (1ULL << 6) | (1ULL << 8));

        HybridBurstOrchestrator lo_skip(runner, nullptr, &wport);
        lo_skip.SetSymbolInt("ZERO_SYM", 42);
        ASSERT_EQ(lo_skip.LoadAndSelectProgram(ir0, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo_skip.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo_skip.RunUntilBlockedOrDone(4000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(lo_skip.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo_skip.DigitalOutMask64(), (1ULL << 8));
    }

    // SkillFlow JSON SWITCH parity + #ISTEP + #BSTEP trace preservation after SWITCH motion
    {
        const nlohmann::json sf = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sf_sw_run"},
            {"nodes", nlohmann::json::array({
                {{"node_id", "sw1"}, {"type", "switch"}, {"symbol", "PART_TYPE"},
                 {"cases", nlohmann::json::array({
                     {{"values", nlohmann::json::array({-5, 1})}, {"nodes", nlohmann::json::array({
                         {{"node_id", "o1"}, {"type", "set_out"}, {"pin", 1}, {"val", true}},
                         {{"node_id", "m1"}, {"type", "ptp_rel"}, {"target_q_deg", {3.0, 0.0, 0.0, 0.0, 0.0, 0.0}}}
                     })}}
                 })},
                 {"default_nodes", nlohmann::json::array({{{"node_id", "o3"}, {"type", "set_out"}, {"pin", 3}, {"val", true}}})}},
                {{"node_id", "o6"}, {"type", "set_out"}, {"pin", 6}, {"val", true}}
            })}
        };
        BurstProgramIr sf_ir{};
        ASSERT_EQ(CompileSkillFlowToBurstIr(sf.dump(), sf_ir, &diag), CompileStatus::OK) << diag.message;
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        const double q0_home = runner.CurrentAllJointPositions()[0];
        // Stay in MANUAL_T1 for #ISTEP + #BSTEP (KUKA KSS 8.3 records backward trace in T1, clears in AUTO)

        HybridBurstOrchestrator lo(runner, nullptr, &wport);
        lo.SetSymbolInt("PART_TYPE", 1);
        ASSERT_EQ(lo.SetStepMode(StepExecMode::ISTEP), OrchestratorStatus::OK);
        ASSERT_EQ(lo.LoadAndSelectProgram(sf_ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo.StartProgram(), OrchestratorStatus::OK);
        int resumes = 0;
        while (lo.Snapshot().state != OrchestratorState::COMPLETED && resumes < 16) {
            ASSERT_EQ(lo.RunUntilBlockedOrDone(10000ULL), OrchestratorStatus::OK);
            if (lo.Snapshot().state == OrchestratorState::PAUSED) {
                ++resumes;
                ASSERT_EQ(lo.IpcResumeJob(), OrchestratorStatus::OK);
            }
        }
        EXPECT_GE(resumes, 2);  // #ISTEP stepped across SWITCH -> set_out -> motion -> set_out
        EXPECT_EQ(lo.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo.DigitalOutMask64(), bit1 | bit6);
        const double q0_after = runner.CurrentAllJointPositions()[0];
        EXPECT_NEAR(q0_after - q0_home, 3.0 * kDegToRad, 1.0e-3);

        // #BSTEP retraces cleanly back toward home with zero SafetyShield violations
        ASSERT_EQ(lo.SetStepMode(StepExecMode::BSTEP), OrchestratorStatus::OK);
        lo.BstepRing().AcknowledgeBackwardWarning(true);
        for (int t = 0; t < 3000; ++t) {
            if ((t % 100) == 0) {
                const auto bst = lo.StepBackwardHoldLease(200000000ULL, 120.0);
                if (bst == BstepStatus::AT_TRACE_START) break;
                ASSERT_EQ(bst, BstepStatus::OK);
            }
            ASSERT_EQ(lo.StepTick1ms(), OrchestratorStatus::OK);
        }
        lo.ReleaseBackwardHold();
        EXPECT_LT(runner.CurrentAllJointPositions()[0], q0_after - 0.005);
    }

    // Fail-closed runtime guard: corrupted out-of-range SWITCH_DISPATCH target_block / false_block -> FAULTED (INVALID_SWITCH_TARGET)
    {
        BurstProgramIr bad_case_ir{}; bad_case_ir.schema_version = "burst-ir/1.0"; bad_case_ir.program_id = "bad_sw_case";
        IrBlock b{}; b.kind = IrBlockKind::FLOW_BRANCH; b.branch.op = BranchOpKind::SWITCH_DISPATCH;
        b.branch.switch_symbol = "X"; b.branch.false_block = 1u; b.branch.switch_cases.push_back({1, 999u});
        bad_case_ir.blocks.push_back(b);
        HybridBurstOrchestrator lo1(runner, nullptr, &wport);
        lo1.SetSymbolInt("X", 1);
        ASSERT_EQ(lo1.LoadAndSelectProgram(bad_case_ir, true), OrchestratorStatus::OK);
        EXPECT_EQ(lo1.StartProgram(), OrchestratorStatus::INVALID_ARGUMENT);
        EXPECT_EQ(lo1.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(lo1.Snapshot().fault_code, "INVALID_SWITCH_TARGET");

        BurstProgramIr bad_def_ir = bad_case_ir;
        bad_def_ir.blocks[0].branch.false_block = 999u;
        HybridBurstOrchestrator lo2(runner, nullptr, &wport);
        lo2.SetSymbolInt("X", 42);
        ASSERT_EQ(lo2.LoadAndSelectProgram(bad_def_ir, true), OrchestratorStatus::OK);
        EXPECT_EQ(lo2.StartProgram(), OrchestratorStatus::INVALID_ARGUMENT);
        EXPECT_EQ(lo2.Snapshot().state, OrchestratorState::FAULTED);
        EXPECT_EQ(lo2.Snapshot().fault_code, "INVALID_SWITCH_TARGET");
    }

    // Empty CASE zero fall-through at runtime + SWITCH as last block jumping to blocks.size() + SWITCH inside ISR + ApprovedSkillTemplateRegistry compatibility
    {
        BurstProgramIr ec_ir{};
        ASSERT_EQ(CompileKrlToBurstIr({"ec_rt", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nCASE 2\n$OUT[2]=TRUE\nENDSWITCH\nEND\n", 0}, ec_ir, &diag), CompileStatus::OK) << diag.message;
        HybridBurstOrchestrator lo_ec(runner, nullptr, &wport);
        lo_ec.SetSymbolInt("X", 1);
        ASSERT_EQ(lo_ec.LoadAndSelectProgram(ec_ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo_ec.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo_ec.RunUntilBlockedOrDone(2000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(lo_ec.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo_ec.DigitalOutMask64(), 0ULL);  // Empty CASE 1 did NOT fall through to CASE 2 ($OUT[2])!

        HybridBurstOrchestrator lo_last(runner, nullptr, &wport);
        lo_last.SetSymbolInt("X", 99);  // Unmatched SWITCH as very last block -> jumps cleanly to blocks.size()
        ASSERT_EQ(lo_last.LoadAndSelectProgram(ec_ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo_last.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo_last.RunUntilBlockedOrDone(2000ULL), OrchestratorStatus::OK);
        EXPECT_EQ(lo_last.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo_last.DigitalOutMask64(), 0ULL);

        // SWITCH inside ISR subroutine (isr_stack_)
        BurstProgramIr isr_sw_ir{};
        const std::string isr_sw_src =
            "DEF M_ISR()\n"
            "  INTERRUPT DECL 5 WHEN $IN[4]==TRUE DO SW_SUB()\n"
            "  INTERRUPT ON 5\n"
            "  WAIT SEC 0.05\n"
            "  INTERRUPT OFF 5\n"
            "END\n"
            "DEF SW_SUB()\n"
            "  INTERRUPT OFF 5\n"
            "  SWITCH ISR_SEL\n"
            "    CASE 7\n"
            "      $OUT[11] = TRUE\n"
            "    DEFAULT\n"
            "      $OUT[12] = TRUE\n"
            "  ENDSWITCH\n"
            "END\n";
        ASSERT_EQ(CompileKrlToBurstIr({"isr_sw", "M_ISR", "", isr_sw_src, 0}, isr_sw_ir, &diag), CompileStatus::OK) << diag.message;
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::AUTO), jobs::MotionStatus::OK);
        HybridBurstOrchestrator lo_isr(runner, nullptr, &wport);
        lo_isr.SetSymbolInt("ISR_SEL", 7);
        lo_isr.SetDigitalInMask64(0ULL);
        ASSERT_EQ(lo_isr.LoadAndSelectProgram(isr_sw_ir, true), OrchestratorStatus::OK);
        ASSERT_EQ(lo_isr.StartProgram(), OrchestratorStatus::OK);
        ASSERT_EQ(lo_isr.StepTick1ms(), OrchestratorStatus::OK);
        lo_isr.SetDigitalInMask64(1ULL << 3);  // Rising edge on $IN[4]
        ASSERT_EQ(lo_isr.RunUntilBlockedOrDone(4000ULL), OrchestratorStatus::OK) << lo_isr.Snapshot().fault_code;
        EXPECT_EQ(lo_isr.Snapshot().state, OrchestratorState::COMPLETED);
        EXPECT_EQ(lo_isr.DigitalOutMask64(), 1ULL << 10);  // $OUT[11] set by ISR CASE 7, $OUT[12] untouched!

        // SkillFlow JSON with "type": "switch" verified cleanly through ApprovedSkillTemplateRegistry offline 64-corner gate
        const nlohmann::json tmpl_sf = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "sw_tmpl"},
            {"nodes", nlohmann::json::array({
                {{"node_id", "sw_t"}, {"type", "switch"}, {"symbol", "PART_TYPE"},
                 {"cases", nlohmann::json::array({
                     {{"value", 1}, {"nodes", nlohmann::json::array({
                         {{"node_id", "m_t"}, {"type", "ptp_rel"}, {"target_q_deg", {2.0, 0.0, 0.0, 0.0, 0.0, 0.0}}}
                     })}}
                 })},
                 {"default_nodes", nlohmann::json::array({
                     {{"node_id", "m_d"}, {"type", "ptp_rel"}, {"target_q_deg", {-2.0, 0.0, 0.0, 0.0, 0.0, 0.0}}}
                 })}}
            })}
        };
        planning::SkillTemplateManifest man{};
        man.schema_version = planning::kSkillTemplateSchemaV10;
        man.template_id = "tpl_switch_ok"; man.robot_model_id = "robot_package_e2_valid";
        man.tcp_id = "welding_torch"; man.tcp_revision = 1;
        man.workpiece_frame_id = "wp_0"; man.workpiece_frame_revision = 1;
        man.sensor_calibration_id = "cal_0"; man.sensor_calib_revision = 1;
        man.workspace_zones_revision = 1;
        man.payload_id = "pay_0"; man.payload_revision = 1;
        man.approved_perception_model_hashes = {std::string(64u, 'a')};
        man.allowed_pose_envelope = {4.0, 4.0, 4.0, 2.0, 2.0, 2.0};
        man.autonomy_limits.max_online_trim_ratio = 0.20;
        man.autonomy_limits.max_loop_iterations = 50;
        man.autonomy_limits.max_autonomous_rework_passes = 1;
        man.autonomy_limits.wait_timeout_ms = 5000;
        ASSERT_TRUE(planning::CanonicalizeSkillFlowJson(tmpl_sf.dump(), man.skill_flow_json, man.skill_flow_canonical_sha256));
        man.template_sha256 = planning::ComputeSkillTemplateSha256(man);
        ASSERT_EQ(runner.SetOperationMode(jobs::OperationMode::MANUAL_T1), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.StartHoming(0.25, "home"), jobs::MotionStatus::OK);
        ASSERT_EQ(runner.RunUntilSettled(30000ULL), jobs::MotionStatus::OK);
        jobs::ToolFrameSnapshot tl{"welding_torch", "base", runner.Package().safety.tcp_xyz_mm, runner.Package().safety.tcp_rpy_rad};
        planning::EnvelopeVerificationContext ectx{runner.Package(), tl, runner.CurrentAllJointPositions()};
        ectx.payload_verified = true;
        planning::EnvelopeVerificationReport erep{};
        EXPECT_EQ(planning::VerifyTemplateEnvelopeOffline(ectx, man, erep), planning::TemplateGateStatus::OK) << erep.diagnostic_code << ": " << erep.detail;
        EXPECT_TRUE(erep.all_clear);
        EXPECT_EQ(erep.corners_checked, 64u);
    }
}

}  // namespace
