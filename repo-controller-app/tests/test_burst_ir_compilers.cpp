#include <gtest/gtest.h>
#include "robotcontroller/exec/BurstFrontendCompilers.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <random>
#include <string>

namespace {
using namespace robotcontroller;
using namespace robotcontroller::exec;

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

TEST(BurstIrCompilersB21U2, SourceSpanPodAbiLayoutAndFlags) {
    EXPECT_EQ(sizeof(SourceSpanPod), 48u);
    EXPECT_TRUE(std::is_standard_layout_v<SourceSpanPod>);
    EXPECT_TRUE(std::is_trivially_copyable_v<SourceSpanPod>);
    EXPECT_EQ(offsetof(SourceSpanPod, module_id), 0u);
    EXPECT_EQ(offsetof(SourceSpanPod, line_no), 4u);
    EXPECT_EQ(offsetof(SourceSpanPod, col_no), 8u);
    EXPECT_EQ(offsetof(SourceSpanPod, dialect), 10u);
    EXPECT_EQ(offsetof(SourceSpanPod, flags), 11u);
    EXPECT_EQ(offsetof(SourceSpanPod, node_id), 12u);
    EXPECT_EQ(kSpanFlagRelativeMotion, 0x01u);
    EXPECT_EQ(kSpanFlagInsideSeam, 0x02u);
}

TEST(BurstIrCompilersB21U2, KrlAndSkillFlowSemanticIsomorphismCoalescingAndIsrLowering) {
    KrlCompileInput krl{};
    krl.program_id = "weld_seam_prog";
    krl.module_name = "SEAM_MOD";
    krl.dat_source = R"(
DEFDAT SEAM_MOD
DECL E6AXIS HOME={A1 0.0, A2 -20.0, A3 35.0, A4 0.0, A5 -75.0, A6 0.0, E1 15.0, E2 -30.0}
DECL E6POS P_START={X 520.0, Y -40.0, Z 310.0, A 90.0, B 10.0, C 180.0}
DECL E6POS P_MID={X 520.0, Y 20.0, Z 310.0, A 90.0, B 10.0, C 180.0}
DECL E6POS P_AUX={X 540.0, Y 50.0, Z 310.0, A 90.0, B 10.0, C 180.0}
DECL E6POS P_END={X 520.0, Y 80.0, Z 310.0, A 90.0, B 10.0, C 180.0}
ENDDAT
)";
    krl.src_source = R"(
DEF SEAM_MOD()
  INTERRUPT DECL 10 WHEN $IN[7]==TRUE DO TOUCH_ISR()
  INTERRUPT ON 10
  $APO.CDIS = 12.5
  $VEL.CP = 0.045
  $EX_AX_IGNORE = 2
  PTP HOME C_DIS
  PTP_REL {A1 5.0, A2 0.0, A3 0.0, A4 0.0, A5 0.0, A6 0.0}
  LIN P_START
  PERCEPTION_CALL("LOCATE_6D", "wp_01", "base")
  WAIT FOR $IN[3]==TRUE
  ArcStart("mig_root", 6200.0, 21.5, 185.0)
  WeaveStart("TRIANGULAR", 1.8, 9.0)
  TRIGGER WHEN PATH=5.0 DELAY=0 DO $OUT[12]=TRUE
  LIN P_MID C_DIS
  ArcSwitch("mig_fill")
  CIRC P_AUX, P_END C_DIS
  LIN_REL {X 0.0, Y 5.0, Z 0.0, A 0.0, B 0.0, C 0.0}
  WeaveEnd()
  ArcEnd()
  WHILE $IN[4]==TRUE ; @MAX_ITER=6
    WAIT SEC 0.05
  ENDWHILE
  IF $IN[5]==TRUE THEN
    $OUT[8] = TRUE
  ELSE
    $OUT[8] = FALSE
  ENDIF
  INTERRUPT OFF 10
END
DEF TOUCH_ISR()
  INTERRUPT OFF 10
  BRAKE
  LIN_REL {X 0.0, Y 0.0, Z 15.0, A 0.0, B 0.0, C 0.0}
  RESUME
END
)";

    BurstProgramIr krl_ir{};
    CompileDiagnostic kdiag{};
    ASSERT_EQ(CompileKrlToBurstIr(krl, krl_ir, &kdiag), CompileStatus::OK) << kdiag.message;
    EXPECT_EQ(krl_ir.schema_version, "burst-ir/1.0");
    ASSERT_EQ(krl_ir.isr_subroutines.size(), 1u);
    EXPECT_EQ(krl_ir.isr_subroutines[0].name, "TOUCH_ISR");

    const nlohmann::json sf_doc = {
        {"schema_version", "skill-flow/1.0"},
        {"program_id", "weld_seam_prog"},
        {"module_name", "SEAM_MOD"},
        {"nodes", nlohmann::json::array({
            {{"node_id", "n_idecl"}, {"type", "interrupt_decl"}, {"priority", 10}, {"in_pin", 7}, {"edge_val", true}, {"isr_subroutine", "TOUCH_ISR"}},
            {{"node_id", "n_ion"}, {"type", "interrupt_on"}, {"priority", 10}},
            {{"node_id", "n_ptp_home"}, {"type", "ptp"}, {"c_dis_mm", 12.5}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2},
             {"target_q_deg", {0.0, -20.0, 35.0, 0.0, -75.0, 0.0}}, {"ext_q_rad", {15.0 * kDegToRad, -30.0 * kDegToRad, 0.0, 0.0, 0.0}}},
            {{"node_id", "n_ptp_rel"}, {"type", "ptp_rel"}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2}, {"target_q_deg", {5.0, 0.0, 0.0, 0.0, 0.0, 0.0}}},
            {{"node_id", "n_lin_st"}, {"type", "lin"}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2},
             {"target_xyz_rpy_mm_rad", {520.0, -40.0, 310.0, 180.0 * kDegToRad, 10.0 * kDegToRad, 90.0 * kDegToRad}}},
            {{"node_id", "n_perc"}, {"type", "perception_call"}, {"op", "LOCATE_6D"}, {"target_id", "wp_01"}, {"frame_id", "base"}},
            {{"node_id", "n_win"}, {"type", "wait_in"}, {"pin", 3}, {"val", true}},
            {{"node_id", "n_arc_on"}, {"type", "arc_start"}, {"recipe_id", "mig_root"}},
            {{"node_id", "n_wv_on"}, {"type", "weave_set"}, {"pattern", "TRIANGULAR"}, {"amplitude_mm", 1.8}, {"wavelength_mm", 9.0}},
            {{"node_id", "n_lin_mid"}, {"type", "lin"}, {"c_dis_mm", 12.5}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2},
             {"target_xyz_rpy_mm_rad", {520.0, 20.0, 310.0, 180.0 * kDegToRad, 10.0 * kDegToRad, 90.0 * kDegToRad}},
             {"triggers", nlohmann::json::array({{{"path_mm", 5.0}, {"out_pin", 12}, {"out_val", true}, {"at_end", false}}})}},
            {{"node_id", "n_arc_sw"}, {"type", "arc_switch"}, {"recipe_id", "mig_fill"}},
            {{"node_id", "n_circ"}, {"type", "circ"}, {"c_dis_mm", 12.5}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2},
             {"aux_xyz_rpy_mm_rad", {540.0, 50.0, 310.0, 180.0 * kDegToRad, 10.0 * kDegToRad, 90.0 * kDegToRad}},
             {"target_xyz_rpy_mm_rad", {520.0, 80.0, 310.0, 180.0 * kDegToRad, 10.0 * kDegToRad, 90.0 * kDegToRad}}},
            {{"node_id", "n_lin_rel"}, {"type", "lin_rel"}, {"speed_mm_s", 45.0}, {"ex_ax_ignore_mask", 2},
             {"target_xyz_rpy_mm_rad", {0.0, 5.0, 0.0, 0.0, 0.0, 0.0}}},
            {{"node_id", "n_wv_off"}, {"type", "weave_set"}, {"pattern", "NONE"}, {"amplitude_mm", 0.0}, {"wavelength_mm", 9.0}},
            {{"node_id", "n_arc_off"}, {"type", "arc_end"}},
            {{"node_id", "n_while"}, {"type", "while"}, {"max_loop_iterations", 6}, {"cond", {{"in_pin", 4}, {"expected_val", true}}},
             {"body_nodes", nlohmann::json::array({{{"node_id", "n_wsec"}, {"type", "wait_sec"}, {"wait_sec", 0.05}}})}},
            {{"node_id", "n_if"}, {"type", "if"}, {"cond", {{"in_pin", 5}, {"expected_val", true}}},
             {"then_nodes", nlohmann::json::array({{{"node_id", "n_ot"}, {"type", "set_out"}, {"pin", 8}, {"val", true}}})},
             {"else_nodes", nlohmann::json::array({{{"node_id", "n_of"}, {"type", "set_out"}, {"pin", 8}, {"val", false}}})}},
            {{"node_id", "n_ioff"}, {"type", "interrupt_off"}, {"priority", 10}}
        })},
        {"isr_subroutines", nlohmann::json::array({
            {{"name", "TOUCH_ISR"}, {"nodes", nlohmann::json::array({
                {{"node_id", "isr_off"}, {"type", "interrupt_off"}, {"priority", 10}},
                {{"node_id", "isr_brk"}, {"type", "brake"}},
                {{"node_id", "isr_ret"}, {"type", "lin_rel"}, {"target_xyz_rpy_mm_rad", {0.0, 0.0, 15.0, 0.0, 0.0, 0.0}}},
                {{"node_id", "isr_res"}, {"type", "krl_isr_resume"}}
            })}}
        })}
    };

    BurstProgramIr sf_ir{};
    CompileDiagnostic sdiag{};
    ASSERT_EQ(CompileSkillFlowToBurstIr(sf_doc.dump(), sf_ir, &sdiag), CompileStatus::OK) << sdiag.message;

    ASSERT_EQ(krl_ir.blocks.size(), sf_ir.blocks.size());
    for (std::size_t i = 0; i < krl_ir.blocks.size(); ++i) {
        EXPECT_EQ(krl_ir.blocks[i].kind, sf_ir.blocks[i].kind) << "block " << i;
    }

    // Block 2: pre-seam coalesced MOTION_BURST (PTP + PTP_REL + LIN)
    ASSERT_EQ(krl_ir.blocks[2].kind, IrBlockKind::MOTION_BURST);
    ASSERT_EQ(krl_ir.blocks[2].motion_segments.size(), 3u);
    ASSERT_EQ(sf_ir.blocks[2].motion_segments.size(), 3u);
    EXPECT_EQ(krl_ir.blocks[2].motion_segments[0].span.dialect, SourceDialect::KRL_SRC);
    EXPECT_EQ(sf_ir.blocks[2].motion_segments[0].span.dialect, SourceDialect::SKILL_FLOW_JSON);
    EXPECT_STREQ(sf_ir.blocks[2].motion_segments[0].span.node_id, "n_ptp_home");
    EXPECT_EQ(krl_ir.blocks[2].motion_segments[1].span.flags, kSpanFlagRelativeMotion);
    EXPECT_EQ(sf_ir.blocks[2].motion_segments[1].span.flags, kSpanFlagRelativeMotion);
    // Verify KUKA E6POS A=90, B=10, C=180 -> ZYX rpy_rad = {C, B, A}
    EXPECT_NEAR(krl_ir.blocks[2].motion_segments[2].target_xyz_rpy_mm_rad[3], 180.0 * kDegToRad, 1e-12);
    EXPECT_NEAR(krl_ir.blocks[2].motion_segments[2].target_xyz_rpy_mm_rad[4], 10.0 * kDegToRad, 1e-12);
    EXPECT_NEAR(krl_ir.blocks[2].motion_segments[2].target_xyz_rpy_mm_rad[5], 90.0 * kDegToRad, 1e-12);

    // Block 6: seam coalesced MOTION_BURST (LIN + ArcSwitch + CIRC + LIN_REL) — ArcSwitch did NOT split burst!
    ASSERT_EQ(krl_ir.blocks[6].kind, IrBlockKind::MOTION_BURST);
    ASSERT_EQ(krl_ir.blocks[6].motion_segments.size(), 4u);
    ASSERT_EQ(sf_ir.blocks[6].motion_segments.size(), 4u);
    EXPECT_EQ(krl_ir.blocks[6].motion_segments[0].has_weave, true);
    EXPECT_EQ(krl_ir.blocks[6].motion_segments[0].triggers.size(), 1u);
    EXPECT_EQ(krl_ir.blocks[6].motion_segments[1].kind, MotionPrimitiveKind::ARC_SWITCH);
    EXPECT_EQ(krl_ir.blocks[6].motion_segments[1].recipe_id, "mig_fill");
    EXPECT_EQ(krl_ir.blocks[6].motion_segments[3].span.flags, static_cast<uint8_t>(kSpanFlagInsideSeam | kSpanFlagRelativeMotion));
    EXPECT_EQ(sf_ir.blocks[6].motion_segments[3].span.flags, static_cast<uint8_t>(kSpanFlagInsideSeam | kSpanFlagRelativeMotion));

    // ISR subroutine blocks match (INTERRUPT OFF -> BRAKE -> MOTION_BURST(LIN_REL) -> KRL_ISR_RESUME)
    ASSERT_EQ(krl_ir.isr_subroutines[0].blocks.size(), 4u);
    ASSERT_EQ(sf_ir.isr_subroutines[0].blocks.size(), 4u);
    EXPECT_EQ(krl_ir.isr_subroutines[0].blocks[1].interrupt.op, InterruptOpKind::BRAKE);
    EXPECT_EQ(krl_ir.isr_subroutines[0].blocks[3].interrupt.op, InterruptOpKind::KRL_ISR_RESUME);
    EXPECT_EQ(sf_ir.isr_subroutines[0].blocks[3].interrupt.op, InterruptOpKind::KRL_ISR_RESUME);
}

TEST(BurstIrCompilersB21U2, FailClosedValidationAndTwoThousandFuzzInputs) {
    BurstProgramIr ir{};
    CompileDiagnostic diag{};

    // Empty inputs
    EXPECT_EQ(CompileKrlToBurstIr({}, ir, &diag), CompileStatus::EMPTY_INPUT);
    EXPECT_EQ(CompileSkillFlowToBurstIr("", ir, &diag), CompileStatus::EMPTY_INPUT);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/0.9","nodes":[]})", ir, &diag), CompileStatus::UNSUPPORTED_SCHEMA);

    // RESUME / BRAKE outside ISR rejected fail-closed
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nRESUME\nEND\n", 0}, ir, &diag), CompileStatus::ILLEGAL_ISR_RESUME);
    EXPECT_EQ(diag.span.line_no, 2u);
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nBRAKE\nEND\n", 0}, ir, &diag), CompileStatus::ILLEGAL_ISR_RESUME);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"node_id":"bad_r","type":"krl_isr_resume"}]})", ir, &diag),
              CompileStatus::ILLEGAL_ISR_RESUME);
    EXPECT_STREQ(diag.span.node_id, "bad_r");

    // Unbounded WHILE loop rejected
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nWHILE $IN[1]==TRUE\nWAIT SEC 0.1\nENDWHILE\nEND\n", 0}, ir, &diag),
              CompileStatus::UNBOUNDED_LOOP);
    EXPECT_EQ(CompileSkillFlowToBurstIr(
                  R"({"schema_version":"skill-flow/1.0","nodes":[{"node_id":"w0","type":"while","cond":{"const_val":true},"body_nodes":[]}]})",
                  ir, &diag),
              CompileStatus::UNBOUNDED_LOOP);

    // Unclosed seam / unclosed block / unresolved symbol / non-finite coordinate
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nArcStart(\"r\")\nLIN {X 10, Y 0, Z 0, A 0, B 0, C 0}\nEND\n", 0}, ir, &diag),
              CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nPTP MISSING_SYM\nEND\n", 0}, ir, &diag),
              CompileStatus::UNRESOLVED_SYMBOL);
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nLIN {X NaN, Y 0, Z 0, A 0, B 0, C 0}\nEND\n", 0}, ir, &diag),
              CompileStatus::NON_FINITE_VALUE);
    EXPECT_EQ(CompileKrlToBurstIr({"p", "M", "", "DEF M()\nLIN {X 1e309, Y 0, Z 0, A 0, B 0, C 0}\nEND\n", 0}, ir, &diag),
              CompileStatus::NON_FINITE_VALUE);

    // Regression tests: KRL '<' operator preserved, C_-containing point names preserved, SkillFlow deep nesting & wrong-type JSON fail-closed
    ASSERT_EQ(CompileKrlToBurstIr({"p", "M", "DECL E6POS C_HOME = {X 100, Y 0, Z 200, A 0, B 90, C 0}\n",
                                   "DEF M()\nIF I < 5 THEN\nPTP C_HOME C_DIS\nENDIF\nEND\n", 0}, ir, &diag), CompileStatus::OK);
    ASSERT_GE(ir.blocks.size(), 2u);
    EXPECT_TRUE(ir.blocks[0].branch.cond.less_than);
    EXPECT_EQ(ir.blocks[0].branch.cond.rhs_int, 5);
    EXPECT_GT(ir.blocks[1].motion_segments[0].c_dis_mm, 0.0);

    std::string deep = R"({"schema_version":"skill-flow/1.0","nodes":[)";
    for (int d = 0; d < 64; ++d) deep += R"({"type":"if","cond":{"const_val":true},"then_nodes":[)";
    deep += R"({"type":"wait_sec","wait_sec":0.01})";
    for (int d = 0; d < 64; ++d) deep += "]}";
    deep += "]}";
    EXPECT_EQ(CompileSkillFlowToBurstIr(deep, ir, &diag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(diag.code, "MAX_NESTING_DEPTH");
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":123,"nodes":[]})", ir, &diag), CompileStatus::UNSUPPORTED_SCHEMA);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"while","max_loop_iterations":"bad","cond":{"const_val":true},"body_nodes":[]}]})", ir, &diag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"if","cond":{"const_val":true},"then_nodes":[{"type":"arc_start"},{"type":"arc_end"}],"else_nodes":[{"type":"arc_start"},{"type":"arc_end"}]}]})", ir, &diag), CompileStatus::OK);

    // 2,000 adversarial fuzz mutations across both compilers — zero crash, zero throw
    std::mt19937 rng(0xB2102u);
    const char* tokens[] = {"DEF A()\n", "END\n", "PTP {X 1e309}\n", "WHILE TRUE\n", "ENDWHILE\n", "IF $IN[0]==TRUE THEN\n",
                            "ELSE\n", "ENDIF\n", "RESUME\n", "BRAKE F\n", "ArcStart(\"x\")\n", "ArcEnd()\n",
                            "INTERRUPT DECL 999 WHEN $IN[1]==TRUE DO NOPE()\n", "CIRC {X 1},{Y NaN}\n", "SPLINE\n"};
    const char* sf_bad[] = {
        R"({"schema_version":"skill-flow/1.0","program_id":123,"nodes":[]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"set_out","pin":"bad","val":99}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"interrupt_decl","priority":"hi","in_pin":true}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"ptp","ex_ax_ignore_mask":"x","use_rtcp":123,"target_q_rad":[0,0,0,0,0,0]}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"if","cond":{"in_pin":1,"expected_val":"nope"},"then_nodes":[]}]})"
    };
    for (int iter = 0; iter < 2000; ++iter) {
        std::string fsrc;
        const int nlines = 1 + static_cast<int>(rng() % 8u);
        for (int k = 0; k < nlines; ++k) fsrc += tokens[rng() % (sizeof(tokens) / sizeof(tokens[0]))];
        BurstProgramIr fir{};
        CompileDiagnostic fdiag{};
        (void)CompileKrlToBurstIr({"fuzz", "FZ", "DECL E6POS P={X Inf, Y -0}", fsrc, static_cast<uint32_t>(rng() % 3u)}, fir, &fdiag);
        (void)CompileSkillFlowToBurstIr((iter & 1) ? sf_bad[iter % 5] : fsrc, fir, &fdiag);
    }
}

TEST(BurstIrCompilersB21U2, SwitchKrlAndSkillFlowIsomorphismFailClosedAndFuzz) {
    // 1. KRL <-> SkillFlow semantic isomorphism: multi-value CASE, negative int64, nested IF/SWITCH, DEFAULT, no-DEFAULT, and ISR SWITCH
    KrlCompileInput krl{};
    krl.program_id = "switch_iso_prog";
    krl.module_name = "SW_MOD";
    krl.src_source = R"(
DEF SW_MOD()
  INTERRUPT DECL 5 WHEN $IN[7]==TRUE DO SW_ISR()
  INTERRUPT ON 5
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
  SWITCH OPT_WELD
    CASE 7
      ArcStart("r1")
      LIN_REL {X 0.0, Y 5.0, Z 0.0, A 0.0, B 0.0, C 0.0}
      ArcEnd()
  ENDSWITCH
  $OUT[6] = TRUE
  INTERRUPT OFF 5
END
DEF SW_ISR()
  INTERRUPT OFF 5
  SWITCH ISR_MODE
    CASE 1
      $OUT[9] = TRUE
    DEFAULT
      $OUT[10] = TRUE
  ENDSWITCH
END
)";
    BurstProgramIr krl_ir{};
    CompileDiagnostic kdiag{};
    ASSERT_EQ(CompileKrlToBurstIr(krl, krl_ir, &kdiag), CompileStatus::OK) << kdiag.code << ": " << kdiag.message;
    ASSERT_EQ(krl_ir.isr_subroutines.size(), 1u);

    const nlohmann::json sf_doc = {
        {"schema_version", "skill-flow/1.0"},
        {"program_id", "switch_iso_prog"},
        {"module_name", "SW_MOD"},
        {"nodes", nlohmann::json::array({
            {{"node_id", "sw_idecl"}, {"type", "interrupt_decl"}, {"priority", 5}, {"in_pin", 7}, {"edge_val", true}, {"isr_subroutine", "SW_ISR"}},
            {{"node_id", "sw_ion"}, {"type", "interrupt_on"}, {"priority", 5}},
            {{"node_id", "sw_outer"}, {"type", "switch"}, {"symbol", "PART_TYPE"},
             {"cases", nlohmann::json::array({
                 {{"values", nlohmann::json::array({-5, 1})}, {"nodes", nlohmann::json::array({
                     {{"node_id", "c1_o1"}, {"type", "set_out"}, {"pin", 1}, {"val", true}},
                     {{"node_id", "c1_m1"}, {"type", "ptp_rel"}, {"target_q_deg", {3.0, 0.0, 0.0, 0.0, 0.0, 0.0}}}
                 })}},
                 {{"value", 2}, {"nodes", nlohmann::json::array({
                     {{"node_id", "c2_o2"}, {"type", "set_out"}, {"pin", 2}, {"val", true}},
                     {{"node_id", "sw_inner"}, {"type", "switch"}, {"symbol", "SUB_MODE"},
                      {"cases", nlohmann::json::array({
                          {{"value", 10}, {"nodes", nlohmann::json::array({{{"node_id", "ci_o4"}, {"type", "set_out"}, {"pin", 4}, {"val", true}}})}}
                      })},
                      {"default_nodes", nlohmann::json::array({{{"node_id", "ci_o5"}, {"type", "set_out"}, {"pin", 5}, {"val", true}}})}}
                 })}}
             })},
             {"default_nodes", nlohmann::json::array({{{"node_id", "cd_o3"}, {"type", "set_out"}, {"pin", 3}, {"val", true}}})}},
            {{"node_id", "sw_opt"}, {"type", "switch"}, {"symbol", "OPT_WELD"},
             {"cases", nlohmann::json::array({
                 {{"value", 7}, {"nodes", nlohmann::json::array({
                     {{"node_id", "ow_as"}, {"type", "arc_start"}, {"recipe_id", "r1"}},
                     {{"node_id", "ow_ln"}, {"type", "lin_rel"}, {"target_xyz_rpy_mm_rad", {0.0, 5.0, 0.0, 0.0, 0.0, 0.0}}},
                     {{"node_id", "ow_ae"}, {"type", "arc_end"}}
                 })}}
             })}},
            {{"node_id", "sw_o6"}, {"type", "set_out"}, {"pin", 6}, {"val", true}},
            {{"node_id", "sw_ioff"}, {"type", "interrupt_off"}, {"priority", 5}}
        })},
        {"isr_subroutines", nlohmann::json::array({
            {{"name", "SW_ISR"}, {"nodes", nlohmann::json::array({
                {{"node_id", "isr_ioff"}, {"type", "interrupt_off"}, {"priority", 5}},
                {{"node_id", "isr_sw"}, {"type", "switch"}, {"symbol", "ISR_MODE"},
                 {"cases", nlohmann::json::array({
                     {{"value", 1}, {"nodes", nlohmann::json::array({{{"node_id", "isr_o9"}, {"type", "set_out"}, {"pin", 9}, {"val", true}}})}}
                 })},
                 {"default_nodes", nlohmann::json::array({{{"node_id", "isr_o10"}, {"type", "set_out"}, {"pin", 10}, {"val", true}}})}}
            })}}
        })}
    };
    BurstProgramIr sf_ir{};
    CompileDiagnostic sdiag{};
    ASSERT_EQ(CompileSkillFlowToBurstIr(sf_doc.dump(), sf_ir, &sdiag), CompileStatus::OK) << sdiag.code << ": " << sdiag.message;

    ASSERT_EQ(krl_ir.blocks.size(), sf_ir.blocks.size());
    for (std::size_t i = 0; i < krl_ir.blocks.size(); ++i) {
        EXPECT_EQ(krl_ir.blocks[i].kind, sf_ir.blocks[i].kind) << "block " << i;
        if (krl_ir.blocks[i].kind == IrBlockKind::FLOW_BRANCH) {
            EXPECT_EQ(krl_ir.blocks[i].branch.op, sf_ir.blocks[i].branch.op) << "block " << i;
            if (krl_ir.blocks[i].branch.op == BranchOpKind::JUMP) {
                EXPECT_EQ(krl_ir.blocks[i].branch.target_block, sf_ir.blocks[i].branch.target_block) << "jump " << i;
            } else if (krl_ir.blocks[i].branch.op == BranchOpKind::SWITCH_DISPATCH) {
                EXPECT_EQ(krl_ir.blocks[i].branch.switch_symbol, sf_ir.blocks[i].branch.switch_symbol);
                EXPECT_EQ(krl_ir.blocks[i].branch.false_block, sf_ir.blocks[i].branch.false_block);
                ASSERT_EQ(krl_ir.blocks[i].branch.switch_cases.size(), sf_ir.blocks[i].branch.switch_cases.size());
                for (std::size_t c = 0; c < krl_ir.blocks[i].branch.switch_cases.size(); ++c) {
                    EXPECT_EQ(krl_ir.blocks[i].branch.switch_cases[c].value, sf_ir.blocks[i].branch.switch_cases[c].value);
                    EXPECT_EQ(krl_ir.blocks[i].branch.switch_cases[c].target_block, sf_ir.blocks[i].branch.switch_cases[c].target_block);
                }
            }
        }
    }
    ASSERT_EQ(krl_ir.blocks[2].kind, IrBlockKind::FLOW_BRANCH);
    EXPECT_EQ(krl_ir.blocks[2].branch.op, BranchOpKind::SWITCH_DISPATCH);
    EXPECT_EQ(krl_ir.blocks[2].branch.switch_symbol, "PART_TYPE");
    ASSERT_EQ(krl_ir.blocks[2].branch.switch_cases.size(), 3u);
    EXPECT_EQ(krl_ir.blocks[2].branch.switch_cases[0].value, -5);
    EXPECT_EQ(krl_ir.blocks[2].branch.switch_cases[1].value, 1);
    EXPECT_EQ(krl_ir.blocks[2].branch.switch_cases[0].target_block, krl_ir.blocks[2].branch.switch_cases[1].target_block);
    EXPECT_EQ(krl_ir.blocks[2].branch.switch_cases[2].value, 2);
    ASSERT_EQ(krl_ir.isr_subroutines.size(), sf_ir.isr_subroutines.size());
    ASSERT_EQ(krl_ir.isr_subroutines[0].blocks.size(), sf_ir.isr_subroutines[0].blocks.size());
    for (std::size_t i = 0; i < krl_ir.isr_subroutines[0].blocks.size(); ++i) {
        EXPECT_EQ(krl_ir.isr_subroutines[0].blocks[i].kind, sf_ir.isr_subroutines[0].blocks[i].kind) << "isr block " << i;
    }

    // Balanced seam transition across ALL branches when DEFAULT is present MUST succeed
    BurstProgramIr bal_ir{};
    ASSERT_EQ(CompileKrlToBurstIr({"bal", "B", "",
        "DEF B()\nSWITCH S\nCASE 1\n  ArcStart(\"r1\")\nDEFAULT\n  ArcStart(\"r2\")\nENDSWITCH\nArcEnd()\nEND\n", 0}, bal_ir, &kdiag), CompileStatus::OK) << kdiag.message;

    // 2. Comprehensive fail-closed rejections (KRL & SkillFlow)
    BurstProgramIr bad_ir{};
    // Duplicate case value (same CASE and across CASEs)
    EXPECT_EQ(CompileKrlToBurstIr({"d1", "M", "", "DEF M()\nSWITCH X\nCASE 1, 1\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(kdiag.code, "DUPLICATE_SWITCH_CASE");
    EXPECT_EQ(CompileKrlToBurstIr({"d2", "M", "", "DEF M()\nSWITCH X\nCASE 1\n$OUT[1]=TRUE\nCASE 2, 1\n$OUT[2]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(kdiag.code, "DUPLICATE_SWITCH_CASE");
    // Non-integer / float / overflow case literal
    EXPECT_NE(CompileKrlToBurstIr({"f1", "M", "", "DEF M()\nSWITCH X\nCASE 1.5\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::OK);
    EXPECT_NE(CompileKrlToBurstIr({"f2", "M", "", "DEF M()\nSWITCH X\nCASE 99999999999999999999999\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::OK);
    // Statement between SWITCH and first CASE, CASE after DEFAULT, duplicate DEFAULT, empty SWITCH
    EXPECT_EQ(CompileKrlToBurstIr({"e1", "M", "", "DEF M()\nSWITCH X\n$OUT[1]=TRUE\nCASE 1\n$OUT[2]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"e2", "M", "", "DEF M()\nSWITCH X\nDEFAULT\n$OUT[1]=TRUE\nCASE 1\n$OUT[2]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"e3", "M", "", "DEF M()\nSWITCH X\nDEFAULT\n$OUT[1]=TRUE\nDEFAULT\n$OUT[2]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"e4", "M", "", "DEF M()\nSWITCH X\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    // Stray CASE/DEFAULT/ENDSWITCH, unclosed SWITCH, cross-mismatched IF/SWITCH, missing symbol
    EXPECT_EQ(CompileKrlToBurstIr({"s1", "M", "", "DEF M()\nCASE 1\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"s2", "M", "", "DEF M()\nDEFAULT\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"s3", "M", "", "DEF M()\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"s4", "M", "", "DEF M()\nSWITCH X\nCASE 1\n$OUT[1]=TRUE\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(CompileKrlToBurstIr({"s5", "M", "", "DEF M()\nSWITCH X\nCASE 1\nIF $IN[1]==TRUE THEN\nENDSWITCH\nENDIF\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileKrlToBurstIr({"s6", "M", "", "DEF M()\nSWITCH   \nCASE 1\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    // Seam / weave mismatch across CASE/DEFAULT and without DEFAULT (KRL)
    EXPECT_EQ(CompileKrlToBurstIr({"m1", "M", "", "DEF M()\nSWITCH X\nCASE 1\nArcStart(\"r1\")\nDEFAULT\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(kdiag.code, "SWITCH_SEAM_MISMATCH");
    EXPECT_EQ(CompileKrlToBurstIr({"m2", "M", "", "DEF M()\nSWITCH X\nCASE 1\nArcStart(\"r1\")\nENDSWITCH\nArcEnd()\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(kdiag.code, "SWITCH_SEAM_MISMATCH");
    EXPECT_EQ(CompileKrlToBurstIr({"m3", "M", "", "DEF M()\nSWITCH X\nCASE 1\nWeaveStart(\"TRIANGULAR\", 1.5, 8.0)\nDEFAULT\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(kdiag.code, "SWITCH_WEAVE_MISMATCH");
    EXPECT_EQ(CompileKrlToBurstIr({"m4", "M", "", "DEF M()\nSWITCH X\nCASE 1\nWeaveStart(\"TRIANGULAR\", 1.5, 8.0)\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(kdiag.code, "SWITCH_WEAVE_MISMATCH");

    // SkillFlow fail-closed rejections (duplicates, bad types, seam/weave mismatch, empty switch, >64 vals, >128 cases, depth >32)
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"values":[1,1],"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(sdiag.code, "DUPLICATE_SWITCH_CASE");
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":1.5,"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":true,"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"","cases":[{"value":1,"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":1,"nodes":[{"type":"arc_start"}]}],"default_nodes":[{"type":"set_out","pin":1,"val":true}]}]})", bad_ir, &sdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(sdiag.code, "SWITCH_SEAM_MISMATCH");
    EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":1,"nodes":[{"type":"weave_set","pattern":"TRIANGULAR","amplitude_mm":1.5,"wavelength_mm":8.0}]}]}]})", bad_ir, &sdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
    EXPECT_EQ(sdiag.code, "SWITCH_WEAVE_MISMATCH");

    // >64 values in one CASE and >128 cases in one SWITCH rejected fail-closed
    std::string big_vals = "DEF M()\nSWITCH X\nCASE ";
    for (int i = 0; i < 65; ++i) big_vals += (i ? "," : "") + std::to_string(i);
    big_vals += "\n$OUT[1]=TRUE\nENDSWITCH\nEND\n";
    EXPECT_EQ(CompileKrlToBurstIr({"bv", "M", "", big_vals, 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    std::string big_cases = "DEF M()\nSWITCH X\n";
    for (int i = 0; i < 129; ++i) big_cases += "CASE " + std::to_string(i) + "\n$OUT[1]=TRUE\n";
    big_cases += "ENDSWITCH\nEND\n";
    EXPECT_EQ(CompileKrlToBurstIr({"bc", "M", "", big_cases, 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);

    // Nesting depth > 32 rejected fail-closed in both KRL & SkillFlow
    std::string deep_krl = "DEF M()\n";
    for (int d = 0; d < 35; ++d) deep_krl += "SWITCH S\nCASE 1\n";
    deep_krl += "$OUT[1]=TRUE\n";
    for (int d = 0; d < 35; ++d) deep_krl += "ENDSWITCH\n";
    deep_krl += "END\n";
    EXPECT_EQ(CompileKrlToBurstIr({"dk", "M", "", deep_krl, 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(kdiag.code, "MAX_NESTING_DEPTH");

    std::string deep_sf = R"({"schema_version":"skill-flow/1.0","nodes":[)";
    for (int d = 0; d < 35; ++d) deep_sf += R"({"type":"switch","symbol":"S","cases":[{"value":1,"nodes":[)";
    deep_sf += R"({"type":"wait_sec","wait_sec":0.01})";
    for (int d = 0; d < 35; ++d) deep_sf += "]}]}";
    deep_sf += "]}";
    EXPECT_EQ(CompileSkillFlowToBurstIr(deep_sf, bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
    EXPECT_EQ(sdiag.code, "MAX_NESTING_DEPTH");

    // 3. Round-1 Review Regressions (MAJOR-1 modal/trigger isolation, MAJOR-2 IF/WHILE/SWITCH seam balance & isomorphism, MINOR edge cases)
    {
        // MAJOR-1: $VEL.CP / $APO.CDIS / $EX_AX_IGNORE / $RTCP set inside CASE 1 MUST NOT leak to CASE 2, DEFAULT, or post-ENDSWITCH!
        BurstProgramIr m_ir{};
        const std::string modal_src =
            "DEF M_ISO()\n"
            "  $VEL.CP = 0.015\n"
            "  $APO.CDIS = 4.0\n"
            "  $EX_AX_IGNORE = 0\n"
            "  $RTCP = FALSE\n"
            "  SWITCH MODE\n"
            "    CASE 1\n"
            "      $VEL.CP = 0.500\n"
            "      $APO.CDIS = 20.0\n"
            "      $EX_AX_IGNORE = 3\n"
            "      $RTCP = TRUE\n"
            "      PTP_REL {A1 1.0, A2 0, A3 0, A4 0, A5 0, A6 0} C_DIS\n"
            "    CASE 2\n"
            "      PTP_REL {A1 2.0, A2 0, A3 0, A4 0, A5 0, A6 0} C_DIS\n"
            "    DEFAULT\n"
            "      PTP_REL {A1 3.0, A2 0, A3 0, A4 0, A5 0, A6 0} C_DIS\n"
            "  ENDSWITCH\n"
            "  PTP_REL {A1 4.0, A2 0, A3 0, A4 0, A5 0, A6 0} C_DIS\n"
            "END\n";
        ASSERT_EQ(CompileKrlToBurstIr({"m_iso", "M_ISO", "", modal_src, 0}, m_ir, &kdiag), CompileStatus::OK) << kdiag.message;
        std::vector<const MotionSegmentIr*> segs;
        for (const auto& blk : m_ir.blocks) if (blk.kind == IrBlockKind::MOTION_BURST) segs.push_back(&blk.motion_segments.front());
        ASSERT_EQ(segs.size(), 4u);
        EXPECT_NEAR(segs[0]->speed_mm_s, 500.0, 1e-6); EXPECT_NEAR(segs[0]->c_dis_mm, 20.0, 1e-6); EXPECT_EQ(segs[0]->ex_ax_ignore_mask, 3u); EXPECT_TRUE(segs[0]->use_rtcp);
        for (std::size_t idx : {1u, 2u, 3u}) {
            EXPECT_NEAR(segs[idx]->speed_mm_s, 15.0, 1e-6) << "seg " << idx;
            EXPECT_NEAR(segs[idx]->c_dis_mm, 4.0, 1e-6) << "seg " << idx;
            EXPECT_EQ(segs[idx]->ex_ax_ignore_mask, 0u) << "seg " << idx;
            EXPECT_FALSE(segs[idx]->use_rtcp) << "seg " << idx;
        }
        // MAJOR-1: Dangling TRIGGER WHEN at CASE/DEFAULT/ENDSWITCH rejected fail-closed (DANGLING_TRIGGER) + out_ir cleared!
        EXPECT_EQ(CompileKrlToBurstIr({"dt1", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nTRIGGER WHEN PATH=5.0 DELAY=0 DO $OUT[12]=TRUE\nCASE 2\nPTP_REL {A1 1,A2 0,A3 0,A4 0,A5 0,A6 0}\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(kdiag.code, "DANGLING_TRIGGER");
        EXPECT_TRUE(bad_ir.blocks.empty());

        // MAJOR-2: IF/ELSE/WHILE nested with SWITCH must enforce exact seam/weave balance & KRL<->SkillFlow isomorphism!
        EXPECT_EQ(CompileKrlToBurstIr({"maj2_a", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nIF $IN[1]==TRUE THEN\nArcStart(\"r1\")\nELSE\nArcEnd()\nENDIF\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(CompileKrlToBurstIr({"maj2_b", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nIF $IN[1]==TRUE THEN\nArcStart(\"r1\")\nENDIF\nDEFAULT\nArcStart(\"r2\")\nENDSWITCH\nArcEnd()\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(kdiag.code, "IF_SEAM_MISMATCH");
        EXPECT_EQ(CompileKrlToBurstIr({"maj2_w", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nWHILE $IN[1]==TRUE ; @MAX_ITER=2\nArcStart(\"r1\")\nENDWHILE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(kdiag.code, "WHILE_SEAM_MISMATCH");
        // Balanced IF/ELSE opening arc in both branches inside SWITCH with DEFAULT -> compiles OK in BOTH KRL & SkillFlow!
        BurstProgramIr maj2_krl{}, maj2_sf{};
        ASSERT_EQ(CompileKrlToBurstIr({"maj2_ok", "M", "",
            "DEF M()\nSWITCH X\nCASE 1\nIF $IN[1]==TRUE THEN\nArcStart(\"r1\")\nELSE\nArcStart(\"r2\")\nENDIF\nDEFAULT\nArcStart(\"r3\")\nENDSWITCH\nArcEnd()\nEND\n", 0}, maj2_krl, &kdiag), CompileStatus::OK) << kdiag.message;
        const nlohmann::json maj2_sf_doc = {
            {"schema_version", "skill-flow/1.0"}, {"program_id", "maj2_ok"},
            {"nodes", nlohmann::json::array({
                {{"node_id", "sw"}, {"type", "switch"}, {"symbol", "X"},
                 {"cases", nlohmann::json::array({
                     {{"value", 1}, {"nodes", nlohmann::json::array({
                         {{"node_id", "if1"}, {"type", "if"}, {"cond", {{"in_pin", 1}, {"expected_val", true}}},
                          {"then_nodes", nlohmann::json::array({{{"node_id", "a1"}, {"type", "arc_start"}, {"recipe_id", "r1"}}})},
                          {"else_nodes", nlohmann::json::array({{{"node_id", "a2"}, {"type", "arc_start"}, {"recipe_id", "r2"}}})}}
                     })}}
                 })},
                 {"default_nodes", nlohmann::json::array({{{"node_id", "a3"}, {"type", "arc_start"}, {"recipe_id", "r3"}}})}},
                {{"node_id", "ae"}, {"type", "arc_end"}}
            })}
        };
        ASSERT_EQ(CompileSkillFlowToBurstIr(maj2_sf_doc.dump(), maj2_sf, &sdiag), CompileStatus::OK) << sdiag.message;
        ASSERT_EQ(maj2_krl.blocks.size(), maj2_sf.blocks.size());
        for (std::size_t i = 0; i < maj2_krl.blocks.size(); ++i) EXPECT_EQ(maj2_krl.blocks[i].kind, maj2_sf.blocks[i].kind);

        // SWITCH nested inside IF & WHILE compiles cleanly
        BurstProgramIr nest_ir{};
        ASSERT_EQ(CompileKrlToBurstIr({"n_iw", "M", "",
            "DEF M()\nIF $IN[1]==TRUE THEN\nWHILE $IN[2]==TRUE ; @MAX_ITER=3\nSWITCH S\nCASE 1\n$OUT[1]=TRUE\nENDSWITCH\nENDWHILE\nENDIF\nEND\n", 0}, nest_ir, &kdiag), CompileStatus::OK) << kdiag.message;

        // Edge cases: INT64_MIN/INT64_MAX PASS, INT64_MAX+1 / INT64_MIN-1 FAIL (KRL & JSON uint64), +0/-0 duplicate FAIL,
        // empty CASE zero fall-through JUMP, DEFAULT-only SWITCH, SkillFlow default_nodes:[], value+values both set,
        // exact 64/65, 128/129, depth 32/33, unclosed SPLINE in SWITCH, numeric symbol "123" rejected, UNCLOSED_FLOW mentions ENDSWITCH
        BurstProgramIr ext_ir{};
        ASSERT_EQ(CompileKrlToBurstIr({"i64", "M", "",
            "DEF M()\nSWITCH X\nCASE -9223372036854775808, 9223372036854775807\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, ext_ir, &kdiag), CompileStatus::OK) << kdiag.message;
        EXPECT_EQ(ext_ir.blocks[0].branch.switch_cases[0].value, std::numeric_limits<int64_t>::min());
        EXPECT_EQ(ext_ir.blocks[0].branch.switch_cases[1].value, std::numeric_limits<int64_t>::max());
        EXPECT_EQ(CompileKrlToBurstIr({"i64o1", "M", "", "DEF M()\nSWITCH X\nCASE 9223372036854775808\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileKrlToBurstIr({"i64o2", "M", "", "DEF M()\nSWITCH X\nCASE -9223372036854775809\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":9223372036854775808,"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileKrlToBurstIr({"zdup", "M", "", "DEF M()\nSWITCH X\nCASE +0, -0\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(kdiag.code, "DUPLICATE_SWITCH_CASE");
        EXPECT_EQ(CompileKrlToBurstIr({"numsym", "M", "", "DEF M()\nSWITCH 123\nCASE 1\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"123","cases":[{"value":1,"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":1,"values":[2],"nodes":[]}]}]})", bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(CompileKrlToBurstIr({"spl", "M", "", "DEF M()\nSWITCH X\nCASE 1\nSPLINE\nENDSWITCH\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_EQ(kdiag.code, "UNCLOSED_SPLINE");
        EXPECT_EQ(CompileKrlToBurstIr({"unc", "M", "", "DEF M()\nSWITCH X\nCASE 1\n$OUT[1]=TRUE\nEND\n", 0}, bad_ir, &kdiag), CompileStatus::UNCLOSED_ARC_OR_BLOCK);
        EXPECT_NE(kdiag.message.find("ENDSWITCH"), std::string::npos);

        // Empty CASE before CASE 2 emits JUMP (zero fall-through); DEFAULT-only SWITCH & SkillFlow default_nodes:[] compile cleanly
        BurstProgramIr ec_ir{}, def_only_ir{}, sf_def_empty{};
        ASSERT_EQ(CompileKrlToBurstIr({"ec", "M", "", "DEF M()\nSWITCH X\nCASE 1\nCASE 2\n$OUT[2]=TRUE\nENDSWITCH\n$OUT[3]=TRUE\nEND\n", 0}, ec_ir, &kdiag), CompileStatus::OK) << kdiag.message;
        ASSERT_EQ(ec_ir.blocks[1].kind, IrBlockKind::FLOW_BRANCH);
        EXPECT_EQ(ec_ir.blocks[1].branch.op, BranchOpKind::JUMP);
        EXPECT_EQ(ec_ir.blocks[0].branch.switch_cases[0].target_block, 1u);
        EXPECT_EQ(ec_ir.blocks[0].branch.switch_cases[1].target_block, 2u);
        ASSERT_EQ(CompileKrlToBurstIr({"do", "M", "", "DEF M()\nSWITCH X\nDEFAULT\n$OUT[1]=TRUE\nENDSWITCH\nEND\n", 0}, def_only_ir, &kdiag), CompileStatus::OK) << kdiag.message;
        ASSERT_EQ(CompileSkillFlowToBurstIr(R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[],"default_nodes":[]}]})", sf_def_empty, &sdiag), CompileStatus::OK) << sdiag.message;

        // Exact boundaries: 64 vals PASS / 65 FAIL, 128 cases PASS / 129 FAIL, depth 32 PASS / 33 FAIL (both KRL & SkillFlow)
        nlohmann::json sf64 = nlohmann::json::array(), sf65 = nlohmann::json::array();
        for (int i = 0; i < 64; ++i) sf64.push_back(i);
        for (int i = 0; i < 65; ++i) sf65.push_back(i);
        BurstProgramIr b64{};
        EXPECT_EQ(CompileSkillFlowToBurstIr(nlohmann::json{{"schema_version","skill-flow/1.0"},{"nodes",{{{"type","switch"},{"symbol","X"},{"cases",{{{"values",sf64},{"nodes",nlohmann::json::array()}}}}}}}}.dump(), b64, &sdiag), CompileStatus::OK);
        EXPECT_EQ(CompileSkillFlowToBurstIr(nlohmann::json{{"schema_version","skill-flow/1.0"},{"nodes",{{{"type","switch"},{"symbol","X"},{"cases",{{{"values",sf65},{"nodes",nlohmann::json::array()}}}}}}}}.dump(), bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
        nlohmann::json sc128 = nlohmann::json::array(), sc129 = nlohmann::json::array();
        for (int i = 0; i < 128; ++i) sc128.push_back({{"value", i}, {"nodes", nlohmann::json::array()}});
        for (int i = 0; i < 129; ++i) sc129.push_back({{"value", i}, {"nodes", nlohmann::json::array()}});
        EXPECT_EQ(CompileSkillFlowToBurstIr(nlohmann::json{{"schema_version","skill-flow/1.0"},{"nodes",{{{"type","switch"},{"symbol","X"},{"cases",sc128}}}}}.dump(), b64, &sdiag), CompileStatus::OK);
        EXPECT_EQ(CompileSkillFlowToBurstIr(nlohmann::json{{"schema_version","skill-flow/1.0"},{"nodes",{{{"type","switch"},{"symbol","X"},{"cases",sc129}}}}}.dump(), bad_ir, &sdiag), CompileStatus::SYNTAX_ERROR);
        std::string k32 = "DEF M()\n", k33 = "DEF M()\n";
        for (int d = 0; d < 32; ++d) k32 += "SWITCH S\nCASE 1\n";
        k32 += "$OUT[1]=TRUE\n"; for (int d = 0; d < 32; ++d) k32 += "ENDSWITCH\n"; k32 += "END\n";
        for (int d = 0; d < 33; ++d) k33 += "SWITCH S\nCASE 1\n";
        k33 += "$OUT[1]=TRUE\n"; for (int d = 0; d < 33; ++d) k33 += "ENDSWITCH\n"; k33 += "END\n";
        EXPECT_EQ(CompileKrlToBurstIr({"d32", "M", "", k32, 0}, b64, &kdiag), CompileStatus::OK) << kdiag.message;
        EXPECT_EQ(CompileKrlToBurstIr({"d33", "M", "", k33, 0}, bad_ir, &kdiag), CompileStatus::SYNTAX_ERROR);
        EXPECT_EQ(kdiag.code, "MAX_NESTING_DEPTH");
    }

    // 4. Fuzz >= 2,000 adversarial SWITCH inputs across both compilers — zero crash, zero throw
    std::mt19937 rng(0xB21025u);
    const char* sw_toks[] = {"DEF M()\n", "END\n", "SWITCH X\n", "SWITCH \n", "CASE 1\n", "CASE -5, 1, 99999999999999999999\n",
                             "CASE 1.5\n", "CASE NaN\n", "DEFAULT\n", "ENDSWITCH\n", "IF $IN[1]==TRUE THEN\n", "ENDIF\n",
                             "ArcStart(\"r\")\n", "ArcEnd()\n", "$OUT[1]=TRUE\n"};
    const char* sf_sw_bad[] = {
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":123,"cases":[]}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":"bad"}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"values":[1,"a"],"nodes":[]}]}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","cases":[{"value":1,"nodes":"bad"}]}]})",
        R"({"schema_version":"skill-flow/1.0","nodes":[{"type":"switch","symbol":"X","default_nodes":"bad"}]})"
    };
    for (int iter = 0; iter < 2000; ++iter) {
        std::string fsrc;
        const int nlines = 1 + static_cast<int>(rng() % 10u);
        for (int k = 0; k < nlines; ++k) fsrc += sw_toks[rng() % (sizeof(sw_toks) / sizeof(sw_toks[0]))];
        BurstProgramIr fir{}; CompileDiagnostic fdiag{};
        (void)CompileKrlToBurstIr({"sw_fz", "FZ", "", fsrc, 0}, fir, &fdiag);
        (void)CompileSkillFlowToBurstIr((iter & 1) ? sf_sw_bad[iter % 5] : fsrc, fir, &fdiag);
    }
}

}  // namespace
