// Unified Non-RT Hybrid Burst IR ("burst-ir/1.0") & 48B SourceSpanPod (ADR-008, B21-U2).
// Non-RT internal execution IR only; does not close M1_ACCEPTANCE FlatBuffers F2/F4.
#pragma once
#include "robotcontroller/welding/WeldProcessTypes.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>

namespace robotcontroller::exec {
enum class SourceDialect : uint8_t { KRL_SRC = 0, SKILL_FLOW_JSON = 1, CYPWELD_IMPORT = 2 };
inline constexpr uint8_t kSpanFlagRelativeMotion = 0x01u;
inline constexpr uint8_t kSpanFlagInsideSeam = 0x02u;

struct SourceSpanPod {
    uint32_t module_id = 0, line_no = 0; uint16_t col_no = 0;
    SourceDialect dialect = SourceDialect::KRL_SRC; uint8_t flags = 0; char node_id[36]{};
};
static_assert(sizeof(SourceSpanPod) == 48, "SourceSpanPod fixed size");
static_assert(std::is_standard_layout_v<SourceSpanPod> && std::is_trivially_copyable_v<SourceSpanPod>);
static_assert(offsetof(SourceSpanPod, module_id) == 0);
static_assert(offsetof(SourceSpanPod, line_no) == 4);
static_assert(offsetof(SourceSpanPod, col_no) == 8);
static_assert(offsetof(SourceSpanPod, dialect) == 10);
static_assert(offsetof(SourceSpanPod, flags) == 11);
static_assert(offsetof(SourceSpanPod, node_id) == 12);

enum class IrBlockKind : uint8_t {
    MOTION_BURST = 0, FLOW_BRANCH = 1, IO_SYNC_BARRIER = 2, WELD_BARRIER = 3, PERCEPTION_CALL = 4, INTERRUPT_CONTROL = 5
};
enum class MotionPrimitiveKind : uint8_t {
    PTP = 0, PTP_REL = 1, LIN = 2, LIN_REL = 3, CIRC = 4, PTP_SPLINE = 5, SLIN = 6, ARC_SWITCH = 7
};
enum class TargetSpaceKind : uint8_t { JOINT_RAD = 0, CARTESIAN_MM_RPY_RAD = 1 };
enum class BranchOpKind : uint8_t { IF_GOTO = 0, WHILE_HEAD = 1, JUMP = 2, SWITCH_DISPATCH = 3 };
enum class IoSyncOpKind : uint8_t { WAIT_SEC = 0, WAIT_FOR_IN = 1, SET_OUT = 2 };
enum class WeldBarrierOpKind : uint8_t { ARC_START = 0, ARC_END = 1 };
enum class PerceptionOpKind : uint8_t { LOCATE_6D = 0, ANALYZE_GROOVE = 1, INSPECT_BEAD = 2 };
enum class InterruptOpKind : uint8_t { DECL = 0, ON = 1, OFF = 2, BRAKE = 3, BRAKE_F = 4, KRL_ISR_RESUME = 5 };

struct TriggerActionIr { double path_mm = 0.0; uint16_t out_pin = 1; bool out_val = false, at_end = false; SourceSpanPod span{}; };
struct MotionSegmentIr {
    MotionPrimitiveKind kind = MotionPrimitiveKind::PTP; TargetSpaceKind space = TargetSpaceKind::CARTESIAN_MM_RPY_RAD;
    std::array<double, 11> target_q_rad{}; std::array<double, 6> target_xyz_rpy_mm_rad{}, aux_xyz_rpy_mm_rad{};
    double c_dis_mm = 0.0, speed_mm_s = 100.0, vel_scale = 0.25; uint8_t ex_ax_ignore_mask = 0;
    bool has_weave = false, use_rtcp = false, has_ext_axes = false; welding::WeaveConfig weave{};
    std::string recipe_id; std::vector<TriggerActionIr> triggers; SourceSpanPod span{};
};
struct FlowConditionIr { bool use_digital_in = false, expected_val = true, const_val = true, less_than = false; uint16_t in_pin = 1; std::string symbol; int64_t rhs_int = 0; };
struct SwitchCaseIr { int64_t value = 0; uint32_t target_block = 0; };
struct FlowBranchIr { BranchOpKind op = BranchOpKind::IF_GOTO; FlowConditionIr cond{}; uint32_t target_block = 0, false_block = 0, max_loop_iterations = 0; SourceSpanPod span{}; std::string switch_symbol; std::vector<SwitchCaseIr> switch_cases; };
struct IoSyncBarrierIr { IoSyncOpKind op = IoSyncOpKind::WAIT_SEC; uint16_t pin = 1; bool val = false; double wait_sec = 0.0, timeout_sec = 5.0; SourceSpanPod span{}; };
struct WeldBarrierIr { WeldBarrierOpKind op = WeldBarrierOpKind::ARC_START; std::string recipe_id; welding::WeldRecipe inline_recipe{}; bool has_inline_recipe = false; SourceSpanPod span{}; };
struct PerceptionCallIr { PerceptionOpKind op = PerceptionOpKind::LOCATE_6D; std::string target_id, frame_id; SourceSpanPod span{}; };
struct InterruptControlIr { InterruptOpKind op = InterruptOpKind::DECL; uint8_t priority = 1; uint16_t in_pin = 1; bool edge_val = true; std::string isr_subroutine; SourceSpanPod span{}; };
struct IrBlock {
    IrBlockKind kind = IrBlockKind::MOTION_BURST; SourceSpanPod span{}; std::vector<MotionSegmentIr> motion_segments;
    FlowBranchIr branch{}; IoSyncBarrierIr io_sync{}; WeldBarrierIr weld{}; PerceptionCallIr perception{}; InterruptControlIr interrupt{};
};
struct IsrSubroutineIr { std::string name; uint32_t module_id = 0; SourceSpanPod decl_span{}; std::vector<IrBlock> blocks; };
struct BurstProgramIr {
    std::string schema_version = "burst-ir/1.0", program_id;
    std::vector<std::string> module_table; std::vector<IrBlock> blocks; std::vector<IsrSubroutineIr> isr_subroutines;
};
}  // namespace robotcontroller::exec
