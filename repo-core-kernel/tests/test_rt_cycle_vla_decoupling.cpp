// Dedicated TU proving RtCycle.hpp has ZERO transitive VLA / FDCC / Ruckig headers.
#include "robotcore/rt/RtCycle.hpp"
#include <gtest/gtest.h>
#include <cstddef>
#include <type_traits>

struct VlaActionWaypointV1;
struct VlaChunkHeaderV1;
struct VlaChunkPacketV1;
struct FtWrenchFeedbackV1;
namespace robotcore::rt {
class FdccAdmittance;
struct FdccConfigPod;
struct FdccStabilityQueryPod;
struct FdccStableParamsPod;
struct FdccCartesianInputPod;
struct FdccCartesianOutputPod;
struct FdccJointInputPod;
struct FdccJointOutputPod;
struct FdccStateSnapshotPod;
}  // namespace robotcore::rt
namespace robotcore::kinematics { struct CbfCollisionSpherePairPod; struct NdofCbfConfigPod; struct NdofCbfInputPod; struct NdofCbfSolutionPod; }
namespace robotcore::safety { struct SafetyDynamicLimitsPod; struct JerkStoppingEnvelopePod; struct WorkspaceZoneSetPod; struct CartesianZonePod; struct AxisZonePod; struct WorkspaceZoneReportPod; }
namespace robotcore::trajectory { class VlaRuckigAdapter; struct VlaRuckigConfigPod; struct VlaRuckigStepOutputPod; }
namespace ruckig {
template <std::size_t> class Ruckig;
template <std::size_t> class TargetCalculator;
template <std::size_t> class InputParameter;
template <std::size_t> class Trajectory;
}  // namespace ruckig

namespace {
template <typename T, typename = void> struct IsComplete : std::false_type {};
template <typename T> struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type {};

static_assert(!IsComplete<VlaActionWaypointV1>::value, "RtCycle.hpp must never pull abi_vla_v1.h");
static_assert(!IsComplete<VlaChunkHeaderV1>::value, "RtCycle.hpp must never pull abi_vla_v1.h");
static_assert(!IsComplete<VlaChunkPacketV1>::value, "RtCycle.hpp must never pull abi_vla_v1.h");
static_assert(!IsComplete<FtWrenchFeedbackV1>::value, "RtCycle.hpp must never pull abi_vla_v1.h");
static_assert(!IsComplete<robotcore::rt::FdccAdmittance>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccConfigPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccStabilityQueryPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccStableParamsPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccCartesianInputPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccCartesianOutputPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccJointInputPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccJointOutputPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::rt::FdccStateSnapshotPod>::value, "RtCycle.hpp must never pull FdccAdmittance.hpp");
static_assert(!IsComplete<robotcore::kinematics::CbfCollisionSpherePairPod>::value, "RtCycle.hpp must never pull NdofCbfQp11.hpp");
static_assert(!IsComplete<robotcore::kinematics::NdofCbfConfigPod>::value, "RtCycle.hpp must never pull NdofCbfQp11.hpp");
static_assert(!IsComplete<robotcore::kinematics::NdofCbfInputPod>::value, "RtCycle.hpp must never pull NdofCbfQp11.hpp");
static_assert(!IsComplete<robotcore::kinematics::NdofCbfSolutionPod>::value, "RtCycle.hpp must never pull NdofCbfQp11.hpp");
static_assert(!IsComplete<robotcore::safety::SafetyDynamicLimitsPod>::value, "RtCycle.hpp must never pull SafetyDynamicLimits.hpp");
static_assert(!IsComplete<robotcore::safety::JerkStoppingEnvelopePod>::value, "RtCycle.hpp must never pull SafetyDynamicLimits.hpp");
static_assert(!IsComplete<robotcore::safety::WorkspaceZoneSetPod>::value, "RtCycle.hpp must never pull WorkspaceZoneMonitor.hpp");
static_assert(!IsComplete<robotcore::safety::CartesianZonePod>::value, "RtCycle.hpp must never pull WorkspaceZoneMonitor.hpp");
static_assert(!IsComplete<robotcore::safety::AxisZonePod>::value, "RtCycle.hpp must never pull WorkspaceZoneMonitor.hpp");
static_assert(!IsComplete<robotcore::safety::WorkspaceZoneReportPod>::value, "RtCycle.hpp must never pull WorkspaceZoneMonitor.hpp");
static_assert(IsComplete<robotcore::safety::SafetyV2PolicyPod>::value, "RtCycle.hpp exposes SafetyV2PolicyPod via SafetyShield.hpp");
static_assert(IsComplete<robotcore::safety::SafetyV2DiagnosticsPod>::value, "RtCycle.hpp exposes SafetyV2DiagnosticsPod via SafetyShield.hpp");
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigAdapter>::value, "RtCycle.hpp must never pull VlaRuckigAdapter.hpp");
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigConfigPod>::value, "RtCycle.hpp must never pull VlaRuckigAdapter.hpp");
static_assert(!IsComplete<robotcore::trajectory::VlaRuckigStepOutputPod>::value, "RtCycle.hpp must never pull VlaRuckigAdapter.hpp");
static_assert(!IsComplete<ruckig::Ruckig<11>>::value, "RtCycle.hpp must never pull Ruckig");
static_assert(!IsComplete<ruckig::TargetCalculator<11>>::value, "RtCycle.hpp must never pull Ruckig");
static_assert(!IsComplete<ruckig::InputParameter<11>>::value, "RtCycle.hpp must never pull Ruckig");
static_assert(!IsComplete<ruckig::Trajectory<11>>::value, "RtCycle.hpp must never pull Ruckig");

static_assert(sizeof(robotcore::rt::RtRollbackEventPod) == 376u && alignof(robotcore::rt::RtRollbackEventPod) == 8u);
static_assert(std::is_trivially_copyable_v<robotcore::rt::RtRollbackEventPod> &&
              std::is_standard_layout_v<robotcore::rt::RtRollbackEventPod>);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, ref_q) == 0u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, ref_qd) == 88u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, clamped_q) == 176u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, clamped_qd) == 264u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, timestamp_ns) == 352u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, input_opcode) == 360u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, output_opcode) == 364u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, violation_code) == 368u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, verdict) == 370u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, publish) == 371u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, fb_valid) == 372u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, hard_halt) == 373u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, num_joints) == 374u);
static_assert(offsetof(robotcore::rt::RtRollbackEventPod, reserved) == 375u);
static_assert(robotcore::rt::kMaxRollbackHooks == 4u);

struct HookLog {
    int id = 0;
    int calls = 0;
    int* order_buf = nullptr;
    int* order_len = nullptr;
    robotcore::rt::RtRollbackEventPod last{};
};
void RecordHook(void* ctx, const robotcore::rt::RtRollbackEventPod& ev) noexcept {
    auto* l = static_cast<HookLog*>(ctx);
    ++l->calls;
    l->last = ev;
    if (l->order_buf && l->order_len && *l->order_len < 16) l->order_buf[(*l->order_len)++] = l->id;
}
}  // namespace

TEST(RtCycleVlaDecoupling, HookLifecycleCapacityOrderAndZeroOverhead) {
    robotcore::safety::SafetyConfig sc{};
    sc.num_joints = 6; sc.cycle_ns = 1000000ULL; sc.stale_feedback_ns = 5000000ULL; sc.stale_command_ns = 2000000ULL;
    sc.strictness = robotcore::safety::Strictness::MIXED;
    for (int i = 0; i < 6; ++i) { sc.q_min[i] = -3.0; sc.q_max[i] = 3.0; sc.qd_max[i] = 2.0; sc.qdd_max[i] = 10.0; }
    robotcore::rt::RtCycle cycle(sc);
    EXPECT_EQ(cycle.RollbackHookCount(), 0u);
    EXPECT_FALSE(cycle.RegisterRollbackHook(nullptr, nullptr));

    int order[16]{}; int order_len = 0;
    HookLog h[5]{};
    for (int i = 0; i < 5; ++i) { h[i].id = i + 1; h[i].order_buf = order; h[i].order_len = &order_len; }
    for (int i = 0; i < 4; ++i) EXPECT_TRUE(cycle.RegisterRollbackHook(&RecordHook, &h[i]));
    EXPECT_EQ(cycle.RollbackHookCount(), 4u);
    EXPECT_FALSE(cycle.RegisterRollbackHook(&RecordHook, &h[0]));  // duplicate rejected
    EXPECT_FALSE(cycle.RegisterRollbackHook(&RecordHook, &h[4]));  // capacity 4 enforced

    RtFeedbackV1 fb{}; fb.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(fb), 0u};
    fb.seq = 1u; fb.ts_ns = 10000000ULL; fb.status_flags = RT_STATUS_RUNNING; fb.safety.verdict = RT_VERDICT_ACCEPT;
    RtCommandV1 cmd{}; cmd.header = {RT_MAGIC_V1, RT_ABI_VERSION_V1, sizeof(cmd), 0u};
    cmd.seq = 1u; cmd.ts_ns = 10000000ULL; cmd.opcode = RT_OP_SETPOINT; cmd.override_pct = 1.0f;

    // ACCEPT does not invoke hooks.
    auto prep = cycle.Prepare(cmd, fb, 10000000ULL);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_ACCEPT);
    EXPECT_EQ(order_len, 0);

    // CLAMP invokes all 4 hooks in exact registration order.
    fb.seq = 2u; fb.ts_ns = 11000000ULL; cmd.seq = 2u; cmd.ts_ns = 11000000ULL; cmd.q[0] = 0.5;
    prep = cycle.Prepare(cmd, fb, 11000000ULL);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
    ASSERT_EQ(order_len, 4);
    EXPECT_EQ(order[0], 1); EXPECT_EQ(order[1], 2); EXPECT_EQ(order[2], 3); EXPECT_EQ(order[3], 4);
    EXPECT_EQ(h[0].last.hard_halt, 0u);
    EXPECT_EQ(h[0].last.fb_valid, 1u);
    EXPECT_EQ(h[0].last.publish, 1u);
    EXPECT_EQ(h[0].last.num_joints, 6u);

    // Unregister slot 1 -> preserves order of remaining [1, 3, 4].
    EXPECT_TRUE(cycle.UnregisterRollbackHook(&RecordHook, &h[1]));
    EXPECT_FALSE(cycle.UnregisterRollbackHook(&RecordHook, &h[1]));
    EXPECT_EQ(cycle.RollbackHookCount(), 3u);
    order_len = 0;
    fb.seq = 3u; fb.ts_ns = 12000000ULL; cmd.seq = 3u; cmd.ts_ns = 12000000ULL;
    prep = cycle.Prepare(cmd, fb, 12000000ULL);
    EXPECT_EQ(prep.safety.verdict, RT_VERDICT_CLAMP);
    ASSERT_EQ(order_len, 3);
    EXPECT_EQ(order[0], 1); EXPECT_EQ(order[1], 3); EXPECT_EQ(order[2], 4);

    cycle.ClearRollbackHooks();
    EXPECT_EQ(cycle.RollbackHookCount(), 0u);

    // Reentrant UnregisterRollbackHook inside callback + valid RT_OP_HOLD while moving (output=SETPOINT, hard_halt=0).
    struct ReentrantCtx {
        robotcore::rt::RtCycle* cyc = nullptr;
        robotcore::rt::RtRollbackHookFn self = nullptr;
        int calls = 0;
        robotcore::rt::RtRollbackEventPod last{};
    } rctx{&cycle, nullptr, 0, {}};
    auto self_unreg = [](void* ctx, const robotcore::rt::RtRollbackEventPod& ev) noexcept {
        auto* rc = static_cast<ReentrantCtx*>(ctx);
        ++rc->calls;
        rc->last = ev;
        (void)rc->cyc->UnregisterRollbackHook(rc->self, rc);
    };
    rctx.self = self_unreg;
    HookLog tail_hook{}; tail_hook.id = 9;
    ASSERT_TRUE(cycle.RegisterRollbackHook(self_unreg, &rctx));
    ASSERT_TRUE(cycle.RegisterRollbackHook(&RecordHook, &tail_hook));
    fb.seq = 4u; fb.ts_ns = 13000000ULL; fb.qd[0] = 0.5;
    cmd.seq = 4u; cmd.ts_ns = 13000000ULL; cmd.opcode = RT_OP_HOLD; cmd.q[0] = 0.0;
    prep = cycle.Prepare(cmd, fb, 13000000ULL);
    EXPECT_TRUE(prep.publish);
    EXPECT_EQ(prep.command.opcode, RT_OP_SETPOINT);
    EXPECT_EQ(rctx.calls, 1);
    EXPECT_EQ(tail_hook.calls, 1);  // snapshot dispatch still invoked 2nd hook safely!
    EXPECT_EQ(rctx.last.input_opcode, RT_OP_HOLD);
    EXPECT_EQ(rctx.last.output_opcode, RT_OP_SETPOINT);
    EXPECT_EQ(rctx.last.hard_halt, 0u);
    EXPECT_GT(rctx.last.clamped_qd[0], 0.0);
    EXPECT_EQ(cycle.RollbackHookCount(), 1u);
}
