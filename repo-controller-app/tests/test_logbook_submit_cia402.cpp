#include "robotcontroller/planning/CellLogbookSubmitAndDrive.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <random>
#include <vector>
namespace {
using namespace robotcontroller::planning;
// R3 Group 1: Unit Tests (Logbook 6x3 & Error Retention, SPS.SUB & RobStopLatch, CiA-402)
TEST(LogbookSubmitCia402Unit, StructuredLogbookKssTimestamp6x3FilterAndAtomicPersistence) {
    EXPECT_EQ(FormatKssTimestampMs(1700000000123LL), "2023-11-14 22:13:20'123");
    StructuredLogbookEngine lb(12);
    uint64_t s1 = 0, s2 = 0, s3 = 0;
    ASSERT_EQ(lb.Append(1700000001000LL, LogbookMessageType::STATUS, LogbookUserClass::USER, "KSS01001", "CELL", "Cell ready", false, &s1), LogbookStatus::OK);
    ASSERT_EQ(lb.Append(1700000002000LL, LogbookMessageType::NOTIFICATION, LogbookUserClass::INTERNAL, "KSS02010", "SPS", "Internal tick", false, &s2), LogbookStatus::OK);
    ASSERT_EQ(lb.Append(1700000003000LL, LogbookMessageType::ERROR_MSG, LogbookUserClass::EXPERT, "KSS15002", "SAFETY", "Drive alarm", true, &s3), LogbookStatus::OK);
    EXPECT_TRUE(s1 < s2 && s2 < s3);
    LogbookFilter6x3 f{};
    f.SetAllowed(LogbookMessageType::NOTIFICATION, LogbookUserClass::INTERNAL, false);
    lb.SetFilter(f);
    const auto visible = lb.Query();
    ASSERT_EQ(visible.size(), 2u);
    EXPECT_EQ(visible[0].code, "KSS01001");
    EXPECT_EQ(visible[1].code, "KSS15002");
    const auto dir = std::filesystem::path(ROBOTCONTROLLER_TEST_SCRATCH_DIR) /
                     ("b19_u4_lb_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    const auto file = dir / "logbook.json";
    ASSERT_EQ(lb.SaveToDisk(file), LogbookStatus::OK);
    // Second atomic overwrite on existing Windows file must also succeed cleanly
    ASSERT_EQ(lb.Append(1700000004000LL, LogbookMessageType::DIALOG, LogbookUserClass::USER, "KSS03001", "HMI", "Confirm", false), LogbookStatus::OK);
    ASSERT_EQ(lb.SaveToDisk(file), LogbookStatus::OK);
    StructuredLogbookEngine lb2(12);
    ASSERT_EQ(lb2.LoadFromDisk(file), LogbookStatus::OK);
    EXPECT_EQ(lb2.Size(), 4u);
    EXPECT_EQ(lb2.ProtectedCount(), 1u);
    const auto corrupt = dir / "corrupt.json";
    { std::ofstream out(corrupt); out << "{bad_json"; }
    EXPECT_EQ(lb2.LoadFromDisk(corrupt), LogbookStatus::CORRUPT_LOGBOOK);
    EXPECT_EQ(lb2.Size(), 4u);  // Unchanged on corrupt load
}
TEST(LogbookSubmitCia402Unit, SubmitSupervisorRejectsMotionConflictsAndLatchesFirstRobStop) {
    BackgroundSubmitSupervisor sup{};
    EXPECT_EQ(sup.Start(), SubmitStatus::NOT_RUNNING);  // Cannot start while DESELECTED
    // External PLC stop latches even while SPS.SUB is DESELECTED
    SubmitSnapshot sn{};
    EXPECT_EQ(sup.StepCycle(0ULL, SubmitStopMode::RAMP_DOWN, &sn), SubmitStatus::NOT_RUNNING);
    EXPECT_TRUE(sn.rob_stopped);
    EXPECT_EQ(sn.latched_stop_mode, SubmitStopMode::RAMP_DOWN);
    EXPECT_EQ(sup.StepCycle(0ULL, SubmitStopMode::NONE, &sn), SubmitStatus::NOT_RUNNING);
    EXPECT_FALSE(sn.rob_stopped);
    const std::vector<SubmitIoRule> bad_motion = {
        {"r_bad", "PTP {A1 10}", SubmitRuleOp::SET_CONST, 1, 1, 2, true, SubmitStopMode::NONE}};
    EXPECT_EQ(sup.ConfigureProgram(bad_motion, 0ULL), SubmitStatus::FORBIDDEN_MOTION_OR_SAFETY_WRITE);
    EXPECT_EQ(sup.Snapshot().state, SubmitTaskState::ERROR_STATE);
    const std::vector<SubmitIoRule> bad_ro_write = {
        {"r_ro", "$USER_SAF = TRUE", SubmitRuleOp::SET_CONST, 1, 1, 2, true, SubmitStopMode::NONE}};
    sup.ClearError();
    EXPECT_EQ(sup.ConfigureProgram(bad_ro_write, 0ULL), SubmitStatus::FORBIDDEN_MOTION_OR_SAFETY_WRITE);
    sup.ClearError();
    const std::vector<SubmitIoRule> rules = {
        {"r_lamp", "$OUT[3] = $IN[1] AND $IN[2]", SubmitRuleOp::AND_IN, 1, 2, 3, false, SubmitStopMode::NONE},
        {"r_guard", "ROB_STOP(#PATH_MAINTAINING)", SubmitRuleOp::REQUEST_ROB_STOP, 4, 1, 0, false, SubmitStopMode::PATH_MAINTAINING}};
    EXPECT_EQ(AuditSharedOutputConflicts(1ULL << 2, rules), (1ULL << 2));
    EXPECT_EQ(sup.ConfigureProgram(rules, 1ULL << 2), SubmitStatus::OUTPUT_CONFLICT);
    EXPECT_TRUE(sup.Snapshot().has_output_conflict);
    EXPECT_EQ(sup.Start(), SubmitStatus::OUTPUT_CONFLICT);
    ASSERT_EQ(sup.ConfigureProgram(rules, 1ULL << 5), SubmitStatus::OK);
    ASSERT_EQ(sup.Start(), SubmitStatus::OK);
    // IN[1]=1, IN[2]=1, IN[4]=1 -> OUT[3]=1 and Submit requests PATH_MAINTAINING first!
    ASSERT_EQ(sup.StepCycle((1ULL << 0) | (1ULL << 1) | (1ULL << 3), SubmitStopMode::NONE, &sn), SubmitStatus::OK);
    EXPECT_EQ(sn.out_values_mask64, (1ULL << 2));
    EXPECT_TRUE(sn.rob_stopped);
    EXPECT_EQ(sn.latched_stop_mode, SubmitStopMode::PATH_MAINTAINING);
    // Stopping SPS.SUB drops OUT values to 0 but keeps active Submit stop latch fail-closed!
    sup.Stop();
    EXPECT_EQ(sup.Snapshot().out_values_mask64, 0ULL);
    EXPECT_TRUE(sup.Snapshot().rob_stopped);
    ASSERT_EQ(sup.Start(), SubmitStatus::OK);
    // PLC now requests RAMP_DOWN -> first stop mode (PATH_MAINTAINING) MUST remain latched!
    ASSERT_EQ(sup.StepCycle((1ULL << 3), SubmitStopMode::RAMP_DOWN, &sn), SubmitStatus::OK);
    EXPECT_EQ(sn.latched_stop_mode, SubmitStopMode::PATH_MAINTAINING);
    // Submit releases IN[4]=0 while PLC still holds RAMP_DOWN -> latch stays PATH_MAINTAINING!
    ASSERT_EQ(sup.StepCycle(0ULL, SubmitStopMode::RAMP_DOWN, &sn), SubmitStatus::OK);
    EXPECT_TRUE(sn.rob_stopped);
    EXPECT_EQ(sn.latched_stop_mode, SubmitStopMode::PATH_MAINTAINING);
    // Both Submit and PLC release -> latch clears!
    ASSERT_EQ(sup.StepCycle(0ULL, SubmitStopMode::NONE, &sn), SubmitStatus::OK);
    EXPECT_FALSE(sn.rob_stopped);
    EXPECT_EQ(sn.latched_stop_mode, SubmitStopMode::NONE);
}
TEST(LogbookSubmitCia402Unit, Cia402Enforces06To07To0FAndRisingEdgeFaultReset) {
    Cia402DriveStateMachine drv{};
    auto s = drv.Step(0x000F, false, false, true);  // Boot -> SWITCH_ON_DISABLED; direct 0x0F rejected!
    EXPECT_EQ(s.state, Cia402State::SWITCH_ON_DISABLED);
    EXPECT_TRUE(s.shortcut_rejected);
    EXPECT_EQ(Cia402DriveStateMachine::DecodeStatuswordState(s.statusword_0x6041), Cia402State::SWITCH_ON_DISABLED);
    s = drv.Step(0x0006, false, false, true);  // Shutdown -> READY_TO_SWITCH_ON
    EXPECT_EQ(s.state, Cia402State::READY_TO_SWITCH_ON);
    s = drv.Step(0x000F, false, false, true);  // Direct 0x0F skipping 0x07 -> rejected!
    EXPECT_EQ(s.state, Cia402State::READY_TO_SWITCH_ON);
    EXPECT_TRUE(s.shortcut_rejected);
    s = drv.Step(0x0007, false, false, true);  // Switch On -> SWITCHED_ON
    EXPECT_EQ(s.state, Cia402State::SWITCHED_ON);
    s = drv.Step(0x000F, false, false, true);  // Enable Operation -> OPERATION_ENABLED
    EXPECT_EQ(s.state, Cia402State::OPERATION_ENABLED);
    EXPECT_TRUE(s.operation_enabled);
    // Sending 0x008F or 0x0080 (Fault Reset bit 7 set outside FAULT) in OPERATION_ENABLED must drop fail-closed!
    s = drv.Step(0x008F, false, false, true);
    EXPECT_EQ(s.state, Cia402State::SWITCH_ON_DISABLED);
    EXPECT_FALSE(s.operation_enabled);
    (void)drv.Step(0x0000, false, false, true);  // Clear bit 7 before re-enable
    (void)drv.Step(0x0006, false, false, true);
    (void)drv.Step(0x0007, false, false, true);
    s = drv.Step(0x000F, false, false, true);
    ASSERT_TRUE(s.operation_enabled);
    // Hardware fault pin asserts -> FAULT_REACTION_ACTIVE -> FAULT
    s = drv.Step(0x000F, true, false, true);
    EXPECT_EQ(s.state, Cia402State::FAULT_REACTION_ACTIVE);
    EXPECT_FALSE(s.operation_enabled);
    s = drv.Step(0x0080, true, false, true);  // Next tick -> FAULT; reset bit held while hw_fault_pin=true fails
    EXPECT_EQ(s.state, Cia402State::FAULT);
    // Fault pin clears, but 0x0080 is STILL held high (no 0->1 rising edge) -> stays FAULT!
    s = drv.Step(0x0080, false, false, true);
    EXPECT_EQ(s.state, Cia402State::FAULT);
    s = drv.Step(0x0000, false, false, true);  // Drop bit 7 low
    EXPECT_EQ(s.state, Cia402State::FAULT);
    s = drv.Step(0x0080, false, false, true);  // Clean 0->1 rising edge with cleared fault -> SWITCH_ON_DISABLED!
    EXPECT_EQ(s.state, Cia402State::SWITCH_ON_DISABLED);
    EXPECT_TRUE(s.reset_edge_accepted);
}
// R3 Group 2: Property Tests (Never-Evict-Error Ring Buffer & CiA-402 Safety Invariants)
TEST(LogbookSubmitCia402Property, OverrunNeverEvictsErrorOrSafetyProtectedEntries) {
    StructuredLogbookEngine lb(16);
    std::vector<uint64_t> protected_seqs;
    for (int i = 0; i < 10; ++i) {
        uint64_t sq = 0;
        ASSERT_EQ(lb.Append(1000LL + i, LogbookMessageType::ERROR_MSG, LogbookUserClass::USER,
                            "ERR" + std::to_string(i), "SAFE", "Safety alarm", true, &sq), LogbookStatus::OK);
        protected_seqs.push_back(sq);
    }
    for (int i = 0; i < 200; ++i) {
        ASSERT_EQ(lb.Append(2000LL + i, LogbookMessageType::STATUS, LogbookUserClass::USER,
                            "INF" + std::to_string(i), "APP", "Status msg", false), LogbookStatus::OK);
    }
    EXPECT_EQ(lb.Size(), 16u);
    EXPECT_EQ(lb.ProtectedCount(), 10u);
    EXPECT_GE(lb.EvictedNonErrorCount(), 194u);
    const auto all = lb.Query(nullptr, 64);
    for (uint64_t req_sq : protected_seqs) {
        const bool present = std::any_of(all.begin(), all.end(), [&](const LogbookEntry& e) { return e.seq == req_sq; });
        EXPECT_TRUE(present);
    }
    // Fill remaining 6 slots with ERROR_MSG -> buffer becomes 100% protected -> rejects overrun fail-closed!
    for (int i = 0; i < 6; ++i)
        ASSERT_EQ(lb.Append(5000LL + i, LogbookMessageType::ERROR_MSG, LogbookUserClass::USER, "ERRF", "SAFE", "Full", true), LogbookStatus::OK);
    EXPECT_EQ(lb.ProtectedCount(), 16u);
    EXPECT_EQ(lb.Append(6000LL, LogbookMessageType::STATUS, LogbookUserClass::USER, "DROP", "APP", "Drop"), LogbookStatus::BUFFER_FULL_PROTECTED);
    EXPECT_EQ(lb.OverrunRejectedCount(), 1u);
}
// R3 Group 3: Fuzz Tests (Random CiA-402 Controlwords, Faults, E-Stop & Submit Inputs)
TEST(LogbookSubmitCia402Fuzz, RandomControlwordAndSubmitFuzzMaintainsFailClosedInvariants) {
    std::mt19937_64 rng(20261129ULL);
    Cia402DriveStateMachine drv{};
    Cia402State prev_state = Cia402State::NOT_READY_TO_SWITCH_ON;
    for (int k = 0; k < 5000; ++k) {
        const uint16_t cw = static_cast<uint16_t>(rng() & 0xFFFFu);
        const bool flt = ((rng() % 11ULL) == 0ULL);
        const bool estop = ((rng() % 13ULL) == 0ULL);
        const bool dc = ((rng() % 17ULL) != 0ULL);
        const auto sn = drv.Step(cw, flt, estop, dc);
        if (flt || estop || !dc || (cw & 0x0002u) == 0u) EXPECT_FALSE(sn.operation_enabled);
        if (sn.operation_enabled && prev_state != Cia402State::OPERATION_ENABLED) {
            EXPECT_EQ(prev_state, Cia402State::SWITCHED_ON);  // Must ALWAYS pass through SWITCHED_ON!
        }
        EXPECT_EQ(sn.operation_enabled, sn.state == Cia402State::OPERATION_ENABLED);
        EXPECT_EQ(Cia402DriveStateMachine::DecodeStatuswordState(sn.statusword_0x6041), sn.state);
        prev_state = sn.state;
    }
}
// R3 Group 4: Timing Tests (Deterministic Bounded Latency for SPS.SUB & CiA-402)
TEST(LogbookSubmitCia402Timing, Sub50usSubmitAndCia402StepLatency) {
    BackgroundSubmitSupervisor sup{};
    std::vector<SubmitIoRule> rules;
    for (uint8_t p = 1; p <= 16; ++p)
        rules.push_back({"r" + std::to_string(p), "", SubmitRuleOp::AND_IN, p, static_cast<uint8_t>(p + 1u), p, false, SubmitStopMode::NONE});
    ASSERT_EQ(sup.ConfigureProgram(rules, 0ULL), SubmitStatus::OK);
    ASSERT_EQ(sup.Start(), SubmitStatus::OK);
    Cia402DriveStateMachine drv{};
    (void)drv.Step(0x0006, false, false, true);
    (void)drv.Step(0x0007, false, false, true);
    (void)drv.Step(0x000F, false, false, true);
    const auto t0 = std::chrono::steady_clock::now();
    for (uint64_t i = 0; i < 10000ULL; ++i) {
        (void)sup.StepCycle(i, SubmitStopMode::NONE);
        (void)drv.Step(0x000F, false, false, true);
    }
    const double avg_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 10000.0;
    EXPECT_LT(avg_us, 50.0);
}
}  // namespace
