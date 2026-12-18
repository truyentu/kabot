// Single-source-of-truth ISO 10218-1 operation mode & cell interlock policy (B24-DEBT01-U1, R3).
#pragma once
#include <cstdint>
#include <type_traits>

namespace robotcontroller::jobs {

enum class OperationMode : uint8_t { MANUAL_T1 = 0, AUTO = 1, MANUAL_T2 = 2, EXT = 3 };

struct CellInterlockState {
    bool user_saf_closed = true;           // Safeguard gate: false blocks T2/AUTO/EXT and triggers STOP 2.
    bool deadman_held = false;             // Fail-closed: explicit enabling hold (+ watchdog) required in T2.
    bool aut_ext_motion_permitted = false; // Fail-closed: PLC AUT_EXT readiness required in EXT.
};
static_assert(std::is_standard_layout_v<CellInterlockState> && std::is_trivially_copyable_v<CellInterlockState>);

constexpr bool IsKnownOperationMode(OperationMode m) noexcept {
    return m == OperationMode::MANUAL_T1 || m == OperationMode::AUTO ||
           m == OperationMode::MANUAL_T2 || m == OperationMode::EXT;
}
constexpr bool IsManualMode(OperationMode m) noexcept {
    return m == OperationMode::MANUAL_T1 || m == OperationMode::MANUAL_T2;
}
constexpr bool IsAutoOrExtMode(OperationMode m) noexcept {
    return m == OperationMode::AUTO || m == OperationMode::EXT;
}
constexpr bool RequiresT1SpeedCap(OperationMode m) noexcept { return m == OperationMode::MANUAL_T1; }
constexpr bool AllowsManualTeachOrJog(OperationMode m) noexcept { return m == OperationMode::MANUAL_T1; }
constexpr bool AllowsBstep(OperationMode m) noexcept { return m == OperationMode::MANUAL_T1; }
constexpr bool AllowsManualDigitalOutput(OperationMode m) noexcept { return m == OperationMode::MANUAL_T1; }
constexpr bool AllowsProgramPreflight(OperationMode m) noexcept { return IsKnownOperationMode(m); }
constexpr bool AllowsLiveWeldArc(OperationMode m) noexcept { return IsAutoOrExtMode(m); }
constexpr bool AllowsDryRunWeld(OperationMode m) noexcept { return IsKnownOperationMode(m); }
constexpr bool RequiresUserSafClosed(OperationMode m) noexcept {
    return m == OperationMode::MANUAL_T2 || m == OperationMode::AUTO || m == OperationMode::EXT;
}
constexpr bool RequiresDeadmanHold(OperationMode m) noexcept { return m == OperationMode::MANUAL_T2; }
constexpr bool RequiresAutExtPermission(OperationMode m) noexcept { return m == OperationMode::EXT; }

constexpr bool IsModeMotionPermitted(OperationMode m, const CellInterlockState& il) noexcept {
    if (m == OperationMode::MANUAL_T1) return true;
    if (m == OperationMode::MANUAL_T2) return il.user_saf_closed && il.deadman_held;
    if (m == OperationMode::AUTO) return il.user_saf_closed;
    if (m == OperationMode::EXT) return il.user_saf_closed && il.aut_ext_motion_permitted;
    return false;
}
constexpr bool AllowsJobStart(OperationMode m, bool allow_manual_dry_run, const CellInterlockState& il) noexcept {
    return IsKnownOperationMode(m) && IsModeMotionPermitted(m, il) && (IsAutoOrExtMode(m) || allow_manual_dry_run);
}
constexpr bool AllowsVlaActiveStream(OperationMode m, const CellInterlockState& il) noexcept {
    return m == OperationMode::AUTO && il.user_saf_closed;  // Decision 3A: AUTO-only.
}

}  // namespace robotcontroller::jobs
