#pragma once
#include <array>
#include <robotcontracts/abi_rt_v1.h>

namespace simulator {

struct Limits {
 int joints=0;
 std::array<double,RT_MAX_JOINTS> minimum{},maximum{},max_velocity{},initial_q{};
 uint64_t timeout_ns=2000000,cycle_ns=1000000;
};

class SimulatedDrive {
public:
 explicit SimulatedDrive(const Limits&) noexcept;
 RtFeedbackV1 Step(const RtCommandV1*,uint64_t now_ns) noexcept;
 void SetHardwareEstop(bool active) noexcept;
 void SetHardwareFault(bool active) noexcept;
 bool ResetFaultWhenSafe() noexcept;
 bool IsFaultLatched() const noexcept { return fault_; }
 bool IsEstopActive() const noexcept { return estop_; }
 const RtFeedbackV1& LastFeedback() const noexcept { return feedback_; }
private:
 Limits limits_;
 RtFeedbackV1 feedback_{};
 uint64_t last_command_ns_=0;
 uint32_t timeouts_=0;
 bool have_command_=false,watchdog_armed_=false;
 bool config_fault_=false,hw_fault_=false,estop_=false,fault_=false;
};

} // namespace simulator
