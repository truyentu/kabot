#pragma once
#include <array>
#include <cstdint>
#include <robotcontracts/abi_vla_v1.h>

namespace simulator {

// Deterministic 1 kHz unilateral Kelvin-Voigt contact wall + 6-axis wrist F/T bench (SI units).
// Frame: wall_normal points OUT of wall into free space; wrench_tcp_comp_n_nm holds gravity-compensated
// reaction force ON TCP [Fx,Fy,Fz] (N) and wrist-sensor-origin moment r_sensor_to_tcp x f [Tx,Ty,Tz] (N*m).
struct ContactWallConfig {
    static constexpr uint32_t kMaxDelayTicks = 16u;
    std::array<double, 3> wall_point_m{0.0, 0.0, 0.0};
    std::array<double, 3> wall_normal{0.0, 0.0, 1.0};
    std::array<double, 3> lever_arm_sensor_to_tcp_m{0.0, 0.0, 0.15};
    std::array<double, 6> gravity_bias_sensor_n_nm{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double stiffness_n_per_m = 100000.0;
    double damping_ns_per_m = 50.0;
    double f_sat_n = 200.0;
    double f_overload_n = 300.0;
    double t_sat_nm = 50.0;
    double noise_sigma_n = 0.0;
    double noise_sigma_nm = 0.0;
    uint32_t delay_ticks = 3u;
    uint64_t seed = 0x564C41365533ULL;

    static ContactWallConfig CompliantPad() noexcept {
        ContactWallConfig c{};
        c.stiffness_n_per_m = 10000.0;
        c.damping_ns_per_m = 20.0;
        c.delay_ticks = 3u;
        return c;
    }
    static ContactWallConfig HardSteel() noexcept {
        ContactWallConfig c{};
        c.stiffness_n_per_m = 100000.0;
        c.damping_ns_per_m = 50.0;
        c.delay_ticks = 3u;
        return c;
    }
    static ContactWallConfig RigidFixture() noexcept {
        ContactWallConfig c{};
        c.stiffness_n_per_m = 500000.0;
        c.damping_ns_per_m = 100.0;
        c.delay_ticks = 4u;
        return c;
    }
};

struct ContactWallStepResult {
    FtWrenchFeedbackV1 feedback{};
    double penetration_m = 0.0;
    double unclamped_normal_force_n = 0.0;
    bool in_contact = false;
};

class ContactWallBench {
public:
    explicit ContactWallBench(const ContactWallConfig& cfg) noexcept;
    ContactWallStepResult Step(const double tcp_pos_m[3], const double tcp_vel_mps[3], uint64_t now_ns) noexcept;
    void SetSensorFault(bool active) noexcept { sensor_fault_ = active; }
    void SetTareActive(bool active) noexcept { tare_active_ = active; }
    bool Reset() noexcept;
    bool IsConfigFault() const noexcept { return config_fault_; }
    bool IsOverloadLatched() const noexcept { return overload_latched_; }
    const FtWrenchFeedbackV1& LastFeedback() const noexcept { return last_fb_; }
private:
    struct Sample { std::array<double, 3> pos{}, vel{}; };
    double NextGaussian() noexcept;
    ContactWallConfig cfg_{};
    std::array<double, 3> unit_n_{0.0, 0.0, 1.0};
    std::array<Sample, ContactWallConfig::kMaxDelayTicks + 1u> ring_{};
    FtWrenchFeedbackV1 last_fb_{};
    uint64_t rng_state_ = 1ULL;
    uint32_t seq_ = 0u, write_pos_ = 0u, filled_ = 0u;
    bool config_fault_ = false, sensor_fault_ = false, tare_active_ = false, overload_latched_ = false;
};

} // namespace simulator
