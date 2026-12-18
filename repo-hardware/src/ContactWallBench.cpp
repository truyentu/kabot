#include "simulator/ContactWallBench.hpp"
#include <algorithm>
#include <cmath>

namespace simulator {
namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;

bool Finite3(const double v[3]) noexcept {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool FiniteArr3(const std::array<double, 3>& v) noexcept {
    return Finite3(v.data());
}

bool FiniteArr6(const std::array<double, 6>& v) noexcept {
    for (double x : v) {
        if (!std::isfinite(x)) return false;
    }
    return true;
}

double Dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double Norm3(const std::array<double, 3>& a) noexcept {
    return std::sqrt(Dot3(a, a));
}

std::array<double, 3> Cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) noexcept {
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    };
}

} // namespace

ContactWallBench::ContactWallBench(const ContactWallConfig& cfg) noexcept : cfg_(cfg) {
    last_fb_.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(FtWrenchFeedbackV1), 0u};
    const double n_norm = FiniteArr3(cfg_.wall_normal) ? Norm3(cfg_.wall_normal) : 0.0;
    const bool valid_cfg =
        FiniteArr3(cfg_.wall_point_m) && FiniteArr3(cfg_.wall_normal) &&
        FiniteArr3(cfg_.lever_arm_sensor_to_tcp_m) && FiniteArr6(cfg_.gravity_bias_sensor_n_nm) &&
        std::isfinite(n_norm) && n_norm > 1e-9 &&
        std::isfinite(cfg_.stiffness_n_per_m) && cfg_.stiffness_n_per_m > 0.0 &&
        std::isfinite(cfg_.damping_ns_per_m) && cfg_.damping_ns_per_m >= 0.0 &&
        std::isfinite(cfg_.f_sat_n) && cfg_.f_sat_n > 0.0 &&
        std::isfinite(cfg_.f_overload_n) && cfg_.f_overload_n >= cfg_.f_sat_n &&
        std::isfinite(cfg_.t_sat_nm) && cfg_.t_sat_nm > 0.0 &&
        std::isfinite(cfg_.noise_sigma_n) && cfg_.noise_sigma_n >= 0.0 &&
        std::isfinite(cfg_.noise_sigma_nm) && cfg_.noise_sigma_nm >= 0.0 &&
        cfg_.delay_ticks <= ContactWallConfig::kMaxDelayTicks;

    if (!valid_cfg) {
        config_fault_ = true;
        last_fb_.status_flags = FT_STATUS_FAULT;
        return;
    }
    unit_n_ = {cfg_.wall_normal[0] / n_norm, cfg_.wall_normal[1] / n_norm, cfg_.wall_normal[2] / n_norm};
    if (!FiniteArr3(unit_n_) || Norm3(unit_n_) < 0.5) {
        config_fault_ = true;
        last_fb_.status_flags = FT_STATUS_FAULT;
        return;
    }
    rng_state_ = (cfg_.seed != 0ULL) ? cfg_.seed : 0x9E3779B97F4A7C15ULL;
    last_fb_.status_flags = FT_STATUS_VALID;
}

bool ContactWallBench::Reset() noexcept {
    if (config_fault_ || sensor_fault_) return false;
    overload_latched_ = false;
    write_pos_ = 0u;
    filled_ = 0u;
    ring_.fill(Sample{});
    rng_state_ = (cfg_.seed != 0ULL) ? cfg_.seed : 0x9E3779B97F4A7C15ULL;
    last_fb_.status_flags = FT_STATUS_VALID | (tare_active_ ? FT_STATUS_TARE_ACTIVE : 0u);
    for (int i = 0; i < 6; ++i) {
        last_fb_.wrench_sensor_n_nm[i] = 0.0;
        last_fb_.wrench_tcp_comp_n_nm[i] = 0.0;
    }
    return true;
}

double ContactWallBench::NextGaussian() noexcept {
    auto next_u01 = [&]() noexcept -> double {
        uint64_t x = rng_state_;
        x ^= x >> 12u;
        x ^= x << 25u;
        x ^= x >> 27u;
        rng_state_ = x;
        const uint64_t y = x * 2685821657736338717ULL;
        const double u = static_cast<double>(y >> 11u) * (1.0 / 9007199254740992.0);
        return std::clamp(u, 1e-12, 1.0 - 1e-12);
    };
    const double u1 = next_u01();
    const double u2 = next_u01();
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

ContactWallStepResult ContactWallBench::Step(const double tcp_pos_m[3], const double tcp_vel_mps[3], uint64_t now_ns) noexcept {
    ContactWallStepResult res{};
    FtWrenchFeedbackV1 fb{};
    fb.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, sizeof(FtWrenchFeedbackV1), 0u};
    fb.seq = ++seq_;
    fb.ts_ns = now_ns;

    if (config_fault_ || sensor_fault_ || !tcp_pos_m || !tcp_vel_mps ||
        !Finite3(tcp_pos_m) || !Finite3(tcp_vel_mps)) {
        fb.status_flags = FT_STATUS_FAULT;
        if (overload_latched_) fb.status_flags |= FT_STATUS_OVERLOAD;
        last_fb_ = fb;
        res.feedback = fb;
        return res;
    }

    constexpr uint32_t kCap = ContactWallConfig::kMaxDelayTicks + 1u;
    const Sample cur{{tcp_pos_m[0], tcp_pos_m[1], tcp_pos_m[2]},
                     {tcp_vel_mps[0], tcp_vel_mps[1], tcp_vel_mps[2]}};
    ring_[write_pos_] = cur;
    Sample delayed = cur;
    if (cfg_.delay_ticks > 0u) {
        if (filled_ >= cfg_.delay_ticks) {
            const uint32_t read_pos = (write_pos_ + kCap - cfg_.delay_ticks) % kCap;
            delayed = ring_[read_pos];
        } else {
            delayed = ring_[0];
        }
    }
    write_pos_ = (write_pos_ + 1u) % kCap;
    if (filled_ < kCap) ++filled_;

    const std::array<double, 3> rel{
        delayed.pos[0] - cfg_.wall_point_m[0],
        delayed.pos[1] - cfg_.wall_point_m[1],
        delayed.pos[2] - cfg_.wall_point_m[2]
    };
    const double signed_dist = Dot3(unit_n_, rel);
    const double pen_rate = -Dot3(unit_n_, delayed.vel);
    if (!std::isfinite(signed_dist) || !std::isfinite(pen_rate)) {
        fb.status_flags = FT_STATUS_FAULT | (overload_latched_ ? FT_STATUS_OVERLOAD : 0u);
        last_fb_ = fb;
        res.feedback = fb;
        return res;
    }
    const double penetration = (signed_dist < 0.0) ? -signed_dist : 0.0;

    double f_normal = 0.0;
    if (penetration > 0.0) {
        const double raw_f = cfg_.stiffness_n_per_m * penetration + cfg_.damping_ns_per_m * pen_rate;
        if (!std::isfinite(raw_f)) {
            overload_latched_ = true;
            fb.status_flags = FT_STATUS_FAULT | FT_STATUS_OVERLOAD;
            last_fb_ = fb;
            res.feedback = fb;
            return res;
        }
        f_normal = (raw_f > 0.0) ? raw_f : 0.0;
    }

    std::array<double, 3> f_vec{
        f_normal * unit_n_[0], f_normal * unit_n_[1], f_normal * unit_n_[2]
    };
    std::array<double, 3> t_vec = Cross3(cfg_.lever_arm_sensor_to_tcp_m, f_vec);

    if (cfg_.noise_sigma_n > 0.0) {
        for (int i = 0; i < 3; ++i) f_vec[i] += cfg_.noise_sigma_n * NextGaussian();
    }
    if (cfg_.noise_sigma_nm > 0.0) {
        for (int i = 0; i < 3; ++i) t_vec[i] += cfg_.noise_sigma_nm * NextGaussian();
    }

    const double f_mag = Norm3(f_vec);
    const double t_mag = Norm3(t_vec);
    if (!std::isfinite(f_mag) || !std::isfinite(t_mag)) {
        overload_latched_ = true;
        fb.status_flags = FT_STATUS_FAULT | FT_STATUS_OVERLOAD;
        last_fb_ = fb;
        res.feedback = fb;
        return res;
    }

    uint32_t flags = FT_STATUS_VALID;
    if (tare_active_) flags |= FT_STATUS_TARE_ACTIVE;
    if (f_mag >= cfg_.f_overload_n) {
        overload_latched_ = true;
    }
    if (overload_latched_) {
        flags |= FT_STATUS_OVERLOAD;
    }
    if (f_mag > cfg_.f_sat_n) {
        flags |= FT_STATUS_SATURATED;
        const double s = cfg_.f_sat_n / f_mag;
        for (int i = 0; i < 3; ++i) f_vec[i] *= s;
    }
    if (t_mag > cfg_.t_sat_nm) {
        flags |= FT_STATUS_SATURATED;
        const double s = cfg_.t_sat_nm / t_mag;
        for (int i = 0; i < 3; ++i) t_vec[i] *= s;
    }

    for (int i = 0; i < 3; ++i) {
        fb.wrench_tcp_comp_n_nm[i] = f_vec[i];
        fb.wrench_tcp_comp_n_nm[i + 3] = t_vec[i];
        fb.wrench_sensor_n_nm[i] = f_vec[i] + (tare_active_ ? 0.0 : cfg_.gravity_bias_sensor_n_nm[i]);
        fb.wrench_sensor_n_nm[i + 3] = t_vec[i] + (tare_active_ ? 0.0 : cfg_.gravity_bias_sensor_n_nm[i + 3]);
    }
    fb.status_flags = flags;
    last_fb_ = fb;

    res.feedback = fb;
    res.penetration_m = penetration;
    res.unclamped_normal_force_n = f_normal;
    res.in_contact = (penetration > 0.0 && f_normal > 0.0);
    return res;
}

} // namespace simulator
