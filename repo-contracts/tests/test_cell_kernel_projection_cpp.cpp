// C++17 conformance check for robotcontroller.cell_package/1 -> ADR-009 11-slot SI projection & weldstudio.fp/1 binding key.
#include "robotcontracts/abi_rt_v1.h"
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == sizeof(uint64_t),
              "weldstudio.fp/1 requires IEEE-754 binary64");

namespace {

constexpr int64_t kMaxInt53SchemaU = 9007199254740991LL;  // 2^53 - 1 (#/$defs/U)
constexpr double kMaxExactFpInt53 = 9007199254740992.0;   // 2^53 exact binary64 boundary
constexpr std::size_t kMinAbiRtJoints = 3u;               // ADR-009 / CELL-017 lower bound
constexpr std::size_t kMaxAbiRtJoints = static_cast<std::size_t>(RT_MAX_JOINTS);

struct Sha256 {
    uint32_t s[8]{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                  0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    uint8_t buf[64]{};
    uint64_t bytes = 0;

    static constexpr uint32_t Ror(uint32_t x, uint32_t n) noexcept {
        return (x >> (n & 31u)) | (x << ((32u - (n & 31u)) & 31u));
    }

    void Transform(const uint8_t block[64]) noexcept {
        static constexpr uint32_t k[64]{
            0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
            0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
            0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
            0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
            0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
            0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
            0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
            0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u};
        uint32_t w[64]{};
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24u) | (static_cast<uint32_t>(block[i * 4 + 1]) << 16u) |
                   (static_cast<uint32_t>(block[i * 4 + 2]) << 8u) | static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for (int i = 16; i < 64; ++i) {
            const uint32_t s0 = Ror(w[i - 15], 7u) ^ Ror(w[i - 15], 18u) ^ (w[i - 15] >> 3u);
            const uint32_t s1 = Ror(w[i - 2], 17u) ^ Ror(w[i - 2], 19u) ^ (w[i - 2] >> 10u);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = s[0], b = s[1], c = s[2], d = s[3], e = s[4], f = s[5], g = s[6], h = s[7];
        for (int i = 0; i < 64; ++i) {
            const uint32_t S1 = Ror(e, 6u) ^ Ror(e, 11u) ^ Ror(e, 25u);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = h + S1 + ch + k[i] + w[i];
            const uint32_t S0 = Ror(a, 2u) ^ Ror(a, 13u) ^ Ror(a, 22u);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        s[0] += a; s[1] += b; s[2] += c; s[3] += d; s[4] += e; s[5] += f; s[6] += g; s[7] += h;
    }

    void Update(const uint8_t* data, std::size_t len) noexcept {
        for (std::size_t i = 0; i < len; ++i) {
            buf[bytes % 64u] = data[i];
            ++bytes;
            if (bytes % 64u == 0u) Transform(buf);
        }
    }

    std::string FinalHex() {
        const uint64_t bit_len = bytes * 8ULL;
        const uint8_t pad = 0x80u, zero = 0x00u;
        Update(&pad, 1u);
        while (bytes % 64u != 56u) Update(&zero, 1u);
        uint8_t len_be[8]{};
        for (int i = 0; i < 8; ++i) len_be[7 - i] = static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu);
        Update(len_be, 8u);
        std::ostringstream oss;
        oss << std::hex << std::setfill('0');
        for (uint32_t word : s) oss << std::setw(8) << word;
        return oss.str();
    }
};

void AppendU32Be(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>((v >> 24u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16u) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8u) & 0xFFu));
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
}

bool AppendStr(std::vector<uint8_t>& out, std::string_view sv) {
    if (sv.size() > static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) return false;
    out.push_back(static_cast<uint8_t>('s'));
    AppendU32Be(out, static_cast<uint32_t>(sv.size()));
    out.insert(out.end(), sv.begin(), sv.end());
    return true;
}

bool AppendDouble(std::vector<uint8_t>& out, double val) {
    if (!std::isfinite(val) || std::fabs(val) > kMaxExactFpInt53) return false;
    const double clean = (val == 0.0) ? 0.0 : val;
    uint64_t bits = 0;
    std::memcpy(&bits, &clean, sizeof(bits));
    out.push_back(static_cast<uint8_t>('d'));
    for (int i = 7; i >= 0; --i) out.push_back(static_cast<uint8_t>((bits >> (i * 8)) & 0xFFu));
    return true;
}

bool IsLowerHex64(std::string_view sv) noexcept {
    if (sv.size() != 64u) return false;
    for (char c : sv) {
        const bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
        if (!ok) return false;
    }
    return true;
}

bool TryComputeBindingKeySha256(std::string_view robot_instance_id,
                                std::string_view hardware_serial_digest,
                                int64_t mount_revision,
                                std::string& out_hex) {
    out_hex.clear();
    if (robot_instance_id.empty() || !IsLowerHex64(hardware_serial_digest) ||
        mount_revision < 0 || mount_revision > kMaxInt53SchemaU) {
        return false;
    }
    static constexpr std::string_view kHdr = "weldstudio.fp/1";
    static constexpr std::string_view kDom = "robotcontroller.binding-key/1";
    std::vector<uint8_t> buf;
    buf.insert(buf.end(), kHdr.begin(), kHdr.end());
    buf.push_back(0u);
    buf.insert(buf.end(), kDom.begin(), kDom.end());
    buf.push_back(0u);
    buf.push_back(static_cast<uint8_t>('a'));
    AppendU32Be(buf, 3u);
    if (!AppendStr(buf, robot_instance_id) ||
        !AppendStr(buf, hardware_serial_digest) ||
        !AppendDouble(buf, static_cast<double>(mount_revision))) {
        return false;
    }
    Sha256 sha;
    sha.Update(buf.data(), buf.size());
    out_hex = sha.FinalHex();
    return true;
}

struct CellJointSpec {
    bool is_prismatic = false;
    double home = 0.0;          // mm for prismatic, rad for revolute
    double min_limit = -3.141592654;
    double max_limit = 3.141592654;
    double velocity = 3.0;
    double acceleration = 10.0;
    bool has_jerk = true;
    double jerk = 20.0;
};

struct ProjectedGroupSi {
    std::size_t slot_count = 0u;
    uint16_t joint_kind_mask11 = 0u;
    std::array<double, RT_MAX_JOINTS> home_si{};
    std::array<double, RT_MAX_JOINTS> min_si{};
    std::array<double, RT_MAX_JOINTS> max_si{};
    std::array<double, RT_MAX_JOINTS> vel_si{};
    std::array<double, RT_MAX_JOINTS> acc_si{};
    std::array<bool, RT_MAX_JOINTS> has_jerk{};
    std::array<double, RT_MAX_JOINTS> jerk_si{};
    bool hardware_validated = false;
    bool live_arc_execution_authorized = false;
    bool execution_authorized = false;

    void Clear() noexcept {
        slot_count = 0u;
        joint_kind_mask11 = 0u;
        home_si.fill(0.0);
        min_si.fill(0.0);
        max_si.fill(0.0);
        vel_si.fill(0.0);
        acc_si.fill(0.0);
        has_jerk.fill(false);
        jerk_si.fill(0.0);
        hardware_validated = false;
        live_arc_execution_authorized = false;
        execution_authorized = false;
    }
};

bool ProjectToAbiRtSlots(const std::vector<CellJointSpec>& group_joints,
                         ProjectedGroupSi& out) noexcept {
    out.Clear();
    if (group_joints.size() < kMinAbiRtJoints || group_joints.size() > kMaxAbiRtJoints) {
        return false;
    }
    for (std::size_t slot = 0; slot < group_joints.size(); ++slot) {
        const auto& j = group_joints[slot];
        if (!std::isfinite(j.home) || !std::isfinite(j.min_limit) || !std::isfinite(j.max_limit) ||
            !std::isfinite(j.velocity) || !std::isfinite(j.acceleration) ||
            (j.has_jerk && (!std::isfinite(j.jerk) || j.jerk <= 0.0)) ||
            !(j.min_limit < j.max_limit && j.min_limit <= j.home && j.home <= j.max_limit) ||
            j.velocity <= 0.0 || j.acceleration <= 0.0) {
            out.Clear();
            return false;
        }
        const double sc = j.is_prismatic ? 1.0e-3 : 1.0;  // Single mm -> m conversion at ADR-009 boundary
        if (j.is_prismatic) {
            out.joint_kind_mask11 = static_cast<uint16_t>(out.joint_kind_mask11 | static_cast<uint16_t>(1u << slot));
        }
        out.home_si[slot] = j.home * sc;
        out.min_si[slot] = j.min_limit * sc;
        out.max_si[slot] = j.max_limit * sc;
        out.vel_si[slot] = j.velocity * sc;
        out.acc_si[slot] = j.acceleration * sc;
        out.has_jerk[slot] = j.has_jerk;
        out.jerk_si[slot] = j.has_jerk ? (j.jerk * sc) : 0.0;
    }
    out.slot_count = group_joints.size();
    return true;
}

bool Near(double a, double b, double tol = 1.0e-9) noexcept { return std::fabs(a - b) <= tol; }

bool VerifyTailZeroed(const ProjectedGroupSi& p) noexcept {
    if (p.hardware_validated || p.live_arc_execution_authorized || p.execution_authorized) return false;
    for (std::size_t s = p.slot_count; s < kMaxAbiRtJoints; ++s) {
        if (p.home_si[s] != 0.0 || p.min_si[s] != 0.0 || p.max_si[s] != 0.0 ||
            p.vel_si[s] != 0.0 || p.acc_si[s] != 0.0 || p.has_jerk[s] || p.jerk_si[s] != 0.0) {
            return false;
        }
    }
    return true;
}

}  // namespace

int main() {
    // 1. Cross-language weldstudio.fp/1 golden vector parity + int53 / hex64 / -0.0 canonicalization guards
    const std::string zeros64(64, '0');
    std::string got_bk;
    const std::string exp_bk = "995483d164554a6ee66d4e3041faee97b6ad72eb5de25a084d0b78b22212633e";
    if (!TryComputeBindingKeySha256("A", zeros64, 1, got_bk) || got_bk != exp_bk) {
        std::cerr << "FAIL golden binding_key_sha256: " << got_bk << "\n";
        return 1;
    }
    std::string bad_bk;
    if (TryComputeBindingKeySha256("", zeros64, 1, bad_bk) ||
        TryComputeBindingKeySha256("A", "0000", 1, bad_bk) ||
        TryComputeBindingKeySha256("A", std::string(64, 'G'), 1, bad_bk) ||
        TryComputeBindingKeySha256("A", zeros64, -1, bad_bk) ||
        TryComputeBindingKeySha256("A", zeros64, (1LL << 53), bad_bk) ||
        TryComputeBindingKeySha256("A", zeros64, (1LL << 53) + 1LL, bad_bk)) {
        std::cerr << "FAIL TryComputeBindingKeySha256 must reject invalid/overflow inputs\n";
        return 1;
    }
    std::vector<uint8_t> b_neg0, b_pos0, b_bad;
    if (!AppendDouble(b_neg0, -0.0) || !AppendDouble(b_pos0, +0.0) || b_neg0 != b_pos0 || b_neg0.size() != 9u ||
        b_neg0[1] != 0u || AppendDouble(b_bad, std::numeric_limits<double>::quiet_NaN()) ||
        AppendDouble(b_bad, std::numeric_limits<double>::infinity()) ||
        AppendDouble(b_bad, 9007199254740994.0)) {
        std::cerr << "FAIL AppendDouble -0.0/+0.0 canonicalization or int53/NaN rejection\n";
        return 1;
    }

    // 2. Full CP01_fixed..CP06_dual SI kernel projection parity into RT_MAX_JOINTS=11 slots
    const CellJointSpec kArmRev{false, 0.0, -3.141592654, 3.141592654, 3.0, 10.0, true, 20.0};
    const CellJointSpec kRailMm{true, 450.0, 0.0, 3000.0, 500.0, 1000.0, true, 2000.0};
    const CellJointSpec kPosRad{false, 1.570796327, -3.141592654, 3.141592654, 3.0, 10.0, true, 20.0};

    ProjectedGroupSi proj{};
    auto dirty_prefill = [&proj]() {
        proj.home_si.fill(999.0);
        proj.max_si.fill(999.0);
        proj.joint_kind_mask11 = 0x7FFu;
        proj.hardware_validated = true;
        proj.live_arc_execution_authorized = true;
        proj.execution_authorized = true;
    };

    // CP01_fixed (6R, 0x000) & CP06_dual (group_A 6R + group_B 6R, 0x000 each)
    const std::vector<CellJointSpec> cp01(6, kArmRev);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(cp01, proj) || proj.slot_count != 6u || proj.joint_kind_mask11 != 0x000u ||
        !Near(proj.max_si[5], 3.141592654) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL CP01_fixed/CP06_dual group_A 6R projection\n";
        return 1;
    }
    ProjectedGroupSi proj_b{};
    if (!ProjectToAbiRtSlots(cp01, proj_b) || proj_b.slot_count != 6u || proj_b.joint_kind_mask11 != 0x000u ||
        !VerifyTailZeroed(proj_b)) {
        std::cerr << "FAIL CP06_dual group_B 6R projection\n";
        return 1;
    }

    // CP02_rail (6R + 1 prismatic rail @ slot 6: 450 mm -> 0.45 m, max 3.0 m, vel 0.5, acc 1.0, jerk 2.0, mask 0x040)
    std::vector<CellJointSpec> cp02 = cp01;
    cp02.push_back(kRailMm);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(cp02, proj) || proj.slot_count != 7u || proj.joint_kind_mask11 != 0x040u ||
        !Near(proj.home_si[6], 0.45) || !Near(proj.max_si[6], 3.0) || !Near(proj.vel_si[6], 0.5) ||
        !Near(proj.acc_si[6], 1.0) || !Near(proj.jerk_si[6], 2.0) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL CP02_rail projection\n";
        return 1;
    }

    // CP03_rz (6R + 1 revolute positioner @ slot 6: pi/2 rad, mask 0x000)
    std::vector<CellJointSpec> cp03 = cp01;
    cp03.push_back(kPosRad);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(cp03, proj) || proj.slot_count != 7u || proj.joint_kind_mask11 != 0x000u ||
        !Near(proj.home_si[6], 1.570796327) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL CP03_rz projection\n";
        return 1;
    }

    // CP04_ryrz (6R + 2 revolute positioner @ slots 6..7, mask 0x000)
    std::vector<CellJointSpec> cp04 = cp03;
    cp04.push_back(kPosRad);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(cp04, proj) || proj.slot_count != 8u || proj.joint_kind_mask11 != 0x000u ||
        !Near(proj.home_si[7], 1.570796327) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL CP04_ryrz projection\n";
        return 1;
    }

    // CP05_combined (6R + rail @ slot 6 + RYRZ @ slots 7..8 -> 9 slots, mask 0x040)
    std::vector<CellJointSpec> cp05 = cp02;
    cp05.push_back(kPosRad);
    cp05.push_back(kPosRad);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(cp05, proj) || proj.slot_count != 9u || proj.joint_kind_mask11 != 0x040u ||
        !Near(proj.home_si[6], 0.45) || !Near(proj.home_si[7], 1.570796327) ||
        !Near(proj.home_si[8], 1.570796327) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL CP05_combined projection\n";
        return 1;
    }

    // 3. DA-07-03 nullable jerk & max valid 11-slot boundary (slot 10 prismatic -> mask 0x400)
    std::vector<CellJointSpec> max11(10, kArmRev);
    CellJointSpec slot10_no_jerk = kRailMm;
    slot10_no_jerk.has_jerk = false;
    slot10_no_jerk.jerk = 0.0;
    max11.push_back(slot10_no_jerk);
    dirty_prefill();
    if (!ProjectToAbiRtSlots(max11, proj) || proj.slot_count != 11u || proj.joint_kind_mask11 != 0x400u ||
        proj.has_jerk[10] || proj.jerk_si[10] != 0.0 || !Near(proj.home_si[10], 0.45) || !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL 11-slot boundary / nullable jerk projection\n";
        return 1;
    }

    // 4. ADR-009 / CELL-017 fail-closed bounds (0, 2, 12 slots) & mid-loop NaN/Inf zeroed output guarantee
    if (ProjectToAbiRtSlots({}, proj) ||
        ProjectToAbiRtSlots(std::vector<CellJointSpec>(2, kArmRev), proj) ||
        ProjectToAbiRtSlots(std::vector<CellJointSpec>(12, kArmRev), proj)) {
        std::cerr << "FAIL out-of-range slot count (0, 2, 12) must fail closed\n";
        return 1;
    }
    std::vector<CellJointSpec> mid_nan = cp02;
    mid_nan[3].home = std::numeric_limits<double>::quiet_NaN();
    dirty_prefill();
    if (ProjectToAbiRtSlots(mid_nan, proj) || proj.slot_count != 0u || proj.joint_kind_mask11 != 0u ||
        !VerifyTailZeroed(proj)) {
        std::cerr << "FAIL mid-loop NaN must fail closed with all outputs zeroed\n";
        return 1;
    }

    std::cout << "C++17 cell_package/1 binding_key & CP01..06 ADR-009 SI projection PASS\n";
    return 0;
}
