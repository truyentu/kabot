#include <robotcontracts/abi_rt_v1.h>
#include <robotcontracts/abi_vla_v1.h>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <type_traits>

#define OFFSET(T, F, N) static_assert(offsetof(T, F) == (N), #T "." #F)

static_assert(sizeof(float) == 4 && sizeof(double) == 8, "IEEE word sizes");
static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<float>::is_iec559, "IEEE-754 required");
static_assert(RT_MAGIC_V1 == UINT32_C(0x31545252), "magic v1");
static_assert(RT_ABI_VERSION_V1 == UINT32_C(1), "abi v1");
static_assert(RT_MAX_JOINTS == 11, "max joints");

static_assert(std::is_standard_layout_v<RtHeaderV1> && std::is_trivially_copyable_v<RtHeaderV1>);
static_assert(std::is_standard_layout_v<RtCommandV1> && std::is_trivially_copyable_v<RtCommandV1>);
static_assert(std::is_standard_layout_v<RtSafetyStateV1> && std::is_trivially_copyable_v<RtSafetyStateV1>);
static_assert(std::is_standard_layout_v<RtFeedbackV1> && std::is_trivially_copyable_v<RtFeedbackV1>);

static_assert(sizeof(RtHeaderV1) == 16, "header size");
OFFSET(RtHeaderV1, magic, 0);
OFFSET(RtHeaderV1, abi_version, 4);
OFFSET(RtHeaderV1, struct_size, 8);
OFFSET(RtHeaderV1, reserved, 12);

static_assert(alignof(RtCommandV1) == 64, "command alignment");
static_assert(sizeof(RtCommandV1) == 256, "command size");
OFFSET(RtCommandV1, header, 0);
OFFSET(RtCommandV1, seq, 16);
OFFSET(RtCommandV1, opcode, 20);
OFFSET(RtCommandV1, ts_ns, 24);
OFFSET(RtCommandV1, override_pct, 32);
OFFSET(RtCommandV1, seam_offset_enabled, 36);
OFFSET(RtCommandV1, reserved_flags, 37);
OFFSET(RtCommandV1, q, 40);
OFFSET(RtCommandV1, qd, 128);
OFFSET(RtCommandV1, seam_offset, 216);
OFFSET(RtCommandV1, reserved, 240);

static_assert(alignof(RtSafetyStateV1) == 64, "safety alignment");
static_assert(sizeof(RtSafetyStateV1) == 64, "safety size");
OFFSET(RtSafetyStateV1, verdict, 0);
OFFSET(RtSafetyStateV1, reserved_byte, 1);
OFFSET(RtSafetyStateV1, violation_code, 2);
OFFSET(RtSafetyStateV1, reserved, 4);

static_assert(alignof(RtFeedbackV1) == 64, "feedback alignment");
static_assert(sizeof(RtFeedbackV1) == 320, "feedback size");
OFFSET(RtFeedbackV1, header, 0);
OFFSET(RtFeedbackV1, seq, 16);
OFFSET(RtFeedbackV1, status_flags, 20);
OFFSET(RtFeedbackV1, ts_ns, 24);
OFFSET(RtFeedbackV1, cycle_jitter_ns, 32);
OFFSET(RtFeedbackV1, last_cmd_seq, 36);
OFFSET(RtFeedbackV1, q, 40);
OFFSET(RtFeedbackV1, qd, 128);
OFFSET(RtFeedbackV1, reserved, 216);
OFFSET(RtFeedbackV1, safety, 256);

static_assert(sizeof(RtCommandV1) < 2048, "command budget");
static_assert(sizeof(RtSafetyStateV1) < 2048, "safety budget");
static_assert(sizeof(RtFeedbackV1) < 2048, "feedback budget");
static_assert(std::is_standard_layout_v<VlaChunkPacketV1> && std::is_trivially_copyable_v<VlaChunkPacketV1>);
static_assert(std::is_standard_layout_v<FtWrenchFeedbackV1> && std::is_trivially_copyable_v<FtWrenchFeedbackV1>);
static_assert(alignof(VlaChunkPacketV1) == 64 && sizeof(VlaChunkPacketV1) == 20608);
static_assert(alignof(FtWrenchFeedbackV1) == 64 && sizeof(FtWrenchFeedbackV1) == 128);
OFFSET(VlaChunkPacketV1, wp, 128);
OFFSET(FtWrenchFeedbackV1, wrench_tcp_comp_n_nm, 80);

int main() {
    const uint32_t word = UINT32_C(0x01020304);
    uint8_t bytes[4]{};
    std::memcpy(bytes, &word, sizeof(bytes));
    if (bytes[0] != 4) {
        return 1;
    }

    RtCommandV1 cmd{};
    cmd.header.magic = RT_MAGIC_V1;
    cmd.header.abi_version = RT_ABI_VERSION_V1;
    cmd.header.struct_size = static_cast<uint32_t>(sizeof(RtCommandV1));
    cmd.opcode = RT_OP_SETPOINT;

    RtFeedbackV1 fb{};
    fb.header.magic = RT_MAGIC_V1;
    fb.header.abi_version = RT_ABI_VERSION_V1;
    fb.header.struct_size = static_cast<uint32_t>(sizeof(RtFeedbackV1));
    fb.safety.verdict = RT_VERDICT_ACCEPT;
    fb.safety.violation_code = RT_V_NONE;

    if (cmd.header.struct_size != 256u || fb.header.struct_size != 320u) {
        return 2;
    }

    VlaChunkPacketV1 pkt{};
    pkt.meta.header = {VLA_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(VlaChunkPacketV1)), 0u};
    FtWrenchFeedbackV1 ft{};
    ft.header = {FT_MAGIC_V1, VLA_ABI_VERSION_V1, static_cast<uint32_t>(sizeof(FtWrenchFeedbackV1)), 0u};
    ft.status_flags = FT_STATUS_VALID;
    if (pkt.meta.header.struct_size != 20608u || ft.header.struct_size != 128u) {
        return 3;
    }

    std::cout << "CONSUMER C++17 ABI PASS: target=robotcontracts::robotcontracts header=16 command=256 safety=64 feedback=320 vla=20608 ft=128 align=64\n";
    return 0;
}
