#include <robotcontracts/abi_rt_v1.h>
#include <robotcontracts/abi_vla_v1.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CHECK _Static_assert
#define ALIGN _Alignof
#define OFFSET(T, F, N) CHECK(offsetof(T, F) == (N), #T "." #F)

CHECK(sizeof(float) == 4 && sizeof(double) == 8, "IEEE word sizes");
CHECK(RT_MAGIC_V1 == UINT32_C(0x31545252), "magic v1");
CHECK(RT_ABI_VERSION_V1 == UINT32_C(1), "abi v1");
CHECK(RT_MAX_JOINTS == 11, "max joints");

CHECK(sizeof(RtHeaderV1) == 16, "header size");
OFFSET(RtHeaderV1, magic, 0);
OFFSET(RtHeaderV1, abi_version, 4);
OFFSET(RtHeaderV1, struct_size, 8);
OFFSET(RtHeaderV1, reserved, 12);

CHECK(ALIGN(RtCommandV1) == 64, "command alignment");
CHECK(sizeof(RtCommandV1) == 256, "command size");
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

CHECK(ALIGN(RtSafetyStateV1) == 64, "safety alignment");
CHECK(sizeof(RtSafetyStateV1) == 64, "safety size");
OFFSET(RtSafetyStateV1, verdict, 0);
OFFSET(RtSafetyStateV1, reserved_byte, 1);
OFFSET(RtSafetyStateV1, violation_code, 2);
OFFSET(RtSafetyStateV1, reserved, 4);

CHECK(ALIGN(RtFeedbackV1) == 64, "feedback alignment");
CHECK(sizeof(RtFeedbackV1) == 320, "feedback size");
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

CHECK(sizeof(RtCommandV1) < 2048, "command budget");
CHECK(sizeof(RtSafetyStateV1) < 2048, "safety budget");
CHECK(sizeof(RtFeedbackV1) < 2048, "feedback budget");
CHECK(ALIGN(VlaActionWaypointV1) == 64 && sizeof(VlaActionWaypointV1) == 320, "vla wp");
CHECK(ALIGN(VlaChunkHeaderV1) == 64 && sizeof(VlaChunkHeaderV1) == 128, "vla hdr");
CHECK(ALIGN(VlaChunkPacketV1) == 64 && sizeof(VlaChunkPacketV1) == 20608, "vla pkt");
CHECK(ALIGN(FtWrenchFeedbackV1) == 64 && sizeof(FtWrenchFeedbackV1) == 128, "ft fb");
OFFSET(VlaChunkPacketV1, wp, 128);
OFFSET(FtWrenchFeedbackV1, wrench_tcp_comp_n_nm, 80);

int main(void) {
    const uint32_t word = UINT32_C(0x01020304);
    uint8_t bytes[4];
    memcpy(bytes, &word, 4);
    if (bytes[0] != 4) {
        return 1;
    }

    RtCommandV1 cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.header.magic = RT_MAGIC_V1;
    cmd.header.abi_version = RT_ABI_VERSION_V1;
    cmd.header.struct_size = (uint32_t)sizeof(RtCommandV1);
    cmd.opcode = RT_OP_HOLD;

    RtFeedbackV1 fb;
    memset(&fb, 0, sizeof(fb));
    fb.header.magic = RT_MAGIC_V1;
    fb.header.abi_version = RT_ABI_VERSION_V1;
    fb.header.struct_size = (uint32_t)sizeof(RtFeedbackV1);
    fb.safety.verdict = RT_VERDICT_REJECT;
    fb.safety.violation_code = RT_V_ESTOP;

    if (cmd.header.magic != RT_MAGIC_V1 || fb.safety.verdict != RT_VERDICT_REJECT ||
        fb.safety.violation_code != RT_V_ESTOP) {
        return 2;
    }

    VlaChunkPacketV1 pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.meta.header.magic = VLA_MAGIC_V1;
    pkt.meta.header.abi_version = VLA_ABI_VERSION_V1;
    pkt.meta.header.struct_size = (uint32_t)sizeof(VlaChunkPacketV1);
    FtWrenchFeedbackV1 ft;
    memset(&ft, 0, sizeof(ft));
    ft.header.magic = FT_MAGIC_V1;
    ft.header.abi_version = VLA_ABI_VERSION_V1;
    ft.header.struct_size = (uint32_t)sizeof(FtWrenchFeedbackV1);
    ft.status_flags = FT_STATUS_VALID;
    if (pkt.meta.header.struct_size != 20608u || ft.header.struct_size != 128u) {
        return 3;
    }

    printf("CONSUMER C11 ABI PASS: target=robotcontracts::abi header=16 command=256 safety=64 feedback=320 vla=20608 ft=128 align=64\n");
    return 0;
}
