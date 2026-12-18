#include "vla_layout_checks.h"
#include <stdio.h>
#include <string.h>

int main(void) {
    const uint32_t vla_magic = VLA_MAGIC_V1;
    const uint32_t ft_magic = FT_MAGIC_V1;
    uint8_t vla_bytes[4];
    uint8_t ft_bytes[4];
    memcpy(vla_bytes, &vla_magic, 4);
    memcpy(ft_bytes, &ft_magic, 4);
    if (memcmp(vla_bytes, "VLA1", 4) != 0) return 1;
    if (memcmp(ft_bytes, "RTF1", 4) != 0) return 2;

    VlaChunkPacketV1 pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.meta.header.magic = VLA_MAGIC_V1;
    pkt.meta.header.abi_version = VLA_ABI_VERSION_V1;
    pkt.meta.header.struct_size = (uint32_t)sizeof(VlaChunkPacketV1);
    pkt.meta.session_epoch = 1;
    pkt.meta.chunk_id = 1;
    pkt.meta.action_dt_ns = UINT32_C(20000000);
    pkt.meta.horizon = 1;
    pkt.meta.execute_horizon_s = 1;
    pkt.meta.active_joints = 6;
    pkt.meta.coord_mode = VLA_COORD_HYBRID_COMPLIANCE;
    pkt.wp[0].flags = VLA_WP_HAS_VEL | VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN;
    pkt.wp[0].force_axis_mask = UINT8_C(4);
    pkt.wp[0].wrench_frame = VLA_FRAME_TCP;

    FtWrenchFeedbackV1 ft;
    memset(&ft, 0, sizeof(ft));
    ft.header.magic = FT_MAGIC_V1;
    ft.header.abi_version = VLA_ABI_VERSION_V1;
    ft.header.struct_size = (uint32_t)sizeof(FtWrenchFeedbackV1);
    ft.status_flags = FT_STATUS_VALID;

    if (pkt.meta.header.struct_size != 20608u || ft.header.struct_size != 128u) return 3;
    printf("C11 VLA ABI PASS: wp=320 hdr=128 pkt=20608 ft=128 align=64\n");
    return 0;
}
