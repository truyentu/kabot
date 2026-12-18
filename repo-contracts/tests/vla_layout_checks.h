#include <stddef.h>
#include "robotcontracts/abi_vla_v1.h"
#ifdef __cplusplus
#define VLA_CHECK static_assert
#define VLA_ALIGN alignof
#else
#define VLA_CHECK _Static_assert
#define VLA_ALIGN _Alignof
#endif
#define VLA_OFFSET(T, F, N) VLA_CHECK(offsetof(T, F) == (N), #T "." #F)

VLA_CHECK(sizeof(float) == 4 && sizeof(double) == 8, "IEEE word sizes");
VLA_CHECK(VLA_MAGIC_V1 == UINT32_C(0x31414C56), "VLA_MAGIC_V1");
VLA_CHECK(FT_MAGIC_V1 == UINT32_C(0x31465452), "FT_MAGIC_V1");
VLA_CHECK(VLA_ABI_VERSION_V1 == UINT32_C(1), "VLA_ABI_VERSION_V1");
VLA_CHECK(VLA_MAX_HORIZON == 64, "VLA_MAX_HORIZON");
VLA_CHECK(VLA_RING_SLOTS == 4, "VLA_RING_SLOTS");
VLA_CHECK((VLA_RING_SLOTS & (VLA_RING_SLOTS - 1)) == 0, "VLA_RING_SLOTS pow2");
VLA_CHECK((VLA_WP_HAS_VEL | VLA_WP_HAS_ACC | VLA_WP_HAS_WRENCH | VLA_WP_COMPLIANCE_EN) == VLA_WP_FLAGS_MASK, "wp flags mask");
VLA_CHECK((FT_STATUS_VALID | FT_STATUS_SATURATED | FT_STATUS_OVERLOAD | FT_STATUS_TARE_ACTIVE | FT_STATUS_FAULT) == FT_STATUS_MASK, "ft status mask");
VLA_CHECK(VLA_FRAME_TCP == 0 && VLA_FRAME_BASE == 1 && VLA_FRAME_WORKPIECE == 2, "frame enum");
VLA_CHECK(VLA_COORD_JOINT_POS == 0 && VLA_COORD_JOINT_POS_VEL == 1 && VLA_COORD_HYBRID_COMPLIANCE == 2, "coord enum");
VLA_CHECK(VLA_FORCE_MASK_VALID == UINT8_C(63), "force mask");

VLA_CHECK(VLA_ALIGN(VlaActionWaypointV1) == 64, "waypoint align");
VLA_CHECK(sizeof(VlaActionWaypointV1) == 320, "waypoint size");
VLA_OFFSET(VlaActionWaypointV1, q, 0);
VLA_OFFSET(VlaActionWaypointV1, qd, 88);
VLA_OFFSET(VlaActionWaypointV1, qdd, 176);
VLA_OFFSET(VlaActionWaypointV1, wrench_d_n_nm, 264);
VLA_OFFSET(VlaActionWaypointV1, flags, 288);
VLA_OFFSET(VlaActionWaypointV1, force_axis_mask, 292);
VLA_OFFSET(VlaActionWaypointV1, wrench_frame, 293);
VLA_OFFSET(VlaActionWaypointV1, reserved, 294);
VLA_CHECK(offsetof(VlaActionWaypointV1, reserved) + sizeof(((VlaActionWaypointV1*)0)->reserved) == sizeof(VlaActionWaypointV1), "waypoint zero trailing pad");

VLA_CHECK(VLA_ALIGN(VlaChunkHeaderV1) == 64, "chunk header align");
VLA_CHECK(sizeof(VlaChunkHeaderV1) == 128, "chunk header size");
VLA_OFFSET(VlaChunkHeaderV1, header, 0);
VLA_OFFSET(VlaChunkHeaderV1, session_epoch, 16);
VLA_OFFSET(VlaChunkHeaderV1, chunk_id, 24);
VLA_OFFSET(VlaChunkHeaderV1, t_obs_ns, 32);
VLA_OFFSET(VlaChunkHeaderV1, t_publish_ns, 40);
VLA_OFFSET(VlaChunkHeaderV1, lease_expiry_ns, 48);
VLA_OFFSET(VlaChunkHeaderV1, action_dt_ns, 56);
VLA_OFFSET(VlaChunkHeaderV1, horizon, 60);
VLA_OFFSET(VlaChunkHeaderV1, execute_horizon_s, 62);
VLA_OFFSET(VlaChunkHeaderV1, est_delay_d, 64);
VLA_OFFSET(VlaChunkHeaderV1, active_joints, 66);
VLA_OFFSET(VlaChunkHeaderV1, coord_mode, 67);
VLA_OFFSET(VlaChunkHeaderV1, authority_pct, 68);
VLA_OFFSET(VlaChunkHeaderV1, reserved_flags, 69);
VLA_OFFSET(VlaChunkHeaderV1, base_rt_tick, 72);
VLA_OFFSET(VlaChunkHeaderV1, crc32, 76);
VLA_OFFSET(VlaChunkHeaderV1, reserved, 80);
VLA_CHECK(offsetof(VlaChunkHeaderV1, reserved) + sizeof(((VlaChunkHeaderV1*)0)->reserved) == sizeof(VlaChunkHeaderV1), "header zero trailing pad");

VLA_CHECK(VLA_ALIGN(VlaChunkPacketV1) == 64, "packet align");
VLA_CHECK(sizeof(VlaChunkPacketV1) == 20608, "packet size");
VLA_OFFSET(VlaChunkPacketV1, meta, 0);
VLA_OFFSET(VlaChunkPacketV1, wp, 128);
VLA_CHECK(offsetof(VlaChunkPacketV1, wp) + sizeof(((VlaChunkPacketV1*)0)->wp) == sizeof(VlaChunkPacketV1), "packet exact size");

VLA_CHECK(VLA_ALIGN(FtWrenchFeedbackV1) == 64, "ft align");
VLA_CHECK(sizeof(FtWrenchFeedbackV1) == 128, "ft size");
VLA_OFFSET(FtWrenchFeedbackV1, header, 0);
VLA_OFFSET(FtWrenchFeedbackV1, seq, 16);
VLA_OFFSET(FtWrenchFeedbackV1, status_flags, 20);
VLA_OFFSET(FtWrenchFeedbackV1, ts_ns, 24);
VLA_OFFSET(FtWrenchFeedbackV1, wrench_sensor_n_nm, 32);
VLA_OFFSET(FtWrenchFeedbackV1, wrench_tcp_comp_n_nm, 80);
VLA_CHECK(offsetof(FtWrenchFeedbackV1, wrench_tcp_comp_n_nm) + sizeof(((FtWrenchFeedbackV1*)0)->wrench_tcp_comp_n_nm) == sizeof(FtWrenchFeedbackV1), "ft exact size");
