/* Public C11/C++17 POD ABI for SERVO_STREAM_VLA (ADR-011), package 0.1.1, ABI 1.
 * Little-endian IEEE-754. Reserved fields MUST be zero. No transport atomics here.
 * Active joints [0..active_joints-1]: REVOLUTE=rad, PRISMATIC=SI m (ADR-009, 3..11).
 * Inactive tail [active_joints..RT_MAX_JOINTS-1] and wp[horizon..63] MUST be zero.
 */
#ifndef ROBOTCONTRACTS_ABI_VLA_V1_H
#define ROBOTCONTRACTS_ABI_VLA_V1_H
#include <stdint.h>
#include "robotcontracts/abi_rt_v1.h"
#if defined(__cplusplus)
#define VLA_ALIGN64 alignas(64)
#else
#define VLA_ALIGN64 _Alignas(64)
#endif
#define VLA_MAGIC_V1                UINT32_C(0x31414C56) /* "VLA1" */
#define FT_MAGIC_V1                 UINT32_C(0x31465452) /* "RTF1" */
#define VLA_ABI_VERSION_V1          UINT32_C(1)
#define VLA_MAX_HORIZON             64
#define VLA_RING_SLOTS              4
#define VLA_WP_HAS_VEL              UINT32_C(1)
#define VLA_WP_HAS_ACC              UINT32_C(2)
#define VLA_WP_HAS_WRENCH           UINT32_C(4)
#define VLA_WP_COMPLIANCE_EN        UINT32_C(8)
#define VLA_WP_FLAGS_MASK           UINT32_C(15)
#define VLA_FRAME_TCP               UINT8_C(0)
#define VLA_FRAME_BASE              UINT8_C(1)
#define VLA_FRAME_WORKPIECE         UINT8_C(2)
#define VLA_FORCE_MASK_VALID        UINT8_C(63)
#define VLA_COORD_JOINT_POS         UINT8_C(0)
#define VLA_COORD_JOINT_POS_VEL     UINT8_C(1)
#define VLA_COORD_HYBRID_COMPLIANCE UINT8_C(2)
#define FT_STATUS_VALID             UINT32_C(1)
#define FT_STATUS_SATURATED         UINT32_C(2)
#define FT_STATUS_OVERLOAD          UINT32_C(4)
#define FT_STATUS_TARE_ACTIVE       UINT32_C(8)
#define FT_STATUS_FAULT             UINT32_C(16)
#define FT_STATUS_MASK              UINT32_C(31)

typedef struct VlaActionWaypointV1 {
    VLA_ALIGN64 double q[RT_MAX_JOINTS];
    double   qd[RT_MAX_JOINTS];
    double   qdd[RT_MAX_JOINTS];
    float    wrench_d_n_nm[6];
    uint32_t flags;
    uint8_t  force_axis_mask;
    uint8_t  wrench_frame;
    uint8_t  reserved[26];
} VlaActionWaypointV1;

typedef struct VlaChunkHeaderV1 {
    VLA_ALIGN64 RtHeaderV1 header;
    uint64_t session_epoch;
    uint64_t chunk_id;
    uint64_t t_obs_ns;
    uint64_t t_publish_ns;
    uint64_t lease_expiry_ns;
    uint32_t action_dt_ns;
    uint16_t horizon;
    uint16_t execute_horizon_s;
    uint16_t est_delay_d;
    uint8_t  active_joints;
    uint8_t  coord_mode;
    uint8_t  authority_pct;
    uint8_t  reserved_flags[3];
    uint32_t base_rt_tick;
    uint32_t crc32;
    uint8_t  reserved[48];
} VlaChunkHeaderV1;

typedef struct VlaChunkPacketV1 {
    VLA_ALIGN64 VlaChunkHeaderV1 meta;
    VlaActionWaypointV1 wp[VLA_MAX_HORIZON];
} VlaChunkPacketV1;

typedef struct FtWrenchFeedbackV1 {
    VLA_ALIGN64 RtHeaderV1 header;
    uint32_t seq;
    uint32_t status_flags;
    uint64_t ts_ns;
    double   wrench_sensor_n_nm[6];
    double   wrench_tcp_comp_n_nm[6];
} FtWrenchFeedbackV1;
#undef VLA_ALIGN64
#endif
