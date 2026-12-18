/* Public C11/C++17 POD ABI, package 0.1.0, ABI 1. Little-endian IEEE-754.
 * One setpoint/cycle. Reserved fields MUST be zero. No transport atomics here.
 * ts_ns: CLOCK_MONOTONIC nanoseconds. q: rad, qd: rad/s, 11 configured axes.
 * seam_offset: base-frame dx/dy/dz in mm, rx/ry/rz in rad (reserved in M1).
 * E-stop/fault bits are hardware feedback, never command authority.
 */
#ifndef ROBOTCONTRACTS_ABI_RT_V1_H
#define ROBOTCONTRACTS_ABI_RT_V1_H
#include <stdint.h>
#if defined(__cplusplus)
#define RC_ALIGN64 alignas(64)
#else
#define RC_ALIGN64 _Alignas(64)
#endif
#define RT_MAGIC_V1 UINT32_C(0x31545252)
#define RT_ABI_VERSION_V1 UINT32_C(1)
#define RT_MAX_JOINTS 11
#define RT_OP_NONE UINT32_C(0)
#define RT_OP_HOLD UINT32_C(1)
#define RT_OP_SETPOINT UINT32_C(2)
#define RT_STATUS_IDLE UINT32_C(1)
#define RT_STATUS_RUNNING UINT32_C(2)
#define RT_STATUS_FAULT UINT32_C(4)
#define RT_STATUS_SAFETY_HOLD UINT32_C(8)
#define RT_STATUS_STALE_COMMAND UINT32_C(16)
#define RT_STATUS_ESTOP UINT32_C(32)
#define RT_STATUS_MASK UINT32_C(63)
#define RT_VERDICT_ACCEPT UINT8_C(0)
#define RT_VERDICT_CLAMP UINT8_C(1)
#define RT_VERDICT_REJECT UINT8_C(2)
#define RT_VERDICT_UNKNOWN UINT8_C(3)
#define RT_V_NONE UINT16_C(0)
#define RT_V_POSITION UINT16_C(1)
#define RT_V_VELOCITY UINT16_C(2)
#define RT_V_ACCELERATION UINT16_C(3)
#define RT_V_CARTESIAN UINT16_C(4)
#define RT_V_SINGULARITY UINT16_C(5)
#define RT_V_STALE_FEEDBACK UINT16_C(6)
#define RT_V_SERVO_FAULT UINT16_C(7)
#define RT_V_ESTOP UINT16_C(8)
#define RT_V_PROCESS UINT16_C(9)
#define RT_V_COLLISION UINT16_C(10)
#define RT_V_INVALID_INPUT UINT16_C(11)
#define RT_V_INVALID_CONFIG UINT16_C(12)
#define RT_V_STALE_COMMAND UINT16_C(13)
#define RT_V_INVALID_ABI UINT16_C(14)

typedef struct RtHeaderV1 {
    uint32_t magic;
    uint32_t abi_version;
    uint32_t struct_size;
    uint32_t reserved;
} RtHeaderV1;

typedef struct RtCommandV1 {
    RC_ALIGN64 RtHeaderV1 header;
    uint32_t seq;
    uint32_t opcode;
    uint64_t ts_ns;
    float override_pct;
    uint8_t seam_offset_enabled;
    uint8_t reserved_flags[3];
    double q[RT_MAX_JOINTS];
    double qd[RT_MAX_JOINTS];
    float seam_offset[6];
    uint8_t reserved[16];
} RtCommandV1;

typedef struct RtSafetyStateV1 {
    RC_ALIGN64 uint8_t verdict;
    uint8_t reserved_byte;
    uint16_t violation_code;
    uint8_t reserved[60];
} RtSafetyStateV1;

typedef struct RtFeedbackV1 {
    RC_ALIGN64 RtHeaderV1 header;
    uint32_t seq;
    uint32_t status_flags;
    uint64_t ts_ns;
    uint32_t cycle_jitter_ns;
    uint32_t last_cmd_seq;
    double q[RT_MAX_JOINTS];
    double qd[RT_MAX_JOINTS];
    uint8_t reserved[40];
    RtSafetyStateV1 safety;
} RtFeedbackV1;
#undef RC_ALIGN64
#endif
