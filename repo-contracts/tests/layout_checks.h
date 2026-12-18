#include <stddef.h>
#include "robotcontracts/abi_rt_v1.h"
#ifdef __cplusplus
#define CHECK static_assert
#define ALIGN alignof
#else
#define CHECK _Static_assert
#define ALIGN _Alignof
#endif
#define OFFSET(T,F,N) CHECK(offsetof(T,F)==N, #T "." #F)
CHECK(sizeof(float)==4 && sizeof(double)==8, "IEEE word sizes");
CHECK(sizeof(RtHeaderV1)==16, "header size");
OFFSET(RtHeaderV1,magic,0); OFFSET(RtHeaderV1,abi_version,4);
OFFSET(RtHeaderV1,struct_size,8); OFFSET(RtHeaderV1,reserved,12);
CHECK(ALIGN(RtCommandV1)==64, "command alignment");
CHECK(sizeof(RtCommandV1)==256, "command size");
OFFSET(RtCommandV1,header,0); OFFSET(RtCommandV1,seq,16);
OFFSET(RtCommandV1,opcode,20); OFFSET(RtCommandV1,ts_ns,24);
OFFSET(RtCommandV1,override_pct,32); OFFSET(RtCommandV1,seam_offset_enabled,36);
OFFSET(RtCommandV1,reserved_flags,37); OFFSET(RtCommandV1,q,40);
OFFSET(RtCommandV1,qd,128); OFFSET(RtCommandV1,seam_offset,216);
OFFSET(RtCommandV1,reserved,240);
CHECK(ALIGN(RtSafetyStateV1)==64, "safety alignment");
CHECK(sizeof(RtSafetyStateV1)==64, "safety size");
OFFSET(RtSafetyStateV1,verdict,0); OFFSET(RtSafetyStateV1,reserved_byte,1);
OFFSET(RtSafetyStateV1,violation_code,2); OFFSET(RtSafetyStateV1,reserved,4);
CHECK(ALIGN(RtFeedbackV1)==64, "feedback alignment");
CHECK(sizeof(RtFeedbackV1)==320, "feedback size");
OFFSET(RtFeedbackV1,header,0); OFFSET(RtFeedbackV1,seq,16);
OFFSET(RtFeedbackV1,status_flags,20); OFFSET(RtFeedbackV1,ts_ns,24);
OFFSET(RtFeedbackV1,cycle_jitter_ns,32); OFFSET(RtFeedbackV1,last_cmd_seq,36);
OFFSET(RtFeedbackV1,q,40); OFFSET(RtFeedbackV1,qd,128);
OFFSET(RtFeedbackV1,reserved,216); OFFSET(RtFeedbackV1,safety,256);
CHECK(sizeof(RtCommandV1)<2048, "command budget");
CHECK(sizeof(RtSafetyStateV1)<2048, "safety budget");
CHECK(sizeof(RtFeedbackV1)<2048, "feedback budget");
