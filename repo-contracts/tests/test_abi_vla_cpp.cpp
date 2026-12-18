#include "vla_layout_checks.h"
#include <iostream>
#include <limits>
#include <type_traits>

static_assert(std::is_standard_layout_v<VlaActionWaypointV1> && std::is_trivially_copyable_v<VlaActionWaypointV1>);
static_assert(std::is_standard_layout_v<VlaChunkHeaderV1> && std::is_trivially_copyable_v<VlaChunkHeaderV1>);
static_assert(std::is_standard_layout_v<VlaChunkPacketV1> && std::is_trivially_copyable_v<VlaChunkPacketV1>);
static_assert(std::is_standard_layout_v<FtWrenchFeedbackV1> && std::is_trivially_copyable_v<FtWrenchFeedbackV1>);
static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<float>::is_iec559);

int main() {
    std::cout << "C++17 VLA ABI PASS: wp=320 hdr=128 pkt=20608 ft=128 align=64\n";
    return 0;
}
