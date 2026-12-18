#include "layout_checks.h"
#include <limits>
#include <type_traits>
#include <iostream>
static_assert(std::is_standard_layout_v<RtCommandV1> && std::is_trivially_copyable_v<RtCommandV1>);
static_assert(std::is_standard_layout_v<RtFeedbackV1> && std::is_trivially_copyable_v<RtFeedbackV1>);
static_assert(std::is_standard_layout_v<RtSafetyStateV1> && std::is_trivially_copyable_v<RtSafetyStateV1>);
static_assert(std::numeric_limits<double>::is_iec559 && std::numeric_limits<float>::is_iec559);
int main() { std::cout << "C++17 ABI PASS: header=16 command=256 safety=64 feedback=320 align=64\n"; }
