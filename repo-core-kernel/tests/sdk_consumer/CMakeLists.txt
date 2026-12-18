cmake_minimum_required(VERSION 3.20)
project(robotcore_sdk_consumer VERSION 0.13.0 LANGUAGES CXX)

include(CTest)

set(ROBOTCORE_FIND_VERSION "0.13.0" CACHE STRING "Requested robotcore_kernel package version")
find_package(robotcore_kernel ${ROBOTCORE_FIND_VERSION} CONFIG REQUIRED)

if(NOT TARGET robotcore::kernel)
    message(FATAL_ERROR "Compatibility target robotcore::kernel was not exported")
endif()
if(NOT TARGET robotcore::robotcore_kernel)
    message(FATAL_ERROR "Canonical target robotcore::robotcore_kernel was not exported")
endif()

set(SDK_VALID_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/robot_package_valid.yaml")
set(SDK_INVALID_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/robot_package_invalid.yaml")
set(SDK_LEGACY_NO_JERK_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/robot_package_legacy_no_jerk.yaml")
set(SDK_8AXIS_FIXTURE "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/robot_package_8axis_valid.yaml")

function(configure_consumer_target target_name link_target)
    add_executable(${target_name} main.cpp)
    target_link_libraries(${target_name} PRIVATE ${link_target})
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /WX /utf-8)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
endfunction()

configure_consumer_target(sdk_consumer robotcore::kernel)
configure_consumer_target(sdk_consumer_canonical robotcore::robotcore_kernel)
configure_consumer_target(sdk_consumer_config_only robotcore::kernel)
target_compile_definitions(sdk_consumer_config_only PRIVATE SDK_CONSUMER_SAFETY_CONFIG_ONLY=1)
configure_consumer_target(sdk_consumer_rt_cycle_only robotcore::kernel)
target_compile_definitions(sdk_consumer_rt_cycle_only PRIVATE SDK_CONSUMER_RT_CYCLE_ONLY=1)

add_test(NAME sdk_consumer_compat
    COMMAND sdk_consumer "${SDK_VALID_FIXTURE}" "${SDK_INVALID_FIXTURE}" "${SDK_LEGACY_NO_JERK_FIXTURE}" "${SDK_8AXIS_FIXTURE}"
)
add_test(NAME sdk_consumer_canonical
    COMMAND sdk_consumer_canonical "${SDK_VALID_FIXTURE}" "${SDK_INVALID_FIXTURE}" "${SDK_LEGACY_NO_JERK_FIXTURE}" "${SDK_8AXIS_FIXTURE}"
)
add_test(NAME sdk_consumer_config_only
    COMMAND sdk_consumer_config_only "${SDK_VALID_FIXTURE}" "${SDK_INVALID_FIXTURE}" "${SDK_LEGACY_NO_JERK_FIXTURE}" "${SDK_8AXIS_FIXTURE}"
)
add_test(NAME sdk_consumer_rt_cycle_only
    COMMAND sdk_consumer_rt_cycle_only
)
