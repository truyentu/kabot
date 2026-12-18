cmake_minimum_required(VERSION 3.20)

project(robotcore_kernel
    VERSION 0.13.0
    DESCRIPTION "Robot core kernel — kinematics, trajectory, safety, RT"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Options
option(ROBOTKERNEL_BUILD_TESTS "Build tests" ON)
option(ROBOTKERNEL_BUILD_BENCHMARK "Build benchmarks" OFF)
option(ROBOTKERNEL_ENABLE_COVERAGE "Enable coverage" OFF)
option(ROBOTKERNEL_STRICT_RT "Enable RT-strict warnings (no malloc, no exceptions in hot path)" OFF)
option(ROBOTKERNEL_USE_INSTALLED_CONTRACTS "Use installed robotcontracts package via find_package instead of sibling add_subdirectory" OFF)

# Warnings
if(MSVC)
    add_compile_options(/W4 /WX)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

# Coverage
if(ROBOTKERNEL_ENABLE_COVERAGE)
    if(NOT MSVC)
        add_compile_options(--coverage -O0 -g)
        add_link_options(--coverage)
    endif()
endif()

# ============================================================================
# Dependencies
# ============================================================================

find_package(Eigen3 3.4 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
if(NOT TARGET yaml-cpp::yaml-cpp)
    add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
endif()

include(CTest)
if(ROBOTKERNEL_USE_INSTALLED_CONTRACTS)
    find_package(robotcontracts 0.1.1 CONFIG REQUIRED)
    set(ROBOTKERNEL_CONTRACTS_TARGET robotcontracts::robotcontracts)
else()
    set(ROBOT_CONTRACTS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../repo-contracts" CACHE PATH "Pinned robotcontracts v0.1.1 source")
    if(NOT EXISTS "${ROBOT_CONTRACTS_ROOT}/include/robotcontracts/abi_vla_v1.h")
        message(FATAL_ERROR "ROBOT_CONTRACTS_ROOT (${ROBOT_CONTRACTS_ROOT}) must provide robotcontracts >= 0.1.1 with include/robotcontracts/abi_vla_v1.h")
    endif()
    add_subdirectory(${ROBOT_CONTRACTS_ROOT} ${CMAKE_CURRENT_BINARY_DIR}/contracts)
    set(ROBOTKERNEL_CONTRACTS_TARGET robotcontracts)
endif()
set(ROBOT_HARDWARE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../repo-hardware" CACHE PATH "Pinned repo-hardware source for tests/benchmarks")

# KDL (numerical IK fallback) — optional in M1
find_package(orocos_kdl QUIET)
if(orocos_kdl_FOUND)
    set(ROBOTKERNEL_HAS_OROCOS_KDL ON)
else()
    set(ROBOTKERNEL_HAS_OROCOS_KDL OFF)
    message(WARNING "orocos_kdl not found — numerical IK will be disabled")
endif()

# FlatBuffers batch loading is Non-RT M2 scope (ADR-006).

# ============================================================================
# Core kernel library
# ============================================================================

# GLOB source files (auto-include new .cpp without editing this file)
# Lesson from old project: 2,657-line CMakeLists with manual targets
file(GLOB_RECURSE ROBOTKERNEL_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
)

# Exclude test/benchmark sources if accidentally under src/
list(FILTER ROBOTKERNEL_SOURCES EXCLUDE REGEX ".*_test\\.cpp$")
list(FILTER ROBOTKERNEL_SOURCES EXCLUDE REGEX ".*_bench\\.cpp$")

set(RUCKIG_MIT_VENDOR_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/brake.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_first_step1.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_first_step2.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_second_step1.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_second_step2.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_third_step1.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/position_third_step2.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/velocity_second_step1.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/velocity_second_step2.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/velocity_third_step1.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/src/ruckig/velocity_third_step2.cpp
)
add_library(ruckig_mit_vendor OBJECT ${RUCKIG_MIT_VENDOR_SOURCES})
set_target_properties(ruckig_mit_vendor PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
target_compile_features(ruckig_mit_vendor PRIVATE cxx_std_17)
target_include_directories(ruckig_mit_vendor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/include)
target_compile_definitions(ruckig_mit_vendor PRIVATE _USE_MATH_DEFINES)
if(MSVC)
    target_compile_options(ruckig_mit_vendor PRIVATE /wd4100)
else()
    target_compile_options(ruckig_mit_vendor PRIVATE -Wno-unused-parameter)
    if(ROBOTKERNEL_STRICT_RT)
        target_compile_options(ruckig_mit_vendor PRIVATE -fno-exceptions -fno-rtti)
    endif()
endif()

add_library(robotcore_kernel STATIC ${ROBOTKERNEL_SOURCES} $<TARGET_OBJECTS:ruckig_mit_vendor>)
add_library(robotcore::kernel ALIAS robotcore_kernel)
set_target_properties(robotcore_kernel PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
if(ROBOTKERNEL_STRICT_RT AND NOT MSVC)
    target_compile_options(robotcore_kernel PRIVATE -fno-exceptions -fno-rtti)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

target_compile_features(robotcore_kernel PUBLIC cxx_std_17)

target_include_directories(robotcore_kernel
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party/ruckig/include
)

target_link_libraries(robotcore_kernel
    PUBLIC
        Eigen3::Eigen
        ${ROBOTKERNEL_CONTRACTS_TARGET}
    PRIVATE
        spdlog::spdlog
        yaml-cpp::yaml-cpp
)

if(orocos_kdl_FOUND)
    target_link_libraries(robotcore_kernel PRIVATE orocos-kdl)
    target_compile_definitions(robotcore_kernel PRIVATE ROBOTKERNEL_HAVE_KDL=1)
endif()


# ============================================================================
# Install (for binary delivery — ADR-003)
# ============================================================================

install(TARGETS robotcore_kernel
    EXPORT robotcore_kernel_targets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# Public headers — this is the API surface for external consumers
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    FILES_MATCHING PATTERN "*.hpp"
)

set(ROBOTKERNEL_INSTALL_CMAKEDIR "${CMAKE_INSTALL_LIBDIR}/cmake/robotcore_kernel")

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/robotcore_kernel-config.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/robotcore_kernelConfig.cmake"
    INSTALL_DESTINATION "${ROBOTKERNEL_INSTALL_CMAKEDIR}"
)

write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/robotcore_kernelConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion
)

install(EXPORT robotcore_kernel_targets
    FILE robotcore_kernel-targets.cmake
    NAMESPACE robotcore::
    DESTINATION "${ROBOTKERNEL_INSTALL_CMAKEDIR}"
)

install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/robotcore_kernelConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/robotcore_kernelConfigVersion.cmake"
    DESTINATION "${ROBOTKERNEL_INSTALL_CMAKEDIR}"
)

# ============================================================================
# Tests (auto-discovery — new test file = automatic, no manual target)
# ============================================================================

if(ROBOTKERNEL_BUILD_TESTS)
    enable_testing()

    find_package(GTest CONFIG QUIET)
    if(NOT GTest_FOUND)
        message(FATAL_ERROR "GTest is required when ROBOTKERNEL_BUILD_TESTS=ON")
    endif()

    # AUTO-DISCOVER test files: add *.cpp under tests/ → each becomes a test target
    file(GLOB TEST_SOURCES CONFIGURE_DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp
    )

    foreach(test_src ${TEST_SOURCES})
        get_filename_component(test_name ${test_src} NAME_WE)

        add_executable(${test_name} ${test_src})
        if(test_name STREQUAL "test_simulated_loop")
            target_sources(${test_name} PRIVATE ${ROBOT_HARDWARE_ROOT}/src/SimulatedDrive.cpp)
            target_include_directories(${test_name} PRIVATE ${ROBOT_HARDWARE_ROOT}/include)
        endif()
        if(test_name STREQUAL "test_safety_fdcc_admittance_and_rollback" OR
           test_name STREQUAL "test_safety_cbf_qp11")
            if(NOT EXISTS "${ROBOT_HARDWARE_ROOT}/include/simulator/ContactWallBench.hpp" OR
               NOT EXISTS "${ROBOT_HARDWARE_ROOT}/src/ContactWallBench.cpp")
                message(FATAL_ERROR "ROBOT_HARDWARE_ROOT (${ROBOT_HARDWARE_ROOT}) must provide robot_hardware_sim >= 0.1.1 with ContactWallBench.{hpp,cpp}")
            endif()
            target_sources(${test_name} PRIVATE
                ${ROBOT_HARDWARE_ROOT}/src/ContactWallBench.cpp
                ${ROBOT_HARDWARE_ROOT}/src/SimulatedDrive.cpp)
            target_include_directories(${test_name} PRIVATE ${ROBOT_HARDWARE_ROOT}/include)
        endif()
        target_link_libraries(${test_name}
            PRIVATE
                robotcore_kernel
                GTest::gtest_main
                GTest::gtest
        )
        target_include_directories(${test_name}
            PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include
        )
        if(MSVC)
            target_compile_options(${test_name} PRIVATE /utf-8)
        endif()
        if(test_name STREQUAL "test_robot_package_loader" OR
           test_name STREQUAL "test_forward_kinematics")
            target_compile_definitions(${test_name} PRIVATE
                ROBOT_PACKAGE_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures")
        endif()

        add_test(NAME ${test_name} COMMAND ${test_name})

        # Safety tests get special treatment (stricter timeout)
        if(test_name MATCHES "safety")
            set_tests_properties(${test_name} PROPERTIES TIMEOUT 60)
        endif()
    endforeach()

    message(STATUS "Found ${TEST_SOURCES} test files")
endif()

# ============================================================================
# Benchmarks (optional)
# ============================================================================

if(ROBOTKERNEL_BUILD_BENCHMARK)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_executable(rt_benchmark tools/rt_benchmark.cpp)
        target_include_directories(rt_benchmark PRIVATE ${ROBOT_HARDWARE_ROOT}/simulation ${ROBOT_HARDWARE_ROOT}/include)
        target_link_libraries(rt_benchmark PRIVATE robotcore_kernel yaml-cpp::yaml-cpp rt)
    endif()
    file(GLOB BENCH_SOURCES CONFIGURE_DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/bench/test_*_bench.cpp
    )
    foreach(bench_src ${BENCH_SOURCES})
        get_filename_component(bench_name ${bench_src} NAME_WE)
        add_executable(${bench_name} ${bench_src})
        target_link_libraries(${bench_name} PRIVATE robotcore_kernel)
    endforeach()
endif()
