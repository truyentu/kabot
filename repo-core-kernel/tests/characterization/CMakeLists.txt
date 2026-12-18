cmake_minimum_required(VERSION 3.20)
project(char_double_s_scalar LANGUAGES CXX)

include(CTest)

set(LEGACY_TRAJECTORY_DIR "" CACHE PATH "Absolute path to read-only legacy trajectory directory")
if(NOT LEGACY_TRAJECTORY_DIR)
    message(FATAL_ERROR "LEGACY_TRAJECTORY_DIR must be provided (read-only path to legacy DoubleSCurveProfile)")
endif()

set(LEGACY_HPP "${LEGACY_TRAJECTORY_DIR}/DoubleSCurveProfile.hpp")
set(LEGACY_CPP "${LEGACY_TRAJECTORY_DIR}/DoubleSCurveProfile.cpp")
set(LEGACY_LA_HPP "${LEGACY_TRAJECTORY_DIR}/LookAheadOptimizer.hpp")
set(LEGACY_LA_CPP "${LEGACY_TRAJECTORY_DIR}/LookAheadOptimizer.cpp")

if(NOT EXISTS "${LEGACY_HPP}" OR NOT EXISTS "${LEGACY_CPP}" OR
   NOT EXISTS "${LEGACY_LA_HPP}" OR NOT EXISTS "${LEGACY_LA_CPP}")
    message(FATAL_ERROR "Missing legacy files in LEGACY_TRAJECTORY_DIR: ${LEGACY_TRAJECTORY_DIR}")
endif()

set(EXPECTED_HPP_SHA256 "26be061b7ffe0c95d07194e82c82f3026f0ba15ad270eb5249c547b5d1d04487")
set(EXPECTED_CPP_SHA256 "0cf80ac2167806deb45d259b6ba56650006ef320801e755527b81e67c465572f")
set(EXPECTED_LA_HPP_SHA256 "95fd0e0c6d9b76c5fca741c68539d95e70a137f6e38f7cd2d97b96ff1ae8108d")
set(EXPECTED_LA_CPP_SHA256 "7ef5ad90a9e0b5049b02d0dd64bc940fc95892af99a5d6b93c863eb12b03066d")

file(SHA256 "${LEGACY_HPP}" ACTUAL_HPP_SHA256)
file(SHA256 "${LEGACY_CPP}" ACTUAL_CPP_SHA256)
file(SHA256 "${LEGACY_LA_HPP}" ACTUAL_LA_HPP_SHA256)
file(SHA256 "${LEGACY_LA_CPP}" ACTUAL_LA_CPP_SHA256)

if(NOT ACTUAL_HPP_SHA256 STREQUAL EXPECTED_HPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for DoubleSCurveProfile.hpp: got ${ACTUAL_HPP_SHA256}, expected ${EXPECTED_HPP_SHA256}")
endif()
if(NOT ACTUAL_CPP_SHA256 STREQUAL EXPECTED_CPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for DoubleSCurveProfile.cpp: got ${ACTUAL_CPP_SHA256}, expected ${EXPECTED_CPP_SHA256}")
endif()
if(NOT ACTUAL_LA_HPP_SHA256 STREQUAL EXPECTED_LA_HPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for LookAheadOptimizer.hpp: got ${ACTUAL_LA_HPP_SHA256}")
endif()
if(NOT ACTUAL_LA_CPP_SHA256 STREQUAL EXPECTED_LA_CPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for LookAheadOptimizer.cpp: got ${ACTUAL_LA_CPP_SHA256}")
endif()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${LEGACY_HPP}" "${LEGACY_CPP}" "${LEGACY_LA_HPP}" "${LEGACY_LA_CPP}")

add_library(legacy_trajectory OBJECT "${LEGACY_CPP}" "${LEGACY_LA_CPP}")
target_include_directories(legacy_trajectory PRIVATE "${LEGACY_TRAJECTORY_DIR}")
target_compile_features(legacy_trajectory PRIVATE cxx_std_17)
set_target_properties(legacy_trajectory PROPERTIES CXX_EXTENSIONS OFF)
if(MSVC)
    target_compile_options(legacy_trajectory PRIVATE /fp:precise /utf-8)
else()
    target_compile_options(legacy_trajectory PRIVATE -ffp-contract=off)
endif()

set(CORE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_executable(test_double_s_scalar
    test_double_s_scalar.cpp
    "${CORE_ROOT}/src/trajectory/DoubleSScalar.cpp"
    "${CORE_ROOT}/src/trajectory/VelocityLookAhead.cpp"
    $<TARGET_OBJECTS:legacy_trajectory>
)
target_include_directories(test_double_s_scalar PRIVATE
    "${CORE_ROOT}/include"
    "${CORE_ROOT}/src"
    "${LEGACY_TRAJECTORY_DIR}"
)
target_compile_features(test_double_s_scalar PRIVATE cxx_std_17)
set_target_properties(test_double_s_scalar PROPERTIES CXX_EXTENSIONS OFF)

if(MSVC)
    target_compile_options(test_double_s_scalar PRIVATE /W4 /WX /fp:precise /utf-8)
else()
    target_compile_options(test_double_s_scalar PRIVATE -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
endif()

add_test(NAME char_double_s_scalar COMMAND test_double_s_scalar)
