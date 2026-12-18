cmake_minimum_required(VERSION 3.20)
project(char_kinematics LANGUAGES CXX)

include(CTest)

set(LEGACY_KINEMATICS_DIR "" CACHE PATH "Absolute path to read-only legacy kinematics directory")
if(NOT LEGACY_KINEMATICS_DIR)
    message(FATAL_ERROR "LEGACY_KINEMATICS_DIR must be provided (read-only path to legacy AnalyticalKinematics)")
endif()

set(LEGACY_HPP "${LEGACY_KINEMATICS_DIR}/AnalyticalKinematics.hpp")
set(LEGACY_CPP "${LEGACY_KINEMATICS_DIR}/AnalyticalKinematics.cpp")
set(LEGACY_WRIST_HPP "${LEGACY_KINEMATICS_DIR}/WristSingularityHandler.hpp")
set(LEGACY_WRIST_CPP "${LEGACY_KINEMATICS_DIR}/WristSingularityHandler.cpp")
set(LEGACY_SEAM_HPP "${LEGACY_KINEMATICS_DIR}/SeamFrameBuilder.hpp")
set(LEGACY_SEAM_CPP "${LEGACY_KINEMATICS_DIR}/SeamFrameBuilder.cpp")
set(LEGACY_CAD_TYPES_HPP "${LEGACY_KINEMATICS_DIR}/../cad/CadTypes.hpp")
set(LEGACY_TORCH_HPP "${LEGACY_KINEMATICS_DIR}/../cad/TorchOrientationComputer.hpp")
set(LEGACY_TORCH_CPP "${LEGACY_KINEMATICS_DIR}/../cad/TorchOrientationComputer.cpp")
set(LEGACY_TWIST_HPP "${LEGACY_KINEMATICS_DIR}/TwistDecomposition.hpp")
set(LEGACY_TWIST_CPP "${LEGACY_KINEMATICS_DIR}/TwistDecomposition.cpp")
set(LEGACY_MATH_TYPES_HPP "${LEGACY_KINEMATICS_DIR}/MathTypes.hpp")
set(LEGACY_POS_HPP "${LEGACY_KINEMATICS_DIR}/PositionerKinematics.hpp")
set(LEGACY_POS_CPP "${LEGACY_KINEMATICS_DIR}/PositionerKinematics.cpp")
set(LEGACY_POS_IK_HPP "${LEGACY_KINEMATICS_DIR}/PositionerInverseKinematics.hpp")
set(LEGACY_POS_IK_CPP "${LEGACY_KINEMATICS_DIR}/PositionerInverseKinematics.cpp")
set(LEGACY_GRAV_HPP "${LEGACY_KINEMATICS_DIR}/GravityConstraintSolver.hpp")
set(LEGACY_GRAV_CPP "${LEGACY_KINEMATICS_DIR}/GravityConstraintSolver.cpp")
set(LEGACY_WPF_HPP "${LEGACY_KINEMATICS_DIR}/WorkpieceFrame.hpp")
set(LEGACY_WPF_CPP "${LEGACY_KINEMATICS_DIR}/WorkpieceFrame.cpp")

if(NOT EXISTS "${LEGACY_HPP}" OR NOT EXISTS "${LEGACY_CPP}" OR
   NOT EXISTS "${LEGACY_WRIST_HPP}" OR NOT EXISTS "${LEGACY_WRIST_CPP}" OR
   NOT EXISTS "${LEGACY_SEAM_HPP}" OR NOT EXISTS "${LEGACY_SEAM_CPP}" OR
   NOT EXISTS "${LEGACY_CAD_TYPES_HPP}" OR NOT EXISTS "${LEGACY_TORCH_HPP}" OR NOT EXISTS "${LEGACY_TORCH_CPP}" OR
   NOT EXISTS "${LEGACY_TWIST_HPP}" OR NOT EXISTS "${LEGACY_TWIST_CPP}" OR NOT EXISTS "${LEGACY_MATH_TYPES_HPP}" OR
   NOT EXISTS "${LEGACY_POS_HPP}" OR NOT EXISTS "${LEGACY_POS_CPP}" OR NOT EXISTS "${LEGACY_POS_IK_HPP}" OR
   NOT EXISTS "${LEGACY_POS_IK_CPP}" OR NOT EXISTS "${LEGACY_GRAV_HPP}" OR NOT EXISTS "${LEGACY_GRAV_CPP}" OR
   NOT EXISTS "${LEGACY_WPF_HPP}" OR NOT EXISTS "${LEGACY_WPF_CPP}")
    message(FATAL_ERROR "Missing legacy files in LEGACY_KINEMATICS_DIR: ${LEGACY_KINEMATICS_DIR}")
endif()

set(EXPECTED_HPP_SHA256 "99aa84219d42eebbb22744e9cff2e51a7a5368e5e4b6b440f82e7aaeed23f136")
set(EXPECTED_CPP_SHA256 "d5cbc43365bf2006c76a6dfa4fab36f1dae4310fc85105813bc7175cd08fd29c")
set(EXPECTED_WRIST_HPP_SHA256 "fad95c2083b3e5f394e54cfd918a3dc846f667c76242ab66ee41993f160ecbe8")
set(EXPECTED_WRIST_CPP_SHA256 "f70bac8e2cefa3f6fe3dc3beb8df0b9c715a1cda71613e9d6732950bf44a979d")
set(EXPECTED_SEAM_HPP_SHA256 "df6674458b546d9de826b5ed297caff1299b0723dfd6e3141d8d3755b60603a0")
set(EXPECTED_SEAM_CPP_SHA256 "ae8f6202bb8e624e54c190eb2d6a2e3872b8208fc1f01f6544913d89234fa046")
set(EXPECTED_CAD_TYPES_SHA256 "0ca73dcf99877eb8fba53432176958dcf57612187b3c7fe678ffe1170ec774ae")
set(EXPECTED_TORCH_HPP_SHA256 "c9f0c047154ca4c3e367b70c992f48dd1dec10b6eda579888a37173357f74966")
set(EXPECTED_TORCH_CPP_SHA256 "02dd015fe340cbfeaf687865405cdceeab33057833cd952fd0de39d79b935db9")
set(EXPECTED_TWIST_HPP_SHA256 "5161cc6eab233baa4b6f5ef77a0e5fdfeb7ffc483f243fc9db58bb38c8a24bcd")
set(EXPECTED_TWIST_CPP_SHA256 "1d4d320aee794a799582fedf076f67dc574d34d218c008411cbcb23e2622b2c7")
set(EXPECTED_MATH_TYPES_SHA256 "ce32b939fd5dd0de742c76db4998e4f8b962fa3a2492246112e61360c11a1221")

file(SHA256 "${LEGACY_HPP}" ACTUAL_HPP_SHA256)
file(SHA256 "${LEGACY_CPP}" ACTUAL_CPP_SHA256)
file(SHA256 "${LEGACY_WRIST_HPP}" ACTUAL_WRIST_HPP_SHA256)
file(SHA256 "${LEGACY_WRIST_CPP}" ACTUAL_WRIST_CPP_SHA256)
file(SHA256 "${LEGACY_SEAM_HPP}" ACTUAL_SEAM_HPP_SHA256)
file(SHA256 "${LEGACY_SEAM_CPP}" ACTUAL_SEAM_CPP_SHA256)
file(SHA256 "${LEGACY_CAD_TYPES_HPP}" ACTUAL_CAD_TYPES_SHA256)
file(SHA256 "${LEGACY_TORCH_HPP}" ACTUAL_TORCH_HPP_SHA256)
file(SHA256 "${LEGACY_TORCH_CPP}" ACTUAL_TORCH_CPP_SHA256)
file(SHA256 "${LEGACY_TWIST_HPP}" ACTUAL_TWIST_HPP_SHA256)
file(SHA256 "${LEGACY_TWIST_CPP}" ACTUAL_TWIST_CPP_SHA256)
file(SHA256 "${LEGACY_MATH_TYPES_HPP}" ACTUAL_MATH_TYPES_SHA256)

if(NOT ACTUAL_HPP_SHA256 STREQUAL EXPECTED_HPP_SHA256 OR NOT ACTUAL_CPP_SHA256 STREQUAL EXPECTED_CPP_SHA256 OR
   NOT ACTUAL_WRIST_HPP_SHA256 STREQUAL EXPECTED_WRIST_HPP_SHA256 OR NOT ACTUAL_WRIST_CPP_SHA256 STREQUAL EXPECTED_WRIST_CPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for legacy AnalyticalKinematics/WristSingularityHandler")
endif()
if(NOT ACTUAL_SEAM_HPP_SHA256 STREQUAL EXPECTED_SEAM_HPP_SHA256 OR NOT ACTUAL_SEAM_CPP_SHA256 STREQUAL EXPECTED_SEAM_CPP_SHA256 OR
   NOT ACTUAL_CAD_TYPES_SHA256 STREQUAL EXPECTED_CAD_TYPES_SHA256 OR NOT ACTUAL_TORCH_HPP_SHA256 STREQUAL EXPECTED_TORCH_HPP_SHA256 OR
   NOT ACTUAL_TORCH_CPP_SHA256 STREQUAL EXPECTED_TORCH_CPP_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for legacy SeamFrameBuilder/TorchOrientationComputer files")
endif()
if(NOT ACTUAL_TWIST_HPP_SHA256 STREQUAL EXPECTED_TWIST_HPP_SHA256 OR
   NOT ACTUAL_TWIST_CPP_SHA256 STREQUAL EXPECTED_TWIST_CPP_SHA256 OR
   NOT ACTUAL_MATH_TYPES_SHA256 STREQUAL EXPECTED_MATH_TYPES_SHA256)
    message(FATAL_ERROR "SHA-256 mismatch for legacy TwistDecomposition/MathTypes files")
endif()

foreach(pair
    "${LEGACY_POS_HPP}:c16cb0657d64e593525999c94a320646178593ee40a5bc1c4c96f980a6b927ab"
    "${LEGACY_POS_CPP}:4b8d87cc874e2d7977a29fc4388c883555e12d688aab36cc8f113804a283421c"
    "${LEGACY_POS_IK_HPP}:d3071d5e8af758a3dbe62209303f82e387a1108c742b570809f2f43c02669d31"
    "${LEGACY_POS_IK_CPP}:eedfdff535a7f841e2d5caa2ee6b9e3dd35f94d8afbfc6e87cdbb432fff4e5d5"
    "${LEGACY_GRAV_HPP}:45e7b9a3b3fb18649aa96d22ab2db910496d36140d10ee29114662d84d6d4f77"
    "${LEGACY_GRAV_CPP}:05497d067087cd451ea9b579f527497ed8e50aa09c364df7dc6d14359b4ecedc"
    "${LEGACY_WPF_HPP}:10d3c7b83452489082286ba63e4bc19e9f2f58f9e9f11afa4e22c7a18acd4c2b"
    "${LEGACY_WPF_CPP}:709fe64cec51c20327a8395572ea5a752781d66ebbb84aebedd1c46cc2d065bb")
    string(FIND "${pair}" ":" sep REVERSE)
    string(SUBSTRING "${pair}" 0 ${sep} lf)
    math(EXPR hstart "${sep} + 1")
    string(SUBSTRING "${pair}" ${hstart} -1 exp_sha)
    file(SHA256 "${lf}" act_sha)
    if(NOT act_sha STREQUAL exp_sha)
        message(FATAL_ERROR "SHA-256 mismatch for legacy positioner file: ${lf}")
    endif()
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${lf}")
endforeach()

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${LEGACY_HPP}" "${LEGACY_CPP}" "${LEGACY_WRIST_HPP}" "${LEGACY_WRIST_CPP}"
    "${LEGACY_SEAM_HPP}" "${LEGACY_SEAM_CPP}" "${LEGACY_CAD_TYPES_HPP}" "${LEGACY_TORCH_HPP}" "${LEGACY_TORCH_CPP}"
    "${LEGACY_TWIST_HPP}" "${LEGACY_TWIST_CPP}" "${LEGACY_MATH_TYPES_HPP}")

find_package(Eigen3 3.4 REQUIRED)

add_library(legacy_analytical_kinematics OBJECT
    "${LEGACY_CPP}" "${LEGACY_WRIST_CPP}" "${LEGACY_SEAM_CPP}" "${LEGACY_TORCH_CPP}" "${LEGACY_TWIST_CPP}"
    "${LEGACY_POS_CPP}" "${LEGACY_POS_IK_CPP}" "${LEGACY_GRAV_CPP}")
target_include_directories(legacy_analytical_kinematics PRIVATE "${LEGACY_KINEMATICS_DIR}" "${LEGACY_KINEMATICS_DIR}/..")
target_link_libraries(legacy_analytical_kinematics PRIVATE Eigen3::Eigen)
target_compile_definitions(legacy_analytical_kinematics PRIVATE _USE_MATH_DEFINES)
target_compile_features(legacy_analytical_kinematics PRIVATE cxx_std_17)
set_target_properties(legacy_analytical_kinematics PROPERTIES CXX_EXTENSIONS OFF)
if(MSVC)
    target_compile_options(legacy_analytical_kinematics PRIVATE /fp:precise /utf-8)
else()
    target_compile_options(legacy_analytical_kinematics PRIVATE -ffp-contract=off)
endif()

set(CORE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
add_executable(test_kinematics_char
    test_kinematics_char.cpp
    "${CORE_ROOT}/src/kinematics/KinematicsTypes.cpp"
    "${CORE_ROOT}/src/kinematics/ForwardKinematics.cpp"
    "${CORE_ROOT}/src/kinematics/GeometricJacobian.cpp"
    "${CORE_ROOT}/src/kinematics/AnalyticalPieperIK.cpp"
    "${CORE_ROOT}/src/kinematics/WristSingularityHandler.cpp"
    "${CORE_ROOT}/src/kinematics/WeldTorchOrientation.cpp"
    "${CORE_ROOT}/src/kinematics/TwistDecomposition.cpp"
    "${CORE_ROOT}/src/kinematics/PositionerKinematics.cpp"
    $<TARGET_OBJECTS:legacy_analytical_kinematics>
)
target_include_directories(test_kinematics_char PRIVATE
    "${CORE_ROOT}/include" "${CORE_ROOT}/src" "${LEGACY_KINEMATICS_DIR}" "${LEGACY_KINEMATICS_DIR}/..")
target_link_libraries(test_kinematics_char PRIVATE Eigen3::Eigen)
target_compile_features(test_kinematics_char PRIVATE cxx_std_17)
set_target_properties(test_kinematics_char PROPERTIES CXX_EXTENSIONS OFF)
if(MSVC)
    target_compile_options(test_kinematics_char PRIVATE /W4 /WX /fp:precise /utf-8)
else()
    target_compile_options(test_kinematics_char PRIVATE -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
endif()

add_test(NAME char_kinematics COMMAND test_kinematics_char)
