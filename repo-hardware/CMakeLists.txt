cmake_minimum_required(VERSION 3.20)
project(robot_hardware_sim VERSION 0.1.1 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOTHARDWARE_USE_INSTALLED_CONTRACTS
    "Use installed robotcontracts package via find_package instead of sibling add_subdirectory" OFF)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
 # Apply to the simulator executable and every test executable in this directory.
 add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

include(CTest)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

if(ROBOTHARDWARE_USE_INSTALLED_CONTRACTS)
 find_package(robotcontracts 0.1.1 CONFIG REQUIRED)
 set(ROBOTHARDWARE_CONTRACTS_TARGET robotcontracts::robotcontracts)
else()
 set(ROBOT_CONTRACTS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../repo-contracts" CACHE PATH "Contract v0.1.1")
 add_subdirectory(${ROBOT_CONTRACTS_ROOT} ${CMAKE_CURRENT_BINARY_DIR}/contracts)
 set(ROBOTHARDWARE_CONTRACTS_TARGET robotcontracts)
endif()

add_library(robot_hardware_sim STATIC
 src/SimulatedDrive.cpp
 src/VlaRingBuffer.cpp
 src/ContactWallBench.cpp)
add_library(robot_hardware::robot_hardware_sim ALIAS robot_hardware_sim)
add_library(robot_hardware::sim ALIAS robot_hardware_sim)
target_compile_features(robot_hardware_sim PUBLIC cxx_std_17)
target_include_directories(robot_hardware_sim PUBLIC
 $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
 $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(robot_hardware_sim PUBLIC ${ROBOTHARDWARE_CONTRACTS_TARGET})
if(MSVC)
 target_compile_options(robot_hardware_sim PRIVATE /W4 /WX /utf-8)
else()
 target_compile_options(robot_hardware_sim PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
 find_package(yaml-cpp REQUIRED)
 if(NOT TARGET yaml-cpp::yaml-cpp)
  add_library(yaml-cpp::yaml-cpp ALIAS yaml-cpp)
 endif()
 add_executable(hardware_sim simulation/hardware_sim.cpp)
 target_link_libraries(hardware_sim PRIVATE robot_hardware_sim yaml-cpp::yaml-cpp rt)
endif()

install(TARGETS robot_hardware_sim
 EXPORT robot_hardware_sim_targets
 ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
 LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
 RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
 DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
 FILES_MATCHING PATTERN "*.hpp")

set(ROBOTHARDWARE_INSTALL_CMAKEDIR "${CMAKE_INSTALL_LIBDIR}/cmake/robot_hardware_sim")
configure_package_config_file(
 "${CMAKE_CURRENT_SOURCE_DIR}/cmake/robot_hardware_sim-config.cmake.in"
 "${CMAKE_CURRENT_BINARY_DIR}/robot_hardware_simConfig.cmake"
 INSTALL_DESTINATION "${ROBOTHARDWARE_INSTALL_CMAKEDIR}")
write_basic_package_version_file(
 "${CMAKE_CURRENT_BINARY_DIR}/robot_hardware_simConfigVersion.cmake"
 VERSION ${PROJECT_VERSION}
 COMPATIBILITY SameMinorVersion)
install(EXPORT robot_hardware_sim_targets
 FILE robot_hardware_sim-targets.cmake
 NAMESPACE robot_hardware::
 DESTINATION "${ROBOTHARDWARE_INSTALL_CMAKEDIR}")
install(FILES
 "${CMAKE_CURRENT_BINARY_DIR}/robot_hardware_simConfig.cmake"
 "${CMAKE_CURRENT_BINARY_DIR}/robot_hardware_simConfigVersion.cmake"
 DESTINATION "${ROBOTHARDWARE_INSTALL_CMAKEDIR}")

if(BUILD_TESTING)
 find_package(GTest CONFIG REQUIRED)
 add_executable(test_simulator tests/test_simulator.cpp)
 target_link_libraries(test_simulator PRIVATE robot_hardware_sim GTest::gtest_main)
 add_test(NAME test_simulator COMMAND test_simulator)
 find_package(Threads REQUIRED)
 add_executable(test_mailbox tests/test_mailbox.cpp)
 target_link_libraries(test_mailbox PRIVATE ${ROBOTHARDWARE_CONTRACTS_TARGET} GTest::gtest_main Threads::Threads)
 add_test(NAME test_mailbox COMMAND test_mailbox)
 add_executable(test_vla_ring_buffer tests/test_vla_ring_buffer.cpp)
 target_link_libraries(test_vla_ring_buffer PRIVATE robot_hardware_sim GTest::gtest_main Threads::Threads)
 add_test(NAME test_vla_ring_buffer COMMAND test_vla_ring_buffer)
 add_executable(test_contact_wall_bench tests/test_contact_wall_bench.cpp)
 target_link_libraries(test_contact_wall_bench PRIVATE robot_hardware_sim GTest::gtest_main)
 add_test(NAME test_contact_wall_bench COMMAND test_contact_wall_bench)
 if(MSVC)
  target_compile_options(test_simulator PRIVATE /W4 /WX /utf-8)
  target_compile_options(test_mailbox PRIVATE /W4 /WX /utf-8)
  target_compile_options(test_vla_ring_buffer PRIVATE /W4 /WX /utf-8)
  target_compile_options(test_contact_wall_bench PRIVATE /W4 /WX /utf-8)
 endif()
endif()
