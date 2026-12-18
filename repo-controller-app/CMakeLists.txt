cmake_minimum_required(VERSION 3.20)
project(robotcore_controller VERSION 0.1.0
    DESCRIPTION "Non-RT robot controller orchestration, IPC, and Data Plane"
    LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOTCONTROLLER_BUILD_TESTS "Build controller-app unit and integration tests" ON)

find_package(robotcontracts 0.1.1 CONFIG REQUIRED)
find_package(robotcore_kernel 0.13 CONFIG REQUIRED)
find_package(robot_hardware_sim 0.1.1 CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(cppzmq CONFIG REQUIRED)

file(GLOB_RECURSE ROBOTCONTROLLER_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

add_library(robotcore_controller STATIC ${ROBOTCONTROLLER_SOURCES})
add_library(robotcontroller::controller ALIAS robotcore_controller)
target_compile_features(robotcore_controller PUBLIC cxx_std_17)
target_include_directories(robotcore_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

if(MSVC)
    target_compile_options(robotcore_controller PRIVATE /W4 /WX /utf-8)
else()
    target_compile_options(robotcore_controller PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

target_link_libraries(robotcore_controller PUBLIC
    robotcontracts::robotcontracts robotcore::robotcore_kernel
    robot_hardware::robot_hardware_sim nlohmann_json::nlohmann_json cppzmq)
if(WIN32)
    target_link_libraries(robotcore_controller PRIVATE advapi32)
endif()

add_executable(robotcontroller_daemon apps/robotcontroller_daemon_main.cpp)
target_link_libraries(robotcontroller_daemon PRIVATE robotcore_controller)
if(MSVC)
    target_compile_options(robotcontroller_daemon PRIVATE /W4 /WX /utf-8)
else()
    target_compile_options(robotcontroller_daemon PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(ROBOTCONTROLLER_BUILD_TESTS)
    include(CTest)
    enable_testing()
    find_package(GTest CONFIG REQUIRED)
    file(GLOB ROBOTCONTROLLER_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp")
    foreach(test_src ${ROBOTCONTROLLER_TEST_SOURCES})
        get_filename_component(test_name ${test_src} NAME_WE)
        add_executable(${test_name} ${test_src})
        target_link_libraries(${test_name} PRIVATE robotcore_controller GTest::gtest_main GTest::gtest)
        if(MSVC)
            target_compile_options(${test_name} PRIVATE /W4 /WX /utf-8)
        else()
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
        endif()
        target_compile_definitions(${test_name} PRIVATE
            ROBOTCONTROLLER_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures"
            ROBOTCONTROLLER_TEST_SCRATCH_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_scratch"
            ROBOTCONTROLLER_DAEMON_EXE="$<TARGET_FILE:robotcontroller_daemon>")
        add_test(NAME ${test_name} COMMAND ${test_name})
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 60)
    endforeach()
endif()
