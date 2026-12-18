cmake_minimum_required(VERSION 3.20)
project(robotcore_perception VERSION 0.1.0
    DESCRIPTION "Isolated Non-RT Perception & World Snapshot Service (M-WORLD / M-PER)"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROBOTPERCEPTION_BUILD_TESTS "Build perception-ai unit and integration tests" ON)

find_package(Eigen3 CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(cppzmq CONFIG REQUIRED)

file(GLOB_RECURSE ROBOTPERCEPTION_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

add_library(robotcore_perception STATIC ${ROBOTPERCEPTION_SOURCES})
add_library(robotperception::perception ALIAS robotcore_perception)
target_compile_features(robotcore_perception PUBLIC cxx_std_17)
target_include_directories(robotcore_perception PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

if(MSVC)
    target_compile_options(robotcore_perception PRIVATE /W4 /WX /utf-8)
else()
    target_compile_options(robotcore_perception PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

target_link_libraries(robotcore_perception PUBLIC
    Eigen3::Eigen nlohmann_json::nlohmann_json cppzmq)

add_executable(robotperception_daemon apps/robotperception_daemon_main.cpp)
target_link_libraries(robotperception_daemon PRIVATE robotcore_perception)
if(MSVC)
    target_compile_options(robotperception_daemon PRIVATE /W4 /WX /utf-8)
else()
    target_compile_options(robotperception_daemon PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(ROBOTPERCEPTION_BUILD_TESTS)
    include(CTest)
    enable_testing()
    find_package(GTest CONFIG REQUIRED)
    file(GLOB ROBOTPERCEPTION_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp")
    foreach(test_src ${ROBOTPERCEPTION_TEST_SOURCES})
        get_filename_component(test_name ${test_src} NAME_WE)
        add_executable(${test_name} ${test_src})
        add_dependencies(${test_name} robotperception_daemon)
        target_link_libraries(${test_name} PRIVATE robotcore_perception GTest::gtest_main GTest::gtest)
        if(MSVC)
            target_compile_options(${test_name} PRIVATE /W4 /WX /utf-8)
        else()
            target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
        endif()
        target_compile_definitions(${test_name} PRIVATE
            ROBOTPERCEPTION_TEST_SCRATCH_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_scratch"
            ROBOTPERCEPTION_DAEMON_EXE="$<TARGET_FILE:robotperception_daemon>")
        add_test(NAME ${test_name} COMMAND ${test_name})
        set_tests_properties(${test_name} PROPERTIES TIMEOUT 60)
    endforeach()
endif()
