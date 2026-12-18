cmake_minimum_required(VERSION 3.20)
project(robotcontracts VERSION 0.1.1 LANGUAGES C CXX)
include(CTest)
include(CMakePackageConfigHelpers)
add_library(robotcontracts INTERFACE)
add_library(robotcontracts::abi ALIAS robotcontracts)
target_include_directories(robotcontracts INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
if(BUILD_TESTING)
  add_executable(test_abi_c tests/test_abi_c.c)
  set_target_properties(test_abi_c PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES C_EXTENSIONS NO)
  add_executable(test_abi_cpp tests/test_abi_cpp.cpp)
  target_compile_features(test_abi_cpp PRIVATE cxx_std_17)
  add_executable(test_abi_vla_c tests/test_abi_vla_c.c)
  set_target_properties(test_abi_vla_c PROPERTIES C_STANDARD 11 C_STANDARD_REQUIRED YES C_EXTENSIONS NO)
  add_executable(test_abi_vla_cpp tests/test_abi_vla_cpp.cpp)
  target_compile_features(test_abi_vla_cpp PRIVATE cxx_std_17)
  add_executable(test_cell_kernel_projection_cpp tests/test_cell_kernel_projection_cpp.cpp)
  target_compile_features(test_cell_kernel_projection_cpp PRIVATE cxx_std_17)
  foreach(t test_abi_c test_abi_cpp test_abi_vla_c test_abi_vla_cpp test_cell_kernel_projection_cpp)
    target_link_libraries(${t} PRIVATE robotcontracts)
    if(MSVC)
      target_compile_options(${t} PRIVATE /W4 /WX)
    else()
      target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -Werror)
    endif()
    add_test(NAME ${t} COMMAND ${t})
  endforeach()
  if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
    find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
    add_test(NAME test_teaching_schemas
      COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_teaching_schemas.py")
    set_tests_properties(test_teaching_schemas PROPERTIES
      TIMEOUT 60
      ENVIRONMENT "GRC_TEACHING_SCHEMAS_DIR=${CMAKE_CURRENT_SOURCE_DIR}/schemas;PYTHONDONTWRITEBYTECODE=1")
    add_test(NAME test_cell_package_v1
      COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cell_package_v1.py")
    set_tests_properties(test_cell_package_v1 PROPERTIES
      TIMEOUT 60
      ENVIRONMENT "GRC_CELL_SCHEMAS_DIR=${CMAKE_CURRENT_SOURCE_DIR}/schemas/cell_package/v1;PYTHONDONTWRITEBYTECODE=1;PYTEST_DISABLE_PLUGIN_AUTOLOAD=1")
  endif()
endif()
configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/robotcontracts-config.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/robotcontractsConfig.cmake"
  INSTALL_DESTINATION lib/cmake/robotcontracts
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/robotcontractsConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMinorVersion
  ARCH_INDEPENDENT
)
install(TARGETS robotcontracts EXPORT robotcontracts_targets)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY schemas/ DESTINATION share/robotcontracts/schemas
  FILES_MATCHING PATTERN "*.schema.json" PATTERN "semantic_rules.json")
install(EXPORT robotcontracts_targets NAMESPACE robotcontracts:: DESTINATION lib/cmake/robotcontracts)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/robotcontractsConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/robotcontractsConfigVersion.cmake"
  DESTINATION lib/cmake/robotcontracts
)
