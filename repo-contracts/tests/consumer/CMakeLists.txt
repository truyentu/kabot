cmake_minimum_required(VERSION 3.20)
project(robotcontracts_consumer LANGUAGES C CXX)

include(CTest)

set(ROBOTCONTRACTS_FIND_VERSION "0.1" CACHE STRING "Requested robotcontracts package version")
find_package(robotcontracts ${ROBOTCONTRACTS_FIND_VERSION} CONFIG REQUIRED)

add_executable(consumer_c main.c)
set_target_properties(consumer_c PROPERTIES
  C_STANDARD 11
  C_STANDARD_REQUIRED YES
  C_EXTENSIONS NO
)
target_link_libraries(consumer_c PRIVATE robotcontracts::abi)

add_executable(consumer_cpp main.cpp)
set_target_properties(consumer_cpp PROPERTIES
  CXX_EXTENSIONS NO
)
target_compile_features(consumer_cpp PRIVATE cxx_std_17)
target_link_libraries(consumer_cpp PRIVATE robotcontracts::robotcontracts)

foreach(t consumer_c consumer_cpp)
  if(MSVC)
    target_compile_options(${t} PRIVATE /W4 /WX)
  else()
    target_compile_options(${t} PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME ${t} COMMAND ${t})
endforeach()
