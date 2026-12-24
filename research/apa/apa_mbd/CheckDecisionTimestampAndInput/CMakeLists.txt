cmake_minimum_required(VERSION 3.20)
project(CheckDecisionTimestampAndInput VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(CheckDecisionTimestampAndInput SHARED src/mbd/CheckDecisionTimestampAndInput.cpp)
add_library(apa::CheckDecisionTimestampAndInput ALIAS CheckDecisionTimestampAndInput)
target_link_libraries(CheckDecisionTimestampAndInput PUBLIC apa::FuncModule)
target_compile_features(CheckDecisionTimestampAndInput PUBLIC cxx_std_20)
target_include_directories(CheckDecisionTimestampAndInput PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckDecisionTimestampAndInput PRIVATE -Wall -Wextra -Wpedantic)
endif()
