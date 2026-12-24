cmake_minimum_required(VERSION 3.20)
project(CheckCandidateSweep VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(CheckCandidateSweep SHARED src/mbd/CheckCandidateSweep.cpp)
add_library(apa::CheckCandidateSweep ALIAS CheckCandidateSweep)
target_link_libraries(CheckCandidateSweep PUBLIC apa::FuncModule)
target_compile_features(CheckCandidateSweep PUBLIC cxx_std_20)
target_include_directories(CheckCandidateSweep PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckCandidateSweep PRIVATE -Wall -Wextra -Wpedantic)
endif()
