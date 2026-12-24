cmake_minimum_required(VERSION 3.20)
project(CompareCandidateQuality VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(CompareCandidateQuality SHARED src/mbd/CompareCandidateQuality.cpp)
add_library(apa::CompareCandidateQuality ALIAS CompareCandidateQuality)
target_link_libraries(CompareCandidateQuality PUBLIC apa::FuncModule)
target_compile_features(CompareCandidateQuality PUBLIC cxx_std_20)
target_include_directories(CompareCandidateQuality PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CompareCandidateQuality PRIVATE -Wall -Wextra -Wpedantic)
endif()
