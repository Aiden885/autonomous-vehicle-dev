cmake_minimum_required(VERSION 3.20)
project(EvaluateCandidates VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::CheckPathStructure)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../CheckPathStructure" "${CMAKE_CURRENT_BINARY_DIR}/_deps/CheckPathStructure")
endif()
if(NOT TARGET apa::CheckCandidateSweep)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../CheckCandidateSweep" "${CMAKE_CURRENT_BINARY_DIR}/_deps/CheckCandidateSweep")
endif()
if(NOT TARGET apa::SelectPrerequisiteError)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectPrerequisiteError" "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectPrerequisiteError")
endif()
if(NOT TARGET apa::CompareCandidateQuality)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../CompareCandidateQuality" "${CMAKE_CURRENT_BINARY_DIR}/_deps/CompareCandidateQuality")
endif()

add_library(EvaluateCandidates SHARED src/mbd/EvaluateCandidates.cpp)
add_library(apa::EvaluateCandidates ALIAS EvaluateCandidates)
target_link_libraries(EvaluateCandidates PUBLIC
  apa::FuncModule
  apa::CheckPathStructure
  apa::CheckCandidateSweep
  apa::SelectPrerequisiteError
  apa::CompareCandidateQuality)
target_compile_features(EvaluateCandidates PUBLIC cxx_std_20)
target_include_directories(EvaluateCandidates PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(EvaluateCandidates PRIVATE -Wall -Wextra -Wpedantic)
endif()
