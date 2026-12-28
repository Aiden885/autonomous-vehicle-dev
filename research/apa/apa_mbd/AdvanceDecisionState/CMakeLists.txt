cmake_minimum_required(VERSION 3.20)
project(AdvanceDecisionState VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    CheckDecisionReplayAndClock
    EvaluatePrimaryTransition
    EvaluateRecoveryHandshake
    CommitDecisionSnapshot)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(AdvanceDecisionState SHARED src/mbd/AdvanceDecisionState.cpp)
add_library(apa::AdvanceDecisionState ALIAS AdvanceDecisionState)
target_link_libraries(AdvanceDecisionState PUBLIC
  apa::FuncModule
  apa::CheckDecisionReplayAndClock
  apa::EvaluatePrimaryTransition
  apa::EvaluateRecoveryHandshake
  apa::CommitDecisionSnapshot)
target_compile_features(AdvanceDecisionState PUBLIC cxx_std_20)
target_include_directories(AdvanceDecisionState PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(AdvanceDecisionState PRIVATE -Wall -Wextra -Wpedantic)
endif()
