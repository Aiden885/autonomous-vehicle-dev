cmake_minimum_required(VERSION 3.20)
project(ValidateDecisionInput VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS CheckDecisionTimestampAndInput ConfirmStandstill ValidateCandidatePlan CheckGoalPoseReached)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}" "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(ValidateDecisionInput SHARED src/mbd/ValidateDecisionInput.cpp)
add_library(apa::ValidateDecisionInput ALIAS ValidateDecisionInput)
target_link_libraries(ValidateDecisionInput PUBLIC
  apa::FuncModule
  apa::CheckDecisionTimestampAndInput
  apa::ConfirmStandstill
  apa::ValidateCandidatePlan
  apa::CheckGoalPoseReached)
target_compile_features(ValidateDecisionInput PUBLIC cxx_std_20)
target_include_directories(ValidateDecisionInput PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ValidateDecisionInput PRIVATE -Wall -Wextra -Wpedantic)
endif()
