cmake_minimum_required(VERSION 3.20)
project(ApaPlanning VERSION 1.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::PreparePlanningScene)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../PreparePlanningScene" "${CMAKE_CURRENT_BINARY_DIR}/_deps/PreparePlanningScene")
endif()
if(NOT TARGET apa::ResolvePlanningRequest)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ResolvePlanningRequest" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ResolvePlanningRequest")
endif()
if(NOT TARGET apa::EvaluateCandidates)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../EvaluateCandidates" "${CMAKE_CURRENT_BINARY_DIR}/_deps/EvaluateCandidates")
endif()
if(NOT TARGET apa::ClearanceRecoveryPlan)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ClearanceRecoveryPlan" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ClearanceRecoveryPlan")
endif()
if(NOT TARGET apa::BuildPlanResult)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../BuildPlanResult" "${CMAKE_CURRENT_BINARY_DIR}/_deps/BuildPlanResult")
endif()

if(NOT TARGET apa::GenerateCandidates)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../GenerateCandidates"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/GenerateCandidates")
endif()
if(NOT TARGET apa::SelectUpstreamError)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectUpstreamError"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectUpstreamError")
endif()
if(NOT TARGET apa::SelectPlanOutput)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectPlanOutput"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectPlanOutput")
endif()

add_library(ApaPlanning SHARED src/mbd/ApaPlanning.cpp)
add_library(apa::ApaPlanning ALIAS ApaPlanning)
target_link_libraries(ApaPlanning PUBLIC
  apa::FuncModule
  apa::PreparePlanningScene
  apa::ResolvePlanningRequest
  apa::EvaluateCandidates
  apa::ClearanceRecoveryPlan
  apa::BuildPlanResult
  apa::GenerateCandidates
  apa::SelectUpstreamError
  apa::SelectPlanOutput)
target_compile_features(ApaPlanning PUBLIC cxx_std_20)
target_include_directories(ApaPlanning PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaPlanning PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR AND
    (NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS) AND (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
  option(APA_USE_FIXED_1112_DISCRETIZATION "Use fixed 1112 path discretization overrides" ON)
  enable_testing()
  add_executable(test_apa_native_planning tests/nativePlanning.cpp)
  target_link_libraries(test_apa_native_planning PRIVATE apa::ApaPlanning)
  target_compile_definitions(test_apa_native_planning PRIVATE
    APA_USE_FIXED_1112_DISCRETIZATION=$<BOOL:${APA_USE_FIXED_1112_DISCRETIZATION}>)
  add_test(NAME apa_native_planning COMMAND test_apa_native_planning)
endif()
