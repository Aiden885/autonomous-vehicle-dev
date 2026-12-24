cmake_minimum_required(VERSION 3.20)
project(ApaDecision VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS ValidateDecisionInput AdvanceDecisionState BuildDecisionOutput)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}" "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(ApaDecision SHARED src/mbd/ApaDecision.cpp)
add_library(apa::ApaDecision ALIAS ApaDecision)
target_link_libraries(ApaDecision PUBLIC
  apa::FuncModule
  apa::ValidateDecisionInput
  apa::AdvanceDecisionState
  apa::BuildDecisionOutput)
target_compile_features(ApaDecision PUBLIC cxx_std_20)
target_include_directories(ApaDecision PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaDecision PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PROJECT_IS_TOP_LEVEL AND (NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS))
  include(CTest)
endif()
if((NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS) AND (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
  add_executable(test_apa_decision_projection tests/lifecycleProjection.cpp)
  target_link_libraries(test_apa_decision_projection PRIVATE apa::ApaDecision)
  add_test(NAME apa_decision_projection COMMAND test_apa_decision_projection)
endif()
