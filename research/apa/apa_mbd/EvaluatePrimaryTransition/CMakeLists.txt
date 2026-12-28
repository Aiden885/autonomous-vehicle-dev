cmake_minimum_required(VERSION 3.20)
project(EvaluatePrimaryTransition VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    EvaluateStandbyAndPlan
    EvaluateFollowingAndStall)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(EvaluatePrimaryTransition SHARED src/mbd/EvaluatePrimaryTransition.cpp)
add_library(apa::EvaluatePrimaryTransition ALIAS EvaluatePrimaryTransition)
target_link_libraries(EvaluatePrimaryTransition PUBLIC
  apa::FuncModule
  apa::EvaluateStandbyAndPlan
  apa::EvaluateFollowingAndStall)
target_compile_features(EvaluatePrimaryTransition PUBLIC cxx_std_20)
target_include_directories(EvaluatePrimaryTransition PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(EvaluatePrimaryTransition PRIVATE -Wall -Wextra -Wpedantic)
endif()
