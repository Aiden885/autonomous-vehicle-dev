cmake_minimum_required(VERSION 3.20)
project(EvaluateSafetyAndStallGuard VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    EvaluateOnlineSafetyGate
    EvaluateStallGuard)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(EvaluateSafetyAndStallGuard SHARED src/mbd/EvaluateSafetyAndStallGuard.cpp)
add_library(apa::EvaluateSafetyAndStallGuard ALIAS EvaluateSafetyAndStallGuard)
target_link_libraries(EvaluateSafetyAndStallGuard PUBLIC
  apa::FuncModule
  apa::EvaluateOnlineSafetyGate
  apa::EvaluateStallGuard)
target_compile_features(EvaluateSafetyAndStallGuard PUBLIC cxx_std_20)
target_include_directories(EvaluateSafetyAndStallGuard PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(EvaluateSafetyAndStallGuard PRIVATE -Wall -Wextra -Wpedantic)
endif()
