cmake_minimum_required(VERSION 3.20)
project(EvaluateRecoveryHandshake VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    CheckRecoveryBudget
    ExecuteRecoveryHandshake)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(EvaluateRecoveryHandshake SHARED src/mbd/EvaluateRecoveryHandshake.cpp)
add_library(apa::EvaluateRecoveryHandshake ALIAS EvaluateRecoveryHandshake)
target_link_libraries(EvaluateRecoveryHandshake PUBLIC
  apa::FuncModule
  apa::CheckRecoveryBudget
  apa::ExecuteRecoveryHandshake)
target_compile_features(EvaluateRecoveryHandshake PUBLIC cxx_std_20)
target_include_directories(EvaluateRecoveryHandshake PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(EvaluateRecoveryHandshake PRIVATE -Wall -Wextra -Wpedantic)
endif()
