cmake_minimum_required(VERSION 3.20)
project(CheckRecoveryEligibility VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::RecoverySupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/recovery"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_recovery_support")
endif()

add_library(CheckRecoveryEligibility SHARED src/mbd/CheckRecoveryEligibility.cpp)
add_library(apa::CheckRecoveryEligibility ALIAS CheckRecoveryEligibility)
target_link_libraries(CheckRecoveryEligibility PUBLIC apa::FuncModule apa::RecoverySupport)
target_compile_features(CheckRecoveryEligibility PUBLIC cxx_std_20)
target_include_directories(CheckRecoveryEligibility PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(CheckRecoveryEligibility PRIVATE -Wall -Wextra -Wpedantic)
endif()
