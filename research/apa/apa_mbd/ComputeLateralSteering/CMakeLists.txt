cmake_minimum_required(VERSION 3.20)
project(ComputeLateralSteering VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ControlSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/control"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_control_support")
endif()

add_library(ComputeLateralSteering SHARED src/mbd/ComputeLateralSteering.cpp)
add_library(apa::ComputeLateralSteering ALIAS ComputeLateralSteering)
target_link_libraries(ComputeLateralSteering PUBLIC apa::FuncModule PRIVATE apa::ControlSupport)
target_compile_features(ComputeLateralSteering PUBLIC cxx_std_20)
target_include_directories(ComputeLateralSteering PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ComputeLateralSteering PRIVATE -Wall -Wextra -Wpedantic)
endif()
