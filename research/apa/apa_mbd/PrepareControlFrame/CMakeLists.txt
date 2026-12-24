cmake_minimum_required(VERSION 3.20)
project(PrepareControlFrame VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::ValidateNativeTelemetry)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ValidateNativeTelemetry"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/ValidateNativeTelemetry")
endif()
if(NOT TARGET apa::ComputeRoadGravityProjection)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ComputeRoadGravityProjection"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/ComputeRoadGravityProjection")
endif()

add_library(PrepareControlFrame SHARED src/mbd/PrepareControlFrame.cpp)
add_library(apa::PrepareControlFrame ALIAS PrepareControlFrame)
target_link_libraries(PrepareControlFrame PUBLIC
  apa::FuncModule
  apa::ValidateNativeTelemetry
  apa::ComputeRoadGravityProjection)
target_compile_features(PrepareControlFrame PUBLIC cxx_std_20)
target_include_directories(PrepareControlFrame PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(PrepareControlFrame PRIVATE -Wall -Wextra -Wpedantic)
endif()
