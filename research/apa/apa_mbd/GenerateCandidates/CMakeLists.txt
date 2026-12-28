cmake_minimum_required(VERSION 3.20)
project(GenerateCandidates VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::GenerateGeometry)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../GenerateGeometry" "${CMAKE_CURRENT_BINARY_DIR}/_deps/GenerateGeometry")
endif()
if(NOT TARGET apa::SearchParkingRoute)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SearchParkingRoute" "${CMAKE_CURRENT_BINARY_DIR}/_deps/SearchParkingRoute")
endif()
if(NOT TARGET apa::ParkingExit)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ParkingExit" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ParkingExit")
endif()
if(NOT TARGET apa::SelectGeometrySlotKind)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectGeometrySlotKind"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectGeometrySlotKind")
endif()
if(NOT TARGET apa::SelectCandidateResult)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../SelectCandidateResult"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/SelectCandidateResult")
endif()

add_library(GenerateCandidates SHARED src/mbd/GenerateCandidates.cpp)
add_library(apa::GenerateCandidates ALIAS GenerateCandidates)
target_link_libraries(GenerateCandidates PUBLIC
  apa::FuncModule
  apa::GenerateGeometry
  apa::SearchParkingRoute
  apa::ParkingExit
  apa::SelectGeometrySlotKind
  apa::SelectCandidateResult)
target_compile_features(GenerateCandidates PUBLIC cxx_std_20)
target_include_directories(GenerateCandidates PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(GenerateCandidates PRIVATE -Wall -Wextra -Wpedantic)
endif()
