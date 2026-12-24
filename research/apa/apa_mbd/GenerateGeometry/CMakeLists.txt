cmake_minimum_required(VERSION 3.20)
project(GenerateGeometry VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
if(NOT TARGET apa::VerticalTailIn)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../VerticalTailIn" "${CMAKE_CURRENT_BINARY_DIR}/_deps/VerticalTailIn")
endif()
if(NOT TARGET apa::ParallelParking)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ParallelParking" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ParallelParking")
endif()
if(NOT TARGET apa::DiagonalParking)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../DiagonalParking" "${CMAKE_CURRENT_BINARY_DIR}/_deps/DiagonalParking")
endif()
if(NOT TARGET apa::VerticalHeadIn)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../VerticalHeadIn" "${CMAKE_CURRENT_BINARY_DIR}/_deps/VerticalHeadIn")
endif()
if(NOT TARGET apa::DiscretizeParkingPath)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../DiscretizeParkingPath" "${CMAKE_CURRENT_BINARY_DIR}/_deps/DiscretizeParkingPath")
endif()

add_library(GenerateGeometry SHARED src/mbd/GenerateGeometry.cpp)
add_library(apa::GenerateGeometry ALIAS GenerateGeometry)
target_link_libraries(GenerateGeometry PUBLIC
  apa::FuncModule
  apa::VerticalTailIn
  apa::ParallelParking
  apa::DiagonalParking
  apa::VerticalHeadIn
  apa::DiscretizeParkingPath)
target_compile_features(GenerateGeometry PUBLIC cxx_std_20)
target_include_directories(GenerateGeometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(GenerateGeometry PRIVATE -Wall -Wextra -Wpedantic)
endif()
