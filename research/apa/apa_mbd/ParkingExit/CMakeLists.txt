cmake_minimum_required(VERSION 3.20)
project(ParkingExit VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

if(NOT TARGET apa_native_candidate_admission)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../native1112/admission"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/native1112-admission")
endif()

add_library(ParkingExit SHARED src/mbd/ParkingExit.cpp)
add_library(apa::ParkingExit ALIAS ParkingExit)
target_link_libraries(ParkingExit PUBLIC apa::FuncModule PRIVATE apa_native_candidate_admission)
target_compile_features(ParkingExit PUBLIC cxx_std_20)
target_include_directories(ParkingExit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ParkingExit PRIVATE -Wall -Wextra -Wpedantic)
endif()
