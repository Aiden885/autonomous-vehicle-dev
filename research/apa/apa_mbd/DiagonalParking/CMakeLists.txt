cmake_minimum_required(VERSION 3.20)
project(DiagonalParking VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

if(NOT TARGET apa_native_candidate_admission)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../native1112/admission"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/native1112-admission")
endif()

add_library(DiagonalParking SHARED src/mbd/DiagonalParking.cpp)
add_library(apa::DiagonalParking ALIAS DiagonalParking)
target_link_libraries(DiagonalParking PUBLIC apa::FuncModule PRIVATE apa_native_candidate_admission)
target_compile_features(DiagonalParking PUBLIC cxx_std_20)
target_include_directories(DiagonalParking PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(DiagonalParking PRIVATE -Wall -Wextra -Wpedantic)
endif()
