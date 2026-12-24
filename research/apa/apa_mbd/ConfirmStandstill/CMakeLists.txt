cmake_minimum_required(VERSION 3.20)
project(ConfirmStandstill VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(ConfirmStandstill SHARED src/mbd/ConfirmStandstill.cpp)
add_library(apa::ConfirmStandstill ALIAS ConfirmStandstill)
target_link_libraries(ConfirmStandstill PUBLIC apa::FuncModule)
target_compile_features(ConfirmStandstill PUBLIC cxx_std_20)
target_include_directories(ConfirmStandstill PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ConfirmStandstill PRIVATE -Wall -Wextra -Wpedantic)
endif()
