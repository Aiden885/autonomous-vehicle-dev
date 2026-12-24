cmake_minimum_required(VERSION 3.20)
project(TransformSlotToLocalFrame VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(TransformSlotToLocalFrame SHARED src/mbd/TransformSlotToLocalFrame.cpp)
add_library(apa::TransformSlotToLocalFrame ALIAS TransformSlotToLocalFrame)
target_link_libraries(TransformSlotToLocalFrame PUBLIC apa::FuncModule)
target_compile_features(TransformSlotToLocalFrame PUBLIC cxx_std_20)
target_include_directories(TransformSlotToLocalFrame PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(TransformSlotToLocalFrame PRIVATE -Wall -Wextra -Wpedantic)
endif()
