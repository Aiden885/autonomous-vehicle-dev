cmake_minimum_required(VERSION 3.20)
project(ValidateInput VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

add_library(ValidateInput SHARED src/mbd/ValidateInput.cpp)
add_library(apa::ValidateInput ALIAS ValidateInput)
target_link_libraries(ValidateInput PUBLIC apa::FuncModule)
target_compile_features(ValidateInput PUBLIC cxx_std_20)
target_include_directories(ValidateInput PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ValidateInput PRIVATE -Wall -Wextra -Wpedantic)
endif()
