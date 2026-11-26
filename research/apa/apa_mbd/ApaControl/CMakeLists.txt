cmake_minimum_required(VERSION 3.20)
project(ApaControl VERSION 1.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()
if(NOT TARGET apa::ControlSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/control"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_control_support")
endif()

add_library(ApaControl SHARED src/mbd/ApaControl.cpp)
add_library(apa::ApaControl ALIAS ApaControl)
target_link_libraries(ApaControl PUBLIC apa::FuncModule apa::ControlSupport)
target_compile_features(ApaControl PUBLIC cxx_std_20)
target_include_directories(ApaControl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaControl PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
endif()
if(NOT DEFINED BUILD_TESTING OR BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()
