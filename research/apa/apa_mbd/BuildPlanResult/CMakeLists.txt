cmake_minimum_required(VERSION 3.20)
project(BuildPlanResult VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

add_library(BuildPlanResult SHARED src/mbd/BuildPlanResult.cpp)
add_library(apa::BuildPlanResult ALIAS BuildPlanResult)
target_link_libraries(BuildPlanResult PUBLIC apa::FuncModule)
target_compile_features(BuildPlanResult PUBLIC cxx_std_20)
target_include_directories(BuildPlanResult PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(BuildPlanResult PRIVATE -Wall -Wextra -Wpedantic)
endif()
