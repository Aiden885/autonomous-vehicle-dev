cmake_minimum_required(VERSION 3.20)
project(SelectCandidateResult VERSION 2.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

add_library(SelectCandidateResult SHARED src/mbd/SelectCandidateResult.cpp)
add_library(apa::SelectCandidateResult ALIAS SelectCandidateResult)
target_link_libraries(SelectCandidateResult PUBLIC apa::FuncModule)
target_compile_features(SelectCandidateResult PUBLIC cxx_std_20)
target_include_directories(SelectCandidateResult PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(SelectCandidateResult PRIVATE -Wall -Wextra -Wpedantic)
endif()
