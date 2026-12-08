cmake_minimum_required(VERSION 3.20)
project(PrepareControlFrame VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

add_library(PrepareControlFrame SHARED src/mbd/PrepareControlFrame.cpp)
add_library(apa::PrepareControlFrame ALIAS PrepareControlFrame)
target_link_libraries(PrepareControlFrame PUBLIC apa::FuncModule)
target_compile_features(PrepareControlFrame PUBLIC cxx_std_20)
target_include_directories(PrepareControlFrame PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(PrepareControlFrame PRIVATE -Wall -Wextra -Wpedantic)
endif()
