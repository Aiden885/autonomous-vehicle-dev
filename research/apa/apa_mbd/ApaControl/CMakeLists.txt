cmake_minimum_required(VERSION 3.20)
project(ApaControl VERSION 1.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS PrepareControlFrame ExecuteSafeTracking ArbitrateControlOutput)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}" "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(ApaControl SHARED src/mbd/ApaControl.cpp)
add_library(apa::ApaControl ALIAS ApaControl)
target_link_libraries(ApaControl PUBLIC
  apa::FuncModule
  apa::PrepareControlFrame
  apa::ExecuteSafeTracking
  apa::ArbitrateControlOutput)
target_compile_features(ApaControl PUBLIC cxx_std_20)
target_include_directories(ApaControl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaControl PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PROJECT_IS_TOP_LEVEL AND (NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS))
  include(CTest)
endif()
if((NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS) AND (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
  enable_testing()
  add_subdirectory(tests)
endif()
