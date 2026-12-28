cmake_minimum_required(VERSION 3.20)
project(ProposeLongitudinalAndSteer VERSION 2.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()
foreach(child IN ITEMS
    ComputeLongitudinalCommand
    ComputeLateralSteering)
  if(NOT TARGET apa::${child})
    add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../${child}"
                     "${CMAKE_CURRENT_BINARY_DIR}/_deps/${child}")
  endif()
endforeach()

add_library(ProposeLongitudinalAndSteer SHARED src/mbd/ProposeLongitudinalAndSteer.cpp)
add_library(apa::ProposeLongitudinalAndSteer ALIAS ProposeLongitudinalAndSteer)
target_link_libraries(ProposeLongitudinalAndSteer PUBLIC
  apa::FuncModule
  apa::ComputeLongitudinalCommand
  apa::ComputeLateralSteering)
target_compile_features(ProposeLongitudinalAndSteer PUBLIC cxx_std_20)
target_include_directories(ProposeLongitudinalAndSteer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ProposeLongitudinalAndSteer PRIVATE -Wall -Wextra -Wpedantic)
endif()
