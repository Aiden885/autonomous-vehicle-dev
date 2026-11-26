cmake_minimum_required(VERSION 3.20)
project(ApaSystem VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()
if(NOT TARGET apa::ValidateInput)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ValidateInput" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ValidateInput")
endif()
if(NOT TARGET apa::ApaDecision)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaDecision" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaDecision")
endif()
if(NOT TARGET apa::ApaPlanning)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaPlanning" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaPlanning")
endif()
if(NOT TARGET apa::ApaControl)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaControl" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaControl")
endif()
if(NOT TARGET apa::PublishOutput)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../PublishOutput" "${CMAKE_CURRENT_BINARY_DIR}/_deps/PublishOutput")
endif()
if(NOT TARGET apa::SystemSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/system"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/apa_system_support")
endif()

add_library(ApaSystem SHARED src/mbd/ApaSystem.cpp)
add_library(apa::ApaSystem ALIAS ApaSystem)
target_link_libraries(ApaSystem PUBLIC
  apa::FuncModule
  apa::ValidateInput
  apa::ApaDecision
  apa::ApaPlanning
  apa::ApaControl
  apa::PublishOutput
  PRIVATE apa::SystemSupport)
target_compile_features(ApaSystem PUBLIC cxx_std_20)
target_include_directories(ApaSystem PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
if(NOT CMAKE_LIBRARY_OUTPUT_DIRECTORY)
  set_target_properties(ApaSystem PROPERTIES LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaSystem PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_dependencies(ApaSystem apa_mbd_planning_worker)
