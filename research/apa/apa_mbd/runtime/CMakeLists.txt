cmake_minimum_required(VERSION 3.20)
project(ApaRuntime VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::ApaSystem)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaSystem" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaSystem")
endif()
if(NOT TARGET apa::SystemSupport)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib/src/system" "${CMAKE_CURRENT_BINARY_DIR}/_deps/system")
endif()

add_library(ApaRuntime SHARED
  src/ApaInputValidator.cpp
  src/ApaOutputPublisher.cpp
  src/ApaRuntimeHost.cpp)
install(TARGETS ApaRuntime LIBRARY DESTINATION lib)
add_library(apa::ApaRuntime ALIAS ApaRuntime)
target_include_directories(ApaRuntime PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa/runtime>)
target_link_libraries(ApaRuntime PUBLIC
  apa::ApaSystem
  apa::SystemSupport
  apa::RecoverySupport
  apa::EvaluateCandidates
  PRIVATE apa_native_candidate_admission)
target_compile_features(ApaRuntime PUBLIC cxx_std_20)
set_target_properties(ApaRuntime PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaRuntime PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
endif()
if((NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS) AND (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
  add_executable(test_apa_publish_progress tests/committedProgress.cpp)
  target_link_libraries(test_apa_publish_progress PRIVATE apa::ApaRuntime)
  add_test(NAME apa_publish_progress COMMAND test_apa_publish_progress)
endif()
