cmake_minimum_required(VERSION 3.20)
project(PublishOutput VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

add_library(PublishOutput SHARED src/mbd/PublishOutput.cpp)
add_library(apa::PublishOutput ALIAS PublishOutput)
target_link_libraries(PublishOutput PUBLIC apa::FuncModule)
target_compile_features(PublishOutput PUBLIC cxx_std_20)
target_include_directories(PublishOutput PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(PublishOutput PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
endif()
if(NOT DEFINED BUILD_TESTING OR BUILD_TESTING)
  add_executable(test_apa_publish_progress tests/committedProgress.cpp)
  target_link_libraries(test_apa_publish_progress PRIVATE apa::PublishOutput)
  add_test(NAME apa_publish_progress COMMAND test_apa_publish_progress)
endif()
