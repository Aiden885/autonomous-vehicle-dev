cmake_minimum_required(VERSION 3.20)
project(SearchParkingRoute VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../common" "${CMAKE_CURRENT_BINARY_DIR}/_deps/common")
endif()

if(NOT TARGET apa_native_candidate_admission)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../native1112/admission"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/native1112-admission")
endif()

add_library(SearchParkingRoute SHARED src/mbd/SearchParkingRoute.cpp)
add_library(apa::SearchParkingRoute ALIAS SearchParkingRoute)
target_link_libraries(SearchParkingRoute PUBLIC apa::FuncModule PRIVATE apa_native_candidate_admission)
target_compile_features(SearchParkingRoute PUBLIC cxx_std_20)
target_include_directories(SearchParkingRoute PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/mbd>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(SearchParkingRoute PRIVATE -Wall -Wextra -Wpedantic)
endif()
