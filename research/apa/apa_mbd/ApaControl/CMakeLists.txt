cmake_minimum_required(VERSION 3.20)
project(ApaControl VERSION 1.0.0 LANGUAGES C CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

set(apa1112_control_vendor "${CMAKE_CURRENT_SOURCE_DIR}/../native1112/vendor/apa/apa")
set(apa1112_control_alg "${apa1112_control_vendor}/module_lib/apa_algorithm/apa")
include("${apa1112_control_vendor}/cmake/ApaVehicleProfile.cmake")
apa_generate_vehicle_profile(apa1112_control_profile)

set(apa1112_control_sources
  apaMocoSteerCtrl.c
  apaMocoLongiCtrlV2.c
  apaMocoActuator.c
  apaMocoParkingControl.c
  apaMocoCtrlChartV2.c
  apaMocoLatCtrlV2.c
  apaMocoPathPointTransferV2.c
  apaMocoPathGeometry.c)
list(TRANSFORM apa1112_control_sources PREPEND "${apa1112_control_alg}/")
add_library(apa_mbd_native1112_control STATIC src/nativeSteering.c ${apa1112_control_sources})
target_include_directories(apa_mbd_native1112_control SYSTEM PUBLIC
  "${apa1112_control_alg}" "${apa1112_control_profile}")
target_compile_features(apa_mbd_native1112_control PRIVATE c_std_99)
set_target_properties(apa_mbd_native1112_control PROPERTIES
  C_VISIBILITY_PRESET hidden POSITION_INDEPENDENT_CODE ON)
if(UNIX)
  target_link_libraries(apa_mbd_native1112_control PRIVATE m)
endif()
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(apa_mbd_native1112_control PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_library(ApaControl SHARED src/ApaControl.cpp src/NativeLongitudinal.cpp)
add_library(apa::ApaControl ALIAS ApaControl)
target_link_libraries(ApaControl PUBLIC apa::FuncModule PRIVATE apa_mbd_native1112_control)
target_compile_features(ApaControl PUBLIC cxx_std_20)
target_include_directories(ApaControl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(TARGET apa1112_runtime_core)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../native1112/prediction"
                   "${CMAKE_CURRENT_BINARY_DIR}/_deps/prediction")
  target_link_libraries(ApaControl PRIVATE apa1112_typed_prediction)
  target_compile_definitions(ApaControl PRIVATE APA_CONTROL_HAS_1112_PREDICTION)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaControl PRIVATE -Wall -Wextra -Wpedantic)
  set_source_files_properties(src/NativeLongitudinal.cpp PROPERTIES
    COMPILE_OPTIONS "-fvisibility=hidden")
endif()

if(PROJECT_IS_TOP_LEVEL)
  include(CTest)
endif()
if(NOT DEFINED BUILD_TESTING OR BUILD_TESTING)
  enable_testing()
  add_subdirectory(tests)
endif()
