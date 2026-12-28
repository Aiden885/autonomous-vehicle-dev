set(apa1112_control_vendor "${CMAKE_CURRENT_SOURCE_DIR}/../../../native1112/vendor/apa/apa")
set(apa1112_control_alg "${apa1112_control_vendor}/module_lib/apa_algorithm/apa")

if(NOT TARGET apa::ControlSupport)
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
  option(APA_USE_FIXED_1112_DISCRETIZATION "Use fixed 1112 path discretization overrides (OFF builds original 1112 baseline)" ON)
  if(APA_USE_FIXED_1112_DISCRETIZATION)
    list(REMOVE_ITEM apa1112_control_sources "${apa1112_control_alg}/apaMocoActuator.c")
    list(APPEND apa1112_control_sources
      "${CMAKE_CURRENT_SOURCE_DIR}/../../../native1112/patches/apa_algorithm/apa/apaMocoActuator.c")
    message(STATUS "APA native control: using downhill stationary-launch patch (apaMocoActuator.c)")
  endif()
  add_library(apa_mbd_native1112_control STATIC nativeSteering.c ${apa1112_control_sources})
  target_include_directories(apa_mbd_native1112_control SYSTEM PUBLIC
    "${apa1112_control_alg}" "${apa1112_control_profile}")
  target_compile_features(apa_mbd_native1112_control PRIVATE c_std_99)
  target_include_directories(apa_mbd_native1112_control PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  set_target_properties(apa_mbd_native1112_control PROPERTIES
    C_VISIBILITY_PRESET hidden POSITION_INDEPENDENT_CODE ON)
  if(UNIX)
    target_link_libraries(apa_mbd_native1112_control PRIVATE m)
  endif()
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(apa_mbd_native1112_control PRIVATE -Wall -Wextra -Wpedantic)
  endif()

  add_library(ApaControlSupport SHARED ApaControlSupport.cpp NativeLongitudinal.cpp)
  add_library(apa::ControlSupport ALIAS ApaControlSupport)
  target_link_libraries(ApaControlSupport PUBLIC apa::ApaSupport PRIVATE apa_mbd_native1112_control)
  target_compile_features(ApaControlSupport PUBLIC cxx_std_20)
  target_include_directories(ApaControlSupport PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}")

  if(TARGET apa1112_runtime_core)
    if(NOT TARGET apa1112_typed_prediction)
      add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../../../native1112/prediction"
                       "${CMAKE_CURRENT_BINARY_DIR}/_deps/prediction")
    endif()
    target_link_libraries(ApaControlSupport PRIVATE apa1112_typed_prediction)
    target_compile_definitions(ApaControlSupport PRIVATE APA_CONTROL_HAS_1112_PREDICTION)
  endif()

  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ApaControlSupport PRIVATE -Wall -Wextra -Wpedantic)
    set_source_files_properties(NativeLongitudinal.cpp PROPERTIES
      COMPILE_OPTIONS "-fvisibility=hidden")
  endif()

  install(TARGETS ApaControlSupport LIBRARY DESTINATION lib)
endif()
