set(native "${CMAKE_CURRENT_LIST_DIR}/../vendor/apa/apa")
find_package(Threads REQUIRED)

if(NOT TARGET apa1112_lite_proto)
  add_subdirectory("${CMAKE_CURRENT_LIST_DIR}/../lite_proto" "${CMAKE_CURRENT_BINARY_DIR}/lite_proto")
endif()

include("${native}/cmake/ApaVehicleProfile.cmake")
apa_generate_vehicle_profile(profile)

set(alg "${native}/module_lib/apa_algorithm")
file(GLOB native_c CONFIGURE_DEPENDS "${alg}/apa/*.c")
set(apa_parking_search_src "${native}/module_lib/apa_parking_search.cpp")
option(APA_USE_FIXED_1112_DISCRETIZATION "Use fixed 1112 path discretization overrides (OFF builds original 1112 baseline)" ON)
if(APA_USE_FIXED_1112_DISCRETIZATION)
  set(apa_1112_patches "${CMAKE_CURRENT_LIST_DIR}/../patches/apa_algorithm/apa")
  list(REMOVE_ITEM native_c
    "${alg}/apa/apaMocoActuator.c"
    "${alg}/apa/geoLnDirectDisctet.c"
    "${alg}/apa/geoPthDiscretCommon.c"
    "${alg}/apa/geoTrnDirectDisctet.c")
  list(APPEND native_c
    "${apa_1112_patches}/apaMocoActuator.c"
    "${apa_1112_patches}/geoLnDirectDisctet.c"
    "${apa_1112_patches}/geoPthDiscretCommon.c"
    "${apa_1112_patches}/geoTrnDirectDisctet.c")
  message(STATUS "APA native runtime core: using FIXED 1112 discretization patches (v3: Ln/Trn/Common) and downhill launch patch (apaMocoActuator.c)")
  set(apa_parking_search_src "${CMAKE_CURRENT_LIST_DIR}/../patches/module_lib/apa_parking_search.cpp")
  message(STATUS "APA native runtime core: using park-out terminal straightening patch (apa_parking_search.cpp)")
else()
  message(STATUS "APA native runtime core: using ORIGINAL 1112 vendor discretization")
endif()
file(GLOB native_modules CONFIGURE_DEPENDS "${alg}/XXX/src/*.cpp")
add_library(apa1112_runtime_core STATIC
    ${native_c} ${native_modules}
    "${apa_parking_search_src}"
    "${native}/module_lib/apa_native_planning.cpp"
    "${native}/module_lib/apa_motion_prediction.cpp"
    "${native}/module_lib/apa_online_safety.cpp"
    "${native}/module_lib/apa_planning_job.cpp"
    "${native}/module_lib/apa_tracking_execution.cpp"
    "${native}/module_lib/apa_control_limits.cpp"
    "${native}/module_lib/apa_virtual_recovery_history.cpp"
    "${native}/module_lib/apa_recovery_context.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/../lite_proto/lite_input_validation.cpp")
set_target_properties(apa1112_runtime_core PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE ON
    C_VISIBILITY_PRESET hidden
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES)
target_include_directories(apa1112_runtime_core SYSTEM PUBLIC
    "${profile}" "${native}/module_lib" "${alg}/apa" "${alg}/XXX/include")
target_compile_features(apa1112_runtime_core PUBLIC cxx_std_20)
target_link_libraries(apa1112_runtime_core PUBLIC
    apa1112_lite_proto Threads::Threads "${CMAKE_DL_LIBS}" m)

add_executable(apa_planner_worker "${native}/worker/apa_planner_worker.cpp")
target_link_libraries(apa_planner_worker PRIVATE apa1112_runtime_core)
set_target_properties(apa_planner_worker PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH FALSE)
install(TARGETS apa_planner_worker RUNTIME DESTINATION bin)

if((NOT DEFINED APA_BUILD_TESTS OR APA_BUILD_TESTS) AND (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
  function(apa1112_add_source_regression name)
    set(sources)
    foreach(source IN LISTS ARGN)
      list(APPEND sources "${native}/tests/${source}")
    endforeach()
    add_executable(apa1112_${name} ${sources})
    target_link_libraries(apa1112_${name} PRIVATE apa1112_runtime_core)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(apa1112_${name} PRIVATE -UNDEBUG)
    endif()
    add_test(NAME apa1112_${name} COMMAND apa1112_${name})
    set_tests_properties(apa1112_${name} PROPERTIES TIMEOUT 40)
  endfunction()

  apa1112_add_source_regression(tracking tracking_regression.c)
  apa1112_add_source_regression(actuator actuator_regression.c)
  apa1112_add_source_regression(slot_guidance slot_guidance_regression.c)
  apa1112_add_source_regression(search_direction parking_search_direction_regression.c)
  apa1112_add_source_regression(search_integration parking_search_integration_regression.c)
endif()
