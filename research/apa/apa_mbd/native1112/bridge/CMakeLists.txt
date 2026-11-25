set(APA_1112_SDK_ROOT "$ENV{APA_1112_SDK_ROOT}" CACHE PATH
    "Dependencies root with thirdparty/X86 and common/os_adapter/icvos/X86/sdk")
set(native "${CMAKE_CURRENT_LIST_DIR}/../vendor/apa/apa")
set(tp "${APA_1112_SDK_ROOT}/thirdparty/X86")
set(sdk "${APA_1112_SDK_ROOT}/common/os_adapter/icvos/X86/sdk")

if(NOT IS_DIRECTORY "${tp}/include" OR NOT EXISTS "${tp}/bin/protoc" OR
   NOT EXISTS "${sdk}/proto/os_proto/node_module_config.proto" OR NOT EXISTS "${tp}/include/zmq.h"
   OR NOT EXISTS "${tp}/include/nlohmann/json.hpp")
  message(FATAL_ERROR "APA_BUILD_NATIVE_BRIDGE requires -DAPA_1112_SDK_ROOT=<Pangu dependencies root>")
endif()
find_library(apa_1112_protobuf protobuf PATHS "${tp}/lib" NO_DEFAULT_PATH REQUIRED)
find_library(apa_1112_os_proto os_proto_pb PATHS "${sdk}/lib" NO_DEFAULT_PATH REQUIRED)
find_library(apa_1112_zmq zmq PATHS "${tp}/lib" NO_DEFAULT_PATH REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

include("${native}/cmake/ApaVehicleProfile.cmake")
apa_generate_vehicle_profile(profile)
set(schema "${native}/proto/apa_config.proto")
set(pbdir "${CMAKE_CURRENT_BINARY_DIR}/proto")
set(runtime_libs "${tp}/lib:${sdk}/lib")
add_custom_command(
  OUTPUT "${pbdir}/apa_config.pb.cc" "${pbdir}/apa_config.pb.h"
  COMMAND "${CMAKE_COMMAND}" -E make_directory "${pbdir}"
  COMMAND "${CMAKE_COMMAND}" -E env "LD_LIBRARY_PATH=${runtime_libs}"
      "${tp}/bin/protoc" -I "${native}/proto" -I "${sdk}/proto/os_proto"
      --cpp_out=${pbdir} "${schema}"
  DEPENDS "${schema}" "${sdk}/proto/os_proto/node_module_config.proto"
  VERBATIM)

add_library(apa1112_bridge_proto STATIC "${pbdir}/apa_config.pb.cc")
set_target_properties(apa1112_bridge_proto PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(apa1112_bridge_proto PUBLIC "${pbdir}")
target_include_directories(apa1112_bridge_proto SYSTEM PUBLIC "${tp}/include" "${sdk}/include")
target_link_libraries(apa1112_bridge_proto PUBLIC "${apa_1112_protobuf}" "${apa_1112_os_proto}")

set(alg "${native}/module_lib/apa_algorithm")
file(GLOB native_c CONFIGURE_DEPENDS "${alg}/apa/*.c")
file(GLOB native_modules CONFIGURE_DEPENDS "${alg}/XXX/src/*.cpp")
add_library(apa1112_runtime_core STATIC
    ${native_c} ${native_modules}
    "${native}/module_lib/apa_parking_search.cpp"
    "${native}/module_lib/apa_native_planning.cpp"
    "${native}/module_lib/apa_motion_prediction.cpp"
    "${native}/module_lib/apa_online_safety.cpp"
    "${native}/module_lib/apa_input_contract.cpp"
    "${native}/module_lib/apa_planning_job.cpp"
    "${native}/module_lib/apa_tracking_execution.cpp"
    "${native}/module_lib/apa_control_limits.cpp"
    "${native}/module_lib/apa_virtual_recovery_history.cpp"
    "${native}/module_lib/apa_recovery_context.cpp")
set_target_properties(apa1112_runtime_core PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE ON)
target_include_directories(apa1112_runtime_core SYSTEM PUBLIC "${profile}" "${native}/module_lib"
    "${alg}/apa" "${alg}/XXX/include")
target_compile_features(apa1112_runtime_core PUBLIC cxx_std_20)
target_link_libraries(apa1112_runtime_core PUBLIC apa1112_bridge_proto Threads::Threads "${CMAKE_DL_LIBS}" m)

add_executable(apa_planner_worker "${native}/worker/apa_planner_worker.cpp")
target_link_libraries(apa_planner_worker PRIVATE apa1112_runtime_core)
add_executable(apa1112_bridge src/main.cpp "${native}/src/ApaModule.cc"
    "${native}/module_lib/apa_zmq_bridge.cpp")
target_include_directories(apa1112_bridge PRIVATE shim "${native}/src")
target_link_libraries(apa1112_bridge PRIVATE apa1112_runtime_core "${apa_1112_zmq}")
add_dependencies(apa1112_bridge apa_planner_worker)
set_target_properties(apa1112_bridge apa_planner_worker PROPERTIES
    INSTALL_RPATH "${tp}/lib;${sdk}/lib")
install(TARGETS apa1112_bridge apa_planner_worker RUNTIME DESTINATION bin)
install(FILES "${native}/conf/apa.pt" "${native}/conf/apa_vehicle_profile.json"
    DESTINATION share/apa1112)

add_test(NAME apa1112_wire
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_bridge.py"
        "$<TARGET_FILE:apa1112_bridge>" "${native}/conf/apa.pt" "${profile}/apaVehicleProfileGenerated.h")
set_tests_properties(apa1112_wire PROPERTIES TIMEOUT 25
    ENVIRONMENT "LD_LIBRARY_PATH=${runtime_libs}:$ENV{LD_LIBRARY_PATH}")

set(APA_1112_CARLA_BRIDGE_DIR "" CACHE PATH
    "Optional unmodified 1112 carla_bridge directory for its offline receiver test")
if(APA_1112_CARLA_BRIDGE_DIR)
  if(NOT EXISTS "${APA_1112_CARLA_BRIDGE_DIR}/carla_bridge_apa.py")
    message(FATAL_ERROR "APA_1112_CARLA_BRIDGE_DIR must contain carla_bridge_apa.py")
  endif()
  add_test(NAME apa1112_wire_bridge_receiver
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/test_bridge.py"
          "$<TARGET_FILE:apa1112_bridge>" "${native}/conf/apa.pt"
          "${profile}/apaVehicleProfileGenerated.h" "${APA_1112_CARLA_BRIDGE_DIR}")
  set_tests_properties(apa1112_wire_bridge_receiver PROPERTIES TIMEOUT 25
      ENVIRONMENT "LD_LIBRARY_PATH=${runtime_libs}:$ENV{LD_LIBRARY_PATH};PYTHONDONTWRITEBYTECODE=1")
endif()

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
  set_tests_properties(apa1112_${name} PROPERTIES TIMEOUT 40
      ENVIRONMENT "LD_LIBRARY_PATH=${runtime_libs}:$ENV{LD_LIBRARY_PATH}")
endfunction()

apa1112_add_source_regression(tracking tracking_regression.c)
apa1112_add_source_regression(actuator actuator_regression.c)
apa1112_add_source_regression(slot_guidance slot_guidance_regression.c)
apa1112_add_source_regression(search_direction parking_search_direction_regression.c)
apa1112_add_source_regression(search_integration parking_search_integration_regression.c)
apa1112_add_source_regression(input_contract input_contract_regression.cpp online_safety_regression.cpp)
