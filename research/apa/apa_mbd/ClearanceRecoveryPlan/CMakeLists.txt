cmake_minimum_required(VERSION 3.20)
project(ClearanceRecoveryPlan VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()

add_library(ClearanceRecoveryPlan SHARED src/ClearanceRecoveryPlan.cpp)
add_library(apa::ClearanceRecoveryPlan ALIAS ClearanceRecoveryPlan)
target_link_libraries(ClearanceRecoveryPlan PUBLIC apa::FuncModule)
target_compile_features(ClearanceRecoveryPlan PUBLIC cxx_std_20)
target_include_directories(ClearanceRecoveryPlan PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ClearanceRecoveryPlan PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET apa1112_runtime_core AND TARGET apa_planner_worker)
  add_subdirectory(../native1112/recovery "${CMAKE_CURRENT_BINARY_DIR}/_deps/recovery")
  target_link_libraries(ClearanceRecoveryPlan PRIVATE apa1112_recovery)
  target_compile_definitions(ClearanceRecoveryPlan PRIVATE APA_HAS_NATIVE_CLEARANCE_RECOVERY)

  if(NOT DEFINED BUILD_TESTING OR BUILD_TESTING)
    add_executable(test_apa_clearance_recovery ../native1112/recovery/recoveryRegression.cpp)
    target_link_libraries(test_apa_clearance_recovery PRIVATE apa::ClearanceRecoveryPlan)
    file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/../native1112/vendor/apa/apa/conf/apa_vehicle_profile.json"
         recovery_test_profile)
    add_test(NAME apa_clearance_recovery
             COMMAND test_apa_clearance_recovery "${recovery_test_profile}")
    set_tests_properties(apa_clearance_recovery PROPERTIES TIMEOUT 30)
  endif()
endif()
