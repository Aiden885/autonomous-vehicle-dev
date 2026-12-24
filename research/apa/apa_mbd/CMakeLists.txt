cmake_minimum_required(VERSION 3.20)
project(APA_MBD VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fconcepts>)
endif()

option(APA_BUILD_TESTS "Build APA unit and integration tests" ON)
# Respect an embedding project's global test switch without changing its cache.
if(DEFINED BUILD_TESTING AND NOT BUILD_TESTING)
  set(APA_BUILD_TESTS OFF)
endif()
if(APA_BUILD_TESTS)
  enable_testing()
endif()

# 基础库
add_subdirectory(common)
option(APA_USE_FIXED_1112_DISCRETIZATION "Use fixed 1112 path discretization overrides (OFF builds original 1112 baseline)" ON)
option(APA_BUILD_NATIVE_BRIDGE "Build the native 1112 prediction and recovery backend" ON)
if(APA_BUILD_NATIVE_BRIDGE)
  add_subdirectory(native1112/bridge)
endif()
add_subdirectory(native1112/admission)

# 任务决策组件
add_subdirectory(CheckDecisionTimestampAndInput)
add_subdirectory(ConfirmStandstill)
add_subdirectory(ValidateCandidatePlan)
add_subdirectory(CheckGoalPoseReached)
add_subdirectory(ValidateDecisionInput)
add_subdirectory(AdvanceDecisionState)
add_subdirectory(BuildDecisionOutput)
add_subdirectory(ApaDecision)

# 运动控制组件
add_subdirectory(ValidateNativeTelemetry)
add_subdirectory(ComputeRoadGravityProjection)
add_subdirectory(PrepareControlFrame)
add_subdirectory(CheckControlReplayAndClock)
add_subdirectory(ComputeSegmentTrackingPose)
add_subdirectory(ProposeLongitudinalAndSteer)
add_subdirectory(CheckSafetyAndCommit)
add_subdirectory(ExecuteSafeTracking)
add_subdirectory(ArbitrateControlOutput)
add_subdirectory(ApaControl)

# 规划场景准备组
add_subdirectory(InitializeScene)
add_subdirectory(CheckSnapshotStart)
add_subdirectory(PreparePlanningScene)

# 规划请求解析组
add_subdirectory(ValidateSlotGeometry)
add_subdirectory(ComputeLocalStartPose)
add_subdirectory(TransformSlotToLocalFrame)
add_subdirectory(NormalizePlanningFrame)
add_subdirectory(BuildTargetConstraints)
add_subdirectory(ResolvePlanningRequest)

# Candidate admission is shared by the native branch components.
add_subdirectory(CheckPathStructure)
add_subdirectory(CheckCandidateSweep)
add_subdirectory(CompareCandidateQuality)
add_subdirectory(EvaluateCandidates)
add_subdirectory(TransformPathToWorld)
add_subdirectory(AssemblePlanningDiagnostics)
add_subdirectory(BuildPlanResult)

# 几何候选生成组
add_subdirectory(VerticalTailIn)
add_subdirectory(ParallelParking)
add_subdirectory(DiagonalParking)
add_subdirectory(VerticalHeadIn)
add_subdirectory(DiscretizeParkingPath)
add_subdirectory(GenerateGeometry)

# 搜索与泊出组
add_subdirectory(SearchParkingRoute)
add_subdirectory(ParkingExit)
add_subdirectory(SelectCandidateResult)
add_subdirectory(GenerateCandidates)

# 净距恢复与结果组装
add_subdirectory(CheckRecoveryEligibility)
add_subdirectory(PlanRecoveryTrajectory)
add_subdirectory(AssembleRecoveryPath)
add_subdirectory(ClearanceRecoveryPlan)

# 规划总控、系统算法编排与外部宿主运行壳
add_subdirectory(SelectPlanOutput)
add_subdirectory(ApaPlanning)
add_subdirectory(ApaSystem)
add_subdirectory(runtime)

if(APA_BUILD_TESTS)
  # 系统集成闭环测试
  add_executable(test_apa_system tests/main.cpp)
  target_link_libraries(test_apa_system PRIVATE apa::ApaRuntime)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_apa_system PRIVATE -UNDEBUG)
  endif()
  add_test(NAME apa_system_smoke COMMAND test_apa_system)
  add_executable(test_apa_safety tests/safety.cpp)
  target_link_libraries(test_apa_safety PRIVATE apa::ApaRuntime)
  add_executable(test_apa_native_planning ApaPlanning/tests/nativePlanning.cpp)
  target_link_libraries(test_apa_native_planning PRIVATE apa::ApaPlanning)
  target_compile_definitions(test_apa_native_planning PRIVATE
    APA_USE_FIXED_1112_DISCRETIZATION=$<BOOL:${APA_USE_FIXED_1112_DISCRETIZATION}>)
  add_test(NAME apa_native_planning COMMAND test_apa_native_planning)
  add_executable(test_apa_candidate_stages ApaPlanning/tests/candidateStages.cpp)
  target_link_libraries(test_apa_candidate_stages PRIVATE apa::GenerateCandidates apa::SelectPlanOutput)
  add_test(NAME apa_candidate_stages COMMAND test_apa_candidate_stages)
  add_executable(test_apa_planning_worker tests/planning_worker.cpp)
  target_link_libraries(test_apa_planning_worker PRIVATE apa::ApaRuntime)
  add_test(NAME apa_planning_worker COMMAND test_apa_planning_worker)
  set_tests_properties(apa_planning_worker PROPERTIES TIMEOUT 8)
  add_executable(test_apa_planning_guards tests/planning_guards.cpp)
  target_link_libraries(test_apa_planning_guards PRIVATE apa::ApaRuntime)
  if(TARGET apa1112_typed_prediction)
    target_compile_definitions(test_apa_planning_guards PRIVATE APA_TEST_LIVE_BACKEND)
  endif()
  add_test(NAME apa_planning_live_guard COMMAND test_apa_planning_guards live)
  add_test(NAME apa_world_path_guard COMMAND test_apa_planning_guards world-path)
  set_tests_properties(apa_world_path_guard PROPERTIES TIMEOUT 5)
  add_test(NAME apa_planning_recovery_guard COMMAND test_apa_planning_guards recovery)
  add_test(NAME apa_native_feedback_replay COMMAND test_apa_planning_guards native-replay)
  if(TARGET apa1112_typed_prediction)
    add_executable(test_apa1112_candidate_execution native1112/prediction/candidateExecutionTest.cpp)
    target_link_libraries(test_apa1112_candidate_execution PRIVATE
      apa::ResolvePlanningRequest apa::GenerateCandidates)
    target_include_directories(test_apa1112_candidate_execution SYSTEM PRIVATE
      "$<TARGET_PROPERTY:apa1112_runtime_core,INTERFACE_SYSTEM_INCLUDE_DIRECTORIES>")
    add_test(NAME apa1112_candidate_execution COMMAND test_apa1112_candidate_execution)
  endif()
  add_executable(test_apa1112_discretization_regression native1112/planning/discretizationRegression.cpp)
  target_link_libraries(test_apa1112_discretization_regression PRIVATE apa_mbd_native1112_planning)
  target_include_directories(test_apa1112_discretization_regression SYSTEM PRIVATE
    "${APA_PLANNING_VEHICLE_PROFILE_DIR}"
    native1112/vendor/apa/apa/module_lib/apa_algorithm/apa)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_apa1112_discretization_regression PRIVATE -Wall -Wextra -UNDEBUG)
  endif()
  add_test(NAME apa1112_discretization_regression COMMAND test_apa1112_discretization_regression)
  set_tests_properties(apa1112_discretization_regression PROPERTIES TIMEOUT 30)
  foreach(case clock fault task shift sweep scene failure input completion)
    add_test(NAME apa_${case} COMMAND test_apa_safety ${case})
  endforeach()
endif()

function(apa_configure_runtime_rpath directory)
  get_property(children DIRECTORY "${directory}" PROPERTY SUBDIRECTORIES)
  foreach(child IN LISTS children)
    apa_configure_runtime_rpath("${child}")
  endforeach()
  get_property(targets DIRECTORY "${directory}" PROPERTY BUILDSYSTEM_TARGETS)
  foreach(item IN LISTS targets)
    get_target_property(kind "${item}" TYPE)
    if(kind STREQUAL "SHARED_LIBRARY")
      set_target_properties("${item}" PROPERTIES
        BUILD_WITH_INSTALL_RPATH TRUE
        INSTALL_RPATH "$ORIGIN"
        INSTALL_RPATH_USE_LINK_PATH FALSE)
    elseif(kind STREQUAL "EXECUTABLE")
      set_target_properties("${item}" PROPERTIES
        BUILD_WITH_INSTALL_RPATH TRUE
        INSTALL_RPATH "$ORIGIN/../lib"
        INSTALL_RPATH_USE_LINK_PATH FALSE)
    endif()
  endforeach()
endfunction()
apa_configure_runtime_rpath("${CMAKE_CURRENT_SOURCE_DIR}")
