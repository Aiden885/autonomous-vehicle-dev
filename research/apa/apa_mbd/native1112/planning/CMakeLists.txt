set(vendor "${CMAKE_CURRENT_SOURCE_DIR}/../vendor/apa/apa")
set(module "${vendor}/module_lib")
set(algorithm "${module}/apa_algorithm/apa")

include("${vendor}/cmake/ApaVehicleProfile.cmake")
apa_generate_vehicle_profile(vehicle_profile)
set(APA_PLANNING_VEHICLE_PROFILE_DIR "${vehicle_profile}" CACHE INTERNAL
  "Generated APA vehicle profile include directory")

# Link only the dependency closure of the native slot planner and search.
set(sources
  apaDebugTrace.c
  apaDthEdVtParkingPathPlanning.c
  apaHtParkingPathPlanning.c
  apaParallelParkinManeuver.c
  apaParkingOutPathPlanning.c
  apaParkingPathPlanning.c
  apaParkingPathPlanningSupport.c
  apaParkingPathPostProcess.c
  apaParkingPathSafetyGate.c
  apaParkingSearchFallback.c
  apaParkingSlotPathPlanning.c
  apaParkingSlotTargetResolve.c
  apaTargetSlotConstraint.c
  apaVhParkingPathPlanning.c
  apaVtParkingPathPlanning.c
  apaVtParkingReverseFallback.c
  checkParkingType.c
  collisionCheckSat.c
  geo2CircleLink.c
  geo2CircleLinkHT.c
  geoAxisTrans.c
  geoCircle1pt1line.c
  geoCircle2lineR.c
  geoCircleIntrvCheck.c
  geoDivide.c
  geoDthEdVtPathPlanning.c
  geoHt1RFix.c
  geoHtDangerPt.c
  geoHtPathPlanning.c
  geoLineCrossPt.c
  geoLineIntrvCheck.c
  geoLnDirectDisctet.c
  geoPosTypClassPkIn.c
  geoPthDiscretCommon.c
  geoPthDiscretHt.c
  geoPthDiscretVh.c
  geoPthDiscretVt.c
  geoPthShortCut.c
  geoRev2CircleLink.c
  geoStPtSpcDthEdVt.c
  geoStPtSpcVt.c
  geoTrnDirectDisctet.c
  geoVhEntrPtDngPt.c
  geoVhPathPlanning.c
  geoVt1RFix.c
  geoVtDangerPt.c
  geoVtEntrPtDngPt.c
  geoVtPathPlanning.c
  rectCollisionCheckForBoundary.c
  vehicleCollisionCheck.c)
list(TRANSFORM sources PREPEND "${algorithm}/")
set(apa_parking_search_src "${module}/apa_parking_search.cpp")
option(APA_USE_FIXED_1112_DISCRETIZATION "Use fixed 1112 path discretization overrides (OFF builds original 1112 baseline)" ON)
if(APA_USE_FIXED_1112_DISCRETIZATION)
  set(apa_1112_patches "${CMAKE_CURRENT_SOURCE_DIR}/../patches/apa_algorithm/apa")
  list(REMOVE_ITEM sources
    "${algorithm}/geoLnDirectDisctet.c"
    "${algorithm}/geoPthDiscretCommon.c"
    "${algorithm}/geoTrnDirectDisctet.c")
  list(APPEND sources
    "${apa_1112_patches}/geoLnDirectDisctet.c"
    "${apa_1112_patches}/geoPthDiscretCommon.c"
    "${apa_1112_patches}/geoTrnDirectDisctet.c")
  message(STATUS "APA native planning: using FIXED 1112 discretization patches (v3: Ln/Trn/Common)")
  set(apa_parking_search_src "${CMAKE_CURRENT_SOURCE_DIR}/../patches/module_lib/apa_parking_search.cpp")
  message(STATUS "APA native planning: using park-out terminal straightening patch (apa_parking_search.cpp)")
else()
  message(STATUS "APA native planning: using ORIGINAL 1112 vendor discretization")
endif()
add_library(apa_mbd_native1112_planning STATIC
  nativePlanning.c "${apa_parking_search_src}" ${sources})
target_include_directories(apa_mbd_native1112_planning
  INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}"
  PRIVATE "${vehicle_profile}" "${module}" "${algorithm}")
target_compile_features(apa_mbd_native1112_planning PRIVATE c_std_11 cxx_std_20)
set_target_properties(apa_mbd_native1112_planning PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  C_VISIBILITY_PRESET hidden
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN YES)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(apa_mbd_native1112_planning PRIVATE -Wall -Wextra)
endif()
if(UNIX)
  target_link_libraries(apa_mbd_native1112_planning PRIVATE m)
endif()
