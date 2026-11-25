cmake_minimum_required(VERSION 3.20)
project(ApaSystem VERSION 1.0.0 LANGUAGES CXX)

if(NOT TARGET apa::FuncModule)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../lib" "${CMAKE_CURRENT_BINARY_DIR}/_deps/lib")
endif()
if(NOT TARGET apa::ValidateInput)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ValidateInput" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ValidateInput")
endif()
if(NOT TARGET apa::ApaDecision)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaDecision" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaDecision")
endif()
if(NOT TARGET apa::ApaPlanning)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaPlanning" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaPlanning")
endif()
if(NOT TARGET apa::ApaControl)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../ApaControl" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ApaControl")
endif()
if(NOT TARGET apa::PublishOutput)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../PublishOutput" "${CMAKE_CURRENT_BINARY_DIR}/_deps/PublishOutput")
endif()

add_library(ApaSystem SHARED src/ApaSystem.cpp src/ApaPlanningWorker.cpp)
add_library(apa::ApaSystem ALIAS ApaSystem)
target_link_libraries(ApaSystem PUBLIC
  apa::FuncModule
  apa::ValidateInput
  apa::ApaDecision
  apa::ApaPlanning
  apa::ApaControl
  apa::PublishOutput
  PRIVATE apa_native_candidate_admission ${CMAKE_DL_LIBS})
target_compile_features(ApaSystem PUBLIC cxx_std_20)
target_include_directories(ApaSystem PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(ApaSystem PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(apa_mbd_planning_worker src/planningWorkerMain.cpp)
target_link_libraries(apa_mbd_planning_worker PRIVATE apa::ApaPlanning)
if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
  set_target_properties(apa_mbd_planning_worker PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
endif()
add_dependencies(ApaSystem apa_mbd_planning_worker)
install(TARGETS apa_mbd_planning_worker RUNTIME DESTINATION bin)
