if(NOT TARGET apa::SystemSupport)
  add_library(ApaSystemSupport STATIC ApaSystemWorkerSupport.cpp ApaPlanningWorker.cpp)
  add_library(apa::SystemSupport ALIAS ApaSystemSupport)
  set_target_properties(ApaSystemSupport PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_link_libraries(ApaSystemSupport PUBLIC
    apa::FuncModule
    apa::ValidateInput
    apa::ApaDecision
    apa::ApaPlanning
    apa::ApaControl
    apa::PublishOutput
    apa::RecoverySupport
    PRIVATE apa_native_candidate_admission ${CMAKE_DL_LIBS})
  target_compile_features(ApaSystemSupport PUBLIC cxx_std_20)
  target_include_directories(ApaSystemSupport PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../ApaSystem/include/mbd")
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ApaSystemSupport PRIVATE -Wall -Wextra -Wpedantic)
  endif()

  add_executable(apa_mbd_planning_worker planningWorkerMain.cpp)
  target_link_libraries(apa_mbd_planning_worker PRIVATE apa::ApaPlanning)
  if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
    set_target_properties(apa_mbd_planning_worker PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  endif()
  add_dependencies(ApaSystemSupport apa_mbd_planning_worker)
  install(TARGETS apa_mbd_planning_worker RUNTIME DESTINATION bin)
endif()
