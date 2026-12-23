if(NOT TARGET apa::SystemSupport)
  add_library(ApaSystemSupport SHARED ApaPlanningWorker.cpp)
  install(TARGETS ApaSystemSupport LIBRARY DESTINATION lib)
  install(FILES ApaPlanningWorker.hpp DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/apa")
  add_library(apa::SystemSupport ALIAS ApaSystemSupport)
  set_target_properties(ApaSystemSupport PROPERTIES POSITION_INDEPENDENT_CODE ON)
  target_include_directories(ApaSystemSupport PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
  target_link_libraries(ApaSystemSupport PUBLIC
    apa::FuncModule
    apa::ApaPlanning
    PRIVATE ${CMAKE_DL_LIBS})
  target_compile_features(ApaSystemSupport PUBLIC cxx_std_20)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(ApaSystemSupport PRIVATE -Wall -Wextra -Wpedantic)
  endif()

  add_executable(apa_mbd_planning_worker planningWorkerMain.cpp)
  target_link_libraries(apa_mbd_planning_worker PRIVATE apa::ApaPlanning)
  if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
    set_target_properties(apa_mbd_planning_worker PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
  endif()
  set_target_properties(apa_mbd_planning_worker PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "$ORIGIN/../lib"
    INSTALL_RPATH_USE_LINK_PATH FALSE)
  add_dependencies(ApaSystemSupport apa_mbd_planning_worker)
  install(TARGETS apa_mbd_planning_worker RUNTIME DESTINATION bin)
endif()
