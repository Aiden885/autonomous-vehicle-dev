add_library(apa1112_recovery INTERFACE)
target_include_directories(apa1112_recovery INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
set(exports "${CMAKE_CURRENT_SOURCE_DIR}/typedRecovery.exports")

# Static vendor protobuf descriptors must be registered by only one DSO per process.
if(TARGET apa1112_typed_prediction)
  set(runtime apa1112_typed_prediction)
  get_target_property(link_options ${runtime} LINK_OPTIONS)
  list(FILTER link_options EXCLUDE REGEX "^LINKER:--version-script=")
  set_property(TARGET ${runtime} PROPERTY LINK_OPTIONS "${link_options}")
else()
  set(runtime apa1112_recovery_backend)
  add_library(${runtime} SHARED)
  target_link_libraries(${runtime} PRIVATE apa1112_runtime_core)
  target_link_options(${runtime} PRIVATE "LINKER:--exclude-libs,ALL" "LINKER:-z,defs")
  target_compile_options(${runtime} PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(${runtime} PROPERTIES
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
endif()
target_sources(${runtime} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/typedRecovery.cpp")
target_compile_features(${runtime} PRIVATE cxx_std_20)
target_link_options(${runtime} PRIVATE "LINKER:--version-script=${exports}")
set_property(TARGET ${runtime} APPEND PROPERTY LINK_DEPENDS "${exports}")
target_link_libraries(apa1112_recovery INTERFACE ${runtime})
add_dependencies(${runtime} apa_planner_worker)

# ApaPlanningJob discovers its executable at ../bin relative to this DSO.
get_target_property(worker_rpath apa_planner_worker INSTALL_RPATH)
set_target_properties(${runtime} PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib" INSTALL_RPATH "${worker_rpath}")
install(TARGETS ${runtime} LIBRARY DESTINATION lib)
