add_library(apa1112_recovery INTERFACE)
target_include_directories(apa1112_recovery INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
set(exports "${CMAKE_CURRENT_SOURCE_DIR}/typedRecovery.exports")

# Pure C++ lite_proto state must remain private inside a single runtime DSO.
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

# Keep shared library RUNPATH relative to its own directory ($ORIGIN).
set_target_properties(${runtime} PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
  BUILD_WITH_INSTALL_RPATH TRUE
  INSTALL_RPATH "$ORIGIN"
  INSTALL_RPATH_USE_LINK_PATH FALSE)
install(TARGETS ${runtime} LIBRARY DESTINATION lib)
