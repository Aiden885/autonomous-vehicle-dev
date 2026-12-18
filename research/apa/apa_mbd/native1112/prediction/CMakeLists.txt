add_library(apa1112_typed_prediction SHARED typedPrediction.cpp)
target_compile_features(apa1112_typed_prediction PRIVATE cxx_std_17)
target_include_directories(apa1112_typed_prediction INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(apa1112_typed_prediction PRIVATE apa1112_runtime_core)

# Embed the same unmodified calibration used by the 1112 runtime, with no runtime path dependency.
set(native_config "${CMAKE_CURRENT_SOURCE_DIR}/../vendor/apa/apa/conf/apa.pt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${native_config}")
file(READ "${native_config}" APA1112_DEFAULT_CONFIG)
configure_file(defaultCalibration.h.in defaultCalibration.h @ONLY)
target_include_directories(apa1112_typed_prediction PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
set_target_properties(apa1112_typed_prediction PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)

# Native and typed code have unrelated types in namespace apa. Never expose
# the static core (or incidental template instantiations) through this DSO.
set(exports "${CMAKE_CURRENT_SOURCE_DIR}/typedPrediction.exports")
target_link_options(apa1112_typed_prediction PRIVATE
  "LINKER:--exclude-libs,ALL" "LINKER:--version-script=${exports}" "LINKER:-z,defs")
set_property(TARGET apa1112_typed_prediction APPEND PROPERTY LINK_DEPENDS "${exports}")
target_compile_options(apa1112_typed_prediction PRIVATE -Wall -Wextra -Wpedantic)

if(APA_BUILD_TESTS)
  add_executable(test_apa1112_typed_candidate typedCandidateTest.cpp)
  target_compile_features(test_apa1112_typed_candidate PRIVATE cxx_std_20)
  target_link_libraries(test_apa1112_typed_candidate PRIVATE apa1112_typed_prediction)
  add_test(NAME apa1112_typed_candidate_intervals COMMAND test_apa1112_typed_candidate)

  add_executable(test_apa1112_candidate_execution candidateExecutionTest.cpp)
  target_link_libraries(test_apa1112_candidate_execution PRIVATE
    apa::ResolvePlanningRequest apa::GenerateCandidates)
  target_include_directories(test_apa1112_candidate_execution SYSTEM PRIVATE
    "$<TARGET_PROPERTY:apa1112_runtime_core,INTERFACE_SYSTEM_INCLUDE_DIRECTORIES>")
  add_test(NAME apa1112_candidate_execution COMMAND test_apa1112_candidate_execution)
endif()
