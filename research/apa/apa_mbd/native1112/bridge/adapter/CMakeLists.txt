if(NOT TARGET apa::ApaRuntime OR NOT TARGET apa1112_runtime_core)
  message(FATAL_ERROR "Register the 1112 adapter after ApaRuntime with APA_BUILD_NATIVE_BRIDGE=ON")
endif()

# The optional experiment loads more than one native DSO. A private copy of the
# generated .pb.o in each DSO aborts on duplicate descriptor registration.
# Resolve those references through one shared owner before the core's
# transitive static proto archive. The stock executable keeps its original link.
get_target_property(bridge_proto_sources apa1112_bridge_proto SOURCES)
add_library(apa1112_adapter_proto SHARED ${bridge_proto_sources})
add_dependencies(apa1112_adapter_proto apa1112_bridge_proto)
target_include_directories(apa1112_adapter_proto PUBLIC
  "$<TARGET_PROPERTY:apa1112_bridge_proto,INTERFACE_INCLUDE_DIRECTORIES>")
target_include_directories(apa1112_adapter_proto SYSTEM PUBLIC
  "$<TARGET_PROPERTY:apa1112_bridge_proto,INTERFACE_SYSTEM_INCLUDE_DIRECTORIES>")
target_link_libraries(apa1112_adapter_proto PUBLIC
  "$<TARGET_PROPERTY:apa1112_bridge_proto,INTERFACE_LINK_LIBRARIES>")

foreach(native_dso IN ITEMS apa1112_typed_prediction apa1112_recovery_backend apa1112_recovery)
  if(TARGET ${native_dso})
    get_target_property(native_dso_type ${native_dso} TYPE)
    if(native_dso_type STREQUAL "SHARED_LIBRARY")
      target_link_libraries(${native_dso} PRIVATE apa1112_adapter_proto)
      set_property(TARGET ${native_dso} APPEND PROPERTY INSTALL_RPATH "$ORIGIN")
    endif()
  endif()
endforeach()
get_target_property(stock_sdk_rpath apa1112_bridge INSTALL_RPATH)
set_target_properties(apa1112_adapter_proto PROPERTIES INSTALL_RPATH "${stock_sdk_rpath}")
install(TARGETS apa1112_adapter_proto LIBRARY DESTINATION lib)

add_library(apa1112_input_adapter SHARED inputAdapter.cpp)
add_library(apa::Apa1112InputAdapter ALIAS apa1112_input_adapter)
target_include_directories(apa1112_input_adapter PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(apa1112_input_adapter
  PUBLIC apa1112_adapter_proto
  PRIVATE apa1112_runtime_core
  INTERFACE apa::ApaRuntime)
target_include_directories(apa1112_input_adapter PRIVATE
  "$<TARGET_PROPERTY:ApaRuntime,INTERFACE_INCLUDE_DIRECTORIES>"
  "$<TARGET_PROPERTY:ApaSystem,INTERFACE_INCLUDE_DIRECTORIES>")
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
  target_compile_options(apa1112_input_adapter PUBLIC -fconcepts)
endif()
set_target_properties(apa1112_input_adapter PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES)
set(adapter_exports "${CMAKE_CURRENT_SOURCE_DIR}/inputAdapter.exports")
target_link_options(apa1112_input_adapter PRIVATE
  "LINKER:--exclude-libs,ALL" "LINKER:--version-script=${adapter_exports}" "LINKER:-z,defs")
set_property(TARGET apa1112_input_adapter APPEND PROPERTY LINK_DEPENDS "${adapter_exports}")

if(NOT DEFINED BUILD_TESTING OR BUILD_TESTING)
  add_executable(test_apa1112_input_adapter inputAdapterTest.cpp)
  target_link_libraries(test_apa1112_input_adapter PRIVATE apa::Apa1112InputAdapter apa::ApaRuntime)
  target_include_directories(test_apa1112_input_adapter SYSTEM PRIVATE
    "$<TARGET_PROPERTY:apa1112_runtime_core,INTERFACE_SYSTEM_INCLUDE_DIRECTORIES>")
  target_compile_options(test_apa1112_input_adapter PRIVATE -UNDEBUG -Wall -Wextra -Wpedantic)
  add_test(NAME apa1112_input_adapter COMMAND test_apa1112_input_adapter)
endif()

target_compile_options(apa1112_input_adapter PRIVATE -Wall -Wextra -Wpedantic)
