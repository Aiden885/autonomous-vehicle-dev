add_library(apa1112_lite_proto STATIC
  apa_config_text.cpp)
set_target_properties(apa1112_lite_proto PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN YES)
target_include_directories(apa1112_lite_proto PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_compile_features(apa1112_lite_proto PUBLIC cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(apa1112_lite_proto PRIVATE -Wall -Wextra -Wpedantic)
endif()
