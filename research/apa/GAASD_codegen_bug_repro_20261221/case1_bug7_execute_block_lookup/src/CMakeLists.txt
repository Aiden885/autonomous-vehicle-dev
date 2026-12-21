cmake_minimum_required(VERSION 3.16)
project(bug7_repro LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(bug7_repro_mbd STATIC
  IdentityLeaf/src/mbd/IdentityLeaf.cpp
  SelectValue/src/mbd/SelectValue.cpp
)
target_include_directories(bug7_repro_mbd PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/common/include
  ${CMAKE_CURRENT_SOURCE_DIR}/IdentityLeaf/include/mbd
  ${CMAKE_CURRENT_SOURCE_DIR}/SelectValue/include/mbd
)
target_compile_options(bug7_repro_mbd PRIVATE -Wall -Wextra)

add_executable(bug7_repro_orig_test tests/orig_test.cpp)
target_link_libraries(bug7_repro_orig_test PRIVATE bug7_repro_mbd)
target_compile_options(bug7_repro_orig_test PRIVATE -Wall -Wextra)
