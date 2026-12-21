cmake_minimum_required(VERSION 3.16)
project(bug9_repro LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(bug9_repro_mbd STATIC
  BranchWorkerA/src/mbd/BranchWorkerA.cpp
  BranchWorkerB/src/mbd/BranchWorkerB.cpp
  DualBranchDispatch/src/mbd/DualBranchDispatch.cpp
)
target_include_directories(bug9_repro_mbd PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/common/include
  ${CMAKE_CURRENT_SOURCE_DIR}/BranchWorkerA/include/mbd
  ${CMAKE_CURRENT_SOURCE_DIR}/BranchWorkerB/include/mbd
  ${CMAKE_CURRENT_SOURCE_DIR}/DualBranchDispatch/include/mbd
)
target_compile_options(bug9_repro_mbd PRIVATE -Wall -Wextra)

add_executable(bug9_repro_orig_test tests/orig_test.cpp)
target_link_libraries(bug9_repro_orig_test PRIVATE bug9_repro_mbd)
target_compile_options(bug9_repro_orig_test PRIVATE -Wall -Wextra)
