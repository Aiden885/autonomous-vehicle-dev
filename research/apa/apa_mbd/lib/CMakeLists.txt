include(GNUInstallDirs)

# 公共基类与公共支持库定义，使用方通过 apa::FuncModule 自动获取头文件路径与公共支持实现
if(NOT TARGET apa::ApaSupport)
    add_library(ApaSupport SHARED
        src/ApaTypes.cpp
        src/ApaStaticSweep.cpp
        src/ApaCandidateEvaluation.cpp
        src/ApaNativeCandidate.cpp
        src/ApaNativePathAssembly.cpp
        src/ApaInputValidation.cpp
        src/ApaDecisionSupport.cpp
        src/ApaSystemSupport.cpp)
    add_library(apa::ApaSupport ALIAS ApaSupport)
    target_compile_features(ApaSupport PUBLIC cxx_std_20)
    target_include_directories(ApaSupport PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../common/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
    set_target_properties(ApaSupport PROPERTIES POSITION_INDEPENDENT_CODE ON)

    # GCC < 10 在 C++20 模式下需显式开启 -fconcepts 支持 concept ModuleTraits
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
        target_compile_options(ApaSupport PUBLIC -fconcepts)
    endif()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(ApaSupport PRIVATE -Wall -Wextra -Wpedantic)
    endif()

    install(TARGETS ApaSupport LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
endif()

if(NOT TARGET apa::FuncModule)
    add_library(FuncModule INTERFACE)
    add_library(apa::FuncModule ALIAS FuncModule)
    target_link_libraries(FuncModule INTERFACE apa::ApaSupport)
    target_compile_features(FuncModule INTERFACE cxx_std_20)
    target_include_directories(FuncModule INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../common/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)

    # GCC < 10 在 C++20 模式下需显式开启 -fconcepts 支持 concept ModuleTraits
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
        target_compile_options(FuncModule INTERFACE -fconcepts)
    endif()

    install(FILES
        ../common/include/FuncModule.hpp
        ../common/include/ApaTypes.hpp
        ../common/include/ApaNativePlanningTypes.hpp
        include/ApaPlanningDiagnostics.hpp
        include/ApaControlFrame.hpp
        include/ApaControlSteps.hpp
        include/ApaStaticSweep.hpp
        include/ApaCandidateEvaluation.hpp
        include/ApaNativeCandidate.hpp
        include/ApaNativePathAssembly.hpp
        include/ApaInputValidation.hpp
        include/ApaDecisionSupport.hpp
        include/ApaSystemSupport.hpp
        include/ApaRecoverySupport.hpp
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/apa")
endif()
