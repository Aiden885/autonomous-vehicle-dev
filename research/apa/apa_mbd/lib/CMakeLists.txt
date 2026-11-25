include(GNUInstallDirs)

# 公共基类与公共类型定义，使用方直接包含 FuncModule.hpp 与 ApaTypes.hpp
if(NOT TARGET apa::FuncModule)
    add_library(FuncModule INTERFACE)
    add_library(apa::FuncModule ALIAS FuncModule)
    target_compile_features(FuncModule INTERFACE cxx_std_20)
    target_include_directories(FuncModule INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/apa>)
    
    # GCC < 10 在 C++20 模式下需显式开启 -fconcepts 支持 concept ModuleTraits
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10)
        target_compile_options(FuncModule INTERFACE -fconcepts)
    endif()

    install(FILES include/FuncModule.hpp include/ApaTypes.hpp include/ApaStaticSweep.hpp
        include/ApaNativeCandidate.hpp include/ApaNativePathAssembly.hpp include/ApaNativePlanningTypes.hpp
        include/ApaPlanningDiagnostics.hpp
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/apa")
endif()
