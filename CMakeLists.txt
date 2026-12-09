cmake_minimum_required(VERSION 3.20)
project(Mesher_mani LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ENABLE_MESH_SPIKE "Build OpenCASCADE/Netgen/Eigen3/CGNS CLI spike target" OFF)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets OpenGL OpenGLWidgets Test)

qt_standard_project_setup()

qt_add_executable(Mesher_mani
    main.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui
    src/core/SolverProfile.h
    src/core/SolverProfile.cpp
    src/core/SimulationTimelineController.h
    src/core/SimulationTimelineController.cpp
    src/core/ModelBrowserModel.h
    src/core/ModelBrowserModel.cpp
    src/ui/RibbonBar.h
    src/ui/RibbonBar.cpp
    src/ui/GlobalSearchBar.h
    src/ui/GlobalSearchBar.cpp
    src/viewports/Viewport3DWidget.h
    src/viewports/Viewport3DWidget.cpp
    src/viewports/XYPlotWidget.h
    src/viewports/XYPlotWidget.cpp
    src/viewports/TimelineBar.h
    src/viewports/TimelineBar.cpp
)

target_include_directories(Mesher_mani
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(Mesher_mani
    PRIVATE
        Qt6::Core
        Qt6::Widgets
        Qt6::OpenGL
        Qt6::OpenGLWidgets
)

if(ENABLE_MESH_SPIKE)
    find_package(OpenCASCADE CONFIG REQUIRED)
    find_package(Netgen CONFIG REQUIRED)
    find_package(Eigen3 CONFIG REQUIRED)
    find_package(cgns CONFIG REQUIRED)
    find_package(GTest CONFIG REQUIRED)
    find_package(mmg CONFIG REQUIRED PATHS "C:/Users/bhagi/mmg_installed_rel")

    target_sources(Mesher_mani PRIVATE
        src/ui/BoundaryConditionDialog.h
        src/ui/BoundaryConditionDialog.cpp
        src/ui/MeshSettingsDialog.h
        src/ui/MeshSettingsDialog.cpp
        src/core/BoundaryLayerMesher.h
        src/core/BoundaryLayerMesher.cpp
        src/core/CgnsExporter.h
        src/core/CgnsExporter.cpp
        src/core/Mesh1D2D.h
        src/core/Mesh1D2D.cpp
        src/core/MeshExporter.h
        src/core/MeshExporter.cpp
        src/core/MeshImporter.h
        src/core/MeshImporter.cpp
        src/core/MeshQuality.h
        src/core/MeshQuality.cpp
        src/core/MeshRepair.h
        src/core/MeshRepair.cpp
        src/core/MeshingPipeline.h
        src/core/MeshingPipeline.cpp
        src/core/MmgRemesher.h
        src/core/MmgRemesher.cpp
        src/core/ShipBoundaryAssigner.h
        src/core/ShipBoundaryAssigner.cpp
        src/core/StructuredTfiMesher.h
        src/core/StructuredTfiMesher.cpp
    )
    target_compile_definitions(Mesher_mani PRIVATE MESHER_HAS_BACKEND OCCGEOMETRY)
    target_include_directories(Mesher_mani PRIVATE ${OpenCASCADE_INCLUDE_DIR})
    target_link_libraries(Mesher_mani PRIVATE
        ${OpenCASCADE_LIBRARIES}
        nglib
        Eigen3::Eigen
        Mmg::libmmg3d_so
        $<IF:$<TARGET_EXISTS:CGNS::cgns_shared>,CGNS::cgns_shared,CGNS::cgns_static>
    )
    add_custom_command(TARGET Mesher_mani POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:Mmg::libmmg3d_so>
            $<TARGET_FILE_DIR:Mesher_mani>
    )

    add_executable(mesh_spike
        mesh_spike.cpp
        src/core/BoundaryLayerMesher.h
        src/core/BoundaryLayerMesher.cpp
        src/core/CgnsExporter.h
        src/core/CgnsExporter.cpp
        src/core/MeshQuality.h
        src/core/MeshQuality.cpp
        src/core/MmgRemesher.h
        src/core/MmgRemesher.cpp
        src/core/ShipBoundaryAssigner.h
        src/core/ShipBoundaryAssigner.cpp
        src/core/StructuredTfiMesher.h
        src/core/StructuredTfiMesher.cpp
    )
    target_compile_definitions(mesh_spike PRIVATE OCCGEOMETRY)
    target_include_directories(mesh_spike PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCASCADE_INCLUDE_DIR}
    )
    target_link_libraries(mesh_spike PRIVATE
        ${OpenCASCADE_LIBRARIES}
        nglib
        Eigen3::Eigen
        Mmg::libmmg3d_so
        $<IF:$<TARGET_EXISTS:CGNS::cgns_shared>,CGNS::cgns_shared,CGNS::cgns_static>
    )
    add_custom_command(TARGET mesh_spike POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:Mmg::libmmg3d_so>
            $<TARGET_FILE_DIR:mesh_spike>
    )

    enable_testing()
    add_executable(mesh_quality_tests
        tests/MeshQualityTests.cpp
        src/core/BoundaryLayerMesher.h
        src/core/BoundaryLayerMesher.cpp
        src/core/CgnsExporter.h
        src/core/CgnsExporter.cpp
        src/core/Mesh1D2D.h
        src/core/Mesh1D2D.cpp
        src/core/MeshExporter.h
        src/core/MeshExporter.cpp
        src/core/MeshImporter.h
        src/core/MeshImporter.cpp
        src/core/MeshQuality.h
        src/core/MeshQuality.cpp
        src/core/MeshRepair.h
        src/core/MeshRepair.cpp
        src/core/MmgRemesher.h
        src/core/MmgRemesher.cpp
        src/core/ShipBoundaryAssigner.h
        src/core/ShipBoundaryAssigner.cpp
        src/core/StructuredTfiMesher.h
        src/core/StructuredTfiMesher.cpp
    )
    target_include_directories(mesh_quality_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(mesh_quality_tests PRIVATE
        Eigen3::Eigen
        Mmg::libmmg3d_so
        $<IF:$<TARGET_EXISTS:CGNS::cgns_shared>,CGNS::cgns_shared,CGNS::cgns_static>
        GTest::gtest_main
    )
    add_custom_command(TARGET mesh_quality_tests POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:Mmg::libmmg3d_so>
            $<TARGET_FILE_DIR:mesh_quality_tests>
    )
    add_test(NAME MeshQualityTests COMMAND mesh_quality_tests)

    add_executable(ui_qt_tests
        tests/UiQtTests.cpp
        mainwindow.cpp
        mainwindow.h
        mainwindow.ui
        src/core/SolverProfile.h
        src/core/SolverProfile.cpp
        src/core/SimulationTimelineController.h
        src/core/SimulationTimelineController.cpp
        src/core/ModelBrowserModel.h
        src/core/ModelBrowserModel.cpp
        src/ui/RibbonBar.h
        src/ui/RibbonBar.cpp
        src/ui/GlobalSearchBar.h
        src/ui/GlobalSearchBar.cpp
        src/ui/MeshSettingsDialog.h
        src/ui/MeshSettingsDialog.cpp
        src/ui/BoundaryConditionDialog.h
        src/ui/BoundaryConditionDialog.cpp
        src/viewports/Viewport3DWidget.h
        src/viewports/Viewport3DWidget.cpp
        src/viewports/XYPlotWidget.h
        src/viewports/XYPlotWidget.cpp
        src/viewports/TimelineBar.h
        src/viewports/TimelineBar.cpp
        src/core/BoundaryLayerMesher.h
        src/core/BoundaryLayerMesher.cpp
        src/core/CgnsExporter.h
        src/core/CgnsExporter.cpp
        src/core/Mesh1D2D.h
        src/core/Mesh1D2D.cpp
        src/core/MeshExporter.h
        src/core/MeshExporter.cpp
        src/core/MeshImporter.h
        src/core/MeshImporter.cpp
        src/core/MeshQuality.h
        src/core/MeshQuality.cpp
        src/core/MeshRepair.h
        src/core/MeshRepair.cpp
        src/core/MeshingPipeline.h
        src/core/MeshingPipeline.cpp
        src/core/MmgRemesher.h
        src/core/MmgRemesher.cpp
        src/core/ShipBoundaryAssigner.h
        src/core/ShipBoundaryAssigner.cpp
        src/core/StructuredTfiMesher.h
        src/core/StructuredTfiMesher.cpp
    )
    target_compile_definitions(ui_qt_tests PRIVATE MESHER_HAS_BACKEND OCCGEOMETRY)
    target_include_directories(ui_qt_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCASCADE_INCLUDE_DIR}
    )
    target_link_libraries(ui_qt_tests PRIVATE
        Qt6::Core
        Qt6::Widgets
        Qt6::OpenGL
        Qt6::OpenGLWidgets
        Qt6::Test
        ${OpenCASCADE_LIBRARIES}
        nglib
        Eigen3::Eigen
        Mmg::libmmg3d_so
        $<IF:$<TARGET_EXISTS:CGNS::cgns_shared>,CGNS::cgns_shared,CGNS::cgns_static>
    )
    set_target_properties(ui_qt_tests PROPERTIES WIN32_EXECUTABLE FALSE)
    add_custom_command(TARGET ui_qt_tests POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:Qt6::Test>
            $<TARGET_FILE_DIR:ui_qt_tests>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_FILE:Mmg::libmmg3d_so>
            $<TARGET_FILE_DIR:ui_qt_tests>
    )
    add_test(NAME UiQtTests COMMAND ui_qt_tests)
endif()

install(TARGETS Mesher_mani
    BUNDLE DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

qt_generate_deploy_app_script(
    TARGET Mesher_mani
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})
