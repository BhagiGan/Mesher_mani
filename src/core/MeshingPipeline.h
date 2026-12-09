#pragma once

#include "core/CgnsExporter.h"
#include "core/Mesh1D2D.h"
#include "core/MeshQuality.h"
#include "core/MeshRepair.h"

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

struct MeshSceneSnapshot
{
    std::string sourceLabel;
    std::vector<Eigen::Vector3d> points;

    // 1D elements
    std::vector<std::array<int, 2>> bars;             // BAR_2

    // 2D / Boundary surface elements
    std::vector<std::array<int, 3>> surfaceTriangles; // TRI_3
    std::vector<int> surfaceFaceIds;
    std::vector<std::array<int, 4>> surfaceQuads;     // QUAD_4
    std::vector<int> surfaceQuadFaceIds;

    std::vector<std::string> faceLabels;
    std::vector<double> faceAreas;

    // 3D elements
    std::vector<std::array<int, 4>> tets;             // TETRA_4
    std::vector<std::array<int, 6>> prisms;           // PENTA_6
    std::vector<std::array<int, 8>> hexes;            // HEXA_8
    std::vector<CgnsBoundaryPatch> patches;
    std::vector<CgnsSolutionFieldData> solutionFields;

    bool is1DMesh = false;
    bool is2DShellMesh = false;
    Mesh1DQualityReport quality1D;
    Mesh2DQualityReport quality2D;
    TetQualityReport qualityReport;
    int sharedChtNodes = 0;
    int invertedPrismsOrHexes = 0;
    double physicalYPlusHeightMm = 0.0;
    double requestedYPlus = 0.0;
    double achievedYPlus = 0.0;
    bool yPlusClamped = false;
    SurfaceTopologyReport topology;
    MeshBoundsInfo bounds;
    std::vector<double> vertexQualityBadness;
    std::string summaryText;
};

struct NetgenMeshSettings
{
    double maxh = 12.0;
    double minh = 1.0;
    double grading = 0.2;
    double fineness = 0.45;
    double elementsPerEdge = 2.0;
    double elementsPerCurve = 2.0;
    bool overrideSizeBounds = false;
    bool enableFunnelRefinement = true;
    double funnelBoxH = 2.5;
    bool useLocalBox = false;
    std::array<double, 3> localBoxMin{0.0, 0.0, 0.0};
    std::array<double, 3> localBoxMax{10.0, 10.0, 10.0};
};

/**
 * @brief Thread-safe facade orchestrating 1D edge/beam meshing, 2D quad/tri shell meshing,
 * 3D tet/MMG/BL/TFI meshing, Eigen quality checks, and CGNS export.
 */
class MeshingPipeline
{
public:
    static bool createDefaultDuctStep(const std::string& stepPath, std::string* errMsg = nullptr);

    /// Load and tessellate a CAD/STL file for immediate 3D viewport preview and topology checks.
    static bool importCadPreview(
        const std::string& cadPath,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    /// Discretize CAD topological edges into connected 1D BAR_2 beam elements.
    static bool runCadTo1dBeamMesh(
        const std::string& cadPath,
        double targetSegLength,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    /// Generate standalone 2D TRI_3 / QUAD_4 shell mesh (no volume meshing).
    static bool runCadTo2dShellMesh(
        const std::string& cadPath,
        bool quadDominated,
        const NetgenMeshSettings& settings,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    /// Generate 3D volume tetrahedral mesh (.step/.igs/.brep/.stl).
    static bool runCadToNetgen(
        const std::string& cadPath,
        const NetgenMeshSettings& settings,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    /// Import an external mesh (.cgns, .msh, .bdf/.fem/.nas, .su2, .inp, .vtk/.vtu, .mesh, .vol, .stl, .obj) without re-meshing.
    static bool importExternalMesh(
        const std::string& meshPath,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    static bool runMmgAdaptation(
        const MeshSceneSnapshot& inputScene,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    static bool runMmgAdaptationWithTarget(
        const MeshSceneSnapshot& inputScene,
        double targetEdgeSize,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    static bool runBoundaryLayerPrisms(
        const MeshSceneSnapshot& inputScene,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    static bool runBoundaryLayerPrismsWithSettings(
        const MeshSceneSnapshot& inputScene,
        double fluidDensity,
        double flowVelocity,
        double dynamicViscosity,
        double refLength,
        double targetYPlus,
        int numLayers,
        double growthRatio,
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr,
        double minFirstLayerHeightMm = 0.02,
        double maxFirstLayerHeightMm = 5.0);

    /// Stitch and auto-heal CAD B-Rep surfaces (.step/.igs/.brep) using OCCT ShapeFix + Sewing.
    static bool healAndSewCad(
        const std::string& inputCadPath,
        const std::string& outputBrepPath,
        double tolerance,
        std::string& reportSummary,
        std::string* errMsg = nullptr);

    /// Merge coincident mesh vertices within tolerance and refresh topology diagnostics.
    static bool mergeCoincidentNodes(
        const MeshSceneSnapshot& inputScene,
        double tolerance,
        MeshSceneSnapshot& outScene,
        int& outMergedCount,
        std::string* errMsg = nullptr);

    /// Smooth 2D surface mesh interior vertices while preserving boundary & feature seams.
    static bool smoothSurfaceScene(
        const MeshSceneSnapshot& inputScene,
        int iterations,
        double relaxation,
        MeshSceneSnapshot& outScene,
        int& outSmoothedCount,
        std::string* errMsg = nullptr);

    static bool runStructuredTfiCht(
        MeshSceneSnapshot& outScene,
        std::string* errMsg = nullptr);

    static std::vector<CgnsBoundaryPatch> classifyBoundaryPatches(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& triangles,
        const std::vector<int>& faceIds,
        bool ductDomain = true);

    static bool exportCgns(
        const MeshSceneSnapshot& scene,
        const std::string& cgnsPath,
        std::string* errMsg = nullptr);

    /// Export 1D/2D/3D mesh by file extension (.cgns, .msh, .fem/.bdf/.nas, .su2, .inp, .vtu, .mesh, .stl, .obj).
    static bool exportMesh(
        const MeshSceneSnapshot& scene,
        const std::string& filePath,
        std::string* errMsg = nullptr);
};
