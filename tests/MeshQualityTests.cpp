#include <gtest/gtest.h>

#include "core/BoundaryLayerMesher.h"
#include "core/CgnsExporter.h"
#include "core/Mesh1D2D.h"
#include "core/MeshExporter.h"
#include "core/MeshImporter.h"
#include "core/MeshQuality.h"
#include "core/MeshRepair.h"
#include "core/MmgRemesher.h"
#include "core/ShipBoundaryAssigner.h"
#include "core/StructuredTfiMesher.h"
#include <cgnslib.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>

namespace {

std::vector<Eigen::Vector3d> makeEquilateralTet()
{
    const double s3 = std::sqrt(3.0);
    const double s6 = std::sqrt(6.0);
    return {
        {0.0, 0.0, 0.0},
        {1.0, 0.0, 0.0},
        {0.5, s3 / 2.0, 0.0},
        {0.5, s3 / 6.0, s6 / 3.0}
    };
}

} // namespace

TEST(MeshQualityTests, EquilateralTetHasIdealMetrics)
{
    const auto pts = makeEquilateralTet();
    const TetElementMetrics m = MeshQualityAnalyzer::evaluateTet(pts[0], pts[1], pts[2], pts[3]);

    EXPECT_GT(m.signedVolume, 0.0);
    EXPECT_NEAR(m.scaledJacobian, 1.0, 1e-6);
    EXPECT_NEAR(m.aspectRatio, 1.0, 1e-6);
    EXPECT_NEAR(m.skewness, 0.0, 1e-6);
}

TEST(MeshQualityTests, InvertedTetDetectsNegativeDeterminant)
{
    const auto pts = makeEquilateralTet();
    // Swap p2 and p3 to invert orientation
    const TetQualityReport report = MeshQualityAnalyzer::evaluateMesh(pts, {{0, 1, 3, 2}});

    EXPECT_EQ(report.tetCount, 1);
    EXPECT_EQ(report.invertedCount, 1);
    EXPECT_LT(report.minScaledJacobian, 0.0);
}

TEST(MeshQualityTests, StretchedSliverDegradesAspectRatioAndSkewness)
{
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0},
        {20.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 0.5}
    };
    const TetElementMetrics m = MeshQualityAnalyzer::evaluateTet(pts[0], pts[1], pts[2], pts[3]);

    EXPECT_GT(m.signedVolume, 0.0);
    EXPECT_GT(m.aspectRatio, 10.0);
    EXPECT_GT(m.skewness, 0.8);
}

TEST(MeshQualityTests, AdjacentTetsComputePositiveOrthogonality)
{
    const auto base = makeEquilateralTet();
    // Reflect apex across the bottom z=0 face to form two symmetric tets sharing (0,1,2)
    std::vector<Eigen::Vector3d> pts = base;
    pts.push_back({base[3].x(), base[3].y(), -base[3].z()});

    const TetQualityReport report = MeshQualityAnalyzer::evaluateMesh(
        pts,
        {{0, 1, 2, 3}, {0, 2, 1, 4}});

    EXPECT_EQ(report.invertedCount, 0);
    EXPECT_EQ(report.interiorFaceCount, 1);
    EXPECT_NEAR(report.minOrthogonality, 1.0, 1e-6);
}

TEST(MeshQualityTests, MmgRemesherImprovesStretchedBoxAndKeepsZeroInverted)
{
    // Build a stretched 20 x 2 x 2 box split into 5 high-aspect-ratio tetrahedra
    MmgMeshData input;
    input.points = {
        {0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {20.0, 2.0, 0.0}, {0.0, 2.0, 0.0},
        {0.0, 0.0, 2.0}, {20.0, 0.0, 2.0}, {20.0, 2.0, 2.0}, {0.0, 2.0, 2.0}
    };
    // Standard 5-tet decomposition of a hexahedron (all positive Jacobian)
    input.tets = {
        {0, 1, 3, 4},
        {1, 2, 3, 6},
        {1, 4, 5, 6},
        {3, 4, 6, 7},
        {1, 3, 4, 6}
    };

    const TetQualityReport before = MeshQualityAnalyzer::evaluateMesh(input.points, input.tets);
    EXPECT_EQ(before.invertedCount, 0);
    EXPECT_GT(before.maxAspectRatio, 5.0);

    std::vector<double> targetSizes(input.points.size(), 2.0);
    MmgRemeshOptions opts;
    opts.hmin = 0.5;
    opts.hmax = 3.0;
    opts.hgrad = 1.2;

    MmgMeshData output;
    ASSERT_TRUE(MmgRemesher::remesh(input, targetSizes, opts, output));
    ASSERT_GT(output.tets.size(), input.tets.size());

    const TetQualityReport after = MeshQualityAnalyzer::evaluateMesh(output.points, output.tets);
    EXPECT_EQ(after.invertedCount, 0);
    EXPECT_LT(after.avgAspectRatio, before.avgAspectRatio);
    EXPECT_GT(after.minScaledJacobian, before.minScaledJacobian);
}

TEST(MeshQualityTests, CgnsExporterWritesValidZoneSectionsAndBoundaryConditions)
{
    const auto pts = makeEquilateralTet();
    const std::vector<std::array<int, 4>> tets = {{0, 1, 2, 3}};
    const std::vector<CgnsBoundaryPatch> patches = {
        {"inlet", CgnsBcKind::Inflow, {{0, 2, 1}}, {}},
        {"wall", CgnsBcKind::Wall, {{0, 1, 3}, {1, 2, 3}, {2, 0, 3}}, {}}
    };

    const std::filesystem::path outPath = std::filesystem::temp_directory_path() / "mesher_mani_test.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportUnstructuredMesh(
        outPath.string(), "Base", "Zone1", pts, tets, patches, &err)) << err;

    int fn = 0;
    ASSERT_EQ(cg_open(outPath.string().c_str(), CG_MODE_READ, &fn), CG_OK);
    int nZones = 0, nSections = 0, nBocos = 0;
    ASSERT_EQ(cg_nzones(fn, 1, &nZones), CG_OK);
    ASSERT_EQ(cg_nsections(fn, 1, 1, &nSections), CG_OK);
    ASSERT_EQ(cg_nbocos(fn, 1, 1, &nBocos), CG_OK);
    EXPECT_EQ(nZones, 1);
    EXPECT_EQ(nSections, 3); // 1 TETRA_4 + 2 TRI_3 patches
    EXPECT_EQ(nBocos, 2);
    cg_close(fn);
    std::filesystem::remove(outPath);
}

TEST(MeshQualityTests, FirstLayerHeightScalesWithYPlusAndVelocity)
{
    const double dy1 = BoundaryLayerMesher::computeFirstLayerHeight(1025.0, 5.0, 1.08e-3, 1.0, 1.0);
    const double dy2 = BoundaryLayerMesher::computeFirstLayerHeight(1025.0, 5.0, 1.08e-3, 1.0, 2.0);
    const double dyFast = BoundaryLayerMesher::computeFirstLayerHeight(1025.0, 15.0, 1.08e-3, 1.0, 1.0);

    EXPECT_GT(dy1, 0.0);
    EXPECT_LT(dy1, 1e-4); // Sub-millimeter y+ ~ 1 in marine water flow
    EXPECT_NEAR(dy2 / dy1, 2.0, 1e-6);
    EXPECT_LT(dyFast, dy1);
}

TEST(MeshQualityTests, PrismExtrusionProducesPositiveVolumePenta6AndClampsThinGaps)
{
    // Two opposing parallel wall plates separated by only 1.0 mm (thin gap!)
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 10.0, 0.0}, {0.0, 10.0, 0.0},
        {0.0, 0.0, 1.0}, {10.0, 0.0, 1.0}, {10.0, 10.0, 1.0}, {0.0, 10.0, 1.0}
    };
    const std::vector<std::array<int, 3>> wallTris = {
        {0, 1, 2}, {0, 2, 3},
        {4, 6, 5}, {4, 7, 6}
    };

    BoundaryLayerParams params;
    params.firstLayerHeight = 0.2;
    params.growthRatio = 1.25;
    params.numLayers = 5; // Nominal sum ~ 1.64 mm > 1.0 mm gap -> must clamp!
    params.gapSafetyFactor = 0.35;

    const BoundaryLayerResult bl = BoundaryLayerMesher::extrudePrismLayers(
        pts, wallTris, Eigen::Vector3d(5.0, 5.0, 0.5), params);

    EXPECT_EQ(bl.prisms.size(), wallTris.size() * params.numLayers);
    EXPECT_EQ(bl.invertedPrisms, 0);
    EXPECT_GT(bl.collapsedOrClampedVertices, 0);
}

TEST(MeshQualityTests, D2StaggeredCloseParallelWallsStopBeforeMidGap)
{
    // Bottom wall has an interior vertex at (10,10,0); top wall corners are at (0,0,1)..(20,20,1)
    // Euclidean vertex distance from (10,10,0) to top corners is ~14.18, while normal gap is only 1.0!
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {20.0, 20.0, 0.0}, {0.0, 20.0, 0.0}, {10.0, 10.0, 0.0},
        {0.0, 0.0, 1.0}, {20.0, 0.0, 1.0}, {20.0, 20.0, 1.0}, {0.0, 20.0, 1.0}
    };
    const std::vector<std::array<int, 3>> wallTris = {
        {0, 1, 4}, {1, 2, 4}, {2, 3, 4}, {3, 0, 4},
        {5, 7, 6}, {5, 8, 7}
    };

    BoundaryLayerParams params;
    params.firstLayerHeight = 0.25;
    params.growthRatio = 1.2;
    params.numLayers = 5; // Nominal sum ~ 1.86 > 1.0 gap
    params.gapSafetyFactor = 0.35;

    const BoundaryLayerResult bl = BoundaryLayerMesher::extrudePrismLayers(
        pts, wallTris, Eigen::Vector3d(10.0, 10.0, 0.5), params);

    ASSERT_EQ(bl.prisms.size(), wallTris.size() * params.numLayers);
    EXPECT_EQ(bl.invertedPrisms, 0);
    // The cap triangle from bottom interior vertex (z=0) must remain strictly below mid-gap z=0.5
    double maxBottomCapZ = -1.0;
    for (size_t ti = 0; ti < 4; ++ti) {
        const auto& cap = bl.capTriangles[ti];
        for (int vi : cap)
            maxBottomCapZ = std::max(maxBottomCapZ, bl.points[static_cast<size_t>(vi)].z());
    }
    EXPECT_LT(maxBottomCapZ, 0.5);
}

TEST(MeshQualityTests, StructuredTfiGeneratesConformalFluidSolidChtHexa8)
{
    TfiBlockSpec spec;
    spec.lengthX = 60.0;
    spec.widthY = 20.0;
    spec.zMin = 0.0;
    spec.zMax = 10.0;
    spec.outletScaleYZ = 0.8;
    spec.nx = 6;
    spec.ny = 4;
    spec.nz = 4;

    const HexMeshData hex = StructuredTfiMesher::generateConformalFluidSolidDuct(spec, 3.0, 2);

    EXPECT_EQ(hex.invertedHexes, 0);
    EXPECT_EQ(hex.fluidHexes.size(), 6u * 4u * 4u);
    EXPECT_EQ(hex.solidHexes.size(), 6u * 4u * 2u);
    EXPECT_EQ(hex.sharedInterfaceNodes, (6 + 1) * (4 + 1));
    EXPECT_EQ(hex.chtInterfaceQuads.size(), 6u * 4u);

    // Verify fluid top hexes and solid bottom hexes share exact CHT interface vertex IDs
    const int strideK = (spec.nx + 1) * (spec.ny + 1);
    EXPECT_EQ(hex.fluidHexes.back()[7], hex.solidHexes[spec.nx * spec.ny - 1][3]);
    EXPECT_EQ(hex.chtInterfaceQuads.front()[0], spec.nz * strideK);
}

TEST(MeshQualityTests, D3StructuredChtAllBoundaryPatchesOutwardNormalsAndRoundTrip)
{
    TfiBlockSpec spec;
    spec.lengthX = 60.0;
    spec.widthY = 20.0;
    spec.zMin = 0.0;
    spec.zMax = 10.0;
    spec.outletScaleYZ = 0.8;
    spec.nx = 4;
    spec.ny = 3;
    spec.nz = 3;
    const int solidNz = 2;

    const HexMeshData hex = StructuredTfiMesher::generateConformalFluidSolidDuct(spec, 3.0, solidNz);
    EXPECT_EQ(hex.invertedHexes, 0);

    // Check D3(a): inlet normals must point -X, outlet normals must point +X
    auto quadNormal = [&](const std::array<int, 4>& q) {
        const Eigen::Vector3d e1 = hex.points[static_cast<size_t>(q[1])] - hex.points[static_cast<size_t>(q[0])];
        const Eigen::Vector3d e2 = hex.points[static_cast<size_t>(q[2])] - hex.points[static_cast<size_t>(q[0])];
        return e1.cross(e2).normalized();
    };
    for (const auto& q : hex.inletQuads)
        EXPECT_LT(quadNormal(q).x(), -0.99);
    for (const auto& q : hex.outletQuads)
        EXPECT_GT(quadNormal(q).x(), 0.99);

    // Collect every face across fluidHexes + solidHexes
    std::vector<std::array<int, 8>> allHexes = hex.fluidHexes;
    allHexes.insert(allHexes.end(), hex.solidHexes.begin(), hex.solidHexes.end());
    for (const auto& h : allHexes)
        EXPECT_GT(StructuredTfiMesher::computeHexVolume(hex.points, h), 0.0);

    auto canonicalQuad = [](std::array<int, 4> q) {
        std::sort(q.begin(), q.end());
        return q;
    };
    std::map<std::array<int, 4>, int> faceUseCount;
    for (const auto& h : allHexes) {
        const std::array<int, 4> faces[6] = {
            {h[0], h[3], h[2], h[1]},
            {h[4], h[5], h[6], h[7]},
            {h[0], h[1], h[5], h[4]},
            {h[1], h[2], h[6], h[5]},
            {h[2], h[3], h[7], h[6]},
            {h[3], h[0], h[4], h[7]}
        };
        for (const auto& f : faces)
            ++faceUseCount[canonicalQuad(f)];
    }

    int exteriorCount = 0;
    int interiorCount = 0;
    for (const auto& kv : faceUseCount) {
        if (kv.second == 1)
            ++exteriorCount;
        else if (kv.second == 2)
            ++interiorCount;
        else
            FAIL() << "Face shared by unexpected cell count: " << kv.second;
    }

    const int nzTotal = spec.nz + solidNz;
    const int expectedExt = 2 * (spec.nx * spec.ny + spec.ny * nzTotal + spec.nx * nzTotal);
    const int expectedInt = 3 * spec.nx * spec.ny * nzTotal - expectedExt / 2;
    EXPECT_EQ(exteriorCount, expectedExt);
    EXPECT_EQ(interiorCount, expectedInt);

    // Build cell-centroid lookup per canonical face so we can verify outward normal of every exterior quad
    std::map<std::array<int, 4>, Eigen::Vector3d> extFaceHexCenter;
    for (const auto& h : allHexes) {
        Eigen::Vector3d hc = Eigen::Vector3d::Zero();
        for (int vi : h)
            hc += hex.points[static_cast<size_t>(vi)];
        hc /= 8.0;
        const std::array<int, 4> faces[6] = {
            {h[0], h[3], h[2], h[1]},
            {h[4], h[5], h[6], h[7]},
            {h[0], h[1], h[5], h[4]},
            {h[1], h[2], h[6], h[5]},
            {h[2], h[3], h[7], h[6]},
            {h[3], h[0], h[4], h[7]}
        };
        for (const auto& f : faces) {
            const auto key = canonicalQuad(f);
            if (faceUseCount[key] == 1)
                extFaceHexCenter[key] = hc;
        }
    }

    const std::vector<CgnsBoundaryPatch> exteriorPatches = {
        {"inlet", CgnsBcKind::Inflow, {}, hex.inletQuads},
        {"outlet", CgnsBcKind::Outflow, {}, hex.outletQuads},
        {"fluid_bottom_wall", CgnsBcKind::Wall, {}, hex.fluidBottomQuads},
        {"fluid_side_walls", CgnsBcKind::Wall, {}, hex.fluidSideQuads},
        {"solid_outer_wall", CgnsBcKind::Wall, {}, hex.solidOuterQuads},
        {"solid_side_walls", CgnsBcKind::Wall, {}, hex.solidSideQuads},
        {"solid_end_walls", CgnsBcKind::Wall, {}, hex.solidEndQuads}
    };

    std::map<std::array<int, 4>, int> patchCoverCount;
    for (const auto& patch : exteriorPatches) {
        for (const auto& q : patch.quads) {
            const auto key = canonicalQuad(q);
            ASSERT_EQ(faceUseCount[key], 1) << "Non-exterior face in patch " << patch.name;
            ++patchCoverCount[key];
            const Eigen::Vector3d qc = 0.25 * (
                hex.points[static_cast<size_t>(q[0])] + hex.points[static_cast<size_t>(q[1])] +
                hex.points[static_cast<size_t>(q[2])] + hex.points[static_cast<size_t>(q[3])]);
            const Eigen::Vector3d outVec = qc - extFaceHexCenter[key];
            EXPECT_GT(quadNormal(q).dot(outVec), 0.0) << "Inward normal in patch " << patch.name;
        }
    }

    EXPECT_EQ(patchCoverCount.size(), static_cast<size_t>(expectedExt));
    for (const auto& kv : patchCoverCount)
        EXPECT_EQ(kv.second, 1);

    // Export then re-read CGNS round-trip preserving all hexes and boundary patches
    CgnsMixedVolumeData vol;
    vol.hexes = allHexes;
    const std::filesystem::path cgnsPath = std::filesystem::temp_directory_path() / "mesher_mani_d3_cht.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportMixedMesh(
        cgnsPath.string(), "BaseCHT", "ZoneCHT", hex.points, vol, exteriorPatches, &err)) << err;

    ImportedMeshData reimported;
    ASSERT_TRUE(MeshImporter::importFile(cgnsPath.string(), reimported, &err)) << err;
    EXPECT_EQ(reimported.points.size(), hex.points.size());
    EXPECT_EQ(reimported.hexes.size(), allHexes.size());
    EXPECT_EQ(reimported.patches.size(), exteriorPatches.size());
    std::filesystem::remove(cgnsPath);
}

TEST(MeshQualityTests, Mesh1DBarQualityAndCgnsExport)
{
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0},
        {5.0, 0.0, 0.0},
        {5.0, 10.0, 0.0}
    };
    const std::vector<std::array<int, 2>> bars = {{0, 1}, {1, 2}};

    const Mesh1DQualityReport q = Mesh1D2DQuality::evaluate1D(pts, bars);
    EXPECT_EQ(q.barCount, 2);
    EXPECT_EQ(q.zeroLengthCount, 0);
    EXPECT_NEAR(q.minLength, 5.0, 1e-6);
    EXPECT_NEAR(q.maxLength, 10.0, 1e-6);
    EXPECT_NEAR(q.lengthRatio, 2.0, 1e-6);

    CgnsMixedVolumeData vol;
    vol.bars = bars;
    const std::filesystem::path outPath = std::filesystem::temp_directory_path() / "mesher_mani_1d_test.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportMixedMesh(outPath.string(), "Base1D", "Frame", pts, vol, {}, &err)) << err;

    int fn = 0;
    ASSERT_EQ(cg_open(outPath.string().c_str(), CG_MODE_READ, &fn), CG_OK);
    int cellDim = 0, physDim = 0, nSections = 0;
    char baseName[64] = {};
    ASSERT_EQ(cg_base_read(fn, 1, baseName, &cellDim, &physDim), CG_OK);
    ASSERT_EQ(cg_nsections(fn, 1, 1, &nSections), CG_OK);
    EXPECT_EQ(cellDim, 1);
    EXPECT_EQ(physDim, 3);
    EXPECT_EQ(nSections, 1);
    cg_close(fn);
    std::filesystem::remove(outPath);
}

TEST(MeshQualityTests, Mesh2DQuadTriQualityAndCgnsExport)
{
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0},
        {1.0, 0.0, 0.0},
        {1.0, 1.0, 0.2}, // Out-of-plane warp
        {0.0, 1.0, 0.0},
        {2.0, 0.0, 0.0}
    };
    const std::vector<std::array<int, 4>> quads = {{0, 1, 2, 3}};
    const std::vector<std::array<int, 3>> tris = {{1, 4, 2}};

    const Mesh2DQualityReport q = Mesh1D2DQuality::evaluate2D(pts, tris, quads);
    EXPECT_EQ(q.quadCount, 1);
    EXPECT_EQ(q.triCount, 1);
    EXPECT_EQ(q.degenerateCount, 0);
    EXPECT_GT(q.maxWarpageDeg, 10.0);

    CgnsMixedVolumeData vol;
    vol.shellTris = tris;
    vol.shellQuads = quads;
    const std::filesystem::path outPath = std::filesystem::temp_directory_path() / "mesher_mani_2d_test.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportMixedMesh(outPath.string(), "Base2D", "Shell", pts, vol, {}, &err)) << err;

    int fn = 0;
    ASSERT_EQ(cg_open(outPath.string().c_str(), CG_MODE_READ, &fn), CG_OK);
    int cellDim = 0, physDim = 0, nSections = 0;
    char baseName[64] = {};
    ASSERT_EQ(cg_base_read(fn, 1, baseName, &cellDim, &physDim), CG_OK);
    ASSERT_EQ(cg_nsections(fn, 1, 1, &nSections), CG_OK);
    EXPECT_EQ(cellDim, 2);
    EXPECT_EQ(physDim, 3);
    EXPECT_EQ(nSections, 2); // ShellTriangles + ShellQuads
    cg_close(fn);
    std::filesystem::remove(outPath);
}

TEST(MeshQualityTests, CgnsImportRoundTripPreservesElementsAndBoundaryPatches)
{
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.5, 1.0, 0.0}, {0.5, 0.5, 1.0}, {0.5, 0.5, -1.0}
    };
    CgnsMixedVolumeData vol;
    vol.tets = {{0, 1, 2, 3}, {0, 2, 1, 4}};
    const std::vector<CgnsBoundaryPatch> patches = {
        {"inlet", CgnsBcKind::Inflow, {{0, 1, 3}}, {}},
        {"outlet", CgnsBcKind::Outflow, {{1, 2, 3}}, {}},
        {"duct_wall", CgnsBcKind::Wall, {{0, 2, 4}, {0, 1, 4}}, {}}
    };

    const std::filesystem::path cgnsPath = std::filesystem::temp_directory_path() / "mesher_mani_roundtrip.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportMixedMesh(cgnsPath.string(), "Base", "Zone1", pts, vol, patches, &err)) << err;

    ImportedMeshData imported;
    ASSERT_TRUE(MeshImporter::importFile(cgnsPath.string(), imported, &err)) << err;
    EXPECT_EQ(imported.formatName, "CGNS");
    EXPECT_EQ(imported.points.size(), pts.size());
    EXPECT_EQ(imported.tets.size(), vol.tets.size());
    EXPECT_EQ(imported.surfaceTriangles.size(), 4u);
    ASSERT_EQ(imported.patches.size(), 3u);
    EXPECT_EQ(imported.patches[0].name, "inlet");
    EXPECT_EQ(imported.patches[0].kind, CgnsBcKind::Inflow);
    EXPECT_EQ(imported.patches[1].name, "outlet");
    EXPECT_EQ(imported.patches[1].kind, CgnsBcKind::Outflow);
    EXPECT_EQ(imported.patches[2].name, "duct_wall");
    EXPECT_EQ(imported.patches[2].kind, CgnsBcKind::Wall);

    std::filesystem::remove(cgnsPath);
}

TEST(MeshQualityTests, GmshV2AndV4ImportParsesPhysicalNamesAndElements)
{
    const std::filesystem::path gmsh2 = std::filesystem::temp_directory_path() / "mesher_mani_test_v2.msh";
    {
        std::ofstream ofs(gmsh2);
        ofs << "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n"
            << "$PhysicalNames\n2\n2 10 \"InletFace\"\n3 20 \"FluidDomain\"\n$EndPhysicalNames\n"
            << "$Nodes\n4\n1 0 0 0\n2 1 0 0\n3 0 1 0\n4 0 0 1\n$EndNodes\n"
            << "$Elements\n2\n"
            << "1 2 2 10 1 1 2 3\n"
            << "2 4 2 20 1 1 2 3 4\n"
            << "$EndElements\n";
    }
    ImportedMeshData m2;
    std::string err;
    ASSERT_TRUE(MeshImporter::importFile(gmsh2.string(), m2, &err)) << err;
    EXPECT_EQ(m2.points.size(), 4u);
    EXPECT_EQ(m2.surfaceTriangles.size(), 1u);
    EXPECT_EQ(m2.tets.size(), 1u);
    ASSERT_EQ(m2.patches.size(), 1u);
    EXPECT_EQ(m2.patches[0].name, "InletFace");
    EXPECT_EQ(m2.patches[0].kind, CgnsBcKind::Inflow);
    std::filesystem::remove(gmsh2);

    const std::filesystem::path gmsh4 = std::filesystem::temp_directory_path() / "mesher_mani_test_v4.msh";
    {
        std::ofstream ofs(gmsh4);
        ofs << "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n"
            << "$Nodes\n1 4 1 4\n3 1 0 4\n10\n20\n30\n40\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n$EndNodes\n"
            << "$Elements\n1 1 1 1\n3 1 4 1\n1 10 20 30 40\n$EndElements\n";
    }
    ImportedMeshData m4;
    ASSERT_TRUE(MeshImporter::importFile(gmsh4.string(), m4, &err)) << err;
    EXPECT_EQ(m4.points.size(), 4u);
    EXPECT_EQ(m4.tets.size(), 1u);
    // Exterior boundary extraction creates 4 boundary triangles for a standalone 3D tet
    EXPECT_EQ(m4.surfaceTriangles.size(), 4u);
    std::filesystem::remove(gmsh4);
}

TEST(MeshQualityTests, NastranOptiStructImportParsesFixedAndFreeCards)
{
    const std::filesystem::path bdfPath = std::filesystem::temp_directory_path() / "mesher_mani_test.fem";
    {
        std::ofstream ofs(bdfPath);
        ofs << "BEGIN BULK\n"
            << "GRID,101,,0.0,0.0,0.0\n"
            << "GRID,102,,1.0,0.0,0.0\n"
            << "GRID,103,,1.0,1.0,0.0\n"
            << "GRID,104,,0.0,1.0,0.0\n"
            << "GRID*   105                     0.0             0.0\n"
            << "*       0.0\n"
            << "CBAR,1,5,101,102,0.0,0.0,1.0\n"
            << "CQUAD4,2,7,101,102,103,104\n"
            << "CTETRA,3,9,101,102,103,105\n"
            << "ENDDATA\n";
    }
    ImportedMeshData mesh;
    std::string err;
    ASSERT_TRUE(MeshImporter::importFile(bdfPath.string(), mesh, &err)) << err;
    EXPECT_EQ(mesh.points.size(), 5u);
    EXPECT_EQ(mesh.bars.size(), 1u);
    EXPECT_EQ(mesh.surfaceQuads.size(), 1u);
    EXPECT_EQ(mesh.tets.size(), 1u);
    std::filesystem::remove(bdfPath);
}

TEST(MeshQualityTests, ExternalSolversSu2AbaqusVtkMeditStlObjImport)
{
    std::string err;

    // SU2
    const std::filesystem::path su2Path = std::filesystem::temp_directory_path() / "mesher_mani_test.su2";
    {
        std::ofstream ofs(su2Path);
        ofs << "NDIME= 3\nNPOIN= 4\n"
            << "0 0 0\n1 0 0\n0 1 0\n0 0 1\n"
            << "NELEM= 1\n10 0 1 2 3 0\n"
            << "NMARK= 1\nMARKER_TAG= wall_body\nMARKER_ELEMS= 1\n5 0 1 2\n";
    }
    ImportedMeshData su2Mesh;
    ASSERT_TRUE(MeshImporter::importFile(su2Path.string(), su2Mesh, &err)) << err;
    EXPECT_EQ(su2Mesh.tets.size(), 1u);
    ASSERT_EQ(su2Mesh.patches.size(), 1u);
    EXPECT_EQ(su2Mesh.patches[0].name, "wall_body");
    std::filesystem::remove(su2Path);

    // Abaqus .inp
    const std::filesystem::path inpPath = std::filesystem::temp_directory_path() / "mesher_mani_test.inp";
    {
        std::ofstream ofs(inpPath);
        ofs << "*NODE\n1, 0., 0., 0.\n2, 1., 0., 0.\n3, 1., 1., 0.\n4, 0., 1., 0.\n"
            << "*ELEMENT, TYPE=S4, ELSET=PlateShell\n10, 1, 2, 3, 4\n";
    }
    ImportedMeshData inpMesh;
    ASSERT_TRUE(MeshImporter::importFile(inpPath.string(), inpMesh, &err)) << err;
    EXPECT_EQ(inpMesh.surfaceQuads.size(), 1u);
    std::filesystem::remove(inpPath);

    // VTK XML .vtu (ASCII)
    const std::filesystem::path vtuPath = std::filesystem::temp_directory_path() / "mesher_mani_test.vtu";
    {
        std::ofstream ofs(vtuPath);
        ofs << "<VTKFile type=\"UnstructuredGrid\">\n<UnstructuredGrid>\n"
            << "<Piece NumberOfPoints=\"4\" NumberOfCells=\"1\">\n"
            << "<Points><DataArray type=\"Float64\" NumberOfComponents=\"3\" format=\"ascii\">"
            << "0 0 0 1 0 0 0 1 0 0 0 1</DataArray></Points>\n"
            << "<Cells>"
            << "<DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">0 1 2 3</DataArray>"
            << "<DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">4</DataArray>"
            << "<DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">10</DataArray>"
            << "</Cells>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    }
    ImportedMeshData vtuMesh;
    ASSERT_TRUE(MeshImporter::importFile(vtuPath.string(), vtuMesh, &err)) << err;
    EXPECT_EQ(vtuMesh.tets.size(), 1u);
    EXPECT_EQ(vtuMesh.surfaceTriangles.size(), 4u);
    std::filesystem::remove(vtuPath);

    // Binary STL deduplication
    const std::filesystem::path stlPath = std::filesystem::temp_directory_path() / "mesher_mani_test_bin.stl";
    {
        std::ofstream ofs(stlPath, std::ios::binary);
        char hdr[80] = "Mesher_mani_test";
        ofs.write(hdr, 80);
        uint32_t triCount = 2;
        ofs.write(reinterpret_cast<const char*>(&triCount), sizeof(triCount));
        auto writeTri = [&](float v0x, float v0y, float v0z,
                            float v1x, float v1y, float v1z,
                            float v2x, float v2y, float v2z) {
            float data[12] = {0.0f, 0.0f, 1.0f, v0x, v0y, v0z, v1x, v1y, v1z, v2x, v2y, v2z};
            uint16_t attr = 0;
            ofs.write(reinterpret_cast<const char*>(data), sizeof(data));
            ofs.write(reinterpret_cast<const char*>(&attr), sizeof(attr));
        };
        writeTri(0, 0, 0, 1, 0, 0, 1, 1, 0);
        writeTri(0, 0, 0, 1, 1, 0, 0, 1, 0);
    }
    ImportedMeshData stlMesh;
    ASSERT_TRUE(MeshImporter::importFile(stlPath.string(), stlMesh, &err)) << err;
    EXPECT_EQ(stlMesh.points.size(), 4u); // 2 tris sharing edge -> 4 unique points
    EXPECT_EQ(stlMesh.surfaceTriangles.size(), 2u);
    std::filesystem::remove(stlPath);

    // Wavefront OBJ
    const std::filesystem::path objPath = std::filesystem::temp_directory_path() / "mesher_mani_test.obj";
    {
        std::ofstream ofs(objPath);
        ofs << "g RoofPanel\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n";
    }
    ImportedMeshData objMesh;
    ASSERT_TRUE(MeshImporter::importFile(objPath.string(), objMesh, &err)) << err;
    EXPECT_EQ(objMesh.surfaceQuads.size(), 1u);
    std::filesystem::remove(objPath);

    // Legacy VTK ASCII
    const std::filesystem::path vtkPath = std::filesystem::temp_directory_path() / "mesher_mani_test.vtk";
    {
        std::ofstream ofs(vtkPath);
        ofs << "# vtk DataFile Version 3.0\nTest\nASCII\nDATASET UNSTRUCTURED_GRID\n"
            << "POINTS 4 double\n0 0 0 1 0 0 0 1 0 0 0 1\n"
            << "CELLS 1 5\n4 0 1 2 3\n"
            << "CELL_TYPES 1\n10\n";
    }
    ImportedMeshData vtkMesh;
    ASSERT_TRUE(MeshImporter::importFile(vtkPath.string(), vtkMesh, &err)) << err;
    EXPECT_EQ(vtkMesh.tets.size(), 1u);
    std::filesystem::remove(vtkPath);

    // Medit / MMG .mesh
    const std::filesystem::path meditPath = std::filesystem::temp_directory_path() / "mesher_mani_test.mesh";
    {
        std::ofstream ofs(meditPath);
        ofs << "MeshVersionFormatted 2\nDimension 3\n"
            << "Vertices\n4\n0 0 0 1\n1 0 0 1\n0 1 0 1\n0 0 1 1\n"
            << "Tetrahedra\n1\n1 2 3 4 1\nEnd\n";
    }
    ImportedMeshData meditMesh;
    ASSERT_TRUE(MeshImporter::importFile(meditPath.string(), meditMesh, &err)) << err;
    EXPECT_EQ(meditMesh.tets.size(), 1u);
    EXPECT_EQ(meditMesh.surfaceTriangles.size(), 4u);
    std::filesystem::remove(meditPath);
}

TEST(MeshQualityTests, MultiFormatExportAndReimportRoundTripAllSolvers)
{
    ExportMeshData data;
    data.points = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0},
        {2.0, 0.0, 0.0}
    };
    data.bars = {{1, 8}};
    data.tets = {{0, 1, 2, 4}};
    data.hexes = {{0, 1, 2, 3, 4, 5, 6, 7}};
    data.shellTris = {{0, 1, 2}, {0, 1, 4}};
    data.shellQuads = {{0, 1, 2, 3}};
    data.patches = {
        {"inlet_face", CgnsBcKind::Inflow, {{0, 1, 4}}, {}},
        {"base_wall", CgnsBcKind::Wall, {}, {{0, 1, 2, 3}}}
    };

    const auto tmpDir = std::filesystem::temp_directory_path();
    std::string err;

    // 1. Gmsh .msh round-trip (preserves physical names, bars, boundary patches, tet, hex)
    {
        const auto p = tmpDir / "mesher_mani_export_rt.msh";
        ASSERT_TRUE(MeshExporter::exportFile(p.string(), data, &err)) << err;
        ImportedMeshData imp;
        ASSERT_TRUE(MeshImporter::importFile(p.string(), imp, &err)) << err;
        EXPECT_EQ(imp.points.size(), data.points.size());
        EXPECT_EQ(imp.bars.size(), 1u);
        EXPECT_EQ(imp.tets.size(), 1u);
        EXPECT_EQ(imp.hexes.size(), 1u);
        EXPECT_EQ(imp.patches.size(), 2u);
        std::filesystem::remove(p);
    }

    // 2. NASTRAN / OptiStruct .fem round-trip (tests CBAR, CTRIA3, CQUAD4, CTETRA, CHEXA continuation)
    {
        const auto p = tmpDir / "mesher_mani_export_rt.fem";
        ASSERT_TRUE(MeshExporter::exportFile(p.string(), data, &err)) << err;
        ImportedMeshData imp;
        ASSERT_TRUE(MeshImporter::importFile(p.string(), imp, &err)) << err;
        EXPECT_EQ(imp.points.size(), data.points.size());
        EXPECT_EQ(imp.bars.size(), 1u);
        EXPECT_EQ(imp.surfaceTriangles.size(), 2u);
        EXPECT_EQ(imp.surfaceQuads.size(), 1u);
        EXPECT_EQ(imp.tets.size(), 1u);
        EXPECT_EQ(imp.hexes.size(), 1u);
        std::filesystem::remove(p);
    }

    // 3. SU2 .su2 round-trip (preserves 3D elements + NMARK boundary tags)
    {
        const auto p = tmpDir / "mesher_mani_export_rt.su2";
        ASSERT_TRUE(MeshExporter::exportFile(p.string(), data, &err)) << err;
        ImportedMeshData imp;
        ASSERT_TRUE(MeshImporter::importFile(p.string(), imp, &err)) << err;
        EXPECT_EQ(imp.points.size(), data.points.size());
        EXPECT_EQ(imp.tets.size(), 1u);
        EXPECT_EQ(imp.hexes.size(), 1u);
        ASSERT_EQ(imp.patches.size(), 2u);
        EXPECT_EQ(imp.patches[0].name, "inlet_face");
        EXPECT_EQ(imp.patches[0].kind, CgnsBcKind::Inflow);
        std::filesystem::remove(p);
    }

    // 4. Abaqus .inp round-trip
    {
        const auto p = tmpDir / "mesher_mani_export_rt.inp";
        ASSERT_TRUE(MeshExporter::exportFile(p.string(), data, &err)) << err;
        ImportedMeshData imp;
        ASSERT_TRUE(MeshImporter::importFile(p.string(), imp, &err)) << err;
        EXPECT_EQ(imp.points.size(), data.points.size());
        EXPECT_EQ(imp.bars.size(), 1u);
        EXPECT_EQ(imp.tets.size(), 1u);
        EXPECT_EQ(imp.hexes.size(), 1u);
        std::filesystem::remove(p);
    }

    // 5. VTK XML .vtu, Medit .mesh, STL, OBJ round-trips
    for (const char* ext : {".vtu", ".mesh", ".stl", ".obj"}) {
        const auto p = tmpDir / (std::string("mesher_mani_export_rt") + ext);
        ASSERT_TRUE(MeshExporter::exportFile(p.string(), data, &err)) << err;
        ImportedMeshData imp;
        ASSERT_TRUE(MeshImporter::importFile(p.string(), imp, &err)) << err;
        EXPECT_FALSE(imp.points.empty()) << "Ext: " << ext;
        EXPECT_FALSE(imp.surfaceTriangles.empty() && imp.surfaceQuads.empty()) << "Ext: " << ext;
        std::filesystem::remove(p);
    }
}

TEST(MeshQualityTests, FreeEdgesDetectSeamAndDuplicateMergeClosesWatertightBox)
{
    // Closed tetrahedron split along one seam into duplicate nodes (8 verts -> 4 after merge)
    std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.5, 1.0, 0.0}, {0.5, 0.5, 1.0},
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0} // Duplicate seam vertices along base edge
    };
    std::vector<std::array<int, 3>> tris = {
        {0, 1, 2}, {4, 5, 3}, {1, 2, 3}, {2, 0, 3}
    };
    std::vector<int> faceIds = {1, 1, 1, 1};
    std::vector<std::array<int, 2>> bars;
    std::vector<std::array<int, 4>> quads, tets;
    std::vector<int> quadIds;
    std::vector<std::array<int, 6>> prisms;
    std::vector<std::array<int, 8>> hexes;
    std::vector<CgnsBoundaryPatch> patches;

    const SurfaceTopologyReport before = MeshRepair::analyzeSurfaceTopology(pts, tris, quads);
    EXPECT_FALSE(before.watertight);
    EXPECT_GT(before.freeEdgeCount, 0);

    const int merged = MeshRepair::mergeDuplicateNodes(
        pts, bars, tris, faceIds, quads, quadIds, tets, prisms, hexes, patches, 1e-6);
    EXPECT_EQ(merged, 2);
    EXPECT_EQ(pts.size(), 4u);

    const SurfaceTopologyReport after = MeshRepair::analyzeSurfaceTopology(pts, tris, quads);
    EXPECT_TRUE(after.watertight);
    EXPECT_EQ(after.freeEdgeCount, 0);
    EXPECT_EQ(after.nonManifoldEdgeCount, 0);
    EXPECT_EQ(after.connectedComponents, 1);
}

TEST(MeshQualityTests, LaplacianSmoothingImprovesInteriorQualityAndPreservesBounds)
{
    // Unit square with 1 distorted interior center node at (0.85, 0.85, 0.0)
    std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
        {0.85, 0.85, 0.0}
    };
    const std::vector<std::array<int, 3>> tris = {
        {0, 1, 4}, {1, 2, 4}, {2, 3, 4}, {3, 0, 4}
    };
    const std::vector<int> faceIds = {1, 1, 1, 1};

    const Mesh2DQualityReport beforeQ = Mesh1D2DQuality::evaluate2D(pts, tris, {});
    const int smoothed = MeshRepair::smoothSurfaceMesh(pts, tris, faceIds, {}, {}, 10, 0.5);
    EXPECT_EQ(smoothed, 1);
    EXPECT_NEAR(pts[4].x(), 0.5, 0.02);
    EXPECT_NEAR(pts[4].y(), 0.5, 0.02);
    // Boundary corners must remain fixed
    EXPECT_DOUBLE_EQ(pts[0].x(), 0.0);
    EXPECT_DOUBLE_EQ(pts[2].x(), 1.0);

    const Mesh2DQualityReport afterQ = Mesh1D2DQuality::evaluate2D(pts, tris, {});
    EXPECT_LT(afterQ.maxAspectRatio, beforeQ.maxAspectRatio);

    const MeshBoundsInfo bounds = MeshRepair::computeBounds(pts);
    EXPECT_DOUBLE_EQ(bounds.span.x(), 1.0);
    EXPECT_DOUBLE_EQ(bounds.span.y(), 1.0);

    const std::vector<double> badness = MeshRepair::computeVertexQualityBadness(pts, tris, {}, {});
    ASSERT_EQ(badness.size(), pts.size());
    for (double v : badness) {
        EXPECT_GE(v, 0.0);
        EXPECT_LE(v, 1.0);
    }
}

TEST(MeshQualityTests, ShipBoundaryAssignerClassifiesTriQuadDomainAndValidates)
{
    // Ship CFD domain box [0,10] x [0,4] x [0,4] plus inclined interior hull triangle
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 4.0, 0.0}, {0.0, 4.0, 0.0},
        {0.0, 0.0, 4.0}, {10.0, 0.0, 4.0}, {10.0, 4.0, 4.0}, {0.0, 4.0, 4.0},
        {3.0, 1.0, 1.5}, {6.0, 1.8, 1.0}, {4.0, 1.2, 2.5}
    };
    const std::vector<std::array<int, 3>> tris = {
        {0, 3, 7}, {0, 7, 4}, // x = 0 plane (Inflow)
        {1, 5, 6}, {1, 6, 2}, // x = 10 plane (Outflow)
        {8, 9, 10}            // inclined ShipHull wall
    };
    const std::vector<std::array<int, 4>> quads = {
        {0, 1, 5, 4}, // y = 0 symmetry plane
        {0, 1, 2, 3}, // z = 0 farfield bottom
        {4, 5, 6, 7}  // z = 4 farfield top
    };

    const auto groups = ShipBoundaryAssigner::assignShipCfdBoundaries(pts, tris, {}, quads, {});
    bool sawWall = false, sawInflow = false, sawOutflow = false, sawSym = false, sawFar = false;
    for (const auto& g : groups) {
        if (g.kind == CgnsBcKind::Wall)
            sawWall = true;
        else if (g.kind == CgnsBcKind::Inflow)
            sawInflow = true;
        else if (g.kind == CgnsBcKind::Outflow)
            sawOutflow = true;
        else if (g.kind == CgnsBcKind::Symmetry)
            sawSym = true;
        else if (g.kind == CgnsBcKind::Farfield)
            sawFar = true;
    }
    EXPECT_TRUE(sawWall);
    EXPECT_TRUE(sawInflow);
    EXPECT_TRUE(sawOutflow);
    EXPECT_TRUE(sawSym);
    EXPECT_TRUE(sawFar);

    std::string err;
    EXPECT_TRUE(ShipBoundaryAssigner::validateGroups(tris.size(), quads.size(), groups, &err)) << err;

    // CGNS >32 char rejection
    std::vector<ShipBoundaryGroup> invalid = groups;
    invalid[0].name = "ThisBoundaryConditionNameIsDefinitelyLongerThan32Chars";
    EXPECT_FALSE(ShipBoundaryAssigner::validateGroups(tris.size(), quads.size(), invalid, &err));

    // Overlapping triangle index rejection
    invalid = {
        {"WallA", CgnsBcKind::Wall, {0}, {}},
        {"WallB", CgnsBcKind::Wall, {0}, {}}
    };
    EXPECT_FALSE(ShipBoundaryAssigner::validateGroups(tris.size(), quads.size(), invalid, &err));
}

TEST(MeshQualityTests, CgnsFlowSolutionAndFarfieldRoundTrip)
{
    const std::vector<Eigen::Vector3d> pts = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.5, 1.0, 0.0}, {0.5, 0.5, 1.0}, {0.5, 0.5, -1.0}
    };
    CgnsMixedVolumeData vol;
    vol.tets = {{0, 1, 2, 3}, {0, 2, 1, 4}};
    const std::vector<CgnsBoundaryPatch> patches = {
        {"inflow", CgnsBcKind::Inflow, {{0, 1, 3}}, {}},
        {"farfield", CgnsBcKind::Farfield, {{1, 2, 3}}, {}},
        {"ship_hull", CgnsBcKind::Wall, {{0, 2, 4}, {0, 1, 4}}, {}}
    };
    const auto sols = ShipBoundaryAssigner::buildSampleFlowSolutions(pts, vol.tets.size(), 6.5);

    const std::filesystem::path cgnsPath = std::filesystem::temp_directory_path() / "mesher_mani_flowsol_rt.cgns";
    std::string err;
    ASSERT_TRUE(CgnsExporter::exportMixedMeshWithSolutions(
        cgnsPath.string(), "Base", "ShipZone", pts, vol, patches, sols, &err)) << err;

    ImportedMeshData imported;
    ASSERT_TRUE(MeshImporter::importFile(cgnsPath.string(), imported, &err)) << err;
    ASSERT_EQ(imported.patches.size(), 3u);
    EXPECT_EQ(imported.patches[1].kind, CgnsBcKind::Farfield);

    ASSERT_EQ(imported.solutionFields.size(), 4u); // Pressure + VelocityX/Y/Z
    bool sawPressure = false, sawVelX = false;
    for (const auto& sf : imported.solutionFields) {
        if (sf.name == "Pressure") {
            sawPressure = true;
            EXPECT_EQ(sf.location, CgnsSolutionLocation::Vertex);
            ASSERT_EQ(sf.values.size(), pts.size());
            EXPECT_NEAR(sf.values[1], 101425.0, 1e-6);
        } else if (sf.name == "VelocityX") {
            sawVelX = true;
            EXPECT_EQ(sf.location, CgnsSolutionLocation::CellCenter);
            ASSERT_EQ(sf.values.size(), vol.tets.size());
            EXPECT_NEAR(sf.values[0], 6.5, 1e-6);
        }
    }
    EXPECT_TRUE(sawPressure);
    EXPECT_TRUE(sawVelX);
    std::filesystem::remove(cgnsPath);
}
