#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <vector>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <Bnd_Box.hxx>
#include <Eigen/Dense>
#include <GProp_GProps.hxx>
#include <STEPControl_Writer.hxx>
#include <Standard_Version.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <cgnslib.h>

#include "core/BoundaryLayerMesher.h"
#include "core/CgnsExporter.h"
#include "core/MeshQuality.h"
#include "core/MmgRemesher.h"
#include "core/StructuredTfiMesher.h"

namespace nglib {
#include <nglib.h>
}

namespace {

bool writeSampleStepDuct(const std::filesystem::path& stepPath)
{
    // 120 x 40 x 40 mm mock duct domain
    TopoDS_Shape box = BRepPrimAPI_MakeBox(120.0, 40.0, 40.0).Shape();

    STEPControl_Writer writer;
    if (writer.Transfer(box, STEPControl_AsIs) != IFSelect_RetDone) {
        std::cerr << "Failed to transfer OCCT duct to STEP writer.\n";
        return false;
    }
    if (writer.Write(stepPath.string().c_str()) != IFSelect_RetDone) {
        std::cerr << "Failed to write STEP file: " << stepPath << '\n';
        return false;
    }
    return true;
}

struct TetStats
{
    int count = 0;
    double minEdge = std::numeric_limits<double>::max();
    double maxEdge = 0.0;
    double sumMeanEdge = 0.0;

    void add(double meanEdge)
    {
        ++count;
        minEdge = std::min(minEdge, meanEdge);
        maxEdge = std::max(maxEdge, meanEdge);
        sumMeanEdge += meanEdge;
    }

    double averageEdge() const { return count > 0 ? sumMeanEdge / count : 0.0; }
};

void analyzeRefinementZones(nglib::Ng_Mesh* mesh)
{
    using namespace nglib;

    const int np = Ng_GetNP(mesh);
    const int ne = Ng_GetNE(mesh);

    std::vector<Eigen::Vector3d> pts(np + 1);
    for (int i = 1; i <= np; ++i) {
        double xyz[3] = {};
        Ng_GetPoint(mesh, i, xyz);
        pts[i] = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    }

    TetStats funnelStats;
    TetStats farFieldStats;
    std::vector<double> tetMeanEdges(ne + 1, 0.0);

    using FaceKey = std::array<int, 3>;
    std::map<FaceKey, std::vector<int>> faceToTets;

    for (int e = 1; e <= ne; ++e) {
        int tet[NG_VOLUME_ELEMENT_MAXPOINTS] = {};
        Ng_GetVolumeElement(mesh, e, tet);

        const Eigen::Vector3d& p0 = pts[tet[0]];
        const Eigen::Vector3d& p1 = pts[tet[1]];
        const Eigen::Vector3d& p2 = pts[tet[2]];
        const Eigen::Vector3d& p3 = pts[tet[3]];

        const double edgeSum =
            (p1 - p0).norm() + (p2 - p0).norm() + (p3 - p0).norm() +
            (p2 - p1).norm() + (p3 - p1).norm() + (p3 - p2).norm();
        const double meanEdge = edgeSum / 6.0;
        tetMeanEdges[e] = meanEdge;

        const Eigen::Vector3d centroid = 0.25 * (p0 + p1 + p2 + p3);
        const bool inFunnel =
            centroid.x() >= 15.0 && centroid.x() <= 35.0 &&
            centroid.y() >= 10.0 && centroid.y() <= 30.0 &&
            centroid.z() >= 10.0 && centroid.z() <= 30.0;
        if (inFunnel)
            funnelStats.add(meanEdge);
        else if (centroid.x() >= 80.0)
            farFieldStats.add(meanEdge);

        const int localFaces[4][3] = {
            {tet[0], tet[1], tet[2]},
            {tet[0], tet[1], tet[3]},
            {tet[0], tet[2], tet[3]},
            {tet[1], tet[2], tet[3]}
        };
        for (const auto& f : localFaces) {
            FaceKey key{f[0], f[1], f[2]};
            std::sort(key.begin(), key.end());
            faceToTets[key].push_back(e);
        }
    }

    // Measure adjacent tetrahedron size growth ratio across shared faces
    double maxAdjacentRatio = 1.0;
    double sumAdjacentRatio = 0.0;
    int sharedFaceCount = 0;
    int withinTarget120 = 0;
    for (const auto& [key, tets] : faceToTets) {
        if (tets.size() != 2)
            continue;
        const double hA = tetMeanEdges[tets[0]];
        const double hB = tetMeanEdges[tets[1]];
        const double ratio = std::max(hA, hB) / std::max(1e-9, std::min(hA, hB));
        maxAdjacentRatio = std::max(maxAdjacentRatio, ratio);
        sumAdjacentRatio += ratio;
        ++sharedFaceCount;
        if (ratio <= 1.5)
            ++withinTarget120;
    }

    std::cout << "\nStep 3 Size Field & Grading Analysis (Eigen):\n";
    std::cout << "  Funnel zone [x:15..35, y:10..30, z:10..30] : tets=" << funnelStats.count
              << ", avgEdge=" << funnelStats.averageEdge() << " mm"
              << ", minEdge=" << funnelStats.minEdge << " mm\n";
    std::cout << "  Far field   [x>=80]                        : tets=" << farFieldStats.count
              << ", avgEdge=" << farFieldStats.averageEdge() << " mm"
              << ", maxEdge=" << farFieldStats.maxEdge << " mm\n";
    if (sharedFaceCount > 0) {
        std::cout << "  Neighbor growth ratio (avg / max)          : "
                  << (sumAdjacentRatio / sharedFaceCount) << " / " << maxAdjacentRatio
                  << " (" << (100.0 * withinTarget120 / sharedFaceCount) << "% <= 1.5x)\n";
    }
}

} // namespace

int main(int argc, char* argv[])
{
    using namespace nglib;
    std::cout << std::unitbuf;

    std::cout << "Step 3: Size Fields & Local Refinement Spike (SOW 2.1b)\n";
    std::cout << "  OCCT version : " << OCC_VERSION_COMPLETE << '\n';
    std::cout << "  CGNS version : " << CGNS_VERSION << '\n';

    std::filesystem::path stepPath = (argc >= 2)
        ? std::filesystem::path(argv[1])
        : (std::filesystem::current_path() / "step3_duct.step");

    if (argc < 2) {
        if (!writeSampleStepDuct(stepPath))
            return 1;
        std::cout << "Generated sample STEP duct: " << stepPath << '\n';
    }

    Ng_Init();

    Ng_OCC_Geometry* occGeom = Ng_OCC_Load_STEP(stepPath.string().c_str());
    if (!occGeom) {
        std::cerr << "Error loading STEP into Netgen: " << stepPath << '\n';
        Ng_Exit();
        return 1;
    }

    TopTools_IndexedMapOfShape fMap;
    auto* occFMap = reinterpret_cast<Ng_OCC_TopTools_IndexedMapOfShape*>(&fMap);
    if (Ng_OCC_GetFMap(occGeom, occFMap) != NG_OK || fMap.Extent() == 0) {
        std::cerr << "Error retrieving OCCT Face Map from Netgen.\n";
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }
    std::cout << "Extracted OCCT Face Map: " << fMap.Extent() << " faces\n";

    Ng_Mesh* mesh = Ng_NewMesh();
    Ng_Meshing_Parameters mp;
    mp.uselocalh = 1;
    mp.maxh = 12.0;          // Coarse far-field target
    mp.minh = 1.0;           // Lower bound protecting against tiny sliver sizing
    mp.grading = 0.2;        // Smooth ~1.2x expansion rate away from fine zones
    mp.elementsperedge = 2.0;
    mp.elementspercurve = 2.0;
    mp.optsurfmeshenable = 1;
    mp.optvolmeshenable = 1;

    // Crucial order: initialize CAD local sizing first (calls DeleteMesh internally),
    // THEN apply custom refinement boxes/points before meshing edges/surfaces.
    Ng_OCC_SetLocalMeshSize(occGeom, mesh, &mp);

    double funnelMin[3] = {15.0, 10.0, 10.0};
    double funnelMax[3] = {35.0, 30.0, 30.0};
    Ng_RestrictMeshSizeBox(mesh, funnelMin, funnelMax, 2.5);

    double hotspot[3] = {25.0, 20.0, 20.0};
    Ng_RestrictMeshSizePoint(mesh, hotspot, 1.5);

    if (Ng_OCC_GenerateEdgeMesh(occGeom, mesh, &mp) != NG_OK) {
        std::cerr << "Edge meshing failed.\n";
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }

    if (Ng_OCC_GenerateSurfaceMesh(occGeom, mesh, &mp) != NG_OK) {
        std::cerr << "Surface meshing failed.\n";
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }

    std::cout << "Surface mesh OK: points=" << Ng_GetNP(mesh)
              << ", surface triangles=" << Ng_GetNSE(mesh) << '\n';

    if (Ng_GenerateVolumeMesh(mesh, &mp) != NG_OK) {
        std::cerr << "Volume meshing failed.\n";
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }

    std::cout << "Volume mesh OK:  total points=" << Ng_GetNP(mesh)
              << ", tetrahedra=" << Ng_GetNE(mesh) << '\n';

    analyzeRefinementZones(mesh);

    // Step 4: Evaluate tetrahedral quality metrics (Skewness, Aspect Ratio, Orthogonality, Scaled Jacobian)
    const int totalPts = Ng_GetNP(mesh);
    const int totalTets = Ng_GetNE(mesh);
    std::vector<Eigen::Vector3d> pts0(totalPts);
    for (int i = 1; i <= totalPts; ++i) {
        double xyz[3] = {};
        Ng_GetPoint(mesh, i, xyz);
        pts0[i - 1] = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    }
    std::vector<std::array<int, 4>> tets0(totalTets);
    for (int e = 1; e <= totalTets; ++e) {
        int tet[NG_VOLUME_ELEMENT_MAXPOINTS] = {};
        Ng_GetVolumeElement(mesh, e, tet);
        // Netgen stores tets with opposite winding to CGNS/VTK; swap indices 2 & 3
        // so positive-volume elements satisfy det(J) > 0 under standard FEM ordering.
        tets0[e - 1] = {tet[0] - 1, tet[1] - 1, tet[3] - 1, tet[2] - 1};
    }

    const TetQualityReport qReport = MeshQualityAnalyzer::evaluateMesh(pts0, tets0);
    std::cout << "\nStep 4 Mesh Quality Report (Eigen):\n";
    std::cout << "  Tets evaluated    : " << qReport.tetCount << '\n';
    std::cout << "  Inverted (detJ<=0): " << qReport.invertedCount << '\n';
    std::cout << "  Scaled Jacobian   : min=" << qReport.minScaledJacobian
              << ", avg=" << qReport.avgScaledJacobian << "  (ideal 1.0, valid > 0)\n";
    std::cout << "  Aspect Ratio      : max=" << qReport.maxAspectRatio
              << ", avg=" << qReport.avgAspectRatio << "  (ideal 1.0)\n";
    std::cout << "  Skewness          : max=" << qReport.maxSkewness
              << ", avg=" << qReport.avgSkewness << "  (ideal 0.0)\n";
    std::cout << "  Orthogonality     : min=" << qReport.minOrthogonality
              << ", avg=" << qReport.avgOrthogonality
              << "  (" << qReport.interiorFaceCount << " interior faces, ideal 1.0)\n";

    // Step 4B: Run libmmg3d metric-based remeshing and compare quality before vs. after
    MmgMeshData mmgIn;
    mmgIn.points = pts0;
    mmgIn.tets = tets0;

    const int nSurf = Ng_GetNSE(mesh);
    mmgIn.triangles.reserve(nSurf);
    mmgIn.triangleRefs.reserve(nSurf);
    for (int f = 1; f <= nSurf; ++f) {
        int tri[NG_SURFACE_ELEMENT_MAXPOINTS] = {};
        Ng_GetSurfaceElement(mesh, f, tri);
        mmgIn.triangles.push_back({tri[0] - 1, tri[1] - 1, tri[2] - 1});
        mmgIn.triangleRefs.push_back(1);
    }

    std::vector<double> targetSizes(mmgIn.points.size(), 8.0);
    for (size_t i = 0; i < mmgIn.points.size(); ++i) {
        const Eigen::Vector3d& p = mmgIn.points[i];
        const bool inFunnel =
            p.x() >= 15.0 && p.x() <= 35.0 &&
            p.y() >= 10.0 && p.y() <= 30.0 &&
            p.z() >= 10.0 && p.z() <= 30.0;
        targetSizes[i] = inFunnel ? 2.2 : 9.5;
    }

    MmgRemeshOptions mmgOpts;
    mmgOpts.hmin = 1.0;
    mmgOpts.hmax = 12.0;
    mmgOpts.hgrad = 1.2;

    MmgMeshData mmgOut;
    if (!MmgRemesher::remesh(mmgIn, targetSizes, mmgOpts, mmgOut)) {
        std::cerr << "MMG3D remeshing failed.\n";
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }

    const TetQualityReport mmgReport = MeshQualityAnalyzer::evaluateMesh(mmgOut.points, mmgOut.tets);
    std::cout << "\nStep 4B MMG3D Remeshed Quality Report (libmmg3d + Eigen):\n";
    std::cout << "  Tets after MMG    : " << mmgReport.tetCount
              << " (points=" << mmgOut.points.size() << ")\n";
    std::cout << "  Inverted (detJ<=0): " << mmgReport.invertedCount << '\n';
    std::cout << "  Scaled Jacobian   : min=" << mmgReport.minScaledJacobian
              << ", avg=" << mmgReport.avgScaledJacobian << '\n';
    std::cout << "  Aspect Ratio      : max=" << mmgReport.maxAspectRatio
              << ", avg=" << mmgReport.avgAspectRatio << '\n';
    std::cout << "  Skewness          : max=" << mmgReport.maxSkewness
              << ", avg=" << mmgReport.avgSkewness << '\n';
    std::cout << "  Orthogonality     : min=" << mmgReport.minOrthogonality
              << ", avg=" << mmgReport.avgOrthogonality << '\n';

    // Step 5: Map surface triangles back to OCCT Face Map (#1..N) and export CGNS
    const int numFaces = fMap.Extent();
    std::vector<Bnd_Box> faceBoxes(numFaces + 1);
    for (int fIdx = 1; fIdx <= numFaces; ++fIdx) {
        BRepBndLib::Add(fMap.FindKey(fIdx), faceBoxes[fIdx]);
        faceBoxes[fIdx].Enlarge(0.5);
    }

    CgnsBoundaryPatch inletPatch{"inlet", CgnsBcKind::Inflow, {}, {}};
    CgnsBoundaryPatch outletPatch{"outlet", CgnsBcKind::Outflow, {}, {}};
    CgnsBoundaryPatch wallPatch{"duct_wall", CgnsBcKind::Wall, {}, {}};

    for (const auto& tri : mmgOut.triangles) {
        const Eigen::Vector3d c =
            (mmgOut.points[tri[0]] + mmgOut.points[tri[1]] + mmgOut.points[tri[2]]) / 3.0;
        const gp_Pnt gpC(c.x(), c.y(), c.z());
        const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(gpC);

        int bestFace = 1;
        double bestDist = std::numeric_limits<double>::max();
        for (int fIdx = 1; fIdx <= numFaces; ++fIdx) {
            if (faceBoxes[fIdx].IsOut(gpC))
                continue;
            BRepExtrema_DistShapeShape distCalc(vtx, fMap.FindKey(fIdx));
            if (distCalc.IsDone() && distCalc.Value() < bestDist) {
                bestDist = distCalc.Value();
                bestFace = fIdx;
            }
        }

        // Tag Face #1 (x=0) as inlet, Face #2 (x=120) as outlet, and remaining faces as duct_wall
        if (bestFace == 1)
            inletPatch.triangles.push_back(tri);
        else if (bestFace == 2)
            outletPatch.triangles.push_back(tri);
        else
            wallPatch.triangles.push_back(tri);
    }

    const std::filesystem::path cgnsPath = stepPath.parent_path() / "step5_duct_mmg.cgns";
    std::string cgnsErr;
    if (!CgnsExporter::exportUnstructuredMesh(
            cgnsPath.string(),
            "NSTL_Duct",
            "FluidDomain",
            mmgOut.points,
            mmgOut.tets,
            {inletPatch, outletPatch, wallPatch},
            &cgnsErr)) {
        std::cerr << "CGNS export failed: " << cgnsErr << '\n';
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }

    std::cout << "\nStep 5 CGNS Export OK: " << cgnsPath << '\n';
    std::cout << "  Boundary patches: inlet=" << inletPatch.triangles.size()
              << ", outlet=" << outletPatch.triangles.size()
              << ", duct_wall=" << wallPatch.triangles.size() << " tris\n";

    // Step 6A: Boundary-Layer (y+ ~ 1) Prism Extrusion (PENTA_6) on duct_wall
    const double y1Water = BoundaryLayerMesher::computeFirstLayerHeight(1025.0, 5.0, 1.08e-3, 0.12, 1.0);
    BoundaryLayerParams blParams;
    blParams.firstLayerHeight = 0.35; // mm (scaled for 40 mm duct visualization; y+1 physical = y1Water * 1000 mm)
    blParams.growthRatio = 1.2;
    blParams.numLayers = 5;

    const BoundaryLayerResult bl = BoundaryLayerMesher::extrudePrismLayers(
        mmgOut.points,
        wallPatch.triangles,
        Eigen::Vector3d(60.0, 20.0, 20.0),
        blParams);

    std::cout << "\nStep 6A Boundary-Layer Prism Extrusion:\n";
    std::cout << "  Physical y+=1 height (5 m/s seawater): " << (y1Water * 1000.0) << " mm\n";
    std::cout << "  Extruded PENTA_6 prisms              : " << bl.prisms.size()
              << " (" << blParams.numLayers << " layers, clamped verts=" << bl.collapsedOrClampedVertices
              << ", inverted=" << bl.invertedPrisms << ")\n";

    CgnsMixedVolumeData blVol;
    blVol.prisms = bl.prisms;
    const std::filesystem::path blCgnsPath = stepPath.parent_path() / "step6_bl_prisms.cgns";
    if (!CgnsExporter::exportMixedMesh(
            blCgnsPath.string(),
            "NSTL_BoundaryLayer",
            "PrismStack",
            bl.points,
            blVol,
            {{"duct_wall_base", CgnsBcKind::Wall, bl.baseTriangles, {}},
             {"prism_cap", CgnsBcKind::Interface, bl.capTriangles, {}}},
            &cgnsErr)) {
        std::cerr << "Step 6A CGNS export failed: " << cgnsErr << '\n';
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }
    std::cout << "  Saved BL Prism CGNS: " << blCgnsPath << '\n';

    // Step 6B: Block-Structured TFI & Conformal Fluid-Solid CHT Duct (HEXA_8)
    TfiBlockSpec tfiSpec;
    tfiSpec.lengthX = 120.0;
    tfiSpec.widthY = 40.0;
    tfiSpec.zMin = 0.0;
    tfiSpec.zMax = 40.0;
    tfiSpec.outletScaleYZ = 0.85;
    tfiSpec.nx = 16;
    tfiSpec.ny = 10;
    tfiSpec.nz = 10;

    const HexMeshData chtHex = StructuredTfiMesher::generateConformalFluidSolidDuct(tfiSpec, 6.0, 3);
    std::cout << "\nStep 6B Block-Structured TFI & Conformal CHT Duct:\n";
    std::cout << "  Fluid HEXA_8  : " << chtHex.fluidHexes.size() << '\n';
    std::cout << "  Solid HEXA_8  : " << chtHex.solidHexes.size() << '\n';
    std::cout << "  Shared CHT nodes: " << chtHex.sharedInterfaceNodes
              << ", inverted hexes: " << chtHex.invertedHexes << '\n';

    CgnsMixedVolumeData chtVol;
    chtVol.hexes = chtHex.fluidHexes;
    chtVol.hexes.insert(chtVol.hexes.end(), chtHex.solidHexes.begin(), chtHex.solidHexes.end());
    const std::filesystem::path chtCgnsPath = stepPath.parent_path() / "step6_tfi_cht.cgns";
    if (!CgnsExporter::exportMixedMesh(
            chtCgnsPath.string(),
            "NSTL_TFI_CHT",
            "FluidSolidDuct",
            chtHex.points,
            chtVol,
            {{"inlet", CgnsBcKind::Inflow, {}, chtHex.inletQuads},
             {"outlet", CgnsBcKind::Outflow, {}, chtHex.outletQuads},
             {"cht_interface", CgnsBcKind::Interface, {}, chtHex.chtInterfaceQuads}},
            &cgnsErr)) {
        std::cerr << "Step 6B CGNS export failed: " << cgnsErr << '\n';
        Ng_OCC_DeleteGeometry(occGeom);
        Ng_Exit();
        return 1;
    }
    std::cout << "  Saved TFI CHT CGNS : " << chtCgnsPath << '\n';

    const std::filesystem::path volPath = stepPath.parent_path() / "step3_refined.vol";
    Ng_SaveMesh(mesh, volPath.string().c_str());
    std::cout << "Saved Netgen VOL mesh: " << volPath << '\n';

    Ng_OCC_DeleteGeometry(occGeom);
    Ng_Exit();
    return 0;
}
