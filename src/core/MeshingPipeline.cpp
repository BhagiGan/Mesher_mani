#include "MeshingPipeline.h"

#include "core/BoundaryLayerMesher.h"
#include "core/MeshExporter.h"
#include "core/MeshImporter.h"
#include "core/MmgRemesher.h"
#include "core/ShipBoundaryAssigner.h"
#include "core/StructuredTfiMesher.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GProp_GProps.hxx>
#include <IGESControl_Reader.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>

namespace nglib {
#include <nglib.h>
}

namespace {

std::mutex& netgenMutex()
{
    static std::mutex m;
    return m;
}

void ensureNgInit()
{
    static bool initialized = false;
    if (!initialized) {
        nglib::Ng_Init();
        initialized = true;
    }
}

std::string lowercaseExt(const std::filesystem::path& p)
{
    std::string ext = p.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return ext;
}

bool isBinaryStlFile(const std::filesystem::path& path)
{
    std::error_code ec;
    const auto fileSize = std::filesystem::file_size(path, ec);
    if (ec || fileSize < 84)
        return false;

    std::ifstream in(path, std::ios::binary);
    if (!in)
        return false;

    in.seekg(80, std::ios::beg);
    std::uint32_t triCount = 0;
    in.read(reinterpret_cast<char*>(&triCount), sizeof(triCount));
    if (!in)
        return false;

    const std::uint64_t expectedBinarySize = 84ULL + static_cast<std::uint64_t>(triCount) * 50ULL;
    return fileSize == expectedBinarySize;
}

std::vector<CgnsBoundaryPatch> buildPatchesGeometric(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& triangles,
    const std::vector<int>& faceIds,
    bool ductDomain)
{
    if (triangles.empty() || points.empty())
        return {};

    if (!ductDomain) {
        const auto groups = ShipBoundaryAssigner::assignShipCfdBoundaries(
            points, triangles, faceIds, {}, {});
        return ShipBoundaryAssigner::toCgnsPatches(triangles, {}, groups);
    }

    // Extract unique surface vertices so interior volume vertices do not bias surface PCA
    std::vector<char> usedVert(points.size(), 0);
    std::vector<Eigen::Vector3d> surfPts;
    surfPts.reserve(triangles.size());
    for (const auto& t : triangles) {
        for (int idx : t) {
            if (idx >= 0 && static_cast<size_t>(idx) < points.size() && !usedVert[static_cast<size_t>(idx)]) {
                usedVert[static_cast<size_t>(idx)] = 1;
                surfPts.push_back(points[static_cast<size_t>(idx)]);
            }
        }
    }
    if (surfPts.size() < 3) {
        const auto groups = ShipBoundaryAssigner::assignSingleShipWall(triangles.size(), 0);
        return ShipBoundaryAssigner::toCgnsPatches(triangles, {}, groups);
    }

    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& p : surfPts)
        mean += p;
    mean /= static_cast<double>(surfPts.size());

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto& p : surfPts) {
        const Eigen::Vector3d d = p - mean;
        cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    Eigen::Vector3d axis = eig.eigenvectors().col(2).normalized();

    // Canonical axis sign: largest-magnitude world component positive (yields +X for X-aligned ducts)
    int domComp = 0;
    for (int k = 1; k < 3; ++k) {
        if (std::abs(axis[k]) > std::abs(axis[domComp]))
            domComp = k;
    }
    if (axis[domComp] < 0.0)
        axis = -axis;

    double sMin = std::numeric_limits<double>::max();
    double sMax = std::numeric_limits<double>::lowest();
    for (const auto& p : surfPts) {
        const double s = (p - mean).dot(axis);
        sMin = std::min(sMin, s);
        sMax = std::max(sMax, s);
    }
    const double spanAxis = std::max(1e-6, sMax - sMin);
    const double tol = std::max(1e-4, spanAxis * 0.015);

    // Tapered duct orientation check: larger end cap = inlet, smaller = outlet
    double rMinSum = 0.0, rMaxSum = 0.0;
    int rMinCnt = 0, rMaxCnt = 0;
    std::vector<Eigen::Vector3d> centroids(triangles.size(), Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> normals(triangles.size(), Eigen::Vector3d::UnitZ());
    for (size_t i = 0; i < triangles.size(); ++i) {
        const auto& t = triangles[i];
        const Eigen::Vector3d& p0 = points[static_cast<size_t>(t[0])];
        const Eigen::Vector3d& p1 = points[static_cast<size_t>(t[1])];
        const Eigen::Vector3d& p2 = points[static_cast<size_t>(t[2])];
        centroids[i] = (p0 + p1 + p2) / 3.0;
        Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
        const double len = n.norm();
        if (len > 1e-12)
            normals[i] = n / len;
        if (std::abs(normals[i].dot(axis)) > 0.90) {
            const Eigen::Vector3d rel = centroids[i] - mean;
            const double s = rel.dot(axis);
            const double rPerp = (rel - s * axis).norm();
            if (s <= sMin + tol) {
                rMinSum += rPerp;
                ++rMinCnt;
            } else if (s >= sMax - tol) {
                rMaxSum += rPerp;
                ++rMaxCnt;
            }
        }
    }
    if (rMinCnt > 0 && rMaxCnt > 0) {
        const double avgRMin = rMinSum / rMinCnt;
        const double avgRMax = rMaxSum / rMaxCnt;
        if (avgRMax - avgRMin > spanAxis * 1e-3) {
            axis = -axis;
            std::swap(sMin, sMax);
            sMin = -sMin;
            sMax = -sMax;
        }
    }

    ShipBoundaryGroup inlet{"inlet", CgnsBcKind::Inflow, {}, {}};
    ShipBoundaryGroup outlet{"outlet", CgnsBcKind::Outflow, {}, {}};
    ShipBoundaryGroup wall{"duct_wall", CgnsBcKind::Wall, {}, {}};

    for (size_t i = 0; i < triangles.size(); ++i) {
        const double s = (centroids[i] - mean).dot(axis);
        const bool aligned = std::abs(normals[i].dot(axis)) > 0.90;
        if (aligned && s <= sMin + tol)
            inlet.triIndices.push_back(static_cast<int>(i));
        else if (aligned && s >= sMax - tol)
            outlet.triIndices.push_back(static_cast<int>(i));
        else
            wall.triIndices.push_back(static_cast<int>(i));
    }

    if (inlet.triIndices.empty() || outlet.triIndices.empty() || wall.triIndices.empty()) {
        const auto groups = ShipBoundaryAssigner::assignShipCfdBoundaries(
            points, triangles, faceIds, {}, {});
        return ShipBoundaryAssigner::toCgnsPatches(triangles, {}, groups);
    }

    const std::vector<ShipBoundaryGroup> ductGroups = {
        std::move(inlet), std::move(outlet), std::move(wall)
    };
    return ShipBoundaryAssigner::toCgnsPatches(triangles, {}, ductGroups);
}

void classifyPointsToOccFaces(
    const TopTools_IndexedMapOfShape& fMap,
    const std::vector<Eigen::Vector3d>& centroids,
    double boxPad,
    std::vector<int>& outFaceIds)
{
    const int numFaces = fMap.Extent();
    outFaceIds.assign(centroids.size(), 1);
    if (numFaces <= 0)
        return;

    const double pad = std::max(1e-4, boxPad);
    std::vector<Bnd_Box> faceBoxes(numFaces + 1);
    for (int fIdx = 1; fIdx <= numFaces; ++fIdx) {
        BRepBndLib::Add(fMap.FindKey(fIdx), faceBoxes[fIdx]);
        faceBoxes[fIdx].Enlarge(pad);
    }

    for (size_t t = 0; t < centroids.size(); ++t) {
        const Eigen::Vector3d& c = centroids[t];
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
                if (bestDist <= 1e-9)
                    break;
            }
        }
        outFaceIds[t] = bestFace;
    }
}

void populateSceneDiagnostics(MeshSceneSnapshot& scene)
{
    scene.bounds = MeshRepair::computeBounds(scene.points);
    scene.topology = MeshRepair::analyzeSurfaceTopology(
        scene.points, scene.surfaceTriangles, scene.surfaceQuads);
    scene.vertexQualityBadness = MeshRepair::computeVertexQualityBadness(
        scene.points, scene.surfaceTriangles, scene.surfaceQuads, scene.tets);
}

int countOccFreeBoundaryEdges(const TopoDS_Shape& shape)
{
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    int freeCount = 0;
    for (int i = 1; i <= edgeFaces.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edgeFaces.FindKey(i));
        if (!BRep_Tool::Degenerated(edge) && edgeFaces.FindFromIndex(i).Extent() == 1)
            ++freeCount;
    }
    return freeCount;
}

double computeOccBoundingBoxDiag(const TopoDS_Shape& shape, std::array<double, 3>* outSize = nullptr)
{
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box, Standard_False, Standard_False);
    if (box.IsVoid()) {
        if (outSize)
            *outSize = {0.0, 0.0, 0.0};
        return 1.0;
    }
    Standard_Real xMin = 0.0, yMin = 0.0, zMin = 0.0;
    Standard_Real xMax = 0.0, yMax = 0.0, zMax = 0.0;
    box.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    const double dx = std::max(0.0, xMax - xMin);
    const double dy = std::max(0.0, yMax - yMin);
    const double dz = std::max(0.0, zMax - zMin);
    if (outSize)
        *outSize = {dx, dy, dz};
    const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    return (diag > 1e-9) ? diag : 1.0;
}

void populateOccFaceMetadata(const TopTools_IndexedMapOfShape& fMap, MeshSceneSnapshot& outScene)
{
    outScene.faceAreas.clear();
    outScene.faceLabels.clear();
    outScene.faceAreas.reserve(static_cast<size_t>(fMap.Extent()));
    outScene.faceLabels.reserve(static_cast<size_t>(fMap.Extent()));
    for (int i = 1; i <= fMap.Extent(); ++i) {
        const TopoDS_Face face = TopoDS::Face(fMap.FindKey(i));
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        outScene.faceAreas.push_back(props.Mass());
        std::string label = "Tag #" + std::to_string(i);
        if (i == 1)
            label += ": face_1";
        else if (i == 2)
            label += ": face_2";
        else
            label += ": wall_face_" + std::to_string(i);
        outScene.faceLabels.push_back(label);
    }
}

void assignTriFaceTagsFromOcc(
    const TopTools_IndexedMapOfShape& fMap,
    double bboxDiag,
    MeshSceneSnapshot& outScene)
{
    std::vector<Eigen::Vector3d> triCentroids;
    triCentroids.reserve(outScene.surfaceTriangles.size());
    for (const auto& t : outScene.surfaceTriangles)
        triCentroids.push_back((outScene.points[t[0]] + outScene.points[t[1]] + outScene.points[t[2]]) / 3.0);
    classifyPointsToOccFaces(fMap, triCentroids, std::max(0.5, bboxDiag * 0.01), outScene.surfaceFaceIds);

    std::vector<Eigen::Vector3d> quadCentroids;
    quadCentroids.reserve(outScene.surfaceQuads.size());
    for (const auto& q : outScene.surfaceQuads)
        quadCentroids.push_back((outScene.points[q[0]] + outScene.points[q[1]] + outScene.points[q[2]] + outScene.points[q[3]]) * 0.25);
    classifyPointsToOccFaces(fMap, quadCentroids, std::max(0.5, bboxDiag * 0.01), outScene.surfaceQuadFaceIds);
}

void extractNetgenMesh(nglib::Ng_Mesh* mesh, bool includeVolume, MeshSceneSnapshot& outScene)
{
    using namespace nglib;
    const int np = Ng_GetNP(mesh);
    const int nse = Ng_GetNSE(mesh);

    outScene.points.resize(static_cast<size_t>(np));
    for (int i = 1; i <= np; ++i) {
        double xyz[3] = {};
        Ng_GetPoint(mesh, i, xyz);
        outScene.points[static_cast<size_t>(i - 1)] = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
    }

    outScene.surfaceTriangles.clear();
    outScene.surfaceQuads.clear();
    for (int f = 1; f <= nse; ++f) {
        int elem[NG_SURFACE_ELEMENT_MAXPOINTS] = {};
        const Ng_Surface_Element_Type et = Ng_GetSurfaceElement(mesh, f, elem);
        if (et == NG_QUAD || et == NG_QUAD6 || et == NG_QUAD8) {
            outScene.surfaceQuads.push_back({elem[0] - 1, elem[1] - 1, elem[2] - 1, elem[3] - 1});
        } else {
            outScene.surfaceTriangles.push_back({elem[0] - 1, elem[1] - 1, elem[2] - 1});
        }
    }

    if (includeVolume) {
        const int ne = Ng_GetNE(mesh);
        outScene.tets.resize(static_cast<size_t>(ne));
        for (int e = 1; e <= ne; ++e) {
            int tet[NG_VOLUME_ELEMENT_MAXPOINTS] = {};
            Ng_GetVolumeElement(mesh, e, tet);
            // Convert Netgen winding to standard positive-Jacobian FEM/CGNS winding
            outScene.tets[static_cast<size_t>(e - 1)] = {tet[0] - 1, tet[1] - 1, tet[3] - 1, tet[2] - 1};
        }
    }
}

void appendQuadPatchAsTris(
    const std::vector<std::array<int, 4>>& quads,
    int faceTag,
    std::vector<std::array<int, 3>>& outTris,
    std::vector<int>& outFaceIds)
{
    for (const auto& q : quads) {
        outTris.push_back({q[0], q[1], q[2]});
        outFaceIds.push_back(faceTag);
        outTris.push_back({q[0], q[2], q[3]});
        outFaceIds.push_back(faceTag);
    }
}

bool readOccShape(const std::filesystem::path& path, TopoDS_Shape& outShape, std::string* errMsg)
{
    const std::string ext = lowercaseExt(path);
    if (ext == ".step" || ext == ".stp") {
        STEPControl_Reader reader;
        if (reader.ReadFile(path.string().c_str()) != IFSelect_RetDone) {
            if (errMsg)
                *errMsg = "STEPControl_Reader failed on: " + path.string();
            return false;
        }
        reader.TransferRoots();
        outShape = reader.OneShape();
        return !outShape.IsNull();
    }
    if (ext == ".igs" || ext == ".iges") {
        IGESControl_Reader reader;
        if (reader.ReadFile(path.string().c_str()) != IFSelect_RetDone) {
            if (errMsg)
                *errMsg = "IGESControl_Reader failed on: " + path.string();
            return false;
        }
        reader.TransferRoots();
        outShape = reader.OneShape();
        return !outShape.IsNull();
    }
    if (ext == ".brep" || ext == ".rle") {
        BRep_Builder builder;
        if (!BRepTools::Read(outShape, path.string().c_str(), builder)) {
            if (errMsg)
                *errMsg = "BRepTools::Read failed on: " + path.string();
            return false;
        }
        return !outShape.IsNull();
    }
    if (errMsg)
        *errMsg = "Unsupported B-Rep format for 1D CAD edge meshing: " + ext;
    return false;
}

bool writeBinaryStlFromTriangles(
    const std::string& stlPath,
    const std::vector<Eigen::Vector3d>& pts,
    const std::vector<std::array<int, 3>>& tris)
{
    if (tris.empty())
        return false;
    std::ofstream out(stlPath, std::ios::binary | std::ios::trunc);
    if (!out)
        return false;

    char header[80] = {};
    const char tag[] = "Mesher_mani OCCT->STL";
    std::copy(tag, tag + sizeof(tag) - 1, header);
    out.write(header, 80);

    const auto count = static_cast<std::uint32_t>(tris.size());
    out.write(reinterpret_cast<const char*>(&count), sizeof(count));

    for (const auto& t : tris) {
        const Eigen::Vector3d& p0 = pts[static_cast<size_t>(t[0])];
        const Eigen::Vector3d& p1 = pts[static_cast<size_t>(t[1])];
        const Eigen::Vector3d& p2 = pts[static_cast<size_t>(t[2])];
        Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
        const double len = n.norm();
        if (len > 1e-18)
            n /= len;
        else
            n = Eigen::Vector3d::Zero();

        const float coords[12] = {
            static_cast<float>(n.x()), static_cast<float>(n.y()), static_cast<float>(n.z()),
            static_cast<float>(p0.x()), static_cast<float>(p0.y()), static_cast<float>(p0.z()),
            static_cast<float>(p1.x()), static_cast<float>(p1.y()), static_cast<float>(p1.z()),
            static_cast<float>(p2.x()), static_cast<float>(p2.y()), static_cast<float>(p2.z())
        };
        out.write(reinterpret_cast<const char*>(coords), sizeof(coords));
        const std::uint16_t attr = 0;
        out.write(reinterpret_cast<const char*>(&attr), sizeof(attr));
    }
    return static_cast<bool>(out);
}

bool tessellateOccShapeToScene(
    const TopoDS_Shape& shape,
    const std::string& sourceLabel,
    double bboxDiag,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    TopTools_IndexedMapOfShape fMap;
    TopExp::MapShapes(shape, TopAbs_FACE, fMap);
    if (fMap.Extent() == 0) {
        if (errMsg)
            *errMsg = "OCCT shape contains 0 faces.";
        return false;
    }

    const double deflection = std::clamp(bboxDiag * 0.0025, 1e-4, 5.0);
    BRepTools::Clean(shape);
    BRepMesh_IncrementalMesh mesher(shape, deflection, Standard_False, 0.35, Standard_True);
    mesher.Perform();

    outScene = MeshSceneSnapshot{};
    outScene.sourceLabel = sourceLabel;
    outScene.is2DShellMesh = true;
    populateOccFaceMetadata(fMap, outScene);

    for (int fIdx = 1; fIdx <= fMap.Extent(); ++fIdx) {
        const TopoDS_Face face = TopoDS::Face(fMap.FindKey(fIdx));
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull() || tri->NbTriangles() == 0)
            continue;

        const gp_Trsf trsf = loc.Transformation();
        const int baseIdx = static_cast<int>(outScene.points.size());
        const int nbNodes = tri->NbNodes();
        outScene.points.reserve(outScene.points.size() + static_cast<size_t>(nbNodes));
        for (int i = 1; i <= nbNodes; ++i) {
            gp_Pnt p = tri->Node(i);
            if (!loc.IsIdentity())
                p.Transform(trsf);
            outScene.points.emplace_back(p.X(), p.Y(), p.Z());
        }

        const bool reversed = (face.Orientation() == TopAbs_REVERSED);
        const int nbTris = tri->NbTriangles();
        outScene.surfaceTriangles.reserve(outScene.surfaceTriangles.size() + static_cast<size_t>(nbTris));
        outScene.surfaceFaceIds.reserve(outScene.surfaceFaceIds.size() + static_cast<size_t>(nbTris));
        for (int t = 1; t <= nbTris; ++t) {
            int n1 = 0, n2 = 0, n3 = 0;
            tri->Triangle(t).Get(n1, n2, n3);
            if (reversed)
                std::swap(n2, n3);
            const int i0 = baseIdx + n1 - 1;
            const int i1 = baseIdx + n2 - 1;
            const int i2 = baseIdx + n3 - 1;
            if (i0 == i1 || i1 == i2 || i0 == i2)
                continue;
            outScene.surfaceTriangles.push_back({i0, i1, i2});
            outScene.surfaceFaceIds.push_back(fIdx);
        }
    }

    if (outScene.points.empty() || outScene.surfaceTriangles.empty()) {
        if (errMsg)
            *errMsg = "OCCT BRepMesh_IncrementalMesh produced 0 surface triangles.";
        return false;
    }

    const double weldTol = std::clamp(bboxDiag * 1e-7, 1e-9, 1e-4);
    MeshRepair::mergeDuplicateNodes(
        outScene.points,
        outScene.bars,
        outScene.surfaceTriangles,
        outScene.surfaceFaceIds,
        outScene.surfaceQuads,
        outScene.surfaceQuadFaceIds,
        outScene.tets,
        outScene.prisms,
        outScene.hexes,
        outScene.patches,
        weldTol);

    outScene.patches = buildPatchesGeometric(outScene.points, outScene.surfaceTriangles, outScene.surfaceFaceIds, true);
    outScene.quality2D = Mesh1D2DQuality::evaluate2D(
        outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
    populateSceneDiagnostics(outScene);
    return true;
}

bool tryNetgenStlFile(
    const std::string& stlPath,
    bool generateVolume,
    bool isBinary,
    const nglib::Ng_Meshing_Parameters& mp,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    using namespace nglib;
    Ng_STL_Geometry* stlGeom = Ng_STL_LoadGeometry(stlPath.c_str(), isBinary ? 1 : 0);
    if (!stlGeom) {
        if (errMsg)
            *errMsg = "Ng_STL_LoadGeometry failed for: " + stlPath;
        return false;
    }

    Ng_Mesh* mesh = Ng_NewMesh();
    Ng_Meshing_Parameters localMp = mp;
    if (Ng_STL_InitSTLGeometry(stlGeom) != NG_OK ||
        Ng_STL_MakeEdges(stlGeom, mesh, &localMp) != NG_OK ||
        Ng_STL_GenerateSurfaceMesh(stlGeom, mesh, &localMp) != NG_OK) {
        Ng_DeleteMesh(mesh);
        if (errMsg)
            *errMsg = "Netgen STL surface meshing failed.";
        return false;
    }
    if (generateVolume && Ng_GenerateVolumeMesh(mesh, &localMp) != NG_OK) {
        Ng_DeleteMesh(mesh);
        if (errMsg)
            *errMsg = "Netgen STL volume meshing failed (mesh may not be watertight).";
        return false;
    }

    extractNetgenMesh(mesh, generateVolume, outScene);
    Ng_DeleteMesh(mesh);
    outScene.surfaceFaceIds.assign(outScene.surfaceTriangles.size(), 1);
    outScene.surfaceQuadFaceIds.assign(outScene.surfaceQuads.size(), 1);
    outScene.faceLabels = {"Tag #1: STL_Surface"};
    return true;
}

bool tryNetgenOccFile(
    const std::string& cadPath,
    const std::string& ext,
    bool generateVolume,
    bool isSampleDuct,
    double bboxDiag,
    const NetgenMeshSettings& settings,
    const nglib::Ng_Meshing_Parameters& mp,
    MeshSceneSnapshot& outScene,
    bool& outEdgeSurfFailed,
    std::string* errMsg)
{
    using namespace nglib;
    outEdgeSurfFailed = false;

    Ng_OCC_Geometry* occGeom = nullptr;
    if (ext == ".step" || ext == ".stp")
        occGeom = Ng_OCC_Load_STEP(cadPath.c_str());
    else if (ext == ".igs" || ext == ".iges")
        occGeom = Ng_OCC_Load_IGES(cadPath.c_str());
    else if (ext == ".brep" || ext == ".rle")
        occGeom = Ng_OCC_Load_BREP(cadPath.c_str());
    else {
        if (errMsg)
            *errMsg = "Unsupported CAD extension '" + ext + "'. Supported: .step, .stp, .igs, .iges, .brep, .stl";
        return false;
    }

    if (!occGeom) {
        if (errMsg)
            *errMsg = "Failed to load OCCT CAD file: " + cadPath;
        return false;
    }

    TopTools_IndexedMapOfShape fMap;
    auto* occFMap = reinterpret_cast<Ng_OCC_TopTools_IndexedMapOfShape*>(&fMap);
    if (Ng_OCC_GetFMap(occGeom, occFMap) != NG_OK || fMap.Extent() == 0) {
        Ng_OCC_DeleteGeometry(occGeom);
        if (errMsg)
            *errMsg = "Ng_OCC_GetFMap failed or returned 0 faces.";
        return false;
    }

    populateOccFaceMetadata(fMap, outScene);

    Ng_Mesh* mesh = Ng_NewMesh();
    Ng_Meshing_Parameters localMp = mp;
    Ng_OCC_SetLocalMeshSize(occGeom, mesh, &localMp);

    if (settings.useLocalBox) {
        double pMin[3] = {settings.localBoxMin[0], settings.localBoxMin[1], settings.localBoxMin[2]};
        double pMax[3] = {settings.localBoxMax[0], settings.localBoxMax[1], settings.localBoxMax[2]};
        Ng_RestrictMeshSizeBox(mesh, pMin, pMax, settings.funnelBoxH);
    } else if (settings.enableFunnelRefinement && isSampleDuct) {
        double pMin[3] = {15.0, 10.0, 10.0};
        double pMax[3] = {35.0, 30.0, 30.0};
        Ng_RestrictMeshSizeBox(mesh, pMin, pMax, settings.funnelBoxH);
    }

    if (Ng_OCC_GenerateEdgeMesh(occGeom, mesh, &localMp) != NG_OK ||
        Ng_OCC_GenerateSurfaceMesh(occGeom, mesh, &localMp) != NG_OK) {
        Ng_OCC_DeleteGeometry(occGeom);
        outEdgeSurfFailed = true;
        if (errMsg)
            *errMsg = "Netgen failed during OCCT edge/surface meshing.";
        return false;
    }
    if (generateVolume && Ng_GenerateVolumeMesh(mesh, &localMp) != NG_OK) {
        Ng_OCC_DeleteGeometry(occGeom);
        if (errMsg)
            *errMsg = "Netgen failed during 3D volume meshing (use 2D Shell mode for open surfaces).";
        return false;
    }

    extractNetgenMesh(mesh, generateVolume, outScene);
    assignTriFaceTagsFromOcc(fMap, bboxDiag, outScene);
    Ng_OCC_DeleteGeometry(occGeom);
    return true;
}

TopoDS_Shape healOccShapeForMeshing(const TopoDS_Shape& inputShape, double tolerance)
{
    ShapeFix_Shape fixer(inputShape);
    fixer.SetPrecision(tolerance);
    fixer.SetMaxTolerance(std::max(tolerance * 10.0, tolerance));
    fixer.Perform();
    const TopoDS_Shape fixedShape = fixer.Shape();

    const int freeEdges = countOccFreeBoundaryEdges(fixedShape);
    if (freeEdges > 0) {
        BRepBuilderAPI_Sewing sewer(tolerance);
        sewer.Add(fixedShape);
        sewer.Perform();
        const TopoDS_Shape sewnShape = sewer.SewedShape();
        if (!sewnShape.IsNull())
            return sewnShape;
    }
    return fixedShape.IsNull() ? inputShape : fixedShape;
}

void finalizeNetgenSceneSummary(bool generateVolume, MeshSceneSnapshot& outScene)
{
    if (generateVolume) {
        outScene.patches = buildPatchesGeometric(outScene.points, outScene.surfaceTriangles, outScene.surfaceFaceIds, true);
        outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);

        std::ostringstream oss;
        oss << "3D Volume (" << outScene.sourceLabel << "): " << outScene.points.size() << " nodes, "
            << outScene.surfaceTriangles.size() << " tris, "
            << outScene.tets.size() << " tets | Inverted=" << outScene.qualityReport.invertedCount
            << ", MinJ=" << outScene.qualityReport.minScaledJacobian;
        outScene.summaryText = oss.str();
    } else {
        outScene.quality2D = Mesh1D2DQuality::evaluate2D(
            outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);

        std::ostringstream oss;
        oss << "2D Shell (" << outScene.sourceLabel << "): " << outScene.points.size() << " nodes, "
            << outScene.surfaceQuads.size() << " QUAD_4 + " << outScene.surfaceTriangles.size()
            << " TRI_3 | AvgAR=" << outScene.quality2D.avgAspectRatio
            << ", MaxWarp=" << outScene.quality2D.maxWarpageDeg << " deg";
        outScene.summaryText = oss.str();
    }

    populateSceneDiagnostics(outScene);
}

bool runNetgenCadPipeline(
    const std::string& cadPath,
    bool generateVolume,
    bool quadDominated,
    const NetgenMeshSettings& settings,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    using namespace nglib;
    std::lock_guard<std::mutex> lock(netgenMutex());
    ensureNgInit();

    const std::filesystem::path fsPath(cadPath);
    const std::string ext = lowercaseExt(fsPath);

    outScene = MeshSceneSnapshot{};
    outScene.sourceLabel = fsPath.filename().string();
    outScene.is2DShellMesh = !generateVolume;

    const bool isSampleDuct = (outScene.sourceLabel == "mesher_mani_duct.step" ||
                               outScene.sourceLabel == "step3_duct.step");

    Ng_Meshing_Parameters mp;
    mp.uselocalh = 1;
    mp.maxh = (isSampleDuct || settings.overrideSizeBounds) ? settings.maxh : 1.0e6;
    mp.minh = (isSampleDuct || settings.overrideSizeBounds) ? settings.minh : 0.0;
    mp.grading = settings.grading;
    mp.fineness = settings.fineness;
    mp.elementsperedge = settings.elementsPerEdge;
    mp.elementspercurve = settings.elementsPerCurve;
    mp.quad_dominated = quadDominated ? 1 : 0;
    mp.optsurfmeshenable = 1;
    mp.optvolmeshenable = generateVolume ? 1 : 0;

    if (ext == ".stl") {
        if (!tryNetgenStlFile(cadPath, generateVolume, isBinaryStlFile(fsPath), mp, outScene, errMsg))
            return false;
        finalizeNetgenSceneSummary(generateVolume, outScene);
        return true;
    }

    TopoDS_Shape occShape;
    double bboxDiag = 100.0;
    std::array<double, 3> bboxSize{0.0, 0.0, 0.0};
    int occFreeEdges = 0;
    int occFaces = 0;
    const bool haveOccShape = readOccShape(fsPath, occShape, nullptr);
    if (haveOccShape) {
        bboxDiag = computeOccBoundingBoxDiag(occShape, &bboxSize);
        occFreeEdges = countOccFreeBoundaryEdges(occShape);
        TopTools_IndexedMapOfShape shapeFaces;
        TopExp::MapShapes(occShape, TopAbs_FACE, shapeFaces);
        occFaces = shapeFaces.Extent();
    }

    if (!isSampleDuct && !settings.overrideSizeBounds && haveOccShape) {
        mp.maxh = std::clamp(bboxDiag * 0.08, 1e-4, 1.0e5);
        mp.minh = std::clamp(bboxDiag * 0.004, 1e-6, mp.maxh * 0.25);
    }

    // Attempt 1: Direct Netgen OCCT meshing with bounding-box-aware size bounds
    bool edgeSurfFailed = false;
    std::string stageErr;
    if (tryNetgenOccFile(cadPath, ext, generateVolume, isSampleDuct, bboxDiag, settings, mp,
                         outScene, edgeSurfFailed, &stageErr)) {
        finalizeNetgenSceneSummary(generateVolume, outScene);
        return true;
    }

    // Attempt 2: Automatic OCCT ShapeFix_Shape + Sewing heal into temp BREP and retry
    if (haveOccShape && edgeSurfFailed) {
        const double healTol = std::clamp(bboxDiag * 1e-4, 1e-5, 0.5);
        const TopoDS_Shape healedShape = healOccShapeForMeshing(occShape, healTol);
        const std::filesystem::path tempHealBrep =
            std::filesystem::temp_directory_path() / "mesher_mani_autoheal.brep";
        std::error_code ec;
        if (BRepTools::Write(healedShape, tempHealBrep.string().c_str())) {
            Ng_Meshing_Parameters retryMp = mp;
            if (!settings.overrideSizeBounds) {
                retryMp.minh = std::max(mp.minh, std::clamp(bboxDiag * 0.008, 1e-5, retryMp.maxh * 0.35));
            }
            retryMp.fineness = std::min(mp.fineness, 0.3);
            retryMp.elementsperedge = std::min(mp.elementsperedge, 1.5);
            retryMp.elementspercurve = std::min(mp.elementspercurve, 1.5);

            outScene = MeshSceneSnapshot{};
            outScene.sourceLabel = fsPath.filename().string() + " [Auto-Healed]";
            outScene.is2DShellMesh = !generateVolume;

            bool retryEdgeSurfFailed = false;
            std::string retryErr;
            const bool retryOk = tryNetgenOccFile(
                tempHealBrep.string(), ".brep", generateVolume, isSampleDuct, bboxDiag,
                settings, retryMp, outScene, retryEdgeSurfFailed, &retryErr);
            std::filesystem::remove(tempHealBrep, ec);
            if (retryOk) {
                finalizeNetgenSceneSummary(generateVolume, outScene);
                return true;
            }
            edgeSurfFailed = retryEdgeSurfFailed;
            stageErr = retryErr;
        }

        // Attempt 3: OCCT BRepMesh_IncrementalMesh welded surface (+ Netgen STL volume fallback if closed)
        if (edgeSurfFailed) {
            MeshSceneSnapshot occSurf;
            std::string tessErr;
            if (tessellateOccShapeToScene(healedShape, fsPath.filename().string(), bboxDiag, occSurf, &tessErr)) {
                if (!generateVolume) {
                    outScene = std::move(occSurf);
                    outScene.sourceLabel = fsPath.filename().string() + " [OCCT Surface]";
                    finalizeNetgenSceneSummary(false, outScene);
                    return true;
                }

                const std::filesystem::path tempStl =
                    std::filesystem::temp_directory_path() / "mesher_mani_fallback.stl";
                if (writeBinaryStlFromTriangles(tempStl.string(), occSurf.points, occSurf.surfaceTriangles)) {
                    MeshSceneSnapshot stlVolScene;
                    stlVolScene.sourceLabel = fsPath.filename().string() + " [OCCT->STL Fallback]";
                    stlVolScene.is2DShellMesh = false;
                    std::string stlErr;
                    const bool stlVolOk = tryNetgenStlFile(
                        tempStl.string(), true, true, mp, stlVolScene, &stlErr);
                    std::filesystem::remove(tempStl, ec);
                    if (stlVolOk) {
                        TopTools_IndexedMapOfShape healedFaces;
                        TopExp::MapShapes(healedShape, TopAbs_FACE, healedFaces);
                        if (healedFaces.Extent() > 0) {
                            populateOccFaceMetadata(healedFaces, stlVolScene);
                            assignTriFaceTagsFromOcc(healedFaces, bboxDiag, stlVolScene);
                        }
                        outScene = std::move(stlVolScene);
                        finalizeNetgenSceneSummary(true, outScene);
                        return true;
                    }
                    stageErr = stlErr;
                }
            }
        }
    }

    if (errMsg) {
        std::ostringstream oss;
        oss << stageErr;
        if (haveOccShape) {
            oss << " (Faces=" << occFaces
                << ", Free boundary edges=" << occFreeEdges
                << ", Size=" << bboxSize[0] << " x " << bboxSize[1] << " x " << bboxSize[2] << ".";
            if (generateVolume && occFreeEdges > 0)
                oss << " Open sheet detected — run '2D Shell Mesh' or 'Heal & Sew CAD'.";
            oss << ")";
        }
        *errMsg = oss.str();
    }
    return false;
}

} // namespace

bool MeshingPipeline::importCadPreview(
    const std::string& cadPath,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    const std::filesystem::path fsPath(cadPath);
    const std::string ext = lowercaseExt(fsPath);

    if (ext == ".stl") {
        ImportedMeshData imported;
        if (!MeshImporter::importFile(cadPath, imported, errMsg))
            return false;
        outScene = MeshSceneSnapshot{};
        outScene.sourceLabel = fsPath.filename().string() + " [STL CAD]";
        outScene.is2DShellMesh = true;
        outScene.points = std::move(imported.points);
        outScene.surfaceTriangles = std::move(imported.surfaceTriangles);
        outScene.surfaceFaceIds = std::move(imported.surfaceFaceIds);
        outScene.surfaceQuads = std::move(imported.surfaceQuads);
        outScene.surfaceQuadFaceIds = std::move(imported.surfaceQuadFaceIds);
        outScene.faceLabels = imported.groupLabels.empty()
            ? std::vector<std::string>{"Tag #1: STL_Surface"}
            : std::move(imported.groupLabels);
        outScene.patches = buildPatchesGeometric(outScene.points, outScene.surfaceTriangles, outScene.surfaceFaceIds, true);
        outScene.quality2D = Mesh1D2DQuality::evaluate2D(
            outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
        populateSceneDiagnostics(outScene);

        std::ostringstream oss;
        oss << "CAD Preview (" << fsPath.filename().string() << "): "
            << outScene.points.size() << " pts, "
            << outScene.surfaceTriangles.size() << " tris | Size="
            << outScene.bounds.span.x() << " x "
            << outScene.bounds.span.y() << " x "
            << outScene.bounds.span.z()
            << " | Free edges=" << outScene.topology.freeEdgeCount;
        outScene.summaryText = oss.str();
        return true;
    }

    TopoDS_Shape shape;
    if (!readOccShape(fsPath, shape, errMsg))
        return false;

    std::array<double, 3> bboxSize{0.0, 0.0, 0.0};
    const double bboxDiag = computeOccBoundingBoxDiag(shape, &bboxSize);
    const int occFreeEdges = countOccFreeBoundaryEdges(shape);

    if (!tessellateOccShapeToScene(shape, fsPath.filename().string() + " [CAD]", bboxDiag, outScene, errMsg))
        return false;

    std::ostringstream oss;
    oss << "CAD Preview (" << fsPath.filename().string() << "): "
        << outScene.faceLabels.size() << " faces, "
        << outScene.surfaceTriangles.size() << " facets | Size="
        << bboxSize[0] << " x " << bboxSize[1] << " x " << bboxSize[2]
        << " | Free edges=" << occFreeEdges
        << (occFreeEdges > 0 ? " (open sheet — use 2D Shell or Heal & Sew)" : " (closed solid)")
        << " | Ready to mesh (1D / 2D / 3D)";
    outScene.summaryText = oss.str();
    return true;
}

bool MeshingPipeline::createDefaultDuctStep(const std::string& stepPath, std::string* errMsg)
{
    TopoDS_Shape box = BRepPrimAPI_MakeBox(120.0, 40.0, 40.0).Shape();
    STEPControl_Writer writer;
    if (writer.Transfer(box, STEPControl_AsIs) != IFSelect_RetDone) {
        if (errMsg)
            *errMsg = "Failed to transfer sample OCCT duct to STEP writer.";
        return false;
    }
    if (writer.Write(stepPath.c_str()) != IFSelect_RetDone) {
        if (errMsg)
            *errMsg = "Failed to write STEP file: " + stepPath;
        return false;
    }
    return true;
}

bool MeshingPipeline::runCadTo1dBeamMesh(
    const std::string& cadPath,
    double targetSegLength,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    const std::filesystem::path fsPath(cadPath);
    const std::string ext = lowercaseExt(fsPath);

    outScene = MeshSceneSnapshot{};
    outScene.sourceLabel = fsPath.filename().string() + " [1D Beams]";
    outScene.is1DMesh = true;

    if (ext == ".stl") {
        // Extract unique mesh edges as 1D BAR_2 segments when given an STL
        using namespace nglib;
        std::lock_guard<std::mutex> lock(netgenMutex());
        ensureNgInit();

        Ng_STL_Geometry* stlGeom = Ng_STL_LoadGeometry(cadPath.c_str(), isBinaryStlFile(fsPath) ? 1 : 0);
        if (!stlGeom) {
            if (errMsg)
                *errMsg = "Failed to load STL for 1D edge extraction.";
            return false;
        }
        Ng_Mesh* mesh = Ng_NewMesh();
        Ng_Meshing_Parameters mp;
        mp.maxh = 1.0e6;
        if (Ng_STL_InitSTLGeometry(stlGeom) != NG_OK ||
            Ng_STL_MakeEdges(stlGeom, mesh, &mp) != NG_OK ||
            Ng_STL_GenerateSurfaceMesh(stlGeom, mesh, &mp) != NG_OK) {
            if (errMsg)
                *errMsg = "Netgen failed extracting STL edges.";
            return false;
        }
        extractNetgenMesh(mesh, false, outScene);
        std::set<std::pair<int, int>> uniqueEdges;
        for (const auto& tri : outScene.surfaceTriangles) {
            for (int k = 0; k < 3; ++k) {
                int a = tri[k];
                int b = tri[(k + 1) % 3];
                if (a > b)
                    std::swap(a, b);
                if (uniqueEdges.insert({a, b}).second)
                    outScene.bars.push_back({a, b});
            }
        }
        outScene.surfaceTriangles.clear();
    } else {
        TopoDS_Shape shape;
        if (!readOccShape(fsPath, shape, errMsg))
            return false;

        TopTools_IndexedMapOfShape vtxMap;
        TopExp::MapShapes(shape, TopAbs_VERTEX, vtxMap);
        outScene.points.reserve(static_cast<size_t>(vtxMap.Extent()));
        for (int i = 1; i <= vtxMap.Extent(); ++i) {
            const gp_Pnt gp = BRep_Tool::Pnt(TopoDS::Vertex(vtxMap.FindKey(i)));
            outScene.points.emplace_back(gp.X(), gp.Y(), gp.Z());
        }

        TopTools_IndexedMapOfShape edgeMap;
        TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
        const double segLen = std::max(1e-3, targetSegLength);

        for (int e = 1; e <= edgeMap.Extent(); ++e) {
            const TopoDS_Edge edge = TopoDS::Edge(edgeMap.FindKey(e));
            if (BRep_Tool::Degenerated(edge))
                continue;

            BRepAdaptor_Curve curve(edge);
            const double arcLen = GCPnts_AbscissaPoint::Length(curve);
            const int numSegments = std::max(1, static_cast<int>(std::ceil(arcLen / segLen)));

            const TopoDS_Vertex vFirst = TopExp::FirstVertex(edge, Standard_True);
            const TopoDS_Vertex vLast = TopExp::LastVertex(edge, Standard_True);
            const int startNode = vtxMap.FindIndex(vFirst) - 1;
            const int endNode = vtxMap.FindIndex(vLast) - 1;
            if (startNode < 0 || endNode < 0)
                continue;

            if (numSegments == 1) {
                outScene.bars.push_back({startNode, endNode});
                continue;
            }

            GCPnts_UniformAbscissa splitter(curve, numSegments + 1);
            if (!splitter.IsDone() || splitter.NbPoints() < 2) {
                outScene.bars.push_back({startNode, endNode});
                continue;
            }

            // Determine curve parameter direction relative to FirstVertex
            const gp_Pnt pParam1 = curve.Value(splitter.Parameter(1));
            const bool forward = pParam1.Distance(BRep_Tool::Pnt(vFirst)) <= pParam1.Distance(BRep_Tool::Pnt(vLast));

            int prevNode = startNode;
            const int nbPts = splitter.NbPoints();
            for (int k = 2; k < nbPts; ++k) {
                const int paramIdx = forward ? k : (nbPts - k + 1);
                const gp_Pnt p = curve.Value(splitter.Parameter(paramIdx));
                const int newIdx = static_cast<int>(outScene.points.size());
                outScene.points.emplace_back(p.X(), p.Y(), p.Z());
                outScene.bars.push_back({prevNode, newIdx});
                prevNode = newIdx;
            }
            outScene.bars.push_back({prevNode, endNode});
        }
        outScene.faceLabels = {
            "1D Edges: " + std::to_string(edgeMap.Extent()) + " CAD edges",
            "1D Joints: " + std::to_string(vtxMap.Extent()) + " shared vertices"
        };
    }

    if (outScene.bars.empty()) {
        if (errMsg)
            *errMsg = "No 1D BAR_2 segments could be generated from input geometry.";
        return false;
    }

    outScene.quality1D = Mesh1D2DQuality::evaluate1D(outScene.points, outScene.bars);

    std::ostringstream oss;
    oss << "1D Beam/Edge Mesh (" << outScene.sourceLabel << "): "
        << outScene.points.size() << " nodes, " << outScene.bars.size()
        << " BAR_2 | Length min=" << outScene.quality1D.minLength
        << ", avg=" << outScene.quality1D.avgLength << " mm";
    outScene.summaryText = oss.str();
    populateSceneDiagnostics(outScene);
    return true;
}

bool MeshingPipeline::runCadTo2dShellMesh(
    const std::string& cadPath,
    bool quadDominated,
    const NetgenMeshSettings& settings,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    return runNetgenCadPipeline(cadPath, false, quadDominated, settings, outScene, errMsg);
}

bool MeshingPipeline::runCadToNetgen(
    const std::string& cadPath,
    const NetgenMeshSettings& settings,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    return runNetgenCadPipeline(cadPath, true, false, settings, outScene, errMsg);
}

bool MeshingPipeline::runMmgAdaptation(
    const MeshSceneSnapshot& inputScene,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    return runMmgAdaptationWithTarget(inputScene, 0.0, outScene, errMsg);
}

bool MeshingPipeline::runMmgAdaptationWithTarget(
    const MeshSceneSnapshot& inputScene,
    double targetEdgeSize,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    if (inputScene.points.empty() || inputScene.tets.empty()) {
        if (errMsg)
            *errMsg = "Run 3D Netgen volume meshing first before MMG3D adaptation.";
        return false;
    }

    MmgMeshData mmgIn;
    mmgIn.points = inputScene.points;
    mmgIn.tets = inputScene.tets;
    mmgIn.triangles = inputScene.surfaceTriangles;
    mmgIn.triangleRefs = inputScene.surfaceFaceIds;

    Eigen::Vector3d minPt = inputScene.points.front();
    Eigen::Vector3d maxPt = inputScene.points.front();
    for (const auto& p : inputScene.points) {
        minPt = minPt.cwiseMin(p);
        maxPt = maxPt.cwiseMax(p);
    }
    const Eigen::Vector3d span = maxPt - minPt;
    const double diag = std::max(1e-3, span.norm());
    const Eigen::Vector3d focusCenter = minPt + Eigen::Vector3d(0.25 * span.x(), 0.5 * span.y(), 0.5 * span.z());
    const double focusRadius = 0.18 * diag;

    std::vector<double> targetSizes(mmgIn.points.size(), 0.08 * diag);
    MmgRemeshOptions opts;
    if (targetEdgeSize > 0.0) {
        std::fill(targetSizes.begin(), targetSizes.end(), targetEdgeSize);
        opts.hmin = std::max(1e-4, targetEdgeSize * 0.4);
        opts.hmax = std::max(opts.hmin * 2.0, targetEdgeSize * 2.0);
        opts.hgrad = 1.25;
    } else {
        for (size_t i = 0; i < mmgIn.points.size(); ++i) {
            const double d = (mmgIn.points[i] - focusCenter).norm();
            targetSizes[i] = (d <= focusRadius) ? (0.02 * diag) : (0.075 * diag);
        }
        opts.hmin = 0.008 * diag;
        opts.hmax = 0.12 * diag;
        opts.hgrad = 1.2;
    }

    MmgMeshData mmgOut;
    if (!MmgRemesher::remesh(mmgIn, targetSizes, opts, mmgOut)) {
        if (errMsg)
            *errMsg = "MMG3D_mmg3dlib failed during adaptation.";
        return false;
    }

    outScene = inputScene;
    outScene.sourceLabel = inputScene.sourceLabel + " [MMG3D]";
    outScene.points = std::move(mmgOut.points);
    outScene.tets = std::move(mmgOut.tets);
    outScene.surfaceTriangles = std::move(mmgOut.triangles);
    outScene.surfaceFaceIds = std::move(mmgOut.triangleRefs);
    outScene.patches = buildPatchesGeometric(outScene.points, outScene.surfaceTriangles, outScene.surfaceFaceIds, true);
    outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);
    populateSceneDiagnostics(outScene);

    std::ostringstream oss;
    oss << "MMG3D adapted: " << outScene.points.size() << " nodes, "
        << outScene.tets.size() << " tets | Inverted=" << outScene.qualityReport.invertedCount
        << ", AvgAR=" << outScene.qualityReport.avgAspectRatio
        << ", AvgOrtho=" << outScene.qualityReport.avgOrthogonality;
    outScene.summaryText = oss.str();
    return true;
}

bool MeshingPipeline::runBoundaryLayerPrisms(
    const MeshSceneSnapshot& inputScene,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    return runBoundaryLayerPrismsWithSettings(
        inputScene, 1025.0, 5.0, 1.08e-3, 1.0, 1.0, 5, 1.2, outScene, errMsg);
}

bool MeshingPipeline::runBoundaryLayerPrismsWithSettings(
    const MeshSceneSnapshot& inputScene,
    double fluidDensity,
    double flowVelocity,
    double dynamicViscosity,
    double refLength,
    double targetYPlus,
    int numLayers,
    double growthRatio,
    MeshSceneSnapshot& outScene,
    std::string* errMsg,
    double minFirstLayerHeightMm,
    double maxFirstLayerHeightMm)
{
    if (inputScene.points.empty() || inputScene.surfaceTriangles.empty()) {
        if (errMsg)
            *errMsg = "Generate a surface/volume mesh first before extruding boundary-layer prisms.";
        return false;
    }

    auto toLowerCopy = [](std::string s) {
        for (char& ch : s)
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return s;
    };

    std::vector<std::array<int, 3>> wallTris;
    std::vector<CgnsBoundaryPatch> preservedPatches;

    if (!inputScene.patches.empty()) {
        for (const auto& patch : inputScene.patches) {
            if (patch.kind == CgnsBcKind::Wall) {
                wallTris.insert(wallTris.end(), patch.triangles.begin(), patch.triangles.end());
            } else {
                preservedPatches.push_back(patch);
            }
        }
    } else if (!inputScene.faceLabels.empty() && inputScene.surfaceFaceIds.size() == inputScene.surfaceTriangles.size()) {
        std::vector<bool> labelIsWall(inputScene.faceLabels.size(), false);
        for (size_t li = 0; li < inputScene.faceLabels.size(); ++li) {
            const std::string low = toLowerCopy(inputScene.faceLabels[li]);
            if (low.find("wall") != std::string::npos || low.find("hull") != std::string::npos)
                labelIsWall[li] = true;
        }
        for (size_t i = 0; i < inputScene.surfaceTriangles.size(); ++i) {
            const int fid = inputScene.surfaceFaceIds[i];
            if (fid >= 1 && static_cast<size_t>(fid) <= labelIsWall.size() && labelIsWall[static_cast<size_t>(fid - 1)])
                wallTris.push_back(inputScene.surfaceTriangles[i]);
        }
    }

    if (wallTris.empty()) {
        if (errMsg)
            *errMsg = "No explicit Wall boundary patch or wall label found; assign a Wall boundary condition before extruding prisms.";
        return false;
    }

    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const auto& p : inputScene.points)
        centroid += p;
    centroid /= static_cast<double>(inputScene.points.size());

    const double y1Meters = BoundaryLayerMesher::computeFirstLayerHeight(
        fluidDensity, flowVelocity, dynamicViscosity, refLength, targetYPlus);
    const double unclampedHeightMm = y1Meters * 1000.0;
    const double minLim = std::max(1e-6, minFirstLayerHeightMm);
    const double maxLim = std::max(minLim, maxFirstLayerHeightMm);
    const double usedHeightMm = std::clamp(unclampedHeightMm, minLim, maxLim);
    const bool wasClamped = std::abs(usedHeightMm - unclampedHeightMm) > 1e-12;
    const double achievedYPlus = (unclampedHeightMm > 1e-18)
        ? (targetYPlus * (usedHeightMm / unclampedHeightMm))
        : targetYPlus;

    BoundaryLayerParams blParams;
    blParams.firstLayerHeight = usedHeightMm;
    blParams.growthRatio = std::clamp(growthRatio, 1.05, 1.6);
    blParams.numLayers = std::clamp(numLayers, 1, 20);
    blParams.minFirstLayerHeight = minLim;
    blParams.maxFirstLayerHeight = maxLim;

    const BoundaryLayerResult bl = BoundaryLayerMesher::extrudePrismLayers(
        inputScene.points, wallTris, centroid, blParams);

    if (bl.prisms.empty()) {
        if (errMsg)
            *errMsg = "Boundary-layer prism extrusion produced 0 prisms.";
        return false;
    }

    const int origPtCount = static_cast<int>(inputScene.points.size());
    const int nWallVerts = static_cast<int>(bl.wallLocalToGlobal.size());
    const int capLocalOffset = nWallVerts * blParams.numLayers;

    outScene = MeshSceneSnapshot{};
    outScene.sourceLabel = inputScene.sourceLabel + " [BL Prisms]";
    outScene.points = inputScene.points;
    outScene.points.reserve(inputScene.points.size() + (bl.points.size() - static_cast<size_t>(nWallVerts)));

    std::vector<int> blLocalToGlobal(bl.points.size(), -1);
    for (int i = 0; i < nWallVerts; ++i)
        blLocalToGlobal[static_cast<size_t>(i)] = bl.wallLocalToGlobal[static_cast<size_t>(i)];

    for (size_t k = static_cast<size_t>(nWallVerts); k < bl.points.size(); ++k) {
        blLocalToGlobal[k] = static_cast<int>(outScene.points.size());
        outScene.points.push_back(bl.points[k]);
    }

    std::vector<int> wallGlobalToCapGlobal(origPtCount, -1);
    for (int i = 0; i < nWallVerts; ++i) {
        const int gWall = bl.wallLocalToGlobal[static_cast<size_t>(i)];
        const int gCap = blLocalToGlobal[static_cast<size_t>(capLocalOffset + i)];
        wallGlobalToCapGlobal[static_cast<size_t>(gWall)] = gCap;
    }

    outScene.prisms.reserve(bl.prisms.size());
    for (const auto& p : bl.prisms) {
        outScene.prisms.push_back({
            blLocalToGlobal[static_cast<size_t>(p[0])],
            blLocalToGlobal[static_cast<size_t>(p[1])],
            blLocalToGlobal[static_cast<size_t>(p[2])],
            blLocalToGlobal[static_cast<size_t>(p[3])],
            blLocalToGlobal[static_cast<size_t>(p[4])],
            blLocalToGlobal[static_cast<size_t>(p[5])]
        });
    }

    // Preserve core tetrahedra conformally attached to the prism cap vertices
    outScene.tets.reserve(inputScene.tets.size());
    for (const auto& tet : inputScene.tets) {
        std::array<int, 4> remapped = tet;
        for (int& v : remapped) {
            if (v >= 0 && v < origPtCount && wallGlobalToCapGlobal[static_cast<size_t>(v)] >= 0)
                v = wallGlobalToCapGlobal[static_cast<size_t>(v)];
        }
        outScene.tets.push_back(remapped);
    }

    std::vector<std::array<int, 3>> baseGlobalTris;
    baseGlobalTris.reserve(bl.baseTriangles.size());
    for (const auto& tri : bl.baseTriangles) {
        baseGlobalTris.push_back({
            blLocalToGlobal[static_cast<size_t>(tri[0])],
            blLocalToGlobal[static_cast<size_t>(tri[1])],
            blLocalToGlobal[static_cast<size_t>(tri[2])]
        });
    }

    std::vector<std::array<int, 3>> capGlobalTris;
    capGlobalTris.reserve(bl.capTriangles.size());
    for (const auto& tri : bl.capTriangles) {
        capGlobalTris.push_back({
            blLocalToGlobal[static_cast<size_t>(tri[0])],
            blLocalToGlobal[static_cast<size_t>(tri[1])],
            blLocalToGlobal[static_cast<size_t>(tri[2])]
        });
    }

    outScene.invertedPrismsOrHexes = bl.invertedPrisms;
    outScene.physicalYPlusHeightMm = usedHeightMm;
    outScene.requestedYPlus = targetYPlus;
    outScene.achievedYPlus = achievedYPlus;
    outScene.yPlusClamped = wasClamped;

    // Consistent 1-based tags matching faceLabels 1-to-1
    outScene.surfaceTriangles.clear();
    outScene.surfaceFaceIds.clear();
    outScene.faceLabels.clear();
    outScene.patches.clear();

    outScene.faceLabels.push_back("Tag #1: Wall Base (BCWall)");
    for (const auto& tri : baseGlobalTris) {
        outScene.surfaceTriangles.push_back(tri);
        outScene.surfaceFaceIds.push_back(1);
    }
    outScene.patches.push_back({"duct_wall_base", CgnsBcKind::Wall, std::move(baseGlobalTris), {}});

    outScene.faceLabels.push_back("Tag #2: Prism Cap Interface");
    for (const auto& tri : capGlobalTris) {
        outScene.surfaceTriangles.push_back(tri);
        outScene.surfaceFaceIds.push_back(2);
    }
    outScene.patches.push_back({"prism_cap", CgnsBcKind::Interface, std::move(capGlobalTris), {}});

    int nextTag = 3;
    for (auto& p : preservedPatches) {
        outScene.faceLabels.push_back(
            "Tag #" + std::to_string(nextTag) + ": " + p.name + " (" +
            ShipBoundaryAssigner::bcKindDisplayName(p.kind) + ")");
        for (const auto& tri : p.triangles) {
            outScene.surfaceTriangles.push_back(tri);
            outScene.surfaceFaceIds.push_back(nextTag);
        }
        outScene.patches.push_back(std::move(p));
        ++nextTag;
    }

    if (!outScene.tets.empty())
        outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);
    populateSceneDiagnostics(outScene);

    std::ostringstream oss;
    oss << "BL Prisms (PENTA_6): " << bl.prisms.size() << " prisms (" << blParams.numLayers
        << " layers, firstH=" << usedHeightMm << " mm), coreTets=" << outScene.tets.size()
        << ", reqY+=" << targetYPlus << ", achY+=" << achievedYPlus
        << ", inverted=" << bl.invertedPrisms;
    if (wasClamped)
        oss << " [WARNING: y1 clamped from " << unclampedHeightMm << " mm to " << usedHeightMm << " mm]";
    outScene.summaryText = oss.str();
    return true;
}

bool MeshingPipeline::healAndSewCad(
    const std::string& inputCadPath,
    const std::string& outputBrepPath,
    double tolerance,
    std::string& reportSummary,
    std::string* errMsg)
{
    const std::filesystem::path fsPath(inputCadPath);
    TopoDS_Shape shape;
    if (!readOccShape(fsPath, shape, errMsg))
        return false;

    const int freeBefore = countOccFreeBoundaryEdges(shape);

    ShapeFix_Shape fixer(shape);
    fixer.SetPrecision(tolerance);
    fixer.SetMaxTolerance(std::max(tolerance * 10.0, tolerance));
    fixer.Perform();
    const TopoDS_Shape fixedShape = fixer.Shape();

    BRepBuilderAPI_Sewing sewer(tolerance);
    sewer.Add(fixedShape);
    sewer.Perform();
    const TopoDS_Shape sewnShape = sewer.SewedShape();
    if (sewnShape.IsNull()) {
        if (errMsg)
            *errMsg = "OCCT BRepBuilderAPI_Sewing returned a null shape.";
        return false;
    }

    const int freeAfter = countOccFreeBoundaryEdges(sewnShape);
    if (!BRepTools::Write(sewnShape, outputBrepPath.c_str())) {
        if (errMsg)
            *errMsg = "Failed to write healed CAD shape to: " + outputBrepPath;
        return false;
    }

    std::ostringstream oss;
    oss << "CAD Heal & Stitch (" << fsPath.filename().string()
        << ", tol=" << tolerance << "): free boundary edges "
        << freeBefore << " -> " << freeAfter;
    reportSummary = oss.str();
    return true;
}

bool MeshingPipeline::mergeCoincidentNodes(
    const MeshSceneSnapshot& inputScene,
    double tolerance,
    MeshSceneSnapshot& outScene,
    int& outMergedCount,
    std::string* errMsg)
{
    if (inputScene.points.empty()) {
        if (errMsg)
            *errMsg = "No active mesh loaded to merge coincident nodes.";
        return false;
    }

    outScene = inputScene;
    outMergedCount = MeshRepair::mergeDuplicateNodes(
        outScene.points,
        outScene.bars,
        outScene.surfaceTriangles,
        outScene.surfaceFaceIds,
        outScene.surfaceQuads,
        outScene.surfaceQuadFaceIds,
        outScene.tets,
        outScene.prisms,
        outScene.hexes,
        outScene.patches,
        tolerance);

    if (outScene.is1DMesh)
        outScene.quality1D = Mesh1D2DQuality::evaluate1D(outScene.points, outScene.bars);
    else if (outScene.is2DShellMesh)
        outScene.quality2D = Mesh1D2DQuality::evaluate2D(outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
    else if (!outScene.tets.empty())
        outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);

    populateSceneDiagnostics(outScene);

    std::ostringstream oss;
    oss << "Equivalence (" << outScene.sourceLabel << "): merged " << outMergedCount
        << " nodes | Free edges=" << outScene.topology.freeEdgeCount
        << ", Non-manifold=" << outScene.topology.nonManifoldEdgeCount
        << (outScene.topology.watertight ? " (Watertight)" : "");
    outScene.summaryText = oss.str();
    return true;
}

bool MeshingPipeline::smoothSurfaceScene(
    const MeshSceneSnapshot& inputScene,
    int iterations,
    double relaxation,
    MeshSceneSnapshot& outScene,
    int& outSmoothedCount,
    std::string* errMsg)
{
    if (inputScene.points.empty() ||
        (inputScene.surfaceTriangles.empty() && inputScene.surfaceQuads.empty())) {
        if (errMsg)
            *errMsg = "Generate or import a 2D/3D surface mesh first before smoothing.";
        return false;
    }

    outScene = inputScene;
    outScene.sourceLabel = inputScene.sourceLabel + " [Smoothed]";
    outSmoothedCount = MeshRepair::smoothSurfaceMesh(
        outScene.points,
        outScene.surfaceTriangles,
        outScene.surfaceFaceIds,
        outScene.surfaceQuads,
        outScene.surfaceQuadFaceIds,
        iterations,
        relaxation);

    outScene.quality2D = Mesh1D2DQuality::evaluate2D(
        outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
    if (!outScene.tets.empty())
        outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);
    populateSceneDiagnostics(outScene);

    std::ostringstream oss;
    oss << "Laplacian Smooth: adjusted " << outSmoothedCount << " interior vertices | "
        << "AvgAR=" << outScene.quality2D.avgAspectRatio
        << ", MaxSkew=" << outScene.quality2D.maxSkewness;
    outScene.summaryText = oss.str();
    return true;
}

bool MeshingPipeline::runStructuredTfiCht(
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    TfiBlockSpec spec;
    spec.lengthX = 120.0;
    spec.widthY = 40.0;
    spec.zMin = 0.0;
    spec.zMax = 40.0;
    spec.outletScaleYZ = 0.85;
    spec.nx = 16;
    spec.ny = 10;
    spec.nz = 10;

    const HexMeshData cht = StructuredTfiMesher::generateConformalFluidSolidDuct(spec, 6.0, 3);
    if (cht.fluidHexes.empty()) {
        if (errMsg)
            *errMsg = "Structured TFI generation returned empty hexes.";
        return false;
    }

    outScene = MeshSceneSnapshot{};
    outScene.sourceLabel = "TFI_Conformal_Fluid_Solid_CHT";
    outScene.points = cht.points;
    outScene.hexes = cht.fluidHexes;
    outScene.hexes.insert(outScene.hexes.end(), cht.solidHexes.begin(), cht.solidHexes.end());
    outScene.sharedChtNodes = cht.sharedInterfaceNodes;
    outScene.invertedPrismsOrHexes = cht.invertedHexes;

    auto addPatch = [&](const std::string& name,
                        CgnsBcKind kind,
                        const std::string& labelDesc,
                        const std::vector<std::array<int, 4>>& quads) {
        if (quads.empty())
            return;
        const int tag = static_cast<int>(outScene.faceLabels.size()) + 1;
        outScene.faceLabels.push_back("Tag #" + std::to_string(tag) + ": " + labelDesc);
        appendQuadPatchAsTris(quads, tag, outScene.surfaceTriangles, outScene.surfaceFaceIds);
        for (const auto& q : quads) {
            outScene.surfaceQuads.push_back(q);
            outScene.surfaceQuadFaceIds.push_back(tag);
        }
        outScene.patches.push_back({name, kind, {}, quads});
    };

    addPatch("inlet", CgnsBcKind::Inflow, "Fluid Inlet (QUAD_4)", cht.inletQuads);
    addPatch("outlet", CgnsBcKind::Outflow, "Fluid Outlet (QUAD_4)", cht.outletQuads);
    addPatch("cht_interface", CgnsBcKind::Interface, "Conformal CHT Interface", cht.chtInterfaceQuads);
    addPatch("fluid_bottom_wall", CgnsBcKind::Wall, "Fluid Bottom Wall (QUAD_4)", cht.fluidBottomQuads);
    addPatch("fluid_side_walls", CgnsBcKind::Wall, "Fluid Side Walls (QUAD_4)", cht.fluidSideQuads);
    addPatch("solid_outer_wall", CgnsBcKind::Wall, "Solid Outer Wall (QUAD_4)", cht.solidOuterQuads);
    addPatch("solid_side_walls", CgnsBcKind::Wall, "Solid Side Walls (QUAD_4)", cht.solidSideQuads);
    addPatch("solid_end_walls", CgnsBcKind::Wall, "Solid End Walls (QUAD_4)", cht.solidEndQuads);

    std::ostringstream oss;
    oss << "Structured TFI CHT: " << cht.fluidHexes.size() << " fluid + "
        << cht.solidHexes.size() << " solid HEXA_8 | Shared CHT nodes="
        << cht.sharedInterfaceNodes << ", inverted=" << cht.invertedHexes;
    outScene.summaryText = oss.str();
    populateSceneDiagnostics(outScene);
    return true;
}

std::vector<CgnsBoundaryPatch> MeshingPipeline::classifyBoundaryPatches(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& triangles,
    const std::vector<int>& faceIds,
    bool ductDomain)
{
    return buildPatchesGeometric(points, triangles, faceIds, ductDomain);
}

bool MeshingPipeline::exportCgns(
    const MeshSceneSnapshot& scene,
    const std::string& cgnsPath,
    std::string* errMsg)
{
    CgnsMixedVolumeData vol;
    vol.bars = scene.bars;
    vol.tets = scene.tets;
    vol.prisms = scene.prisms;
    vol.hexes = scene.hexes;
    if (scene.is2DShellMesh && vol.tets.empty() && vol.prisms.empty() && vol.hexes.empty()) {
        vol.shellTris = scene.surfaceTriangles;
        vol.shellQuads = scene.surfaceQuads;
    }

    const std::vector<CgnsBoundaryPatch> emptyPatches;
    const auto& patchesToWrite = (!vol.tets.empty() || !vol.prisms.empty() || !vol.hexes.empty())
        ? scene.patches
        : emptyPatches;

    return CgnsExporter::exportMixedMeshWithSolutions(
        cgnsPath,
        "MesherMani_Base",
        "DomainZone",
        scene.points,
        vol,
        patchesToWrite,
        scene.solutionFields,
        errMsg);
}

bool MeshingPipeline::exportMesh(
    const MeshSceneSnapshot& scene,
    const std::string& filePath,
    std::string* errMsg)
{
    ExportMeshData data;
    data.points = scene.points;
    data.bars = scene.bars;
    data.shellTris = scene.surfaceTriangles;
    data.shellTriFaceIds = scene.surfaceFaceIds;
    data.shellQuads = scene.surfaceQuads;
    data.shellQuadFaceIds = scene.surfaceQuadFaceIds;
    data.tets = scene.tets;
    data.prisms = scene.prisms;
    data.hexes = scene.hexes;
    data.patches = scene.patches;
    data.groupLabels = scene.faceLabels;
    data.solutionFields = scene.solutionFields;

    return MeshExporter::exportFile(filePath, data, errMsg);
}

bool MeshingPipeline::importExternalMesh(
    const std::string& meshPath,
    MeshSceneSnapshot& outScene,
    std::string* errMsg)
{
    const std::filesystem::path fsPath(meshPath);
    const std::string ext = lowercaseExt(fsPath);
    outScene = MeshSceneSnapshot{};

    if (ext == ".vol") {
        using namespace nglib;
        std::lock_guard<std::mutex> lock(netgenMutex());
        ensureNgInit();

        Ng_Mesh* ngMesh = Ng_LoadMesh(meshPath.c_str());
        if (!ngMesh) {
            if (errMsg)
                *errMsg = "Ng_LoadMesh failed on Netgen .vol file: " + meshPath;
            return false;
        }

        const int ne = Ng_GetNE(ngMesh);
        const bool hasVol = (ne > 0);
        extractNetgenMesh(ngMesh, hasVol, outScene);
        Ng_DeleteMesh(ngMesh);

        if (outScene.points.empty()) {
            if (errMsg)
                *errMsg = "Netgen .vol file contained zero mesh vertices.";
            return false;
        }
        outScene.sourceLabel = fsPath.filename().string() + " [Netgen .vol]";
        outScene.surfaceFaceIds.assign(outScene.surfaceTriangles.size(), 1);
        outScene.surfaceQuadFaceIds.assign(outScene.surfaceQuads.size(), 1);
        outScene.is2DShellMesh = !hasVol && (!outScene.surfaceTriangles.empty() || !outScene.surfaceQuads.empty());
        outScene.faceLabels = {"Netgen Surface Faces"};
        if (hasVol && !outScene.tets.empty()) {
            outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);
            outScene.patches.push_back({"netgen_boundary", CgnsBcKind::Wall, outScene.surfaceTriangles, outScene.surfaceQuads});
        } else if (outScene.is2DShellMesh) {
            outScene.quality2D = Mesh1D2DQuality::evaluate2D(
                outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
        }

        std::ostringstream oss;
        oss << "Imported Netgen (.vol): " << outScene.points.size() << " pts | "
            << outScene.surfaceTriangles.size() << " tris, "
            << outScene.surfaceQuads.size() << " quads, "
            << outScene.tets.size() << " tets";
        outScene.summaryText = oss.str();
        populateSceneDiagnostics(outScene);
        return true;
    }

    ImportedMeshData imported;
    if (!MeshImporter::importFile(meshPath, imported, errMsg))
        return false;

    outScene.sourceLabel = fsPath.filename().string() + " [" + imported.formatName + "]";
    outScene.points = std::move(imported.points);
    outScene.bars = std::move(imported.bars);
    outScene.surfaceTriangles = std::move(imported.surfaceTriangles);
    outScene.surfaceFaceIds = std::move(imported.surfaceFaceIds);
    outScene.surfaceQuads = std::move(imported.surfaceQuads);
    outScene.surfaceQuadFaceIds = std::move(imported.surfaceQuadFaceIds);
    outScene.tets = std::move(imported.tets);
    outScene.prisms = std::move(imported.prisms);
    outScene.hexes = std::move(imported.hexes);
    outScene.patches = std::move(imported.patches);
    outScene.faceLabels = std::move(imported.groupLabels);
    outScene.solutionFields = std::move(imported.solutionFields);

    const bool hasVolume = !outScene.tets.empty() || !outScene.prisms.empty() || !outScene.hexes.empty();
    const bool hasShell = !outScene.surfaceTriangles.empty() || !outScene.surfaceQuads.empty();
    const bool has1D = !outScene.bars.empty();

    outScene.is1DMesh = has1D && !hasShell && !hasVolume;
    outScene.is2DShellMesh = !hasVolume && hasShell;

    std::ostringstream oss;
    oss << "Imported " << imported.formatName << " (" << fsPath.filename().string() << "): "
        << outScene.points.size() << " pts";
    if (has1D)
        oss << " | 1D bars=" << outScene.bars.size();
    if (hasShell)
        oss << " | 2D tris=" << outScene.surfaceTriangles.size()
            << ", quads=" << outScene.surfaceQuads.size();
    if (hasVolume)
        oss << " | 3D tets=" << outScene.tets.size()
            << ", prisms=" << outScene.prisms.size()
            << ", hexes=" << outScene.hexes.size();
    if (!outScene.solutionFields.empty())
        oss << " | SolFields=" << outScene.solutionFields.size();

    if (outScene.is1DMesh) {
        outScene.quality1D = Mesh1D2DQuality::evaluate1D(outScene.points, outScene.bars);
        oss << " | MinLen=" << outScene.quality1D.minLength
            << ", MaxLen=" << outScene.quality1D.maxLength;
    } else if (outScene.is2DShellMesh) {
        outScene.quality2D = Mesh1D2DQuality::evaluate2D(
            outScene.points, outScene.surfaceTriangles, outScene.surfaceQuads);
        oss << " | AvgAR=" << outScene.quality2D.avgAspectRatio
            << ", MaxSkew=" << outScene.quality2D.maxSkewness;
    } else if (!outScene.tets.empty()) {
        outScene.qualityReport = MeshQualityAnalyzer::evaluateMesh(outScene.points, outScene.tets);
        oss << " | Inverted=" << outScene.qualityReport.invertedCount
            << ", AvgAR=" << outScene.qualityReport.avgAspectRatio
            << ", AvgOrtho=" << outScene.qualityReport.avgOrthogonality;
    }

    outScene.summaryText = oss.str();
    populateSceneDiagnostics(outScene);
    return true;
}
