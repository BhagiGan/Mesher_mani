#include "CgnsExporter.h"

#include <cgnslib.h>

namespace {

CGNS_ENUMT(BCType_t) toCgnsBcType(CgnsBcKind kind)
{
    switch (kind) {
    case CgnsBcKind::Inflow:
        return CGNS_ENUMV(BCInflow);
    case CgnsBcKind::Outflow:
        return CGNS_ENUMV(BCOutflow);
    case CgnsBcKind::Symmetry:
        return CGNS_ENUMV(BCSymmetryPlane);
    case CgnsBcKind::Farfield:
        return CGNS_ENUMV(BCFarfield);
    case CgnsBcKind::Interface:
        return CGNS_ENUMV(BCGeneral);
    case CgnsBcKind::Wall:
    default:
        return CGNS_ENUMV(BCWall);
    }
}

bool checkCgns(int err, int fn, const char* step, std::string* errorMessage)
{
    if (err == CG_OK)
        return true;
    if (errorMessage) {
        const char* msg = cg_get_error();
        *errorMessage = std::string(step) + ": " + (msg ? msg : "CGNS error");
    }
    if (fn > 0)
        cg_close(fn);
    return false;
}

template <size_t N>
bool writeElementSection(
    int fn,
    int baseIdx,
    int zoneIdx,
    const char* name,
    CGNS_ENUMT(ElementType_t) elemType,
    const std::vector<std::array<int, N>>& elems,
    cgsize_t& elemCursor,
    cgsize_t& outStart,
    cgsize_t& outEnd,
    std::string* errorMessage)
{
    if (elems.empty())
        return true;

    outStart = elemCursor + 1;
    outEnd = elemCursor + static_cast<cgsize_t>(elems.size());

    std::vector<cgsize_t> conn(elems.size() * N);
    for (size_t i = 0; i < elems.size(); ++i) {
        for (size_t k = 0; k < N; ++k)
            conn[i * N + k] = static_cast<cgsize_t>(elems[i][k] + 1);
    }

    int secIdx = 0;
    if (!checkCgns(cg_section_write(fn, baseIdx, zoneIdx, name, elemType,
                                    outStart, outEnd, 0, conn.data(), &secIdx),
                   fn, name, errorMessage)) {
        return false;
    }

    elemCursor = outEnd;
    return true;
}

} // namespace

bool CgnsExporter::exportUnstructuredMesh(
    const std::string& filePath,
    const std::string& baseName,
    const std::string& zoneName,
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 4>>& tets,
    const std::vector<CgnsBoundaryPatch>& patches,
    std::string* errorMessage)
{
    CgnsMixedVolumeData vol;
    vol.tets = tets;
    return exportMixedMesh(filePath, baseName, zoneName, points, vol, patches, errorMessage);
}

bool CgnsExporter::exportMixedMesh(
    const std::string& filePath,
    const std::string& baseName,
    const std::string& zoneName,
    const std::vector<Eigen::Vector3d>& points,
    const CgnsMixedVolumeData& volume,
    const std::vector<CgnsBoundaryPatch>& patches,
    std::string* errorMessage)
{
    return exportMixedMeshWithSolutions(
        filePath, baseName, zoneName, points, volume, patches, {}, errorMessage);
}

bool CgnsExporter::exportMixedMeshWithSolutions(
    const std::string& filePath,
    const std::string& baseName,
    const std::string& zoneName,
    const std::vector<Eigen::Vector3d>& points,
    const CgnsMixedVolumeData& volume,
    const std::vector<CgnsBoundaryPatch>& patches,
    const std::vector<CgnsSolutionFieldData>& solutions,
    std::string* errorMessage)
{
    const size_t total3D = volume.tets.size() + volume.prisms.size() + volume.hexes.size();
    const size_t total2D = volume.shellTris.size() + volume.shellQuads.size();
    const size_t total1D = volume.bars.size();

    int cellDim = 0;
    size_t primaryElemCount = 0;
    if (total3D > 0) {
        cellDim = 3;
        primaryElemCount = total3D;
    } else if (total2D > 0) {
        cellDim = 2;
        primaryElemCount = total2D;
    } else if (total1D > 0) {
        cellDim = 1;
        primaryElemCount = total1D;
    }

    if (points.empty() || primaryElemCount == 0) {
        if (errorMessage)
            *errorMessage = "Cannot export empty points or elements.";
        return false;
    }

    int fn = 0;
    if (!checkCgns(cg_open(filePath.c_str(), CG_MODE_WRITE, &fn), 0, "cg_open", errorMessage))
        return false;

    int baseIdx = 0;
    if (!checkCgns(cg_base_write(fn, baseName.c_str(), cellDim, 3, &baseIdx), fn, "cg_base_write", errorMessage))
        return false;

    const cgsize_t np = static_cast<cgsize_t>(points.size());
    const cgsize_t ne = static_cast<cgsize_t>(primaryElemCount);
    const cgsize_t zoneSize[3] = {np, ne, 0};

    int zoneIdx = 0;
    if (!checkCgns(cg_zone_write(fn, baseIdx, zoneName.c_str(), zoneSize, CGNS_ENUMV(Unstructured), &zoneIdx),
                   fn, "cg_zone_write", errorMessage)) {
        return false;
    }

    std::vector<double> xs(points.size()), ys(points.size()), zs(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        xs[i] = points[i].x();
        ys[i] = points[i].y();
        zs[i] = points[i].z();
    }

    int coordIdx = 0;
    if (!checkCgns(cg_coord_write(fn, baseIdx, zoneIdx, CGNS_ENUMV(RealDouble), "CoordinateX", xs.data(), &coordIdx),
                   fn, "cg_coord_write(X)", errorMessage))
        return false;
    if (!checkCgns(cg_coord_write(fn, baseIdx, zoneIdx, CGNS_ENUMV(RealDouble), "CoordinateY", ys.data(), &coordIdx),
                   fn, "cg_coord_write(Y)", errorMessage))
        return false;
    if (!checkCgns(cg_coord_write(fn, baseIdx, zoneIdx, CGNS_ENUMV(RealDouble), "CoordinateZ", zs.data(), &coordIdx),
                   fn, "cg_coord_write(Z)", errorMessage))
        return false;

    cgsize_t elemCursor = 0;
    cgsize_t dummyStart = 0, dummyEnd = 0;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "VolumeTets", CGNS_ENUMV(TETRA_4),
                             volume.tets, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "BoundaryLayerPrisms", CGNS_ENUMV(PENTA_6),
                             volume.prisms, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "StructuredHexes", CGNS_ENUMV(HEXA_8),
                             volume.hexes, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "ShellTriangles", CGNS_ENUMV(TRI_3),
                             volume.shellTris, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "ShellQuads", CGNS_ENUMV(QUAD_4),
                             volume.shellQuads, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;
    if (!writeElementSection(fn, baseIdx, zoneIdx, "BeamBars", CGNS_ENUMV(BAR_2),
                             volume.bars, elemCursor, dummyStart, dummyEnd, errorMessage))
        return false;

    for (const auto& patch : patches) {
        if (patch.triangles.empty() && patch.quads.empty())
            continue;

        cgsize_t start = 0, end = 0;
        if (!patch.triangles.empty()) {
            if (!writeElementSection(fn, baseIdx, zoneIdx, patch.name.c_str(), CGNS_ENUMV(TRI_3),
                                     patch.triangles, elemCursor, start, end, errorMessage)) {
                return false;
            }
        } else {
            if (!writeElementSection(fn, baseIdx, zoneIdx, patch.name.c_str(), CGNS_ENUMV(QUAD_4),
                                     patch.quads, elemCursor, start, end, errorMessage)) {
                return false;
            }
        }

        const cgsize_t bcRange[2] = {start, end};
        int bcIdx = 0;
        if (!checkCgns(cg_boco_write(fn, baseIdx, zoneIdx, patch.name.c_str(),
                                     toCgnsBcType(patch.kind), CGNS_ENUMV(ElementRange),
                                     2, bcRange, &bcIdx),
                       fn, "cg_boco_write", errorMessage)) {
            return false;
        }
    }

    auto writeSolutionGroup = [&](CgnsSolutionLocation targetLoc, const char* solName, size_t expectedCount) -> bool {
        int solIdx = 0;
        for (const auto& field : solutions) {
            if (field.location != targetLoc || field.name.empty())
                continue;
            const int comp = (field.componentCount == 3) ? 3 : 1;
            if (field.values.size() < expectedCount * static_cast<size_t>(comp)) {
                if (errorMessage) {
                    *errorMessage = "Solution field '" + field.name + "' size does not match " +
                                    std::to_string(expectedCount) + " x " + std::to_string(comp);
                }
                cg_close(fn);
                return false;
            }
            if (solIdx == 0) {
                const CGNS_ENUMT(GridLocation_t) cgLoc = (targetLoc == CgnsSolutionLocation::Vertex)
                    ? CGNS_ENUMV(Vertex)
                    : CGNS_ENUMV(CellCenter);
                if (!checkCgns(cg_sol_write(fn, baseIdx, zoneIdx, solName, cgLoc, &solIdx),
                               fn, "cg_sol_write", errorMessage)) {
                    return false;
                }
            }
            int fieldIdx = 0;
            if (comp == 1) {
                if (!checkCgns(cg_field_write(fn, baseIdx, zoneIdx, solIdx, CGNS_ENUMV(RealDouble),
                                              field.name.c_str(), field.values.data(), &fieldIdx),
                               fn, "cg_field_write", errorMessage)) {
                    return false;
                }
            } else {
                const char* suffixes[3] = {"X", "Y", "Z"};
                for (int c = 0; c < 3; ++c) {
                    const std::string compName = field.name.substr(0, 31) + suffixes[c];
                    const double* ptr = field.values.data() + static_cast<size_t>(c) * expectedCount;
                    if (!checkCgns(cg_field_write(fn, baseIdx, zoneIdx, solIdx, CGNS_ENUMV(RealDouble),
                                                  compName.c_str(), ptr, &fieldIdx),
                                   fn, "cg_field_write", errorMessage)) {
                        return false;
                    }
                }
            }
        }
        return true;
    };

    if (!solutions.empty()) {
        if (!writeSolutionGroup(CgnsSolutionLocation::Vertex, "FlowSolutionVertex", points.size()))
            return false;
        if (!writeSolutionGroup(CgnsSolutionLocation::CellCenter, "FlowSolutionCellCenter", primaryElemCount))
            return false;
    }

    if (!checkCgns(cg_close(fn), 0, "cg_close", errorMessage))
        return false;

    return true;
}
