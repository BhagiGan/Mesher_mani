#include "MeshImporter.h"

#include <cgnslib.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <unordered_map>

namespace {

std::string toLowerAscii(std::string s)
{
    for (char& ch : s)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

std::string trim(const std::string& s)
{
    size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b])))
        ++b;
    size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
        --e;
    return s.substr(b, e - b);
}

std::vector<std::string> splitWhitespace(const std::string& s)
{
    std::vector<std::string> out;
    std::istringstream iss(s);
    std::string tok;
    while (iss >> tok)
        out.push_back(tok);
    return out;
}

std::vector<std::string> splitChar(const std::string& s, char delim)
{
    std::vector<std::string> out;
    std::string cur;
    for (char ch : s) {
        if (ch == delim) {
            out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(ch);
        }
    }
    out.push_back(cur);
    return out;
}

bool startsWithInsensitive(const std::string& text, const std::string& prefix)
{
    if (text.size() < prefix.size())
        return false;
    for (size_t i = 0; i < prefix.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(text[i])) !=
            std::tolower(static_cast<unsigned char>(prefix[i]))) {
            return false;
        }
    }
    return true;
}

CgnsBcKind inferBcKindFromName(const std::string& rawName, CGNS_ENUMT(BCType_t) cgType = CGNS_ENUMV(BCTypeNull))
{
    switch (cgType) {
    case CGNS_ENUMV(BCInflow):
    case CGNS_ENUMV(BCInflowSubsonic):
    case CGNS_ENUMV(BCInflowSupersonic):
    case CGNS_ENUMV(BCTunnelInflow):
        return CgnsBcKind::Inflow;
    case CGNS_ENUMV(BCOutflow):
    case CGNS_ENUMV(BCOutflowSubsonic):
    case CGNS_ENUMV(BCOutflowSupersonic):
    case CGNS_ENUMV(BCTunnelOutflow):
        return CgnsBcKind::Outflow;
    case CGNS_ENUMV(BCSymmetryPlane):
    case CGNS_ENUMV(BCSymmetryPolar):
        return CgnsBcKind::Symmetry;
    case CGNS_ENUMV(BCFarfield):
        return CgnsBcKind::Farfield;
    case CGNS_ENUMV(BCGeneral):
        return CgnsBcKind::Interface;
    case CGNS_ENUMV(BCWall):
    case CGNS_ENUMV(BCWallInviscid):
    case CGNS_ENUMV(BCWallViscous):
    case CGNS_ENUMV(BCWallViscousHeatFlux):
    case CGNS_ENUMV(BCWallViscousIsothermal):
        return CgnsBcKind::Wall;
    default:
        break;
    }

    const std::string low = toLowerAscii(rawName);
    if (low.find("inlet") != std::string::npos || low.find("inflow") != std::string::npos)
        return CgnsBcKind::Inflow;
    if (low.find("outlet") != std::string::npos || low.find("outflow") != std::string::npos)
        return CgnsBcKind::Outflow;
    if (low.find("sym") != std::string::npos)
        return CgnsBcKind::Symmetry;
    if (low.find("farfield") != std::string::npos || low == "far")
        return CgnsBcKind::Farfield;
    if (low.find("interface") != std::string::npos || low.find("cht") != std::string::npos ||
        low.find("coupled") != std::string::npos) {
        return CgnsBcKind::Interface;
    }
    return CgnsBcKind::Wall;
}

struct Vec3Key
{
    uint64_t x = 0;
    uint64_t y = 0;
    uint64_t z = 0;

    bool operator==(const Vec3Key& o) const noexcept
    {
        return x == o.x && y == o.y && z == o.z;
    }
};

struct Vec3KeyHash
{
    size_t operator()(const Vec3Key& k) const noexcept
    {
        size_t h = std::hash<uint64_t>{}(k.x);
        h ^= std::hash<uint64_t>{}(k.y) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<uint64_t>{}(k.z) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

uint64_t canonicalDoubleBits(double v)
{
    if (v == 0.0)
        v = 0.0; // Normalize -0.0 to +0.0
    uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return bits;
}

int addUniquePoint(
    const Eigen::Vector3d& p,
    std::vector<Eigen::Vector3d>& points,
    std::unordered_map<Vec3Key, int, Vec3KeyHash>& table)
{
    const Vec3Key key{canonicalDoubleBits(p.x()), canonicalDoubleBits(p.y()), canonicalDoubleBits(p.z())};
    const auto it = table.find(key);
    if (it != table.end())
        return it->second;
    const int idx = static_cast<int>(points.size());
    points.push_back(p);
    table.emplace(key, idx);
    return idx;
}

int ensureGroupTag(std::vector<std::string>& labels, std::unordered_map<std::string, int>& labelToTag, const std::string& label)
{
    const auto it = labelToTag.find(label);
    if (it != labelToTag.end())
        return it->second;
    const int tag = static_cast<int>(labels.size()) + 1;
    labels.push_back(label);
    labelToTag.emplace(label, tag);
    return tag;
}

template <size_t N>
bool validNodeTuple(const std::array<int, N>& arr, int numPoints)
{
    for (int idx : arr) {
        if (idx < 0 || idx >= numPoints)
            return false;
    }
    return true;
}

void finalizeAndValidate(ImportedMeshData& mesh)
{
    const int nPts = static_cast<int>(mesh.points.size());

    auto filterVec = [&](auto& vec) {
        vec.erase(
            std::remove_if(vec.begin(), vec.end(), [&](const auto& elem) {
                return !validNodeTuple(elem, nPts);
            }),
            vec.end());
    };

    filterVec(mesh.bars);
    filterVec(mesh.tets);
    filterVec(mesh.prisms);
    filterVec(mesh.hexes);

    // Keep faceId vectors synchronized with filtered surface triangles / quads
    std::vector<std::array<int, 3>> cleanTris;
    std::vector<int> cleanTriIds;
    cleanTris.reserve(mesh.surfaceTriangles.size());
    cleanTriIds.reserve(mesh.surfaceTriangles.size());
    for (size_t i = 0; i < mesh.surfaceTriangles.size(); ++i) {
        if (validNodeTuple(mesh.surfaceTriangles[i], nPts)) {
            cleanTris.push_back(mesh.surfaceTriangles[i]);
            cleanTriIds.push_back(i < mesh.surfaceFaceIds.size() ? mesh.surfaceFaceIds[i] : 1);
        }
    }
    mesh.surfaceTriangles.swap(cleanTris);
    mesh.surfaceFaceIds.swap(cleanTriIds);

    std::vector<std::array<int, 4>> cleanQuads;
    std::vector<int> cleanQuadIds;
    cleanQuads.reserve(mesh.surfaceQuads.size());
    cleanQuadIds.reserve(mesh.surfaceQuads.size());
    for (size_t i = 0; i < mesh.surfaceQuads.size(); ++i) {
        if (validNodeTuple(mesh.surfaceQuads[i], nPts)) {
            cleanQuads.push_back(mesh.surfaceQuads[i]);
            cleanQuadIds.push_back(i < mesh.surfaceQuadFaceIds.size() ? mesh.surfaceQuadFaceIds[i] : 1);
        }
    }
    mesh.surfaceQuads.swap(cleanQuads);
    mesh.surfaceQuadFaceIds.swap(cleanQuadIds);

    const bool hasVolume = !mesh.tets.empty() || !mesh.prisms.empty() || !mesh.hexes.empty();
    if (hasVolume && mesh.surfaceTriangles.empty() && mesh.surfaceQuads.empty())
        MeshImporter::extractExteriorBoundaryFaces(mesh);

    if (mesh.groupLabels.empty()) {
        if (!mesh.patches.empty()) {
            for (const auto& p : mesh.patches)
                mesh.groupLabels.push_back(p.name);
        } else if (!mesh.tets.empty() || !mesh.prisms.empty() || !mesh.hexes.empty()) {
            mesh.groupLabels.push_back("ImportedVolumeBoundary");
        } else if (!mesh.surfaceTriangles.empty() || !mesh.surfaceQuads.empty()) {
            mesh.groupLabels.push_back("ImportedShell");
        } else if (!mesh.bars.empty()) {
            mesh.groupLabels.push_back("Imported1DBeams");
        }
    }
}

// ------------------------- 1. CGNS IMPORTER -------------------------

bool importCgnsFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    int fn = 0;
    if (cg_open(filePath.c_str(), CG_MODE_READ, &fn) != CG_OK) {
        if (errMsg) {
            const char* msg = cg_get_error();
            *errMsg = std::string("cg_open failed: ") + (msg ? msg : "unknown error");
        }
        return false;
    }

    auto fail = [&](const std::string& step) -> bool {
        if (errMsg) {
            const char* msg = cg_get_error();
            *errMsg = step + ": " + (msg ? msg : "CGNS read error");
        }
        cg_close(fn);
        return false;
    };

    int nbases = 0;
    if (cg_nbases(fn, &nbases) != CG_OK || nbases <= 0)
        return fail("No CGNS base found");

    outMesh = ImportedMeshData{};
    outMesh.formatName = "CGNS";
    std::unordered_map<std::string, int> labelToTag;

    for (int B = 1; B <= nbases; ++B) {
        char baseName[64] = {};
        int cellDim = 0, physDim = 0;
        if (cg_base_read(fn, B, baseName, &cellDim, &physDim) != CG_OK)
            return fail("cg_base_read");

        int nzones = 0;
        if (cg_nzones(fn, B, &nzones) != CG_OK)
            return fail("cg_nzones");

        for (int Z = 1; Z <= nzones; ++Z) {
            char zoneName[64] = {};
            cgsize_t zoneSize[9] = {};
            if (cg_zone_read(fn, B, Z, zoneName, zoneSize) != CG_OK)
                return fail("cg_zone_read");

            CGNS_ENUMT(ZoneType_t) zoneType = CGNS_ENUMV(ZoneTypeNull);
            if (cg_zone_type(fn, B, Z, &zoneType) != CG_OK)
                return fail("cg_zone_type");

            int idxDim = 1;
            if (cg_index_dim(fn, B, Z, &idxDim) != CG_OK)
                idxDim = (zoneType == CGNS_ENUMV(Structured)) ? std::max(1, cellDim) : 1;

            cgsize_t rmin[3] = {1, 1, 1};
            cgsize_t rmax[3] = {1, 1, 1};
            size_t np = 0;
            cgsize_t ni = 1, nj = 1, nk = 1;

            if (zoneType == CGNS_ENUMV(Structured)) {
                ni = std::max<cgsize_t>(1, zoneSize[0]);
                nj = (idxDim >= 2) ? std::max<cgsize_t>(1, zoneSize[1]) : 1;
                nk = (idxDim >= 3) ? std::max<cgsize_t>(1, zoneSize[2]) : 1;
                rmax[0] = ni;
                rmax[1] = nj;
                rmax[2] = nk;
                np = static_cast<size_t>(ni * nj * nk);
            } else {
                np = static_cast<size_t>(zoneSize[0]);
                rmax[0] = zoneSize[0];
            }

            if (np == 0)
                continue;

            const int pointOffset = static_cast<int>(outMesh.points.size());
            std::vector<double> xs(np, 0.0), ys(np, 0.0), zs(np, 0.0);

            int ncoords = 0;
            if (cg_ncoords(fn, B, Z, &ncoords) != CG_OK)
                return fail("cg_ncoords");

            for (int c = 1; c <= ncoords; ++c) {
                CGNS_ENUMT(DataType_t) dtype = CGNS_ENUMV(RealDouble);
                char cname[64] = {};
                if (cg_coord_info(fn, B, Z, c, &dtype, cname) != CG_OK)
                    return fail("cg_coord_info");
                const std::string cLower = toLowerAscii(trim(cname));
                if (cLower == "coordinatex" || cLower == "x") {
                    if (cg_coord_read(fn, B, Z, cname, CGNS_ENUMV(RealDouble), rmin, rmax, xs.data()) != CG_OK)
                        return fail("cg_coord_read X");
                } else if (cLower == "coordinatey" || cLower == "y") {
                    if (cg_coord_read(fn, B, Z, cname, CGNS_ENUMV(RealDouble), rmin, rmax, ys.data()) != CG_OK)
                        return fail("cg_coord_read Y");
                } else if (cLower == "coordinatez" || cLower == "z") {
                    if (cg_coord_read(fn, B, Z, cname, CGNS_ENUMV(RealDouble), rmin, rmax, zs.data()) != CG_OK)
                        return fail("cg_coord_read Z");
                }
            }

            outMesh.points.reserve(outMesh.points.size() + np);
            for (size_t i = 0; i < np; ++i)
                outMesh.points.emplace_back(xs[i], ys[i], zs[i]);

            if (zoneType == CGNS_ENUMV(Structured)) {
                auto vtx = [&](cgsize_t i, cgsize_t j, cgsize_t k) -> int {
                    return pointOffset + static_cast<int>(i + ni * (j + nj * k));
                };
                if (idxDim >= 3 && ni > 1 && nj > 1 && nk > 1) {
                    for (cgsize_t k = 0; k + 1 < nk; ++k) {
                        for (cgsize_t j = 0; j + 1 < nj; ++j) {
                            for (cgsize_t i = 0; i + 1 < ni; ++i) {
                                outMesh.hexes.push_back({
                                    vtx(i, j, k),
                                    vtx(i + 1, j, k),
                                    vtx(i + 1, j + 1, k),
                                    vtx(i, j + 1, k),
                                    vtx(i, j, k + 1),
                                    vtx(i + 1, j, k + 1),
                                    vtx(i + 1, j + 1, k + 1),
                                    vtx(i, j + 1, k + 1)});
                            }
                        }
                    }
                } else if (idxDim >= 2 && ni > 1 && nj > 1) {
                    const int tag = ensureGroupTag(outMesh.groupLabels, labelToTag, zoneName);
                    for (cgsize_t j = 0; j + 1 < nj; ++j) {
                        for (cgsize_t i = 0; i + 1 < ni; ++i) {
                            outMesh.surfaceQuads.push_back({
                                vtx(i, j, 0), vtx(i + 1, j, 0), vtx(i + 1, j + 1, 0), vtx(i, j + 1, 0)});
                            outMesh.surfaceQuadFaceIds.push_back(tag);
                        }
                    }
                } else if (ni > 1) {
                    for (cgsize_t i = 0; i + 1 < ni; ++i)
                        outMesh.bars.push_back({vtx(i, 0, 0), vtx(i + 1, 0, 0)});
                }
                continue;
            }

            // Track global 1-based section element ID -> surface tri/quad index for BC lookup
            struct SurfRef
            {
                bool isQuad = false;
                size_t idx = 0;
            };
            std::unordered_map<cgsize_t, SurfRef> elemIdToSurf;

            int nsections = 0;
            if (cg_nsections(fn, B, Z, &nsections) != CG_OK)
                return fail("cg_nsections");

            for (int S = 1; S <= nsections; ++S) {
                char secName[64] = {};
                CGNS_ENUMT(ElementType_t) etype = CGNS_ENUMV(ElementTypeNull);
                cgsize_t start = 0, end = 0;
                int nbndry = 0, parentFlag = 0;
                if (cg_section_read(fn, B, Z, S, secName, &etype, &start, &end, &nbndry, &parentFlag) != CG_OK)
                    return fail("cg_section_read");

                cgsize_t dataSize = 0;
                if (cg_ElementDataSize(fn, B, Z, S, &dataSize) != CG_OK)
                    return fail("cg_ElementDataSize");
                if (dataSize <= 0 || end < start)
                    continue;

                std::vector<cgsize_t> conn(static_cast<size_t>(dataSize));
                std::vector<cgsize_t> polyOffsets;
                if (etype == CGNS_ENUMV(NGON_n) || etype == CGNS_ENUMV(NFACE_n)) {
                    polyOffsets.resize(static_cast<size_t>(end - start + 2), 0);
                    if (cg_poly_elements_read(fn, B, Z, S, conn.data(), polyOffsets.data(), nullptr) != CG_OK)
                        return fail("cg_poly_elements_read");
                } else {
                    if (cg_elements_read(fn, B, Z, S, conn.data(), nullptr) != CG_OK)
                        return fail("cg_elements_read");
                }

                const int secFaceTag = ensureGroupTag(outMesh.groupLabels, labelToTag,
                                                      std::string(zoneName) + ":" + secName);

                auto dispatchSingle = [&](CGNS_ENUMT(ElementType_t) et, const cgsize_t* ptr, cgsize_t elemId) {
                    auto pt = [&](int localIdx) -> int {
                        return pointOffset + static_cast<int>(ptr[localIdx] - 1);
                    };
                    switch (et) {
                    case CGNS_ENUMV(BAR_2):
                    case CGNS_ENUMV(BAR_3):
                    case CGNS_ENUMV(BAR_4):
                    case CGNS_ENUMV(BAR_5):
                        outMesh.bars.push_back({pt(0), pt(1)});
                        break;
                    case CGNS_ENUMV(TRI_3):
                    case CGNS_ENUMV(TRI_6):
                    case CGNS_ENUMV(TRI_9):
                    case CGNS_ENUMV(TRI_10):
                    case CGNS_ENUMV(TRI_12):
                    case CGNS_ENUMV(TRI_15): {
                        const size_t idx = outMesh.surfaceTriangles.size();
                        outMesh.surfaceTriangles.push_back({pt(0), pt(1), pt(2)});
                        outMesh.surfaceFaceIds.push_back(secFaceTag);
                        elemIdToSurf[elemId] = {false, idx};
                        break;
                    }
                    case CGNS_ENUMV(QUAD_4):
                    case CGNS_ENUMV(QUAD_8):
                    case CGNS_ENUMV(QUAD_9):
                    case CGNS_ENUMV(QUAD_12):
                    case CGNS_ENUMV(QUAD_16): {
                        const size_t idx = outMesh.surfaceQuads.size();
                        outMesh.surfaceQuads.push_back({pt(0), pt(1), pt(2), pt(3)});
                        outMesh.surfaceQuadFaceIds.push_back(secFaceTag);
                        elemIdToSurf[elemId] = {true, idx};
                        break;
                    }
                    case CGNS_ENUMV(TETRA_4):
                    case CGNS_ENUMV(TETRA_10):
                    case CGNS_ENUMV(TETRA_16):
                    case CGNS_ENUMV(TETRA_20):
                        outMesh.tets.push_back({pt(0), pt(1), pt(2), pt(3)});
                        break;
                    case CGNS_ENUMV(PENTA_6):
                    case CGNS_ENUMV(PENTA_15):
                    case CGNS_ENUMV(PENTA_18):
                        outMesh.prisms.push_back({pt(0), pt(1), pt(2), pt(3), pt(4), pt(5)});
                        break;
                    case CGNS_ENUMV(HEXA_8):
                    case CGNS_ENUMV(HEXA_20):
                    case CGNS_ENUMV(HEXA_27):
                        outMesh.hexes.push_back({pt(0), pt(1), pt(2), pt(3), pt(4), pt(5), pt(6), pt(7)});
                        break;
                    case CGNS_ENUMV(PYRA_5):
                    case CGNS_ENUMV(PYRA_13):
                    case CGNS_ENUMV(PYRA_14):
                        // Split pyramid (0,1,2,3 base + 4 apex) into 2 positive-volume tetrahedra
                        outMesh.tets.push_back({pt(0), pt(1), pt(2), pt(4)});
                        outMesh.tets.push_back({pt(0), pt(2), pt(3), pt(4)});
                        break;
                    default:
                        break;
                    }
                };

                if (etype == CGNS_ENUMV(MIXED)) {
                    size_t cursor = 0;
                    cgsize_t elemId = start;
                    while (cursor < conn.size() && elemId <= end) {
                        const auto subType = static_cast<CGNS_ENUMT(ElementType_t)>(conn[cursor++]);
                        if (subType == CGNS_ENUMV(NGON_n) || subType == CGNS_ENUMV(NFACE_n)) {
                            if (cursor >= conn.size())
                                break;
                            const cgsize_t nVerts = conn[cursor++];
                            if (cursor + static_cast<size_t>(nVerts) > conn.size())
                                break;
                            if (subType == CGNS_ENUMV(NGON_n) && nVerts == 3) {
                                dispatchSingle(CGNS_ENUMV(TRI_3), &conn[cursor], elemId);
                            } else if (subType == CGNS_ENUMV(NGON_n) && nVerts == 4) {
                                dispatchSingle(CGNS_ENUMV(QUAD_4), &conn[cursor], elemId);
                            } else if (subType == CGNS_ENUMV(NGON_n) && nVerts > 4) {
                                for (cgsize_t k = 1; k + 1 < nVerts; ++k) {
                                    const size_t idx = outMesh.surfaceTriangles.size();
                                    outMesh.surfaceTriangles.push_back({
                                        pointOffset + static_cast<int>(conn[cursor] - 1),
                                        pointOffset + static_cast<int>(conn[cursor + k] - 1),
                                        pointOffset + static_cast<int>(conn[cursor + k + 1] - 1)});
                                    outMesh.surfaceFaceIds.push_back(secFaceTag);
                                    elemIdToSurf[elemId] = {false, idx};
                                }
                            }
                            cursor += static_cast<size_t>(nVerts);
                        } else {
                            int npe = 0;
                            if (cg_npe(subType, &npe) != CG_OK || npe <= 0)
                                break;
                            if (cursor + static_cast<size_t>(npe) > conn.size())
                                break;
                            dispatchSingle(subType, &conn[cursor], elemId);
                            cursor += static_cast<size_t>(npe);
                        }
                        ++elemId;
                    }
                } else if (etype == CGNS_ENUMV(NGON_n)) {
                    const cgsize_t count = end - start + 1;
                    for (cgsize_t e = 0; e < count; ++e) {
                        const cgsize_t beg = polyOffsets[static_cast<size_t>(e)];
                        const cgsize_t fin = polyOffsets[static_cast<size_t>(e + 1)];
                        const cgsize_t nv = fin - beg;
                        if (nv == 3) {
                            dispatchSingle(CGNS_ENUMV(TRI_3), &conn[static_cast<size_t>(beg)], start + e);
                        } else if (nv == 4) {
                            dispatchSingle(CGNS_ENUMV(QUAD_4), &conn[static_cast<size_t>(beg)], start + e);
                        } else if (nv > 4) {
                            for (cgsize_t k = 1; k + 1 < nv; ++k) {
                                outMesh.surfaceTriangles.push_back({
                                    pointOffset + static_cast<int>(conn[static_cast<size_t>(beg)] - 1),
                                    pointOffset + static_cast<int>(conn[static_cast<size_t>(beg + k)] - 1),
                                    pointOffset + static_cast<int>(conn[static_cast<size_t>(beg + k + 1)] - 1)});
                                outMesh.surfaceFaceIds.push_back(secFaceTag);
                            }
                        }
                    }
                } else {
                    int npe = 0;
                    if (cg_npe(etype, &npe) == CG_OK && npe > 0) {
                        const cgsize_t count = end - start + 1;
                        for (cgsize_t e = 0; e < count; ++e) {
                            const size_t off = static_cast<size_t>(e) * static_cast<size_t>(npe);
                            if (off + static_cast<size_t>(npe) <= conn.size())
                                dispatchSingle(etype, &conn[off], start + e);
                        }
                    }
                }
            }

            // Read BC_t definitions and bind surface patches & colors
            int nbocos = 0;
            if (cg_nbocos(fn, B, Z, &nbocos) == CG_OK && nbocos > 0) {
                for (int bc = 1; bc <= nbocos; ++bc) {
                    char bocoName[64] = {};
                    CGNS_ENUMT(BCType_t) bcType = CGNS_ENUMV(BCTypeNull);
                    CGNS_ENUMT(PointSetType_t) ptsetType = CGNS_ENUMV(PointSetTypeNull);
                    cgsize_t npnts = 0, normalListSize = 0;
                    int normalIndex[3] = {};
                    CGNS_ENUMT(DataType_t) normalDtype = CGNS_ENUMV(DataTypeNull);
                    int ndataset = 0;
                    if (cg_boco_info(fn, B, Z, bc, bocoName, &bcType, &ptsetType,
                                     &npnts, normalIndex, &normalListSize, &normalDtype, &ndataset) != CG_OK) {
                        continue;
                    }
                    if (npnts <= 0)
                        continue;

                    std::vector<cgsize_t> pnts(static_cast<size_t>(npnts));
                    if (cg_boco_read(fn, B, Z, bc, pnts.data(), nullptr) != CG_OK)
                        continue;

                    CgnsBoundaryPatch patch;
                    patch.name = bocoName;
                    patch.kind = inferBcKindFromName(patch.name, bcType);
                    const int patchTag = static_cast<int>(outMesh.patches.size()) + 1;

                    auto addSurfId = [&](cgsize_t eid) {
                        const auto it = elemIdToSurf.find(eid);
                        if (it == elemIdToSurf.end())
                            return;
                        if (it->second.isQuad) {
                            patch.quads.push_back(outMesh.surfaceQuads[it->second.idx]);
                            outMesh.surfaceQuadFaceIds[it->second.idx] = patchTag;
                        } else {
                            patch.triangles.push_back(outMesh.surfaceTriangles[it->second.idx]);
                            outMesh.surfaceFaceIds[it->second.idx] = patchTag;
                        }
                    };

                    CGNS_ENUMT(GridLocation_t) loc = CGNS_ENUMV(Vertex);
                    cg_boco_gridlocation_read(fn, B, Z, bc, &loc);

                    if (ptsetType == CGNS_ENUMV(ElementRange) ||
                        (ptsetType == CGNS_ENUMV(PointRange) &&
                         (loc == CGNS_ENUMV(FaceCenter) || loc == CGNS_ENUMV(CellCenter)))) {
                        if (pnts.size() >= 2) {
                            for (cgsize_t eid = pnts[0]; eid <= pnts[1]; ++eid)
                                addSurfId(eid);
                        }
                    } else if (ptsetType == CGNS_ENUMV(ElementList) ||
                               (ptsetType == CGNS_ENUMV(PointList) &&
                                (loc == CGNS_ENUMV(FaceCenter) || loc == CGNS_ENUMV(CellCenter)))) {
                        for (cgsize_t eid : pnts)
                            addSurfId(eid);
                    }

                    if (!patch.triangles.empty() || !patch.quads.empty())
                        outMesh.patches.push_back(std::move(patch));
                }
            }

            // Read optional FlowSolution_t fields on unstructured zones
            int nsols = 0;
            if (cg_nsols(fn, B, Z, &nsols) == CG_OK && nsols > 0) {
                for (int sol = 1; sol <= nsols; ++sol) {
                    char solName[64] = {};
                    CGNS_ENUMT(GridLocation_t) solLoc = CGNS_ENUMV(Vertex);
                    if (cg_sol_info(fn, B, Z, sol, solName, &solLoc) != CG_OK)
                        continue;

                    const bool isVertex = (solLoc == CGNS_ENUMV(Vertex));
                    const bool isCell = (solLoc == CGNS_ENUMV(CellCenter));
                    if (!isVertex && !isCell)
                        continue;

                    const cgsize_t nItems = isVertex ? static_cast<cgsize_t>(np) : zoneSize[1];
                    if (nItems <= 0)
                        continue;

                    int nfields = 0;
                    if (cg_nfields(fn, B, Z, sol, &nfields) != CG_OK || nfields <= 0)
                        continue;

                    const cgsize_t fmin[1] = {1};
                    const cgsize_t fmax[1] = {nItems};
                    for (int f = 1; f <= nfields; ++f) {
                        CGNS_ENUMT(DataType_t) dtype = CGNS_ENUMV(RealDouble);
                        char fname[64] = {};
                        if (cg_field_info(fn, B, Z, sol, f, &dtype, fname) != CG_OK)
                            continue;
                        std::vector<double> vals(static_cast<size_t>(nItems), 0.0);
                        if (cg_field_read(fn, B, Z, sol, fname, CGNS_ENUMV(RealDouble), fmin, fmax, vals.data()) == CG_OK) {
                            CgnsSolutionFieldData fd;
                            fd.name = fname;
                            fd.location = isVertex ? CgnsSolutionLocation::Vertex : CgnsSolutionLocation::CellCenter;
                            fd.componentCount = 1;
                            fd.values = std::move(vals);
                            outMesh.solutionFields.push_back(std::move(fd));
                        }
                    }
                }
            }
        }
    }

    cg_close(fn);
    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "CGNS file contained zero mesh vertices.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 2. GMSH (.msh) IMPORTER -------------------------

bool importGmshFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open Gmsh file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "Gmsh";

    double version = 2.2;
    std::unordered_map<long long, int> nodeIdToIdx;
    std::unordered_map<int, std::string> physNames;
    // Key: (dim << 32) | entityTag -> first physical tag
    std::unordered_map<uint64_t, int> entityToPhys;
    std::unordered_map<std::string, int> labelToTag;

    auto dispatchGmshElem = [&](int elemType, int tag, const std::vector<int>& nodes) {
        switch (elemType) {
        case 1: // 2-node line
        case 8: // 3-node line
            if (nodes.size() >= 2)
                outMesh.bars.push_back({nodes[0], nodes[1]});
            break;
        case 2: // 3-node tri
        case 9: // 6-node tri
            if (nodes.size() >= 3) {
                outMesh.surfaceTriangles.push_back({nodes[0], nodes[1], nodes[2]});
                outMesh.surfaceFaceIds.push_back(tag);
            }
            break;
        case 3:  // 4-node quad
        case 10: // 9-node quad
        case 16: // 8-node quad
            if (nodes.size() >= 4) {
                outMesh.surfaceQuads.push_back({nodes[0], nodes[1], nodes[2], nodes[3]});
                outMesh.surfaceQuadFaceIds.push_back(tag);
            }
            break;
        case 4:  // 4-node tet
        case 11: // 10-node tet
            if (nodes.size() >= 4)
                outMesh.tets.push_back({nodes[0], nodes[1], nodes[2], nodes[3]});
            break;
        case 5:  // 8-node hex
        case 12: // 27-node hex
        case 17: // 20-node hex
            if (nodes.size() >= 8)
                outMesh.hexes.push_back({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]});
            break;
        case 6:  // 6-node prism
        case 13: // 18-node prism
        case 18: // 15-node prism
            if (nodes.size() >= 6)
                outMesh.prisms.push_back({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5]});
            break;
        case 7:  // 5-node pyramid
        case 14: // 14-node pyramid
            if (nodes.size() >= 5) {
                outMesh.tets.push_back({nodes[0], nodes[1], nodes[2], nodes[4]});
                outMesh.tets.push_back({nodes[0], nodes[2], nodes[3], nodes[4]});
            }
            break;
        default:
            break;
        }
    };

    auto gmshNodeCount = [](int elemType) -> int {
        switch (elemType) {
        case 1: return 2;
        case 2: return 3;
        case 3: return 4;
        case 4: return 4;
        case 5: return 8;
        case 6: return 6;
        case 7: return 5;
        case 8: return 3;
        case 9: return 6;
        case 10: return 9;
        case 11: return 10;
        case 12: return 27;
        case 13: return 18;
        case 14: return 14;
        case 15: return 1;
        case 16: return 8;
        case 17: return 20;
        case 18: return 15;
        default: return 0;
        }
    };

    std::string line;
    while (std::getline(ifs, line)) {
        const std::string t = trim(line);
        if (t == "$MeshFormat") {
            if (!std::getline(ifs, line))
                break;
            const auto toks = splitWhitespace(line);
            if (toks.size() >= 2) {
                version = std::stod(toks[0]);
                if (std::stoi(toks[1]) != 0) {
                    if (errMsg)
                        *errMsg = "Binary Gmsh .msh files are not supported yet; export as ASCII .msh.";
                    return false;
                }
            }
        } else if (t == "$PhysicalNames") {
            int nNames = 0;
            if (!(ifs >> nNames))
                break;
            std::getline(ifs, line);
            for (int i = 0; i < nNames; ++i) {
                std::getline(ifs, line);
                std::istringstream iss(line);
                int dim = 0, tag = 0;
                std::string namePart;
                if (iss >> dim >> tag) {
                    std::getline(iss, namePart);
                    namePart = trim(namePart);
                    if (namePart.size() >= 2 && namePart.front() == '"' && namePart.back() == '"')
                        namePart = namePart.substr(1, namePart.size() - 2);
                    physNames[tag] = namePart;
                    ensureGroupTag(outMesh.groupLabels, labelToTag, namePart);
                }
            }
        } else if (t == "$Entities") {
            size_t nPts = 0, nCurves = 0, nSurfs = 0, nVols = 0;
            if (!(ifs >> nPts >> nCurves >> nSurfs >> nVols))
                break;
            auto readEntitiesBlock = [&](int dim, size_t count, bool hasBounds, bool hasBoundary) {
                for (size_t i = 0; i < count; ++i) {
                    int entTag = 0;
                    ifs >> entTag;
                    double dummy = 0.0;
                    const int coordFloats = hasBounds ? 6 : 3;
                    for (int k = 0; k < coordFloats; ++k)
                        ifs >> dummy;
                    size_t nPhys = 0;
                    ifs >> nPhys;
                    int firstPhys = 0;
                    for (size_t k = 0; k < nPhys; ++k) {
                        int pt = 0;
                        ifs >> pt;
                        if (k == 0)
                            firstPhys = pt;
                    }
                    if (firstPhys > 0) {
                        const uint64_t key = (static_cast<uint64_t>(dim) << 32) | static_cast<uint32_t>(entTag);
                        entityToPhys[key] = firstPhys;
                    }
                    if (hasBoundary) {
                        size_t nBnd = 0;
                        ifs >> nBnd;
                        for (size_t k = 0; k < nBnd; ++k) {
                            int b = 0;
                            ifs >> b;
                        }
                    }
                }
            };
            readEntitiesBlock(0, nPts, false, false);
            readEntitiesBlock(1, nCurves, true, true);
            readEntitiesBlock(2, nSurfs, true, true);
            readEntitiesBlock(3, nVols, true, true);
        } else if (t == "$Nodes") {
            if (version < 4.0) {
                size_t numNodes = 0;
                if (!(ifs >> numNodes))
                    break;
                outMesh.points.reserve(numNodes);
                for (size_t i = 0; i < numNodes; ++i) {
                    long long nid = 0;
                    double x = 0.0, y = 0.0, z = 0.0;
                    if (!(ifs >> nid >> x >> y >> z))
                        break;
                    nodeIdToIdx[nid] = static_cast<int>(outMesh.points.size());
                    outMesh.points.emplace_back(x, y, z);
                }
            } else {
                size_t numBlocks = 0, numNodes = 0, minTag = 0, maxTag = 0;
                if (!(ifs >> numBlocks >> numNodes >> minTag >> maxTag))
                    break;
                outMesh.points.reserve(numNodes);
                for (size_t b = 0; b < numBlocks; ++b) {
                    int eDim = 0, eTag = 0, param = 0;
                    size_t nInBlock = 0;
                    if (!(ifs >> eDim >> eTag >> param >> nInBlock))
                        break;
                    std::vector<long long> blockTags(nInBlock);
                    for (size_t i = 0; i < nInBlock; ++i)
                        ifs >> blockTags[i];
                    for (size_t i = 0; i < nInBlock; ++i) {
                        double x = 0.0, y = 0.0, z = 0.0;
                        ifs >> x >> y >> z;
                        if (param) {
                            double u = 0.0;
                            for (int p = 0; p < eDim; ++p)
                                ifs >> u;
                        }
                        nodeIdToIdx[blockTags[i]] = static_cast<int>(outMesh.points.size());
                        outMesh.points.emplace_back(x, y, z);
                    }
                }
            }
        } else if (t == "$Elements") {
            if (version < 4.0) {
                size_t numElems = 0;
                if (!(ifs >> numElems))
                    break;
                std::getline(ifs, line);
                for (size_t i = 0; i < numElems; ++i) {
                    if (!std::getline(ifs, line))
                        break;
                    std::istringstream iss(line);
                    long long elemId = 0;
                    int elemType = 0, nTags = 0;
                    if (!(iss >> elemId >> elemType >> nTags))
                        continue;
                    int physTag = 1;
                    for (int k = 0; k < nTags; ++k) {
                        int tv = 1;
                        iss >> tv;
                        if (k == 0)
                            physTag = tv;
                    }
                    std::vector<int> mapped;
                    long long nid = 0;
                    while (iss >> nid) {
                        const auto it = nodeIdToIdx.find(nid);
                        mapped.push_back(it != nodeIdToIdx.end() ? it->second : -1);
                    }
                    dispatchGmshElem(elemType, std::max(1, physTag), mapped);
                }
            } else {
                size_t numBlocks = 0, numElems = 0, minTag = 0, maxTag = 0;
                if (!(ifs >> numBlocks >> numElems >> minTag >> maxTag))
                    break;
                for (size_t b = 0; b < numBlocks; ++b) {
                    int eDim = 0, eTag = 0, elemType = 0;
                    size_t nInBlock = 0;
                    if (!(ifs >> eDim >> eTag >> elemType >> nInBlock))
                        break;
                    const uint64_t key = (static_cast<uint64_t>(eDim) << 32) | static_cast<uint32_t>(eTag);
                    const auto physIt = entityToPhys.find(key);
                    const int tag = (physIt != entityToPhys.end()) ? physIt->second : std::max(1, eTag);
                    const int npe = gmshNodeCount(elemType);
                    for (size_t i = 0; i < nInBlock; ++i) {
                        long long elemTag = 0;
                        ifs >> elemTag;
                        std::vector<int> mapped;
                        mapped.reserve(static_cast<size_t>(npe));
                        for (int k = 0; k < npe; ++k) {
                            long long nid = 0;
                            ifs >> nid;
                            const auto it = nodeIdToIdx.find(nid);
                            mapped.push_back(it != nodeIdToIdx.end() ? it->second : -1);
                        }
                        dispatchGmshElem(elemType, tag, mapped);
                    }
                }
            }
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "Gmsh .msh contained zero nodes.";
        return false;
    }

    // Build boundary patches for named 2D physical groups when 3D volume elements exist
    if (!outMesh.tets.empty() || !outMesh.prisms.empty() || !outMesh.hexes.empty()) {
        std::map<int, CgnsBoundaryPatch> byTag;
        for (size_t i = 0; i < outMesh.surfaceTriangles.size(); ++i) {
            const int tag = outMesh.surfaceFaceIds[i];
            auto& patch = byTag[tag];
            if (patch.name.empty()) {
                const auto pIt = physNames.find(tag);
                patch.name = (pIt != physNames.end()) ? pIt->second : ("PhysicalSurface_" + std::to_string(tag));
                patch.kind = inferBcKindFromName(patch.name);
            }
            patch.triangles.push_back(outMesh.surfaceTriangles[i]);
        }
        for (size_t i = 0; i < outMesh.surfaceQuads.size(); ++i) {
            const int tag = outMesh.surfaceQuadFaceIds[i];
            auto& patch = byTag[tag];
            if (patch.name.empty()) {
                const auto pIt = physNames.find(tag);
                patch.name = (pIt != physNames.end()) ? pIt->second : ("PhysicalSurface_" + std::to_string(tag));
                patch.kind = inferBcKindFromName(patch.name);
            }
            patch.quads.push_back(outMesh.surfaceQuads[i]);
        }
        for (auto& kv : byTag)
            outMesh.patches.push_back(std::move(kv.second));
    }

    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 3. NASTRAN / OPTISTRUCT (.bdf / .fem / .nas) -------------------------

double parseNastranDouble(const std::string& raw)
{
    std::string s = trim(raw);
    if (s.empty())
        return 0.0;
    // Handle Nastran shorthand exponents like "1.5-3" or "-.25+2"
    std::string normalized;
    normalized.reserve(s.size() + 2);
    for (size_t i = 0; i < s.size(); ++i) {
        char ch = s[i];
        if (ch == 'd' || ch == 'D')
            ch = 'e';
        if ((ch == '+' || ch == '-') && i > 0) {
            const char prev = s[i - 1];
            if (prev != 'e' && prev != 'E' && prev != 'd' && prev != 'D') {
                normalized.push_back('e');
            }
        }
        normalized.push_back(ch);
    }
    try {
        return std::stod(normalized);
    } catch (...) {
        return 0.0;
    }
}

long long parseNastranInt(const std::string& raw, long long fallback = 0)
{
    const std::string s = trim(raw);
    if (s.empty())
        return fallback;
    try {
        return std::stoll(s);
    } catch (...) {
        return fallback;
    }
}

std::vector<std::string> tokenizeNastranCard(const std::vector<std::string>& lines)
{
    std::vector<std::string> fields;
    if (lines.empty())
        return fields;

    const std::string& first = lines[0];
    if (first.find(',') != std::string::npos) {
        // Free-field comma-separated bulk data (strip trailing continuation mnemonic like "+H1" if continued)
        for (size_t li = 0; li < lines.size(); ++li) {
            auto parts = splitChar(lines[li], ',');
            if (li + 1 < lines.size() && !parts.empty()) {
                const std::string last = trim(parts.back());
                if (parts.size() >= 10 || (!last.empty() && (last[0] == '+' || last[0] == '*')))
                    parts.pop_back();
            }
            for (size_t pi = (li == 0 ? 0 : 1); pi < parts.size(); ++pi)
                fields.push_back(trim(parts[pi]));
        }
        return fields;
    }

    const bool largeField = (lines[0].size() >= 8 && lines[0].substr(0, 8).find('*') != std::string::npos);
    for (size_t li = 0; li < lines.size(); ++li) {
        std::string row = lines[li];
        if (row.size() < 80)
            row.append(80 - row.size(), ' ');

        if (li == 0)
            fields.push_back(trim(row.substr(0, 8)));

        const int width = largeField ? 16 : 8;
        const int maxCols = largeField ? 4 : 8;
        for (int c = 0; c < maxCols; ++c) {
            const size_t pos = static_cast<size_t>(8 + c * width);
            fields.push_back(trim(row.substr(pos, static_cast<size_t>(width))));
        }
    }
    return fields;
}

bool importNastranFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open NASTRAN/OptiStruct file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "NASTRAN / OptiStruct";

    std::vector<std::vector<std::string>> cards;
    std::string line;
    while (std::getline(ifs, line)) {
        const auto dollarPos = line.find('$');
        if (dollarPos != std::string::npos)
            line = line.substr(0, dollarPos);
        if (!line.empty() && line.back() == '\r')
            line.pop_back();
        if (trim(line).empty())
            continue;
        const std::string up = trim(line);
        if (startsWithInsensitive(up, "ENDDATA"))
            break;

        const bool isCont = (!line.empty() && (line[0] == '+' || line[0] == '*' || line[0] == ' '));
        if (isCont && !cards.empty() && line.find(',') == std::string::npos) {
            // Check previous card doesn't already look unrelated unless first char is +/* or space
            cards.back().push_back(line);
        } else if (isCont && !cards.empty() && !cards.back().empty() && cards.back().back().find(',') != std::string::npos) {
            cards.back().push_back(line);
        } else {
            cards.push_back({line});
        }
    }

    std::unordered_map<long long, int> nidToIdx;
    struct PendingElem
    {
        std::string card;
        int pid = 1;
        std::vector<long long> nids;
    };
    std::vector<PendingElem> elems;

    for (const auto& cardLines : cards) {
        const auto f = tokenizeNastranCard(cardLines);
        if (f.empty())
            continue;
        std::string key = toLowerAscii(f[0]);
        if (!key.empty() && key.back() == '*')
            key.pop_back();

        if (key == "grid" && f.size() >= 6) {
            const long long nid = parseNastranInt(f[1], -1);
            if (nid < 0)
                continue;
            const double x = parseNastranDouble(f[3]);
            const double y = parseNastranDouble(f[4]);
            const double z = parseNastranDouble(f[5]);
            nidToIdx[nid] = static_cast<int>(outMesh.points.size());
            outMesh.points.emplace_back(x, y, z);
        } else if ((key == "cbar" || key == "cbeam" || key == "crod") && f.size() >= 5) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1)};
            elems.push_back(std::move(pe));
        } else if ((key == "ctria3" || key == "ctria6") && f.size() >= 6) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1), parseNastranInt(f[5], -1)};
            elems.push_back(std::move(pe));
        } else if ((key == "cquad4" || key == "cquad8") && f.size() >= 7) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1),
                       parseNastranInt(f[5], -1), parseNastranInt(f[6], -1)};
            elems.push_back(std::move(pe));
        } else if (key == "ctetra" && f.size() >= 7) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1),
                       parseNastranInt(f[5], -1), parseNastranInt(f[6], -1)};
            elems.push_back(std::move(pe));
        } else if (key == "cpenta" && f.size() >= 9) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1), parseNastranInt(f[5], -1),
                       parseNastranInt(f[6], -1), parseNastranInt(f[7], -1), parseNastranInt(f[8], -1)};
            elems.push_back(std::move(pe));
        } else if (key == "chexa" && f.size() >= 11) {
            PendingElem pe;
            pe.card = key;
            pe.pid = static_cast<int>(parseNastranInt(f[2], 1));
            pe.nids = {parseNastranInt(f[3], -1), parseNastranInt(f[4], -1), parseNastranInt(f[5], -1),
                       parseNastranInt(f[6], -1), parseNastranInt(f[7], -1), parseNastranInt(f[8], -1),
                       parseNastranInt(f[9], -1), parseNastranInt(f[10], -1)};
            elems.push_back(std::move(pe));
        }
    }

    std::unordered_map<std::string, int> labelToTag;
    auto mapNodes = [&](const std::vector<long long>& nids, std::vector<int>& outIdx) -> bool {
        outIdx.clear();
        for (long long nid : nids) {
            const auto it = nidToIdx.find(nid);
            if (it == nidToIdx.end())
                return false;
            outIdx.push_back(it->second);
        }
        return true;
    };

    std::vector<int> idx;
    for (const auto& pe : elems) {
        if (!mapNodes(pe.nids, idx))
            continue;
        if (pe.card == "cbar" || pe.card == "cbeam" || pe.card == "crod") {
            outMesh.bars.push_back({idx[0], idx[1]});
        } else if (pe.card == "ctria3" || pe.card == "ctria6") {
            const int tag = ensureGroupTag(outMesh.groupLabels, labelToTag, "PID_" + std::to_string(pe.pid));
            outMesh.surfaceTriangles.push_back({idx[0], idx[1], idx[2]});
            outMesh.surfaceFaceIds.push_back(tag);
        } else if (pe.card == "cquad4" || pe.card == "cquad8") {
            const int tag = ensureGroupTag(outMesh.groupLabels, labelToTag, "PID_" + std::to_string(pe.pid));
            outMesh.surfaceQuads.push_back({idx[0], idx[1], idx[2], idx[3]});
            outMesh.surfaceQuadFaceIds.push_back(tag);
        } else if (pe.card == "ctetra") {
            outMesh.tets.push_back({idx[0], idx[1], idx[2], idx[3]});
        } else if (pe.card == "cpenta") {
            outMesh.prisms.push_back({idx[0], idx[1], idx[2], idx[3], idx[4], idx[5]});
        } else if (pe.card == "chexa") {
            outMesh.hexes.push_back({idx[0], idx[1], idx[2], idx[3], idx[4], idx[5], idx[6], idx[7]});
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "NASTRAN/OptiStruct file contained zero GRID nodes.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 4. SU2 (.su2) IMPORTER -------------------------

bool importSu2File(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open SU2 file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "SU2";

    auto nextMeaningfulLine = [&](std::string& outLine) -> bool {
        while (std::getline(ifs, outLine)) {
            const auto pct = outLine.find('%');
            if (pct != std::string::npos)
                outLine = outLine.substr(0, pct);
            outLine = trim(outLine);
            if (!outLine.empty())
                return true;
        }
        return false;
    };

    auto parseKvValue = [](const std::string& line) -> std::string {
        const auto eq = line.find('=');
        return (eq != std::string::npos) ? trim(line.substr(eq + 1)) : "";
    };

    int ndime = 3;
    std::string line;
    while (nextMeaningfulLine(line)) {
        if (startsWithInsensitive(line, "NDIME")) {
            ndime = std::stoi(parseKvValue(line));
        } else if (startsWithInsensitive(line, "NPOIN")) {
            const size_t npoin = static_cast<size_t>(std::stoull(parseKvValue(line)));
            outMesh.points.reserve(npoin);
            for (size_t i = 0; i < npoin; ++i) {
                if (!nextMeaningfulLine(line))
                    break;
                const auto toks = splitWhitespace(line);
                if (toks.size() >= 2) {
                    const double x = std::stod(toks[0]);
                    const double y = std::stod(toks[1]);
                    const double z = (ndime >= 3 && toks.size() >= 3) ? std::stod(toks[2]) : 0.0;
                    outMesh.points.emplace_back(x, y, z);
                }
            }
        } else if (startsWithInsensitive(line, "NELEM")) {
            const size_t nelem = static_cast<size_t>(std::stoull(parseKvValue(line)));
            for (size_t i = 0; i < nelem; ++i) {
                if (!nextMeaningfulLine(line))
                    break;
                const auto toks = splitWhitespace(line);
                if (toks.size() < 3)
                    continue;
                const int vtkType = std::stoi(toks[0]);
                auto nd = [&](size_t pos) { return std::stoi(toks[pos + 1]); };
                if (vtkType == 3 && toks.size() >= 3) {
                    outMesh.bars.push_back({nd(0), nd(1)});
                } else if (vtkType == 5 && toks.size() >= 4) {
                    outMesh.surfaceTriangles.push_back({nd(0), nd(1), nd(2)});
                    outMesh.surfaceFaceIds.push_back(1);
                } else if (vtkType == 9 && toks.size() >= 5) {
                    outMesh.surfaceQuads.push_back({nd(0), nd(1), nd(2), nd(3)});
                    outMesh.surfaceQuadFaceIds.push_back(1);
                } else if (vtkType == 10 && toks.size() >= 5) {
                    outMesh.tets.push_back({nd(0), nd(1), nd(2), nd(3)});
                } else if (vtkType == 12 && toks.size() >= 9) {
                    outMesh.hexes.push_back({nd(0), nd(1), nd(2), nd(3), nd(4), nd(5), nd(6), nd(7)});
                } else if (vtkType == 13 && toks.size() >= 7) {
                    outMesh.prisms.push_back({nd(0), nd(1), nd(2), nd(3), nd(4), nd(5)});
                } else if (vtkType == 14 && toks.size() >= 6) {
                    outMesh.tets.push_back({nd(0), nd(1), nd(2), nd(4)});
                    outMesh.tets.push_back({nd(0), nd(2), nd(3), nd(4)});
                }
            }
        } else if (startsWithInsensitive(line, "NMARK")) {
            const size_t nmark = static_cast<size_t>(std::stoull(parseKvValue(line)));
            for (size_t m = 0; m < nmark; ++m) {
                if (!nextMeaningfulLine(line))
                    break;
                std::string markerTag = "Marker_" + std::to_string(m + 1);
                if (startsWithInsensitive(line, "MARKER_TAG")) {
                    markerTag = parseKvValue(line);
                    if (!nextMeaningfulLine(line))
                        break;
                }
                if (!startsWithInsensitive(line, "MARKER_ELEMS"))
                    continue;

                const size_t nMarkElems = static_cast<size_t>(std::stoull(parseKvValue(line)));
                CgnsBoundaryPatch patch;
                patch.name = markerTag;
                patch.kind = inferBcKindFromName(markerTag);
                const int faceTag = static_cast<int>(outMesh.patches.size()) + 1;
                outMesh.groupLabels.push_back(markerTag);

                for (size_t e = 0; e < nMarkElems; ++e) {
                    if (!nextMeaningfulLine(line))
                        break;
                    const auto toks = splitWhitespace(line);
                    if (toks.size() < 3)
                        continue;
                    const int vtkType = std::stoi(toks[0]);
                    if (vtkType == 3 && toks.size() >= 3) {
                        outMesh.bars.push_back({std::stoi(toks[1]), std::stoi(toks[2])});
                    } else if (vtkType == 5 && toks.size() >= 4) {
                        const std::array<int, 3> tri{std::stoi(toks[1]), std::stoi(toks[2]), std::stoi(toks[3])};
                        outMesh.surfaceTriangles.push_back(tri);
                        outMesh.surfaceFaceIds.push_back(faceTag);
                        patch.triangles.push_back(tri);
                    } else if (vtkType == 9 && toks.size() >= 5) {
                        const std::array<int, 4> q{std::stoi(toks[1]), std::stoi(toks[2]), std::stoi(toks[3]), std::stoi(toks[4])};
                        outMesh.surfaceQuads.push_back(q);
                        outMesh.surfaceQuadFaceIds.push_back(faceTag);
                        patch.quads.push_back(q);
                    }
                }
                if (!patch.triangles.empty() || !patch.quads.empty())
                    outMesh.patches.push_back(std::move(patch));
            }
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "SU2 file contained zero NPOIN points.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 5. ABAQUS (.inp) IMPORTER -------------------------

int abaqusNodesPerElement(const std::string& typeUpper)
{
    if (typeUpper == "B31" || typeUpper == "B21" || typeUpper == "T3D2" || typeUpper == "T2D2" || typeUpper == "CONN3D2")
        return 2;
    if (typeUpper == "B32" || typeUpper == "S3" || typeUpper == "S3R" || typeUpper == "STRI3" ||
        typeUpper == "CPS3" || typeUpper == "CPE3" || typeUpper == "CAX3" || typeUpper == "M3D3")
        return 3;
    if (typeUpper == "S4" || typeUpper == "S4R" || typeUpper == "CPS4" || typeUpper == "CPE4" ||
        typeUpper == "CAX4" || typeUpper == "M3D4" || typeUpper == "C3D4")
        return 4;
    if (typeUpper == "S6" || typeUpper == "STRI65" || typeUpper == "C3D6")
        return 6;
    if (typeUpper == "S8" || typeUpper == "S8R" || typeUpper == "C3D8" || typeUpper == "C3D8R" || typeUpper == "C3D8I")
        return 8;
    if (typeUpper == "C3D10" || typeUpper == "C3D10M")
        return 10;
    if (typeUpper == "C3D15")
        return 15;
    if (typeUpper == "C3D20" || typeUpper == "C3D20R")
        return 20;
    return 0;
}

bool importAbaqusFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open Abaqus file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "Abaqus";

    enum class Section
    {
        None,
        Node,
        Element
    };

    Section section = Section::None;
    std::string elemType;
    int expectedNodes = 0;
    int elemFaceTag = 1;
    std::unordered_map<long long, int> nidToIdx;
    std::unordered_map<std::string, int> labelToTag;
    std::vector<long long> accumTokens;

    auto flushAbaqusElem = [&]() {
        if (expectedNodes <= 0 || accumTokens.size() < static_cast<size_t>(1 + expectedNodes)) {
            accumTokens.clear();
            return;
        }
        std::vector<int> n;
        n.reserve(static_cast<size_t>(expectedNodes));
        for (int k = 0; k < expectedNodes; ++k) {
            const auto it = nidToIdx.find(accumTokens[static_cast<size_t>(k + 1)]);
            if (it == nidToIdx.end()) {
                accumTokens.clear();
                return;
            }
            n.push_back(it->second);
        }
        accumTokens.clear();

        if (elemType == "B31" || elemType == "B21" || elemType == "T3D2" || elemType == "T2D2" ||
            elemType == "CONN3D2" || elemType == "B32") {
            outMesh.bars.push_back({n[0], n[1]});
        } else if (elemType == "S3" || elemType == "S3R" || elemType == "STRI3" || elemType == "CPS3" ||
                   elemType == "CPE3" || elemType == "CAX3" || elemType == "M3D3" || elemType == "S6" ||
                   elemType == "STRI65") {
            outMesh.surfaceTriangles.push_back({n[0], n[1], n[2]});
            outMesh.surfaceFaceIds.push_back(elemFaceTag);
        } else if (elemType == "S4" || elemType == "S4R" || elemType == "CPS4" || elemType == "CPE4" ||
                   elemType == "CAX4" || elemType == "M3D4" || elemType == "S8" || elemType == "S8R") {
            outMesh.surfaceQuads.push_back({n[0], n[1], n[2], n[3]});
            outMesh.surfaceQuadFaceIds.push_back(elemFaceTag);
        } else if (elemType == "C3D4" || elemType == "C3D10" || elemType == "C3D10M") {
            outMesh.tets.push_back({n[0], n[1], n[2], n[3]});
        } else if (elemType == "C3D6" || elemType == "C3D15") {
            outMesh.prisms.push_back({n[0], n[1], n[2], n[3], n[4], n[5]});
        } else if (elemType == "C3D8" || elemType == "C3D8R" || elemType == "C3D8I" ||
                   elemType == "C3D20" || elemType == "C3D20R") {
            outMesh.hexes.push_back({n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]});
        }
    };

    std::string line;
    while (std::getline(ifs, line)) {
        const std::string t = trim(line);
        if (t.empty() || t.rfind("**", 0) == 0)
            continue;

        if (t[0] == '*') {
            flushAbaqusElem();
            section = Section::None;
            const auto parts = splitChar(t, ',');
            const std::string kw = toLowerAscii(trim(parts[0]));
            if (kw == "*node") {
                section = Section::Node;
            } else if (kw == "*element") {
                section = Section::Element;
                elemType.clear();
                std::string elsetName = "AbaqusSet";
                for (size_t i = 1; i < parts.size(); ++i) {
                    const auto eq = parts[i].find('=');
                    if (eq == std::string::npos)
                        continue;
                    const std::string k = toLowerAscii(trim(parts[i].substr(0, eq)));
                    const std::string v = trim(parts[i].substr(eq + 1));
                    if (k == "type") {
                        for (char ch : v)
                            elemType.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
                    } else if (k == "elset") {
                        elsetName = v;
                    }
                }
                expectedNodes = abaqusNodesPerElement(elemType);
                elemFaceTag = ensureGroupTag(outMesh.groupLabels, labelToTag, elsetName);
            }
            continue;
        }

        if (section == Section::Node) {
            const auto cols = splitChar(t, ',');
            if (cols.size() >= 3) {
                const long long nid = std::stoll(trim(cols[0]));
                const double x = std::stod(trim(cols[1]));
                const double y = std::stod(trim(cols[2]));
                const double z = (cols.size() >= 4 && !trim(cols[3]).empty()) ? std::stod(trim(cols[3])) : 0.0;
                nidToIdx[nid] = static_cast<int>(outMesh.points.size());
                outMesh.points.emplace_back(x, y, z);
            }
        } else if (section == Section::Element && expectedNodes > 0) {
            const auto cols = splitChar(t, ',');
            for (const auto& c : cols) {
                const std::string tc = trim(c);
                if (!tc.empty())
                    accumTokens.push_back(std::stoll(tc));
            }
            if (accumTokens.size() >= static_cast<size_t>(1 + expectedNodes))
                flushAbaqusElem();
        }
    }
    flushAbaqusElem();

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "Abaqus .inp contained zero *NODE points.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 6. VTK (.vtk / .vtu) IMPORTER -------------------------

void pushVtkCell(int vtkType, const std::vector<int>& nodes, ImportedMeshData& outMesh)
{
    switch (vtkType) {
    case 3: // VTK_LINE
    case 21: // VTK_QUADRATIC_EDGE
        if (nodes.size() >= 2)
            outMesh.bars.push_back({nodes[0], nodes[1]});
        break;
    case 5: // VTK_TRIANGLE
    case 22: // VTK_QUADRATIC_TRIANGLE
        if (nodes.size() >= 3) {
            outMesh.surfaceTriangles.push_back({nodes[0], nodes[1], nodes[2]});
            outMesh.surfaceFaceIds.push_back(1);
        }
        break;
    case 7: // VTK_POLYGON
        if (nodes.size() == 3) {
            outMesh.surfaceTriangles.push_back({nodes[0], nodes[1], nodes[2]});
            outMesh.surfaceFaceIds.push_back(1);
        } else if (nodes.size() == 4) {
            outMesh.surfaceQuads.push_back({nodes[0], nodes[1], nodes[2], nodes[3]});
            outMesh.surfaceQuadFaceIds.push_back(1);
        } else if (nodes.size() > 4) {
            for (size_t k = 1; k + 1 < nodes.size(); ++k) {
                outMesh.surfaceTriangles.push_back({nodes[0], nodes[k], nodes[k + 1]});
                outMesh.surfaceFaceIds.push_back(1);
            }
        }
        break;
    case 9: // VTK_QUAD
    case 23: // VTK_QUADRATIC_QUAD
        if (nodes.size() >= 4) {
            outMesh.surfaceQuads.push_back({nodes[0], nodes[1], nodes[2], nodes[3]});
            outMesh.surfaceQuadFaceIds.push_back(1);
        }
        break;
    case 10: // VTK_TETRA
    case 24: // VTK_QUADRATIC_TETRA
        if (nodes.size() >= 4)
            outMesh.tets.push_back({nodes[0], nodes[1], nodes[2], nodes[3]});
        break;
    case 12: // VTK_HEXAHEDRON
    case 25: // VTK_QUADRATIC_HEXAHEDRON
        if (nodes.size() >= 8)
            outMesh.hexes.push_back({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]});
        break;
    case 13: // VTK_WEDGE
    case 26: // VTK_QUADRATIC_WEDGE
        if (nodes.size() >= 6)
            outMesh.prisms.push_back({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5]});
        break;
    case 14: // VTK_PYRAMID
        if (nodes.size() >= 5) {
            outMesh.tets.push_back({nodes[0], nodes[1], nodes[2], nodes[4]});
            outMesh.tets.push_back({nodes[0], nodes[2], nodes[3], nodes[4]});
        }
        break;
    default:
        break;
    }
}

bool importVtkLegacyFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open VTK file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "VTK Legacy";

    std::string tok;
    bool sawAscii = false;
    std::vector<std::vector<int>> pendingCells;
    std::vector<int> cellTypes;

    while (ifs >> tok) {
        const std::string up = toLowerAscii(tok);
        if (up == "binary") {
            if (!sawAscii) {
                if (errMsg)
                    *errMsg = "Binary legacy .vtk is not supported yet; export as ASCII .vtk.";
                return false;
            }
        } else if (up == "ascii") {
            sawAscii = true;
        } else if (up == "points") {
            size_t nPts = 0;
            std::string dtype;
            if (!(ifs >> nPts >> dtype))
                break;
            outMesh.points.reserve(nPts);
            for (size_t i = 0; i < nPts; ++i) {
                double x = 0.0, y = 0.0, z = 0.0;
                if (!(ifs >> x >> y >> z))
                    break;
                outMesh.points.emplace_back(x, y, z);
            }
        } else if (up == "cells") {
            size_t nCells = 0, totalInts = 0;
            if (!(ifs >> nCells >> totalInts))
                break;
            std::string nextTok;
            // Support both VTK legacy ("CELLS N size" -> count n0...) and VTK 9 ("CELLS nOffsets nConn" + OFFSETS/CONNECTIVITY)
            const std::streampos saved = ifs.tellg();
            ifs >> nextTok;
            if (toLowerAscii(nextTok) == "offsets") {
                std::string offType;
                ifs >> offType;
                std::vector<size_t> offsets(nCells);
                for (size_t i = 0; i < nCells; ++i)
                    ifs >> offsets[i];
                std::string connKw, connType;
                ifs >> connKw >> connType;
                std::vector<int> conn(totalInts);
                for (size_t i = 0; i < totalInts; ++i)
                    ifs >> conn[i];
                for (size_t c = 0; c + 1 < offsets.size(); ++c) {
                    std::vector<int> cellNodes;
                    for (size_t k = offsets[c]; k < offsets[c + 1] && k < conn.size(); ++k)
                        cellNodes.push_back(conn[k]);
                    pendingCells.push_back(std::move(cellNodes));
                }
            } else {
                ifs.seekg(saved);
                for (size_t c = 0; c < nCells; ++c) {
                    size_t n = 0;
                    if (!(ifs >> n))
                        break;
                    std::vector<int> cellNodes(n);
                    for (size_t k = 0; k < n; ++k)
                        ifs >> cellNodes[k];
                    pendingCells.push_back(std::move(cellNodes));
                }
            }
        } else if (up == "cell_types") {
            size_t nTypes = 0;
            if (!(ifs >> nTypes))
                break;
            cellTypes.resize(nTypes);
            for (size_t i = 0; i < nTypes; ++i)
                ifs >> cellTypes[i];
        } else if (up == "polygons" || up == "lines") {
            size_t nItems = 0, totalInts = 0;
            if (!(ifs >> nItems >> totalInts))
                break;
            for (size_t i = 0; i < nItems; ++i) {
                size_t n = 0;
                if (!(ifs >> n))
                    break;
                std::vector<int> nodes(n);
                for (size_t k = 0; k < n; ++k)
                    ifs >> nodes[k];
                if (up == "lines" && nodes.size() >= 2)
                    outMesh.bars.push_back({nodes[0], nodes[1]});
                else if (up == "polygons")
                    pushVtkCell(7, nodes, outMesh);
            }
        }
    }

    for (size_t i = 0; i < pendingCells.size() && i < cellTypes.size(); ++i)
        pushVtkCell(cellTypes[i], pendingCells[i], outMesh);

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "VTK file contained zero POINTS.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

std::string extractXmlAttr(const std::string& tagText, const std::string& attrName)
{
    const std::string lowTag = toLowerAscii(tagText);
    const std::string key = toLowerAscii(attrName) + "=";
    const size_t pos = lowTag.find(key);
    if (pos == std::string::npos)
        return "";
    size_t qStart = pos + key.size();
    while (qStart < tagText.size() && std::isspace(static_cast<unsigned char>(tagText[qStart])))
        ++qStart;
    if (qStart >= tagText.size())
        return "";
    const char quote = tagText[qStart];
    if (quote != '"' && quote != '\'')
        return "";
    const size_t qEnd = tagText.find(quote, qStart + 1);
    if (qEnd == std::string::npos)
        return "";
    return tagText.substr(qStart + 1, qEnd - qStart - 1);
}

bool importVtuXmlFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open VTU file: " + filePath;
        return false;
    }

    const std::string xml((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    outMesh = ImportedMeshData{};
    outMesh.formatName = "VTK XML (.vtu)";

    std::vector<int> connectivity, offsets, types;
    bool sawNonAscii = false;

    size_t pos = 0;
    while (pos < xml.size()) {
        const size_t openPos = xml.find('<', pos);
        if (openPos == std::string::npos)
            break;
        const size_t closePos = xml.find('>', openPos + 1);
        if (closePos == std::string::npos)
            break;

        const std::string tag = xml.substr(openPos + 1, closePos - openPos - 1);
        pos = closePos + 1;

        if (!startsWithInsensitive(trim(tag), "DataArray"))
            continue;
        if (tag.back() == '/')
            continue;

        const size_t endTag = xml.find("</DataArray>", pos);
        if (endTag == std::string::npos)
            break;

        const std::string fmt = toLowerAscii(extractXmlAttr(tag, "format"));
        const std::string name = toLowerAscii(extractXmlAttr(tag, "Name"));
        const std::string body = xml.substr(pos, endTag - pos);
        pos = endTag + 12;

        if (!fmt.empty() && fmt != "ascii") {
            sawNonAscii = true;
            continue;
        }

        const std::string nCompStr = extractXmlAttr(tag, "NumberOfComponents");
        if (nCompStr == "3" && outMesh.points.empty()) {
            std::istringstream iss(body);
            double x = 0.0, y = 0.0, z = 0.0;
            while (iss >> x >> y >> z)
                outMesh.points.emplace_back(x, y, z);
        } else if (name == "connectivity") {
            std::istringstream iss(body);
            int v = 0;
            while (iss >> v)
                connectivity.push_back(v);
        } else if (name == "offsets") {
            std::istringstream iss(body);
            int v = 0;
            while (iss >> v)
                offsets.push_back(v);
        } else if (name == "types") {
            std::istringstream iss(body);
            int v = 0;
            while (iss >> v)
                types.push_back(v);
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg) {
            *errMsg = sawNonAscii
                ? "Binary/appended .vtu is not supported yet; save .vtu with ASCII DataArray format."
                : "VTU file contained zero points.";
        }
        return false;
    }

    int prevOff = 0;
    for (size_t c = 0; c < offsets.size() && c < types.size(); ++c) {
        const int nextOff = offsets[c];
        std::vector<int> nodes;
        for (int k = prevOff; k < nextOff && k < static_cast<int>(connectivity.size()); ++k)
            nodes.push_back(connectivity[static_cast<size_t>(k)]);
        pushVtkCell(types[c], nodes, outMesh);
        prevOff = nextOff;
    }

    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 7. MEDIT / MMG (.mesh) IMPORTER -------------------------

bool importMeditFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open Medit .mesh file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "MMG / Medit (.mesh)";

    int dim = 3;
    std::string tok;
    while (ifs >> tok) {
        if (tok[0] == '#') {
            std::string rest;
            std::getline(ifs, rest);
            continue;
        }
        const std::string kw = toLowerAscii(tok);
        if (kw == "dimension") {
            ifs >> dim;
        } else if (kw == "vertices") {
            size_t n = 0;
            ifs >> n;
            outMesh.points.reserve(n);
            for (size_t i = 0; i < n; ++i) {
                double x = 0.0, y = 0.0, z = 0.0;
                int ref = 0;
                if (dim == 2)
                    ifs >> x >> y >> ref;
                else
                    ifs >> x >> y >> z >> ref;
                outMesh.points.emplace_back(x, y, z);
            }
        } else if (kw == "edges") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, ref = 0;
                ifs >> a >> b >> ref;
                outMesh.bars.push_back({a - 1, b - 1});
            }
        } else if (kw == "triangles") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, c = 0, ref = 1;
                ifs >> a >> b >> c >> ref;
                outMesh.surfaceTriangles.push_back({a - 1, b - 1, c - 1});
                outMesh.surfaceFaceIds.push_back(std::max(1, ref));
            }
        } else if (kw == "quadrilaterals") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, c = 0, d = 0, ref = 1;
                ifs >> a >> b >> c >> d >> ref;
                outMesh.surfaceQuads.push_back({a - 1, b - 1, c - 1, d - 1});
                outMesh.surfaceQuadFaceIds.push_back(std::max(1, ref));
            }
        } else if (kw == "tetrahedra") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, c = 0, d = 0, ref = 0;
                ifs >> a >> b >> c >> d >> ref;
                outMesh.tets.push_back({a - 1, b - 1, c - 1, d - 1});
            }
        } else if (kw == "prisms") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0, ref = 0;
                ifs >> a >> b >> c >> d >> e >> f >> ref;
                outMesh.prisms.push_back({a - 1, b - 1, c - 1, d - 1, e - 1, f - 1});
            }
        } else if (kw == "hexahedra") {
            size_t n = 0;
            ifs >> n;
            for (size_t i = 0; i < n; ++i) {
                int a = 0, b = 0, c = 0, d = 0, e = 0, f = 0, g = 0, h = 0, ref = 0;
                ifs >> a >> b >> c >> d >> e >> f >> g >> h >> ref;
                outMesh.hexes.push_back({a - 1, b - 1, c - 1, d - 1, e - 1, f - 1, g - 1, h - 1});
            }
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "Medit .mesh file contained zero Vertices.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

// ------------------------- 8. DIRECT STL & OBJ IMPORTERS -------------------------

bool isBinaryStl(const std::filesystem::path& p, uint64_t fileSize)
{
    if (fileSize < 84)
        return false;
    std::ifstream ifs(p, std::ios::binary);
    if (!ifs)
        return false;
    char header[80] = {};
    uint32_t triCount = 0;
    ifs.read(header, 80);
    ifs.read(reinterpret_cast<char*>(&triCount), sizeof(triCount));
    const uint64_t expected = 84ULL + static_cast<uint64_t>(triCount) * 50ULL;
    return expected == fileSize;
}

bool importDirectStlFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    const std::filesystem::path fsPath(filePath);
    std::error_code ec;
    const uint64_t fileSize = std::filesystem::file_size(fsPath, ec);
    if (ec) {
        if (errMsg)
            *errMsg = "Cannot access STL file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "STL Surface Mesh";
    std::unordered_map<Vec3Key, int, Vec3KeyHash> dedup;

    if (isBinaryStl(fsPath, fileSize)) {
        std::ifstream ifs(fsPath, std::ios::binary);
        ifs.seekg(80);
        uint32_t triCount = 0;
        ifs.read(reinterpret_cast<char*>(&triCount), sizeof(triCount));
        for (uint32_t i = 0; i < triCount && ifs.good(); ++i) {
            float buf[12] = {};
            uint16_t attr = 0;
            ifs.read(reinterpret_cast<char*>(buf), sizeof(buf));
            ifs.read(reinterpret_cast<char*>(&attr), sizeof(attr));
            const int i0 = addUniquePoint({buf[3], buf[4], buf[5]}, outMesh.points, dedup);
            const int i1 = addUniquePoint({buf[6], buf[7], buf[8]}, outMesh.points, dedup);
            const int i2 = addUniquePoint({buf[9], buf[10], buf[11]}, outMesh.points, dedup);
            if (i0 != i1 && i1 != i2 && i2 != i0) {
                outMesh.surfaceTriangles.push_back({i0, i1, i2});
                outMesh.surfaceFaceIds.push_back(1);
            }
        }
    } else {
        std::ifstream ifs(fsPath);
        if (!ifs) {
            if (errMsg)
                *errMsg = "Failed to open ASCII STL file: " + filePath;
            return false;
        }
        std::vector<int> triVerts;
        int solidTag = 0;
        std::string tok;
        while (ifs >> tok) {
            const std::string kw = toLowerAscii(tok);
            if (kw == "solid") {
                ++solidTag;
                std::string name;
                std::getline(ifs, name);
                name = trim(name);
                outMesh.groupLabels.push_back(name.empty() ? ("STL_Solid_" + std::to_string(solidTag)) : name);
            } else if (kw == "vertex") {
                double x = 0.0, y = 0.0, z = 0.0;
                ifs >> x >> y >> z;
                triVerts.push_back(addUniquePoint({x, y, z}, outMesh.points, dedup));
                if (triVerts.size() == 3) {
                    if (triVerts[0] != triVerts[1] && triVerts[1] != triVerts[2] && triVerts[2] != triVerts[0]) {
                        outMesh.surfaceTriangles.push_back({triVerts[0], triVerts[1], triVerts[2]});
                        outMesh.surfaceFaceIds.push_back(std::max(1, solidTag));
                    }
                    triVerts.clear();
                }
            }
        }
    }

    if (outMesh.points.empty() || outMesh.surfaceTriangles.empty()) {
        if (errMsg)
            *errMsg = "STL file contained zero triangles.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

bool importObjFile(const std::string& filePath, ImportedMeshData& outMesh, std::string* errMsg)
{
    std::ifstream ifs(filePath);
    if (!ifs) {
        if (errMsg)
            *errMsg = "Failed to open OBJ file: " + filePath;
        return false;
    }

    outMesh = ImportedMeshData{};
    outMesh.formatName = "Wavefront OBJ";

    int activeTag = 1;
    std::unordered_map<std::string, int> labelToTag;
    std::string line;

    while (std::getline(ifs, line)) {
        const std::string t = trim(line);
        if (t.empty() || t[0] == '#')
            continue;
        const auto toks = splitWhitespace(t);
        if (toks.empty())
            continue;

        if (toks[0] == "v" && toks.size() >= 4) {
            outMesh.points.emplace_back(std::stod(toks[1]), std::stod(toks[2]), std::stod(toks[3]));
        } else if ((toks[0] == "g" || toks[0] == "o" || toks[0] == "usemtl") && toks.size() >= 2) {
            activeTag = ensureGroupTag(outMesh.groupLabels, labelToTag, toks[1]);
        } else if (toks[0] == "l" && toks.size() >= 3) {
            for (size_t i = 1; i + 1 < toks.size(); ++i) {
                const int a = std::stoi(toks[i]) - 1;
                const int b = std::stoi(toks[i + 1]) - 1;
                outMesh.bars.push_back({a, b});
            }
        } else if (toks[0] == "f" && toks.size() >= 4) {
            std::vector<int> fVerts;
            fVerts.reserve(toks.size() - 1);
            for (size_t i = 1; i < toks.size(); ++i) {
                const auto slash = toks[i].find('/');
                const int rawIdx = std::stoi(toks[i].substr(0, slash));
                const int idx = (rawIdx < 0)
                    ? (static_cast<int>(outMesh.points.size()) + rawIdx)
                    : (rawIdx - 1);
                fVerts.push_back(idx);
            }
            if (fVerts.size() == 3) {
                outMesh.surfaceTriangles.push_back({fVerts[0], fVerts[1], fVerts[2]});
                outMesh.surfaceFaceIds.push_back(activeTag);
            } else if (fVerts.size() == 4) {
                outMesh.surfaceQuads.push_back({fVerts[0], fVerts[1], fVerts[2], fVerts[3]});
                outMesh.surfaceQuadFaceIds.push_back(activeTag);
            } else if (fVerts.size() > 4) {
                for (size_t k = 1; k + 1 < fVerts.size(); ++k) {
                    outMesh.surfaceTriangles.push_back({fVerts[0], fVerts[k], fVerts[k + 1]});
                    outMesh.surfaceFaceIds.push_back(activeTag);
                }
            }
        }
    }

    if (outMesh.points.empty()) {
        if (errMsg)
            *errMsg = "OBJ file contained zero vertices.";
        return false;
    }
    finalizeAndValidate(outMesh);
    return true;
}

} // namespace

void MeshImporter::extractExteriorBoundaryFaces(ImportedMeshData& mesh)
{
    struct CanonicalFace
    {
        bool isQuad = false;
        std::array<int, 4> ordered{0, 0, 0, 0};
        int count = 0;
    };

    struct Key4Hash
    {
        size_t operator()(const std::array<int, 4>& k) const noexcept
        {
            size_t h = 0;
            for (int v : k)
                h ^= std::hash<int>{}(v) + 0x9e3779b9 + (h << 6) + (h >> 2);
            return h;
        }
    };

    std::unordered_map<std::array<int, 4>, CanonicalFace, Key4Hash> faceMap;

    auto addTriFace = [&](int a, int b, int c) {
        std::array<int, 3> sorted{a, b, c};
        std::sort(sorted.begin(), sorted.end());
        const std::array<int, 4> key{sorted[0], sorted[1], sorted[2], -1};
        auto& entry = faceMap[key];
        entry.isQuad = false;
        entry.ordered = {a, b, c, 0};
        ++entry.count;
    };

    auto addQuadFace = [&](int a, int b, int c, int d) {
        std::array<int, 4> sorted{a, b, c, d};
        std::sort(sorted.begin(), sorted.end());
        auto& entry = faceMap[sorted];
        entry.isQuad = true;
        entry.ordered = {a, b, c, d};
        ++entry.count;
    };

    for (const auto& t : mesh.tets) {
        addTriFace(t[0], t[2], t[1]);
        addTriFace(t[0], t[1], t[3]);
        addTriFace(t[1], t[2], t[3]);
        addTriFace(t[0], t[3], t[2]);
    }
    for (const auto& p : mesh.prisms) {
        addTriFace(p[0], p[2], p[1]);
        addTriFace(p[3], p[4], p[5]);
        addQuadFace(p[0], p[1], p[4], p[3]);
        addQuadFace(p[1], p[2], p[5], p[4]);
        addQuadFace(p[2], p[0], p[3], p[5]);
    }
    for (const auto& h : mesh.hexes) {
        addQuadFace(h[0], h[3], h[2], h[1]);
        addQuadFace(h[4], h[5], h[6], h[7]);
        addQuadFace(h[0], h[1], h[5], h[4]);
        addQuadFace(h[1], h[2], h[6], h[5]);
        addQuadFace(h[2], h[3], h[7], h[6]);
        addQuadFace(h[3], h[0], h[4], h[7]);
    }

    CgnsBoundaryPatch boundaryPatch;
    boundaryPatch.name = "ExteriorBoundary";
    boundaryPatch.kind = CgnsBcKind::Wall;

    for (const auto& kv : faceMap) {
        if (kv.second.count != 1)
            continue;
        const auto& f = kv.second;
        if (f.isQuad) {
            const std::array<int, 4> q{f.ordered[0], f.ordered[1], f.ordered[2], f.ordered[3]};
            mesh.surfaceQuads.push_back(q);
            mesh.surfaceQuadFaceIds.push_back(1);
            boundaryPatch.quads.push_back(q);
        } else {
            const std::array<int, 3> tri{f.ordered[0], f.ordered[1], f.ordered[2]};
            mesh.surfaceTriangles.push_back(tri);
            mesh.surfaceFaceIds.push_back(1);
            boundaryPatch.triangles.push_back(tri);
        }
    }

    if (mesh.patches.empty() && (!boundaryPatch.triangles.empty() || !boundaryPatch.quads.empty()))
        mesh.patches.push_back(std::move(boundaryPatch));
}

bool MeshImporter::importFile(
    const std::string& filePath,
    ImportedMeshData& outMesh,
    std::string* errorMessage)
{
    const std::filesystem::path fsPath(filePath);
    const std::string ext = toLowerAscii(fsPath.extension().string());

    if (ext == ".cgns")
        return importCgnsFile(filePath, outMesh, errorMessage);
    if (ext == ".msh")
        return importGmshFile(filePath, outMesh, errorMessage);
    if (ext == ".bdf" || ext == ".fem" || ext == ".nas" || ext == ".dat")
        return importNastranFile(filePath, outMesh, errorMessage);
    if (ext == ".su2")
        return importSu2File(filePath, outMesh, errorMessage);
    if (ext == ".inp")
        return importAbaqusFile(filePath, outMesh, errorMessage);
    if (ext == ".vtk")
        return importVtkLegacyFile(filePath, outMesh, errorMessage);
    if (ext == ".vtu")
        return importVtuXmlFile(filePath, outMesh, errorMessage);
    if (ext == ".mesh")
        return importMeditFile(filePath, outMesh, errorMessage);
    if (ext == ".stl")
        return importDirectStlFile(filePath, outMesh, errorMessage);
    if (ext == ".obj")
        return importObjFile(filePath, outMesh, errorMessage);

    if (errorMessage) {
        *errorMessage = "Unsupported external mesh format '" + ext +
                        "'. Supported: .cgns, .msh (Gmsh), .bdf/.fem/.nas (NASTRAN/OptiStruct), "
                        ".su2, .inp (Abaqus), .vtk/.vtu (VTK), .mesh (MMG/Medit), .vol (Netgen), .stl, .obj.";
    }
    return false;
}
