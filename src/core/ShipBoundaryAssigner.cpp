#include "ShipBoundaryAssigner.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace {

struct FaceGeom
{
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
};

FaceGeom triGeom(const std::vector<Eigen::Vector3d>& pts, const std::array<int, 3>& t)
{
    FaceGeom g;
    const Eigen::Vector3d& p0 = pts[static_cast<size_t>(t[0])];
    const Eigen::Vector3d& p1 = pts[static_cast<size_t>(t[1])];
    const Eigen::Vector3d& p2 = pts[static_cast<size_t>(t[2])];
    g.centroid = (p0 + p1 + p2) / 3.0;
    g.normal = (p1 - p0).cross(p2 - p0);
    const double len = g.normal.norm();
    if (len > 1e-12)
        g.normal /= len;
    return g;
}

FaceGeom quadGeom(const std::vector<Eigen::Vector3d>& pts, const std::array<int, 4>& q)
{
    FaceGeom g;
    const Eigen::Vector3d& p0 = pts[static_cast<size_t>(q[0])];
    const Eigen::Vector3d& p1 = pts[static_cast<size_t>(q[1])];
    const Eigen::Vector3d& p2 = pts[static_cast<size_t>(q[2])];
    const Eigen::Vector3d& p3 = pts[static_cast<size_t>(q[3])];
    g.centroid = 0.25 * (p0 + p1 + p2 + p3);
    g.normal = (p2 - p0).cross(p3 - p1);
    const double len = g.normal.norm();
    if (len > 1e-12)
        g.normal /= len;
    return g;
}

void computeBounds(
    const std::vector<Eigen::Vector3d>& pts,
    Eigen::Vector3d& outMin,
    Eigen::Vector3d& outMax)
{
    if (pts.empty()) {
        outMin = outMax = Eigen::Vector3d::Zero();
        return;
    }
    outMin = pts[0];
    outMax = pts[0];
    for (const auto& p : pts) {
        outMin = outMin.cwiseMin(p);
        outMax = outMax.cwiseMax(p);
    }
}

std::string trimCopy(const std::string& s)
{
    size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b])))
        ++b;
    size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])))
        --e;
    return s.substr(b, e - b);
}

CgnsBcKind classifyPlaneKind(
    const FaceGeom& g,
    const Eigen::Vector3d& minB,
    const Eigen::Vector3d& maxB,
    const Eigen::Vector3d& tol)
{
    const bool planarX = std::abs(g.normal.x()) > 0.85;
    const bool planarY = std::abs(g.normal.y()) > 0.85;
    const bool planarZ = std::abs(g.normal.z()) > 0.85;

    if (planarX && std::abs(g.centroid.x() - minB.x()) <= tol.x())
        return CgnsBcKind::Inflow;
    if (planarX && std::abs(g.centroid.x() - maxB.x()) <= tol.x())
        return CgnsBcKind::Outflow;
    if (planarY && std::abs(g.centroid.y() - minB.y()) <= tol.y() && std::abs(minB.y()) <= tol.y())
        return CgnsBcKind::Symmetry;
    if ((planarY && (std::abs(g.centroid.y() - minB.y()) <= tol.y() ||
                     std::abs(g.centroid.y() - maxB.y()) <= tol.y())) ||
        (planarZ && (std::abs(g.centroid.z() - minB.z()) <= tol.z() ||
                     std::abs(g.centroid.z() - maxB.z()) <= tol.z()))) {
        return CgnsBcKind::Farfield;
    }
    return CgnsBcKind::Wall;
}

CgnsBcKind suggestPatchKind(
    const std::vector<Eigen::Vector3d>& pts,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads,
    const ShipBoundaryGroup& group,
    const Eigen::Vector3d& minB,
    const Eigen::Vector3d& maxB,
    const Eigen::Vector3d& tol)
{
    const size_t total = group.triIndices.size() + group.quadIndices.size();
    if (total == 0 || pts.empty())
        return CgnsBcKind::Wall;

    std::map<CgnsBcKind, size_t> counts;
    for (int ti : group.triIndices) {
        const FaceGeom g = triGeom(pts, tris[static_cast<size_t>(ti)]);
        ++counts[classifyPlaneKind(g, minB, maxB, tol)];
    }
    for (int qi : group.quadIndices) {
        const FaceGeom g = quadGeom(pts, quads[static_cast<size_t>(qi)]);
        ++counts[classifyPlaneKind(g, minB, maxB, tol)];
    }

    const size_t threshold = std::max<size_t>(1, static_cast<size_t>(total * 0.7));
    for (CgnsBcKind candidate : {CgnsBcKind::Inflow, CgnsBcKind::Outflow, CgnsBcKind::Symmetry, CgnsBcKind::Farfield}) {
        if (counts[candidate] >= threshold)
            return candidate;
    }
    return CgnsBcKind::Wall;
}

std::string defaultPrefixForKind(CgnsBcKind k)
{
    switch (k) {
    case CgnsBcKind::Inflow:
        return "Inflow";
    case CgnsBcKind::Outflow:
        return "Outflow";
    case CgnsBcKind::Symmetry:
        return "Symmetry";
    case CgnsBcKind::Farfield:
        return "Farfield";
    case CgnsBcKind::Interface:
        return "Interface";
    case CgnsBcKind::Wall:
    default:
        return "Wall";
    }
}

uint64_t canonicalTriKey(const std::array<int, 3>& t)
{
    std::array<int, 3> s = t;
    std::sort(s.begin(), s.end());
    return (static_cast<uint64_t>(s[0]) * 1000003ULL) ^
           (static_cast<uint64_t>(s[1]) * 1000033ULL) ^
           (static_cast<uint64_t>(s[2]) * 1000037ULL);
}

uint64_t canonicalQuadKey(const std::array<int, 4>& q)
{
    std::array<int, 4> s = q;
    std::sort(s.begin(), s.end());
    return (static_cast<uint64_t>(s[0]) * 1000003ULL) ^
           (static_cast<uint64_t>(s[1]) * 1000033ULL) ^
           (static_cast<uint64_t>(s[2]) * 1000037ULL) ^
           (static_cast<uint64_t>(s[3]) * 1000039ULL);
}

} // namespace

std::string ShipBoundaryAssigner::bcKindDisplayName(CgnsBcKind kind)
{
    switch (kind) {
    case CgnsBcKind::Inflow:
        return "BCInflow";
    case CgnsBcKind::Outflow:
        return "BCOutflow";
    case CgnsBcKind::Symmetry:
        return "BCSymmetryPlane";
    case CgnsBcKind::Farfield:
        return "BCFarfield";
    case CgnsBcKind::Interface:
        return "BCGeneral (Interface)";
    case CgnsBcKind::Wall:
    default:
        return "BCWall";
    }
}

std::vector<ShipBoundaryGroup> ShipBoundaryAssigner::assignSingleShipWall(
    size_t triCount,
    size_t quadCount)
{
    if (triCount == 0 && quadCount == 0)
        return {};
    ShipBoundaryGroup hull;
    hull.name = "ShipHull";
    hull.kind = CgnsBcKind::Wall;
    hull.triIndices.reserve(triCount);
    for (size_t i = 0; i < triCount; ++i)
        hull.triIndices.push_back(static_cast<int>(i));
    hull.quadIndices.reserve(quadCount);
    for (size_t i = 0; i < quadCount; ++i)
        hull.quadIndices.push_back(static_cast<int>(i));
    return {hull};
}

std::vector<ShipBoundaryGroup> ShipBoundaryAssigner::assignByFaceTags(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<int>& triFaceIds,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<int>& quadFaceIds)
{
    if (tris.empty() && quads.empty())
        return {};

    std::map<int, ShipBoundaryGroup> grouped;
    for (size_t i = 0; i < tris.size(); ++i) {
        const int tag = (i < triFaceIds.size()) ? triFaceIds[i] : 1;
        grouped[tag].triIndices.push_back(static_cast<int>(i));
    }
    for (size_t i = 0; i < quads.size(); ++i) {
        const int tag = (i < quadFaceIds.size()) ? quadFaceIds[i] : 1;
        grouped[tag].quadIndices.push_back(static_cast<int>(i));
    }

    if (grouped.size() <= 1)
        return assignSingleShipWall(tris.size(), quads.size());

    Eigen::Vector3d minB, maxB;
    computeBounds(points, minB, maxB);
    const Eigen::Vector3d span = maxB - minB;
    const Eigen::Vector3d tol(
        std::max(span.x() * 0.015, 1e-4),
        std::max(span.y() * 0.015, 1e-4),
        std::max(span.z() * 0.015, 1e-4));

    std::vector<ShipBoundaryGroup> result;
    result.reserve(grouped.size());
    for (auto& kv : grouped) {
        ShipBoundaryGroup g = std::move(kv.second);
        g.kind = suggestPatchKind(points, tris, quads, g, minB, maxB, tol);
        g.name = (defaultPrefixForKind(g.kind) + "_Tag_" + std::to_string(kv.first)).substr(0, 32);
        result.push_back(std::move(g));
    }
    return result;
}

std::vector<ShipBoundaryGroup> ShipBoundaryAssigner::assignShipCfdBoundaries(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<int>& triFaceIds,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<int>& quadFaceIds)
{
    if ((tris.empty() && quads.empty()) || points.empty())
        return {};

    // Check if there are multiple distinct surface tags already
    std::unordered_set<int> distinctTags;
    for (size_t i = 0; i < tris.size(); ++i)
        distinctTags.insert(i < triFaceIds.size() ? triFaceIds[i] : 1);
    for (size_t i = 0; i < quads.size(); ++i)
        distinctTags.insert(i < quadFaceIds.size() ? quadFaceIds[i] : 1);
    if (distinctTags.size() > 1)
        return assignByFaceTags(points, tris, triFaceIds, quads, quadFaceIds);

    Eigen::Vector3d minB, maxB;
    computeBounds(points, minB, maxB);
    const Eigen::Vector3d span = maxB - minB;
    const Eigen::Vector3d tol(
        std::max(span.x() * 0.01, 1e-4),
        std::max(span.y() * 0.01, 1e-4),
        std::max(span.z() * 0.01, 1e-4));

    std::map<CgnsBcKind, ShipBoundaryGroup> byKind;
    for (size_t i = 0; i < tris.size(); ++i) {
        const CgnsBcKind k = classifyPlaneKind(triGeom(points, tris[i]), minB, maxB, tol);
        byKind[k].triIndices.push_back(static_cast<int>(i));
    }
    for (size_t i = 0; i < quads.size(); ++i) {
        const CgnsBcKind k = classifyPlaneKind(quadGeom(points, quads[i]), minB, maxB, tol);
        byKind[k].quadIndices.push_back(static_cast<int>(i));
    }

    std::vector<ShipBoundaryGroup> result;
    auto pushIfAny = [&](CgnsBcKind k, const std::string& name) {
        auto it = byKind.find(k);
        if (it == byKind.end())
            return;
        if (it->second.triIndices.empty() && it->second.quadIndices.empty())
            return;
        it->second.kind = k;
        it->second.name = name;
        result.push_back(std::move(it->second));
    };

    pushIfAny(CgnsBcKind::Wall, "ShipHull");
    pushIfAny(CgnsBcKind::Inflow, "Inflow");
    pushIfAny(CgnsBcKind::Outflow, "Outflow");
    pushIfAny(CgnsBcKind::Symmetry, "SymmetryPlane");
    pushIfAny(CgnsBcKind::Farfield, "Farfield");

    if (result.empty())
        return assignSingleShipWall(tris.size(), quads.size());
    return result;
}

std::vector<ShipBoundaryGroup> ShipBoundaryAssigner::fromCgnsPatches(
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<CgnsBoundaryPatch>& patches)
{
    if (patches.empty())
        return assignSingleShipWall(tris.size(), quads.size());

    std::unordered_map<uint64_t, int> triKeyToIdx;
    triKeyToIdx.reserve(tris.size());
    for (size_t i = 0; i < tris.size(); ++i)
        triKeyToIdx.emplace(canonicalTriKey(tris[i]), static_cast<int>(i));

    std::unordered_map<uint64_t, int> quadKeyToIdx;
    quadKeyToIdx.reserve(quads.size());
    for (size_t i = 0; i < quads.size(); ++i)
        quadKeyToIdx.emplace(canonicalQuadKey(quads[i]), static_cast<int>(i));

    std::vector<ShipBoundaryGroup> groups;
    std::vector<char> usedTri(tris.size(), 0);
    std::vector<char> usedQuad(quads.size(), 0);

    for (const auto& p : patches) {
        ShipBoundaryGroup g;
        g.name = p.name;
        g.kind = p.kind;
        for (const auto& t : p.triangles) {
            const auto it = triKeyToIdx.find(canonicalTriKey(t));
            if (it != triKeyToIdx.end() && !usedTri[static_cast<size_t>(it->second)]) {
                usedTri[static_cast<size_t>(it->second)] = 1;
                g.triIndices.push_back(it->second);
            }
        }
        for (const auto& q : p.quads) {
            const auto it = quadKeyToIdx.find(canonicalQuadKey(q));
            if (it != quadKeyToIdx.end() && !usedQuad[static_cast<size_t>(it->second)]) {
                usedQuad[static_cast<size_t>(it->second)] = 1;
                g.quadIndices.push_back(it->second);
            }
        }
        if (!g.triIndices.empty() || !g.quadIndices.empty())
            groups.push_back(std::move(g));
    }

    if (groups.empty())
        return assignSingleShipWall(tris.size(), quads.size());
    return groups;
}

bool ShipBoundaryAssigner::validateGroups(
    size_t triCount,
    size_t quadCount,
    const std::vector<ShipBoundaryGroup>& groups,
    std::string* errorMessage)
{
    std::unordered_set<std::string> seenNames;
    std::vector<char> seenTris(triCount, 0);
    std::vector<char> seenQuads(quadCount, 0);

    for (const auto& g : groups) {
        const std::string name = trimCopy(g.name);
        if (name.empty()) {
            if (errorMessage)
                *errorMessage = "Boundary condition name cannot be empty.";
            return false;
        }
        if (name.size() > 32) {
            if (errorMessage)
                *errorMessage = "Boundary condition name '" + name + "' exceeds 32 characters (CGNS limit).";
            return false;
        }
        if (!seenNames.insert(name).second) {
            if (errorMessage)
                *errorMessage = "Duplicate boundary condition name '" + name + "'.";
            return false;
        }
        if (g.triIndices.empty() && g.quadIndices.empty()) {
            if (errorMessage)
                *errorMessage = "Boundary condition '" + name + "' has no assigned faces.";
            return false;
        }
        for (int ti : g.triIndices) {
            if (ti < 0 || static_cast<size_t>(ti) >= triCount) {
                if (errorMessage)
                    *errorMessage = "Boundary condition '" + name + "' references out-of-range triangle index.";
                return false;
            }
            if (seenTris[static_cast<size_t>(ti)]) {
                if (errorMessage)
                    *errorMessage = "Triangle face " + std::to_string(ti) + " is assigned to multiple BCs.";
                return false;
            }
            seenTris[static_cast<size_t>(ti)] = 1;
        }
        for (int qi : g.quadIndices) {
            if (qi < 0 || static_cast<size_t>(qi) >= quadCount) {
                if (errorMessage)
                    *errorMessage = "Boundary condition '" + name + "' references out-of-range quad index.";
                return false;
            }
            if (seenQuads[static_cast<size_t>(qi)]) {
                if (errorMessage)
                    *errorMessage = "Quad face " + std::to_string(qi) + " is assigned to multiple BCs.";
                return false;
            }
            seenQuads[static_cast<size_t>(qi)] = 1;
        }
    }
    return true;
}

std::vector<CgnsBoundaryPatch> ShipBoundaryAssigner::toCgnsPatches(
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<ShipBoundaryGroup>& groups,
    std::vector<int>* outTriFaceIds,
    std::vector<int>* outQuadFaceIds)
{
    if (outTriFaceIds)
        outTriFaceIds->assign(tris.size(), 1);
    if (outQuadFaceIds)
        outQuadFaceIds->assign(quads.size(), 1);

    std::vector<CgnsBoundaryPatch> patches;
    patches.reserve(groups.size());

    for (size_t gi = 0; gi < groups.size(); ++gi) {
        const auto& g = groups[gi];
        const int faceTag = static_cast<int>(gi + 1);
        CgnsBoundaryPatch patch;
        patch.name = trimCopy(g.name);
        patch.kind = g.kind;

        for (int ti : g.triIndices) {
            if (ti >= 0 && static_cast<size_t>(ti) < tris.size()) {
                patch.triangles.push_back(tris[static_cast<size_t>(ti)]);
                if (outTriFaceIds)
                    (*outTriFaceIds)[static_cast<size_t>(ti)] = faceTag;
            }
        }
        for (int qi : g.quadIndices) {
            if (qi >= 0 && static_cast<size_t>(qi) < quads.size()) {
                patch.quads.push_back(quads[static_cast<size_t>(qi)]);
                if (outQuadFaceIds)
                    (*outQuadFaceIds)[static_cast<size_t>(qi)] = faceTag;
            }
        }
        if (!patch.triangles.empty() || !patch.quads.empty())
            patches.push_back(std::move(patch));
    }
    return patches;
}

std::vector<CgnsSolutionFieldData> ShipBoundaryAssigner::buildSampleFlowSolutions(
    const std::vector<Eigen::Vector3d>& points,
    size_t primaryElemCount,
    double inflowVelocityX)
{
    std::vector<CgnsSolutionFieldData> fields;
    if (!points.empty()) {
        CgnsSolutionFieldData pressure;
        pressure.name = "Pressure";
        pressure.location = CgnsSolutionLocation::Vertex;
        pressure.componentCount = 1;
        pressure.values.resize(points.size());
        for (size_t i = 0; i < points.size(); ++i)
            pressure.values[i] = 101325.0 + 100.0 * points[i].x();
        fields.push_back(std::move(pressure));
    }
    if (primaryElemCount > 0) {
        CgnsSolutionFieldData vel;
        vel.name = "Velocity";
        vel.location = CgnsSolutionLocation::CellCenter;
        vel.componentCount = 3;
        vel.values.assign(primaryElemCount * 3, 0.0);
        for (size_t e = 0; e < primaryElemCount; ++e)
            vel.values[e] = inflowVelocityX;
        fields.push_back(std::move(vel));
    }
    return fields;
}
