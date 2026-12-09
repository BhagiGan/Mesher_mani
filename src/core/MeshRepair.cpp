#include "MeshRepair.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace {

uint64_t edgeKey(int a, int b)
{
    const uint32_t u0 = static_cast<uint32_t>(std::min(a, b));
    const uint32_t u1 = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(u0) << 32) | u1;
}

struct GridCellKey
{
    int64_t ix = 0;
    int64_t iy = 0;
    int64_t iz = 0;

    bool operator==(const GridCellKey& o) const noexcept
    {
        return ix == o.ix && iy == o.iy && iz == o.iz;
    }
};

struct GridCellKeyHash
{
    size_t operator()(const GridCellKey& k) const noexcept
    {
        size_t h = std::hash<int64_t>{}(k.ix);
        h ^= std::hash<int64_t>{}(k.iy) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<int64_t>{}(k.iz) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

template <size_t N>
bool hasDuplicateVerts(const std::array<int, N>& arr)
{
    for (size_t i = 0; i < N; ++i) {
        for (size_t j = i + 1; j < N; ++j) {
            if (arr[i] == arr[j])
                return true;
        }
    }
    return false;
}

} // namespace

SurfaceTopologyReport MeshRepair::analyzeSurfaceTopology(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads)
{
    SurfaceTopologyReport report;
    const int nPts = static_cast<int>(points.size());
    if (nPts == 0 || (tris.empty() && quads.empty()))
        return report;

    struct EdgeInfo
    {
        int a = 0;
        int b = 0;
        int count = 0;
        int firstFace = -1;
    };

    const size_t totalFaces = tris.size() + quads.size();
    std::unordered_map<uint64_t, EdgeInfo> edgeMap;
    edgeMap.reserve(totalFaces * 2);

    std::vector<std::vector<int>> faceAdj(totalFaces);
    auto registerEdge = [&](int u, int v, int faceIdx) {
        if (u < 0 || v < 0 || u >= nPts || v >= nPts || u == v)
            return;
        const uint64_t k = edgeKey(u, v);
        auto it = edgeMap.find(k);
        if (it == edgeMap.end()) {
            edgeMap.emplace(k, EdgeInfo{std::min(u, v), std::max(u, v), 1, faceIdx});
        } else {
            ++it->second.count;
            const int otherFace = it->second.firstFace;
            if (otherFace >= 0 && otherFace != faceIdx) {
                faceAdj[static_cast<size_t>(faceIdx)].push_back(otherFace);
                faceAdj[static_cast<size_t>(otherFace)].push_back(faceIdx);
            }
        }
    };

    for (size_t i = 0; i < tris.size(); ++i) {
        const auto& t = tris[i];
        registerEdge(t[0], t[1], static_cast<int>(i));
        registerEdge(t[1], t[2], static_cast<int>(i));
        registerEdge(t[2], t[0], static_cast<int>(i));
    }
    for (size_t i = 0; i < quads.size(); ++i) {
        const auto& q = quads[i];
        const int fIdx = static_cast<int>(tris.size() + i);
        registerEdge(q[0], q[1], fIdx);
        registerEdge(q[1], q[2], fIdx);
        registerEdge(q[2], q[3], fIdx);
        registerEdge(q[3], q[0], fIdx);
    }

    report.uniqueEdgeCount = static_cast<int>(edgeMap.size());
    for (const auto& kv : edgeMap) {
        const auto& e = kv.second;
        if (e.count == 1) {
            ++report.freeEdgeCount;
            report.freeEdges.push_back({e.a, e.b});
        } else if (e.count == 2) {
            ++report.manifoldEdgeCount;
        } else {
            ++report.nonManifoldEdgeCount;
            report.nonManifoldEdges.push_back({e.a, e.b});
        }
    }
    report.watertight = (report.freeEdgeCount == 0 && report.nonManifoldEdgeCount == 0 && totalFaces > 0);

    std::vector<char> visited(totalFaces, 0);
    for (size_t start = 0; start < totalFaces; ++start) {
        if (visited[start])
            continue;
        ++report.connectedComponents;
        std::queue<int> q;
        q.push(static_cast<int>(start));
        visited[start] = 1;
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            for (int nb : faceAdj[static_cast<size_t>(cur)]) {
                if (!visited[static_cast<size_t>(nb)]) {
                    visited[static_cast<size_t>(nb)] = 1;
                    q.push(nb);
                }
            }
        }
    }
    return report;
}

int MeshRepair::mergeDuplicateNodes(
    std::vector<Eigen::Vector3d>& points,
    std::vector<std::array<int, 2>>& bars,
    std::vector<std::array<int, 3>>& tris,
    std::vector<int>& triFaceIds,
    std::vector<std::array<int, 4>>& quads,
    std::vector<int>& quadFaceIds,
    std::vector<std::array<int, 4>>& tets,
    std::vector<std::array<int, 6>>& prisms,
    std::vector<std::array<int, 8>>& hexes,
    std::vector<CgnsBoundaryPatch>& patches,
    double tolerance)
{
    if (points.empty())
        return 0;

    const double tol = std::max(1e-12, tolerance);
    const double tolSq = tol * tol;
    const double cellSize = tol * 2.0;

    std::unordered_map<GridCellKey, std::vector<int>, GridCellKeyHash> grid;
    grid.reserve(points.size());

    std::vector<Eigen::Vector3d> newPoints;
    newPoints.reserve(points.size());
    std::vector<int> remap(points.size(), -1);
    int mergedCount = 0;

    for (size_t i = 0; i < points.size(); ++i) {
        const Eigen::Vector3d& p = points[i];
        const int64_t cx = static_cast<int64_t>(std::llround(std::floor(p.x() / cellSize)));
        const int64_t cy = static_cast<int64_t>(std::llround(std::floor(p.y() / cellSize)));
        const int64_t cz = static_cast<int64_t>(std::llround(std::floor(p.z() / cellSize)));

        int matchIdx = -1;
        double bestDistSq = tolSq;
        for (int64_t dx = -1; dx <= 1; ++dx) {
            for (int64_t dy = -1; dy <= 1; ++dy) {
                for (int64_t dz = -1; dz <= 1; ++dz) {
                    const auto it = grid.find({cx + dx, cy + dy, cz + dz});
                    if (it == grid.end())
                        continue;
                    for (int cand : it->second) {
                        const double d2 = (newPoints[static_cast<size_t>(cand)] - p).squaredNorm();
                        if (d2 <= bestDistSq) {
                            bestDistSq = d2;
                            matchIdx = cand;
                        }
                    }
                }
            }
        }

        if (matchIdx >= 0) {
            remap[i] = matchIdx;
            ++mergedCount;
        } else {
            const int newIdx = static_cast<int>(newPoints.size());
            newPoints.push_back(p);
            remap[i] = newIdx;
            grid[{cx, cy, cz}].push_back(newIdx);
        }
    }

    if (mergedCount == 0)
        return 0;

    points.swap(newPoints);

    auto remapFilter = [&](auto& vec) {
        size_t write = 0;
        for (size_t i = 0; i < vec.size(); ++i) {
            auto elem = vec[i];
            for (int& idx : elem)
                idx = remap[static_cast<size_t>(idx)];
            if (!hasDuplicateVerts(elem))
                vec[write++] = elem;
        }
        vec.resize(write);
    };

    remapFilter(bars);
    remapFilter(tets);
    remapFilter(prisms);
    remapFilter(hexes);

    // Preserve synchronized face IDs on tris & quads
    {
        std::vector<std::array<int, 3>> outTris;
        std::vector<int> outIds;
        outTris.reserve(tris.size());
        outIds.reserve(tris.size());
        for (size_t i = 0; i < tris.size(); ++i) {
            std::array<int, 3> t = {
                remap[static_cast<size_t>(tris[i][0])],
                remap[static_cast<size_t>(tris[i][1])],
                remap[static_cast<size_t>(tris[i][2])]};
            if (!hasDuplicateVerts(t)) {
                outTris.push_back(t);
                outIds.push_back(i < triFaceIds.size() ? triFaceIds[i] : 1);
            }
        }
        tris.swap(outTris);
        triFaceIds.swap(outIds);
    }

    {
        std::vector<std::array<int, 4>> outQuads;
        std::vector<int> outIds;
        outQuads.reserve(quads.size());
        outIds.reserve(quads.size());
        for (size_t i = 0; i < quads.size(); ++i) {
            std::array<int, 4> q = {
                remap[static_cast<size_t>(quads[i][0])],
                remap[static_cast<size_t>(quads[i][1])],
                remap[static_cast<size_t>(quads[i][2])],
                remap[static_cast<size_t>(quads[i][3])]};
            if (!hasDuplicateVerts(q)) {
                outQuads.push_back(q);
                outIds.push_back(i < quadFaceIds.size() ? quadFaceIds[i] : 1);
            }
        }
        quads.swap(outQuads);
        quadFaceIds.swap(outIds);
    }

    for (auto& patch : patches) {
        remapFilter(patch.triangles);
        remapFilter(patch.quads);
    }

    return mergedCount;
}

int MeshRepair::smoothSurfaceMesh(
    std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<int>& triFaceIds,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<int>& quadFaceIds,
    int iterations,
    double relaxation)
{
    const size_t nPts = points.size();
    if (nPts == 0 || (tris.empty() && quads.empty()))
        return 0;

    // Lock boundary vertices and feature-seam vertices shared between distinct face IDs
    struct EdgeTag
    {
        int count = 0;
        int faceId = -1;
        bool isFeature = false;
        int a = 0;
        int b = 0;
    };
    std::unordered_map<uint64_t, EdgeTag> edgeTags;
    std::vector<std::unordered_set<int>> neighbors(nPts);

    auto visitEdge = [&](int u, int v, int fid) {
        if (u < 0 || v < 0 || static_cast<size_t>(u) >= nPts || static_cast<size_t>(v) >= nPts || u == v)
            return;
        neighbors[static_cast<size_t>(u)].insert(v);
        neighbors[static_cast<size_t>(v)].insert(u);

        const uint64_t k = edgeKey(u, v);
        auto it = edgeTags.find(k);
        if (it == edgeTags.end()) {
            edgeTags.emplace(k, EdgeTag{1, fid, false, u, v});
        } else {
            ++it->second.count;
            if (it->second.faceId != fid)
                it->second.isFeature = true;
        }
    };

    for (size_t i = 0; i < tris.size(); ++i) {
        const int fid = (i < triFaceIds.size()) ? triFaceIds[i] : 1;
        const auto& t = tris[i];
        visitEdge(t[0], t[1], fid);
        visitEdge(t[1], t[2], fid);
        visitEdge(t[2], t[0], fid);
    }
    for (size_t i = 0; i < quads.size(); ++i) {
        const int fid = (i < quadFaceIds.size()) ? quadFaceIds[i] : 1;
        const auto& q = quads[i];
        visitEdge(q[0], q[1], fid);
        visitEdge(q[1], q[2], fid);
        visitEdge(q[2], q[3], fid);
        visitEdge(q[3], q[0], fid);
    }

    std::vector<char> locked(nPts, 0);
    for (const auto& kv : edgeTags) {
        if (kv.second.count != 2 || kv.second.isFeature) {
            locked[static_cast<size_t>(kv.second.a)] = 1;
            locked[static_cast<size_t>(kv.second.b)] = 1;
        }
    }

    int smoothedVertices = 0;
    for (size_t i = 0; i < nPts; ++i) {
        if (!locked[i] && !neighbors[i].empty())
            ++smoothedVertices;
    }
    if (smoothedVertices == 0)
        return 0;

    const double lam = std::clamp(relaxation, 0.05, 0.9);
    std::vector<Eigen::Vector3d> nextPts = points;
    for (int iter = 0; iter < std::max(1, iterations); ++iter) {
        for (size_t i = 0; i < nPts; ++i) {
            if (locked[i] || neighbors[i].empty())
                continue;
            Eigen::Vector3d avg = Eigen::Vector3d::Zero();
            for (int nb : neighbors[i])
                avg += points[static_cast<size_t>(nb)];
            avg /= static_cast<double>(neighbors[i].size());
            nextPts[i] = (1.0 - lam) * points[i] + lam * avg;
        }
        points.swap(nextPts);
    }

    return smoothedVertices;
}

std::vector<double> MeshRepair::computeVertexQualityBadness(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<std::array<int, 4>>& tets)
{
    std::vector<double> badness(points.size(), 0.0);
    if (points.empty())
        return badness;

    auto assignWorst = [&](int vIdx, double b) {
        if (vIdx >= 0 && static_cast<size_t>(vIdx) < badness.size())
            badness[static_cast<size_t>(vIdx)] = std::max(badness[static_cast<size_t>(vIdx)], std::clamp(b, 0.0, 1.0));
    };

    if (!tets.empty()) {
        for (const auto& t : tets) {
            const TetElementMetrics m = MeshQualityAnalyzer::evaluateTet(
                points[static_cast<size_t>(t[0])],
                points[static_cast<size_t>(t[1])],
                points[static_cast<size_t>(t[2])],
                points[static_cast<size_t>(t[3])]);
            const double jacBad = (m.scaledJacobian <= 0.0) ? 1.0 : (1.0 - std::clamp(m.scaledJacobian, 0.0, 1.0));
            const double arBad = std::clamp((m.aspectRatio - 1.0) / 5.0, 0.0, 1.0);
            const double b = std::max(jacBad, 0.75 * arBad);
            for (int vi : t)
                assignWorst(vi, b);
        }
        return badness;
    }

    for (const auto& tri : tris) {
        const Eigen::Vector3d& p0 = points[static_cast<size_t>(tri[0])];
        const Eigen::Vector3d& p1 = points[static_cast<size_t>(tri[1])];
        const Eigen::Vector3d& p2 = points[static_cast<size_t>(tri[2])];
        const double l0 = (p1 - p0).norm();
        const double l1 = (p2 - p1).norm();
        const double l2 = (p0 - p2).norm();
        const double area = 0.5 * (p1 - p0).cross(p2 - p0).norm();
        const double lMax = std::max({l0, l1, l2});
        const double s = 0.5 * (l0 + l1 + l2);
        const double rIn = (s > 1e-15) ? (area / s) : 0.0;
        const double ar = (rIn > 1e-15) ? (lMax / (2.0 * std::sqrt(3.0) * rIn)) : 10.0;
        const double b = std::clamp((ar - 1.0) / 3.5, 0.0, 1.0);
        for (int vi : tri)
            assignWorst(vi, b);
    }

    for (const auto& q : quads) {
        const Eigen::Vector3d& p0 = points[static_cast<size_t>(q[0])];
        const Eigen::Vector3d& p1 = points[static_cast<size_t>(q[1])];
        const Eigen::Vector3d& p2 = points[static_cast<size_t>(q[2])];
        const Eigen::Vector3d& p3 = points[static_cast<size_t>(q[3])];
        const double lMin = std::min({(p1 - p0).norm(), (p2 - p1).norm(), (p3 - p2).norm(), (p0 - p3).norm()});
        const double lMax = std::max({(p1 - p0).norm(), (p2 - p1).norm(), (p3 - p2).norm(), (p0 - p3).norm()});
        const double ar = (lMin > 1e-15) ? (lMax / lMin) : 10.0;
        const double b = std::clamp((ar - 1.0) / 3.5, 0.0, 1.0);
        for (int vi : q)
            assignWorst(vi, b);
    }

    return badness;
}

MeshBoundsInfo MeshRepair::computeBounds(const std::vector<Eigen::Vector3d>& points)
{
    MeshBoundsInfo info;
    if (points.empty())
        return info;
    info.minCorner = points[0];
    info.maxCorner = points[0];
    for (const auto& p : points) {
        info.minCorner = info.minCorner.cwiseMin(p);
        info.maxCorner = info.maxCorner.cwiseMax(p);
    }
    info.span = info.maxCorner - info.minCorner;
    info.centroid = 0.5 * (info.minCorner + info.maxCorner);
    return info;
}
