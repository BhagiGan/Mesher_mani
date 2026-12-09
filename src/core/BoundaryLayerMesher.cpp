#include "BoundaryLayerMesher.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace {

double signedTetVol(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    return (b - a).dot((c - a).cross(d - a)) / 6.0;
}

double rayTriangleDistance(
    const Eigen::Vector3d& origin,
    const Eigen::Vector3d& dir,
    const Eigen::Vector3d& v0,
    const Eigen::Vector3d& v1,
    const Eigen::Vector3d& v2)
{
    const Eigen::Vector3d e1 = v1 - v0;
    const Eigen::Vector3d e2 = v2 - v0;
    const Eigen::Vector3d pvec = dir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) < 1e-12)
        return std::numeric_limits<double>::max();
    const double invDet = 1.0 / det;
    const Eigen::Vector3d tvec = origin - v0;
    const double u = tvec.dot(pvec) * invDet;
    if (u < -1e-6 || u > 1.0 + 1e-6)
        return std::numeric_limits<double>::max();
    const Eigen::Vector3d qvec = tvec.cross(e1);
    const double v = dir.dot(qvec) * invDet;
    if (v < -1e-6 || u + v > 1.0 + 1e-6)
        return std::numeric_limits<double>::max();
    const double t = e2.dot(qvec) * invDet;
    return (t > 1e-9) ? t : std::numeric_limits<double>::max();
}

} // namespace

double BoundaryLayerMesher::computeFirstLayerHeight(
    double density,
    double velocity,
    double dynamicViscosity,
    double referenceLength,
    double targetYPlus)
{
    const double re = (density * velocity * referenceLength) / std::max(1e-12, dynamicViscosity);
    const double cf = 0.058 * std::pow(std::max(1.0, re), -0.2);
    const double tauW = 0.5 * density * velocity * velocity * cf;
    const double uTau = std::sqrt(std::max(1e-18, tauW / std::max(1e-12, density)));
    return (targetYPlus * dynamicViscosity) / std::max(1e-12, density * uTau);
}

double BoundaryLayerMesher::computePrismVolume(
    const Eigen::Vector3d& b0, const Eigen::Vector3d& b1, const Eigen::Vector3d& b2,
    const Eigen::Vector3d& t0, const Eigen::Vector3d& t1, const Eigen::Vector3d& t2)
{
    // Standard 3-tetrahedron decomposition of a triangular prism (base b0,b1,b2 -> top t0,t1,t2)
    return signedTetVol(b0, b1, b2, t0) +
           signedTetVol(b1, b2, t0, t1) +
           signedTetVol(b2, t0, t1, t2);
}

BoundaryLayerResult BoundaryLayerMesher::extrudePrismLayers(
    const std::vector<Eigen::Vector3d>& surfacePoints,
    const std::vector<std::array<int, 3>>& wallTriangles,
    const Eigen::Vector3d& interiorReferencePoint,
    const BoundaryLayerParams& params)
{
    BoundaryLayerResult result;
    if (surfacePoints.empty() || wallTriangles.empty() || params.numLayers <= 0)
        return result;

    // Collect only vertices referenced by wallTriangles so compact indexing is clean
    std::unordered_map<int, int> globalToLocal;
    std::vector<int> localToGlobal;
    for (const auto& tri : wallTriangles) {
        for (int v : tri) {
            if (globalToLocal.find(v) == globalToLocal.end()) {
                globalToLocal[v] = static_cast<int>(localToGlobal.size());
                localToGlobal.push_back(v);
                result.points.push_back(surfacePoints[v]);
            }
        }
    }

    const int nWallVerts = static_cast<int>(localToGlobal.size());
    std::vector<Eigen::Vector3d> vertexNormals(nWallVerts, Eigen::Vector3d::Zero());
    std::vector<std::unordered_set<int>> neighbors(nWallVerts);

    // Orient each face normal inward toward interiorReferencePoint and accumulate area-weighted vertex normals
    std::vector<std::array<int, 3>> orientedBaseTris;
    orientedBaseTris.reserve(wallTriangles.size());
    for (const auto& tri : wallTriangles) {
        const int l0 = globalToLocal[tri[0]];
        const int l1 = globalToLocal[tri[1]];
        const int l2 = globalToLocal[tri[2]];

        const Eigen::Vector3d& p0 = result.points[l0];
        const Eigen::Vector3d& p1 = result.points[l1];
        const Eigen::Vector3d& p2 = result.points[l2];

        Eigen::Vector3d faceNormal = (p1 - p0).cross(p2 - p0);
        const Eigen::Vector3d faceCenter = (p0 + p1 + p2) / 3.0;
        const bool flipWinding = faceNormal.dot(interiorReferencePoint - faceCenter) < 0.0;
        if (flipWinding) {
            faceNormal = -faceNormal;
            orientedBaseTris.push_back({l0, l2, l1});
        } else {
            orientedBaseTris.push_back({l0, l1, l2});
        }

        vertexNormals[l0] += faceNormal;
        vertexNormals[l1] += faceNormal;
        vertexNormals[l2] += faceNormal;

        neighbors[l0].insert({l1, l2});
        neighbors[l1].insert({l0, l2});
        neighbors[l2].insert({l0, l1});
    }

    for (auto& n : vertexNormals) {
        const double len = n.norm();
        if (len > 1e-12)
            n /= len;
    }

    // Total requested stack thickness
    double nominalTotalThickness = 0.0;
    double stepH = params.firstLayerHeight;
    for (int k = 0; k < params.numLayers; ++k) {
        nominalTotalThickness += stepH;
        stepH *= params.growthRatio;
    }

    // Thin-gap & sharp-corner safety clamping using distance projected along extrusion normal
    std::vector<double> vertexScale(nWallVerts, 1.0);
    for (int i = 0; i < nWallVerts; ++i) {
        const Eigen::Vector3d& pi = result.points[i];
        const Eigen::Vector3d& ni = vertexNormals[i];
        double minNormalGap = std::numeric_limits<double>::max();

        // 1. Check ray intersection along extrusion normal against non-incident opposing wall faces
        for (const auto& base : orientedBaseTris) {
            if (base[0] == i || base[1] == i || base[2] == i)
                continue;
            const double hitT = rayTriangleDistance(
                pi, ni, result.points[base[0]], result.points[base[1]], result.points[base[2]]);
            if (hitT < minNormalGap)
                minNormalGap = hitT;
        }

        // 2. Check non-adjacent opposing vertices projected onto extrusion normal
        for (int j = 0; j < nWallVerts; ++j) {
            if (i == j || neighbors[i].count(j) > 0)
                continue;
            const Eigen::Vector3d diff = result.points[j] - pi;
            const double proj = diff.dot(ni);
            if (proj <= 1e-9)
                continue;
            const double lateral = (diff - proj * ni).norm();
            const bool opposingNormal = (vertexNormals[j].dot(ni) < -0.25);
            if (opposingNormal || lateral <= proj * 1.5)
                minNormalGap = std::min(minNormalGap, proj);
        }

        if (minNormalGap < std::numeric_limits<double>::max()) {
            const double maxAllowed = std::min(params.gapSafetyFactor * minNormalGap, 0.45 * minNormalGap);
            if (nominalTotalThickness > maxAllowed) {
                vertexScale[i] = std::max(0.05, maxAllowed / nominalTotalThickness);
                ++result.collapsedOrClampedVertices;
            }
        }
    }

    // Extrude layer by layer
    std::vector<int> prevLayerIndices(nWallVerts);
    for (int i = 0; i < nWallVerts; ++i)
        prevLayerIndices[i] = i;

    double cumulativeFraction = 0.0;
    stepH = params.firstLayerHeight;
    for (int layer = 0; layer < params.numLayers; ++layer) {
        cumulativeFraction += stepH;
        stepH *= params.growthRatio;

        std::vector<int> nextLayerIndices(nWallVerts);
        for (int i = 0; i < nWallVerts; ++i) {
            const double offset = cumulativeFraction * vertexScale[i];
            nextLayerIndices[i] = static_cast<int>(result.points.size());
            result.points.push_back(result.points[i] + offset * vertexNormals[i]);
        }

        for (const auto& base : orientedBaseTris) {
            const std::array<int, 6> prism = {
                prevLayerIndices[base[0]],
                prevLayerIndices[base[1]],
                prevLayerIndices[base[2]],
                nextLayerIndices[base[0]],
                nextLayerIndices[base[1]],
                nextLayerIndices[base[2]]
            };
            const double vol = computePrismVolume(
                result.points[prism[0]], result.points[prism[1]], result.points[prism[2]],
                result.points[prism[3]], result.points[prism[4]], result.points[prism[5]]);
            if (vol <= 0.0)
                ++result.invertedPrisms;
            result.prisms.push_back(prism);
        }

        prevLayerIndices = std::move(nextLayerIndices);
    }

    result.baseTriangles = orientedBaseTris;
    result.wallLocalToGlobal = std::move(localToGlobal);
    for (const auto& base : orientedBaseTris) {
        result.capTriangles.push_back({
            prevLayerIndices[base[0]],
            prevLayerIndices[base[1]],
            prevLayerIndices[base[2]]
        });
    }

    return result;
}
