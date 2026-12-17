#include "StructuredTfiMesher.h"

#include <algorithm>
#include <cmath>

namespace {

double signedTetVol(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d)
{
    return (b - a).dot((c - a).cross(d - a)) / 6.0;
}

double clusteredParam(int idx, int n, double beta)
{
    const double u = static_cast<double>(idx) / static_cast<double>(n);
    if (beta <= 1e-6)
        return u;
    return 0.5 * (1.0 + std::tanh(beta * (2.0 * u - 1.0)) / std::tanh(beta));
}

Eigen::Vector3d evaluateDuctTfiPoint(
    const TfiBlockSpec& spec,
    double u,
    double v,
    double w,
    double z0,
    double z1)
{
    // Linearly tapered duct cross-section from 1.0 at inlet (u=0) to outletScaleYZ at outlet (u=1)
    const double scale = 1.0 + (spec.outletScaleYZ - 1.0) * u;
    const double yCenter = 0.5 * spec.widthY;
    const double halfY = 0.5 * spec.widthY * scale;

    const double x = u * spec.lengthX;
    const double y = (yCenter - halfY) + v * (2.0 * halfY);
    const double z = z0 + w * (z1 - z0);
    return Eigen::Vector3d(x, y, z);
}

} // namespace

double StructuredTfiMesher::computeHexVolume(
    const std::vector<Eigen::Vector3d>& pts,
    const std::array<int, 8>& h)
{
    // Standard 5-tet decomposition of HEXA_8 (0..3 bottom CCW, 4..7 top CCW)
    return signedTetVol(pts[h[0]], pts[h[1]], pts[h[3]], pts[h[4]]) +
           signedTetVol(pts[h[1]], pts[h[2]], pts[h[3]], pts[h[6]]) +
           signedTetVol(pts[h[1]], pts[h[4]], pts[h[5]], pts[h[6]]) +
           signedTetVol(pts[h[3]], pts[h[4]], pts[h[6]], pts[h[7]]) +
           signedTetVol(pts[h[1]], pts[h[3]], pts[h[4]], pts[h[6]]);
}

HexMeshData StructuredTfiMesher::generateConformalFluidSolidDuct(
    const TfiBlockSpec& fluidSpec,
    double solidThicknessZ,
    int solidNz)
{
    HexMeshData out;
    const int nx = std::max(1, fluidSpec.nx);
    const int ny = std::max(1, fluidSpec.ny);
    const int nzFluid = std::max(1, fluidSpec.nz);
    const int nzSolid = std::max(1, solidNz);
    const int nzTotal = nzFluid + nzSolid;

    const int strideK = (nx + 1) * (ny + 1);
    const int strideJ = (nx + 1);
    auto nodeId = [&](int i, int j, int k) {
        return k * strideK + j * strideJ + i;
    };

    out.points.resize(static_cast<size_t>((nx + 1) * (ny + 1) * (nzTotal + 1)));

    // Generate fluid nodes (k = 0..nzFluid) and solid nodes (k = nzFluid..nzTotal)
    // sharing exact node indices at k == nzFluid for a conformal CHT interface.
    for (int k = 0; k <= nzTotal; ++k) {
        const bool isFluid = (k <= nzFluid);
        const double w = isFluid
            ? clusteredParam(k, nzFluid, fluidSpec.wallClustering * 0.5)
            : static_cast<double>(k - nzFluid) / static_cast<double>(nzSolid);
        const double z0 = isFluid ? fluidSpec.zMin : fluidSpec.zMax;
        const double z1 = isFluid ? fluidSpec.zMax : (fluidSpec.zMax + solidThicknessZ);

        for (int j = 0; j <= ny; ++j) {
            const double v = clusteredParam(j, ny, fluidSpec.wallClustering);
            for (int i = 0; i <= nx; ++i) {
                const double u = static_cast<double>(i) / static_cast<double>(nx);
                out.points[nodeId(i, j, k)] = evaluateDuctTfiPoint(fluidSpec, u, v, w, z0, z1);
            }
        }
    }

    out.sharedInterfaceNodes = (nx + 1) * (ny + 1);

    for (int k = 0; k < nzTotal; ++k) {
        auto& targetVec = (k < nzFluid) ? out.fluidHexes : out.solidHexes;
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const std::array<int, 8> hex = {
                    nodeId(i,     j,     k),
                    nodeId(i + 1, j,     k),
                    nodeId(i + 1, j + 1, k),
                    nodeId(i,     j + 1, k),
                    nodeId(i,     j,     k + 1),
                    nodeId(i + 1, j,     k + 1),
                    nodeId(i + 1, j + 1, k + 1),
                    nodeId(i,     j + 1, k + 1)
                };
                if (computeHexVolume(out.points, hex) <= 0.0)
                    ++out.invertedHexes;
                targetVec.push_back(hex);
            }
        }
    }

    // Boundary quads: fluid inlet (i=0), outlet (i=nx), conformal CHT interface (k=nzFluid),
    // fluid bottom/side duct walls, and solid outer/side/end walls (all outward normals).
    for (int k = 0; k < nzFluid; ++k) {
        for (int j = 0; j < ny; ++j) {
            out.inletQuads.push_back({nodeId(0, j, k), nodeId(0, j, k + 1), nodeId(0, j + 1, k + 1), nodeId(0, j + 1, k)});
            out.outletQuads.push_back({nodeId(nx, j, k), nodeId(nx, j + 1, k), nodeId(nx, j + 1, k + 1), nodeId(nx, j, k + 1)});
        }
    }
    for (int k = nzFluid; k < nzTotal; ++k) {
        for (int j = 0; j < ny; ++j) {
            out.solidEndQuads.push_back({nodeId(0, j, k), nodeId(0, j, k + 1), nodeId(0, j + 1, k + 1), nodeId(0, j + 1, k)});
            out.solidEndQuads.push_back({nodeId(nx, j, k), nodeId(nx, j + 1, k), nodeId(nx, j + 1, k + 1), nodeId(nx, j, k + 1)});
        }
    }
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            out.fluidBottomQuads.push_back({
                nodeId(i, j, 0),
                nodeId(i, j + 1, 0),
                nodeId(i + 1, j + 1, 0),
                nodeId(i + 1, j, 0)
            });
            out.chtInterfaceQuads.push_back({
                nodeId(i, j, nzFluid),
                nodeId(i + 1, j, nzFluid),
                nodeId(i + 1, j + 1, nzFluid),
                nodeId(i, j + 1, nzFluid)
            });
            out.solidOuterQuads.push_back({
                nodeId(i, j, nzTotal),
                nodeId(i + 1, j, nzTotal),
                nodeId(i + 1, j + 1, nzTotal),
                nodeId(i, j + 1, nzTotal)
            });
        }
    }
    for (int k = 0; k < nzTotal; ++k) {
        auto& sideVec = (k < nzFluid) ? out.fluidSideQuads : out.solidSideQuads;
        for (int i = 0; i < nx; ++i) {
            sideVec.push_back({nodeId(i, 0, k), nodeId(i + 1, 0, k), nodeId(i + 1, 0, k + 1), nodeId(i, 0, k + 1)});
            sideVec.push_back({nodeId(i, ny, k), nodeId(i, ny, k + 1), nodeId(i + 1, ny, k + 1), nodeId(i + 1, ny, k)});
        }
    }

    return out;
}
