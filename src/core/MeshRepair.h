#pragma once

#include "core/CgnsExporter.h"
#include "core/Mesh1D2D.h"
#include "core/MeshQuality.h"

#include <Eigen/Dense>
#include <array>
#include <vector>

struct SurfaceTopologyReport
{
    int uniqueEdgeCount = 0;
    int manifoldEdgeCount = 0;
    int freeEdgeCount = 0;
    int nonManifoldEdgeCount = 0;
    int connectedComponents = 0;
    bool watertight = false;

    std::vector<std::array<int, 2>> freeEdges;
    std::vector<std::array<int, 2>> nonManifoldEdges;
};

struct MeshBoundsInfo
{
    Eigen::Vector3d minCorner = Eigen::Vector3d::Zero();
    Eigen::Vector3d maxCorner = Eigen::Vector3d::Zero();
    Eigen::Vector3d span = Eigen::Vector3d::Zero();
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
};

/**
 * @brief Mesh repair, diagnostics, smoothing, and per-vertex quality scalar utilities
 * tailored for complex multi-surface hull and engineering meshes.
 */
class MeshRepair
{
public:
    static SurfaceTopologyReport analyzeSurfaceTopology(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<std::array<int, 4>>& quads);

    /// Merges coincident nodes within tolerance and compacts element connectivity.
    /// Returns the number of merged duplicate vertices.
    static int mergeDuplicateNodes(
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
        double tolerance);

    /// Applies boundary- and feature-seam-preserving Laplacian smoothing to 2D surfaces.
    /// Returns the number of interior vertices smoothed.
    static int smoothSurfaceMesh(
        std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<int>& triFaceIds,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<int>& quadFaceIds,
        int iterations = 8,
        double relaxation = 0.45);

    /// Computes normalized per-vertex badness scalars in [0.0 (good), 1.0 (poor)]
    /// for 3D openGL mesh quality heatmap visualization.
    static std::vector<double> computeVertexQualityBadness(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<std::array<int, 4>>& tets);

    static MeshBoundsInfo computeBounds(const std::vector<Eigen::Vector3d>& points);
};
