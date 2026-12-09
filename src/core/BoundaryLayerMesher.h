#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

struct BoundaryLayerParams
{
    double firstLayerHeight = 0.05; // y+ ~ 1 target height
    double growthRatio = 1.2;
    int numLayers = 5;
    double gapSafetyFactor = 0.35;  // Clamp local BL stack height to avoid thin-gap collision
    double minFirstLayerHeight = 0.02;
    double maxFirstLayerHeight = 5.0;
};

struct BoundaryLayerResult
{
    std::vector<Eigen::Vector3d> points;
    std::vector<std::array<int, 6>> prisms;       // PENTA_6: {b0, b1, b2, t0, t1, t2}
    std::vector<std::array<int, 3>> baseTriangles; // Compacted wall triangles matching points
    std::vector<std::array<int, 3>> capTriangles;  // Top interface triangles after last layer
    std::vector<int> wallLocalToGlobal;            // Local base vertex index -> input surfacePoints index
    int collapsedOrClampedVertices = 0;
    int invertedPrisms = 0;
};

/**
 * @brief In-house Boundary-Layer (y+) calculator & normal prism extruder (#Step 6).
 */
class BoundaryLayerMesher
{
public:
    /// Flat-plate turbulent correlation (Re_L = rho*U*L/mu, Cf = 0.058*Re^-0.2).
    static double computeFirstLayerHeight(
        double density,
        double velocity,
        double dynamicViscosity,
        double referenceLength,
        double targetYPlus);

    /// Signed volume estimate of a PENTA_6 prism using 3-tet decomposition.
    static double computePrismVolume(
        const Eigen::Vector3d& b0, const Eigen::Vector3d& b1, const Eigen::Vector3d& b2,
        const Eigen::Vector3d& t0, const Eigen::Vector3d& t1, const Eigen::Vector3d& t2);

    /// Extrude inward prism layers from surface triangles, clamping at thin gaps/corners.
    static BoundaryLayerResult extrudePrismLayers(
        const std::vector<Eigen::Vector3d>& surfacePoints,
        const std::vector<std::array<int, 3>>& wallTriangles,
        const Eigen::Vector3d& interiorReferencePoint,
        const BoundaryLayerParams& params);
};
