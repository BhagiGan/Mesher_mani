#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

/**
 * @brief Per-element and aggregate mesh quality metrics computed with Eigen (#Step 4).
 */
struct TetQualityReport
{
    int tetCount = 0;
    int invertedCount = 0;       // det(J) <= 0
    int interiorFaceCount = 0;

    double minScaledJacobian = 1.0; // Ideal: 1.0, valid: > 0.0
    double avgScaledJacobian = 0.0;

    double maxAspectRatio = 1.0;    // Ideal: 1.0 (lower is better)
    double avgAspectRatio = 0.0;

    double maxSkewness = 0.0;       // Ideal: 0.0, worst: 1.0
    double avgSkewness = 0.0;

    double minOrthogonality = 1.0;  // Ideal: 1.0, worst: 0.0
    double avgOrthogonality = 0.0;
};

struct TetElementMetrics
{
    double signedVolume = 0.0;
    double scaledJacobian = 0.0;
    double aspectRatio = 0.0;
    double skewness = 0.0;
};

class MeshQualityAnalyzer
{
public:
    /// Compute metrics for a single tetrahedron given its 4 corner coordinates.
    static TetElementMetrics evaluateTet(
        const Eigen::Vector3d& p0,
        const Eigen::Vector3d& p1,
        const Eigen::Vector3d& p2,
        const Eigen::Vector3d& p3);

    /// Evaluate all tetrahedra and interior shared faces in a 0-based mesh.
    static TetQualityReport evaluateMesh(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 4>>& tets);
};
