#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

struct Mesh1DQualityReport
{
    int barCount = 0;
    int zeroLengthCount = 0;
    double minLength = 0.0;
    double maxLength = 0.0;
    double avgLength = 0.0;
    double lengthRatio = 1.0; // maxLength / minLength
};

struct Mesh2DQualityReport
{
    int triCount = 0;
    int quadCount = 0;
    int degenerateCount = 0;

    double minArea = 0.0;
    double maxAspectRatio = 1.0;
    double avgAspectRatio = 0.0;
    double maxSkewness = 0.0;
    double avgSkewness = 0.0;
    double maxWarpageDeg = 0.0; // Out-of-plane quad twist angle in degrees
};

/**
 * @brief Quality evaluation for 1D BAR_2 beams and 2D TRI_3/QUAD_4 shells (#1D & #2D).
 */
class Mesh1D2DQuality
{
public:
    static Mesh1DQualityReport evaluate1D(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 2>>& bars);

    static Mesh2DQualityReport evaluate2D(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<std::array<int, 4>>& quads);
};
