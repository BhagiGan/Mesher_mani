#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

struct TfiBlockSpec
{
    double lengthX = 120.0;
    double widthY = 40.0;
    double zMin = 0.0;
    double zMax = 40.0;
    double outletScaleYZ = 0.85; // Taper factor at x = lengthX to exercise curved/non-orthogonal TFI
    double wallClustering = 1.6; // > 0 clusters points toward walls via tanh
    int nx = 12;
    int ny = 8;
    int nz = 8;
};

struct HexMeshData
{
    std::vector<Eigen::Vector3d> points;
    std::vector<std::array<int, 8>> fluidHexes;
    std::vector<std::array<int, 8>> solidHexes;
    std::vector<std::array<int, 4>> inletQuads;
    std::vector<std::array<int, 4>> outletQuads;
    std::vector<std::array<int, 4>> chtInterfaceQuads;
    std::vector<std::array<int, 4>> fluidBottomQuads;
    std::vector<std::array<int, 4>> fluidSideQuads;
    std::vector<std::array<int, 4>> solidOuterQuads;
    std::vector<std::array<int, 4>> solidSideQuads;
    std::vector<std::array<int, 4>> solidEndQuads;
    int sharedInterfaceNodes = 0;
    int invertedHexes = 0;
};

/**
 * @brief Block-structured 3D Transfinite Interpolation (TFI) and conformal
 * fluid-solid Conjugate Heat Transfer (CHT) HEXA_8 mesher (#Step 6).
 */
class StructuredTfiMesher
{
public:
    static double computeHexVolume(const std::vector<Eigen::Vector3d>& pts, const std::array<int, 8>& hex);

    static HexMeshData generateConformalFluidSolidDuct(
        const TfiBlockSpec& fluidSpec,
        double solidThicknessZ,
        int solidNz);
};
