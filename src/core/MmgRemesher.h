#pragma once

#include <Eigen/Dense>
#include <array>
#include <vector>

struct MmgMeshData
{
    std::vector<Eigen::Vector3d> points;
    std::vector<std::array<int, 4>> tets;
    std::vector<std::array<int, 3>> triangles;
    std::vector<int> triangleRefs;
};

struct MmgRemeshOptions
{
    double hmin = 0.8;
    double hmax = 15.0;
    double hgrad = 1.2;
    double hausd = 0.05;
    int verbosity = -1; // -1 = silent
};

/**
 * @brief C++ wrapper around libmmg3d (MMG3D_mmg3dlib) for metric-based
 * tetrahedral mesh optimization and adaptation (#Step 4B).
 */
class MmgRemesher
{
public:
    static bool remesh(
        const MmgMeshData& input,
        const std::vector<double>& targetVertexSizes,
        const MmgRemeshOptions& options,
        MmgMeshData& output);
};
