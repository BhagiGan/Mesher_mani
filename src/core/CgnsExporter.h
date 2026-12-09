#pragma once

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

enum class CgnsBcKind
{
    Inflow,
    Outflow,
    Wall,
    Symmetry,
    Interface,
    Farfield
};

enum class CgnsSolutionLocation
{
    Vertex,
    CellCenter
};

struct CgnsSolutionFieldData
{
    std::string name;
    CgnsSolutionLocation location = CgnsSolutionLocation::Vertex;
    int componentCount = 1; // 1 = scalar, 3 = vector (component-major: [X..., Y..., Z...])
    std::vector<double> values;
};

struct CgnsBoundaryPatch
{
    std::string name;
    CgnsBcKind kind = CgnsBcKind::Wall;
    std::vector<std::array<int, 3>> triangles; // 0-based vertex indices (TRI_3)
    std::vector<std::array<int, 4>> quads;     // 0-based vertex indices (QUAD_4)
};

struct CgnsMixedVolumeData
{
    std::vector<std::array<int, 2>> bars;       // 1D BAR_2
    std::vector<std::array<int, 3>> shellTris;  // 2D shell TRI_3
    std::vector<std::array<int, 4>> shellQuads; // 2D shell QUAD_4
    std::vector<std::array<int, 4>> tets;       // 3D TETRA_4
    std::vector<std::array<int, 6>> prisms;     // 3D PENTA_6
    std::vector<std::array<int, 8>> hexes;      // 3D HEXA_8
};

/**
 * @brief Exports 1D (BAR_2), 2D (TRI_3/QUAD_4), and 3D (TETRA_4/PENTA_6/HEXA_8) meshes to CGNS.
 */
class CgnsExporter
{
public:
    static bool exportUnstructuredMesh(
        const std::string& filePath,
        const std::string& baseName,
        const std::string& zoneName,
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 4>>& tets,
        const std::vector<CgnsBoundaryPatch>& patches,
        std::string* errorMessage = nullptr);

    static bool exportMixedMesh(
        const std::string& filePath,
        const std::string& baseName,
        const std::string& zoneName,
        const std::vector<Eigen::Vector3d>& points,
        const CgnsMixedVolumeData& volume,
        const std::vector<CgnsBoundaryPatch>& patches,
        std::string* errorMessage = nullptr);

    static bool exportMixedMeshWithSolutions(
        const std::string& filePath,
        const std::string& baseName,
        const std::string& zoneName,
        const std::vector<Eigen::Vector3d>& points,
        const CgnsMixedVolumeData& volume,
        const std::vector<CgnsBoundaryPatch>& patches,
        const std::vector<CgnsSolutionFieldData>& solutions,
        std::string* errorMessage = nullptr);
};
