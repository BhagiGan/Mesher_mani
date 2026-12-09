#pragma once

#include "core/CgnsExporter.h"

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

struct ExportMeshData
{
    std::vector<Eigen::Vector3d> points;
    std::vector<std::array<int, 2>> bars;
    std::vector<std::array<int, 3>> shellTris;
    std::vector<int> shellTriFaceIds;
    std::vector<std::array<int, 4>> shellQuads;
    std::vector<int> shellQuadFaceIds;
    std::vector<std::array<int, 4>> tets;
    std::vector<std::array<int, 6>> prisms;
    std::vector<std::array<int, 8>> hexes;
    std::vector<CgnsBoundaryPatch> patches;
    std::vector<std::string> groupLabels;
    std::vector<CgnsSolutionFieldData> solutionFields;
};

/**
 * @brief Exports 1D, 2D, and 3D meshes to external CAE/CFD solver formats:
 * CGNS (.cgns), Gmsh (.msh), NASTRAN/OptiStruct (.fem/.bdf/.nas), SU2 (.su2),
 * Abaqus (.inp), VTK XML (.vtu), MMG/Medit (.mesh), STL (.stl), and OBJ (.obj).
 */
class MeshExporter
{
public:
    static bool exportFile(
        const std::string& filePath,
        const ExportMeshData& mesh,
        std::string* errorMessage = nullptr);
};
