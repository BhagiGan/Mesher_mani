#pragma once

#include "core/CgnsExporter.h"

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

struct ImportedMeshData
{
    std::string formatName;
    std::vector<Eigen::Vector3d> points;

    // 1D elements
    std::vector<std::array<int, 2>> bars;

    // 2D / Boundary surface elements
    std::vector<std::array<int, 3>> surfaceTriangles;
    std::vector<int> surfaceFaceIds;
    std::vector<std::array<int, 4>> surfaceQuads;
    std::vector<int> surfaceQuadFaceIds;

    // 3D elements
    std::vector<std::array<int, 4>> tets;
    std::vector<std::array<int, 6>> prisms;
    std::vector<std::array<int, 8>> hexes;

    std::vector<CgnsBoundaryPatch> patches;
    std::vector<std::string> groupLabels;
    std::vector<CgnsSolutionFieldData> solutionFields;
};

/**
 * @brief Imports external FE/CFD/surface meshes produced by other meshing tools
 * (CGNS, Gmsh, NASTRAN/OptiStruct, SU2, Abaqus, VTK/VTU, MMG/Medit, STL, OBJ).
 */
class MeshImporter
{
public:
    static bool importFile(
        const std::string& filePath,
        ImportedMeshData& outMesh,
        std::string* errorMessage = nullptr);

    /// Extracts exposed exterior TRI_3 / QUAD_4 faces when a 3D mesh has no boundary faces.
    static void extractExteriorBoundaryFaces(ImportedMeshData& mesh);
};
