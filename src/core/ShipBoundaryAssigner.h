#pragma once

#include "core/CgnsExporter.h"

#include <Eigen/Dense>
#include <array>
#include <string>
#include <vector>

struct ShipBoundaryGroup
{
    std::string name;
    CgnsBcKind kind = CgnsBcKind::Wall;
    std::vector<int> triIndices;  // 0-based indices into surfaceTriangles
    std::vector<int> quadIndices; // 0-based indices into surfaceQuads
};

/**
 * @brief Classifies and validates Ship CFD / FEA boundary-condition groups
 * across both TRI_3 and QUAD_4 boundary surfaces in pure C++20/Eigen.
 */
class ShipBoundaryAssigner
{
public:
    static std::string bcKindDisplayName(CgnsBcKind kind);

    static std::vector<ShipBoundaryGroup> assignSingleShipWall(
        size_t triCount,
        size_t quadCount);

    static std::vector<ShipBoundaryGroup> assignByFaceTags(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<int>& triFaceIds,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<int>& quadFaceIds);

    static std::vector<ShipBoundaryGroup> assignShipCfdBoundaries(
        const std::vector<Eigen::Vector3d>& points,
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<int>& triFaceIds,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<int>& quadFaceIds);

    static std::vector<ShipBoundaryGroup> fromCgnsPatches(
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<CgnsBoundaryPatch>& patches);

    static bool validateGroups(
        size_t triCount,
        size_t quadCount,
        const std::vector<ShipBoundaryGroup>& groups,
        std::string* errorMessage = nullptr);

    static std::vector<CgnsBoundaryPatch> toCgnsPatches(
        const std::vector<std::array<int, 3>>& tris,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<ShipBoundaryGroup>& groups,
        std::vector<int>* outTriFaceIds = nullptr,
        std::vector<int>* outQuadFaceIds = nullptr);

    static std::vector<CgnsSolutionFieldData> buildSampleFlowSolutions(
        const std::vector<Eigen::Vector3d>& points,
        size_t primaryElemCount,
        double inflowVelocityX = 5.0);
};
