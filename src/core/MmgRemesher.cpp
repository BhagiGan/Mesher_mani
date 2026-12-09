#include "MmgRemesher.h"

#include <mmg/mmg3d/libmmg3d.h>
#include <iostream>

bool MmgRemesher::remesh(
    const MmgMeshData& input,
    const std::vector<double>& targetVertexSizes,
    const MmgRemeshOptions& options,
    MmgMeshData& output)
{
    if (input.points.empty() || input.tets.empty())
        return false;

    MMG5_pMesh mmgMesh = nullptr;
    MMG5_pSol mmgMet = nullptr;

    MMG3D_Init_mesh(
        MMG5_ARG_start,
        MMG5_ARG_ppMesh, &mmgMesh,
        MMG5_ARG_ppMet, &mmgMet,
        MMG5_ARG_end);

    MMG3D_Set_iparameter(mmgMesh, mmgMet, MMG3D_IPARAM_verbose, options.verbosity);
    MMG3D_Set_dparameter(mmgMesh, mmgMet, MMG3D_DPARAM_hmin, options.hmin);
    MMG3D_Set_dparameter(mmgMesh, mmgMet, MMG3D_DPARAM_hmax, options.hmax);
    MMG3D_Set_dparameter(mmgMesh, mmgMet, MMG3D_DPARAM_hgrad, options.hgrad);
    MMG3D_Set_dparameter(mmgMesh, mmgMet, MMG3D_DPARAM_hausd, options.hausd);

    const MMG5_int np = static_cast<MMG5_int>(input.points.size());
    const MMG5_int ne = static_cast<MMG5_int>(input.tets.size());
    const MMG5_int nt = static_cast<MMG5_int>(input.triangles.size());

    if (MMG3D_Set_meshSize(mmgMesh, np, ne, 0, nt, 0, 0) != 1) {
        MMG3D_Free_all(MMG5_ARG_start, MMG5_ARG_ppMesh, &mmgMesh, MMG5_ARG_ppMet, &mmgMet, MMG5_ARG_end);
        return false;
    }

    for (MMG5_int i = 0; i < np; ++i) {
        const auto& p = input.points[i];
        MMG3D_Set_vertex(mmgMesh, p.x(), p.y(), p.z(), 0, i + 1);
    }

    for (MMG5_int e = 0; e < ne; ++e) {
        const auto& t = input.tets[e];
        MMG3D_Set_tetrahedron(mmgMesh, t[0] + 1, t[1] + 1, t[2] + 1, t[3] + 1, 1, e + 1);
    }

    for (MMG5_int f = 0; f < nt; ++f) {
        const auto& tri = input.triangles[f];
        const MMG5_int ref = (f < static_cast<MMG5_int>(input.triangleRefs.size()))
            ? input.triangleRefs[f]
            : 1;
        MMG3D_Set_triangle(mmgMesh, tri[0] + 1, tri[1] + 1, tri[2] + 1, ref, f + 1);
    }

    if (!targetVertexSizes.empty() && targetVertexSizes.size() == input.points.size()) {
        if (MMG3D_Set_solSize(mmgMesh, mmgMet, MMG5_Vertex, np, MMG5_Scalar) != 1) {
            MMG3D_Free_all(MMG5_ARG_start, MMG5_ARG_ppMesh, &mmgMesh, MMG5_ARG_ppMet, &mmgMet, MMG5_ARG_end);
            return false;
        }
        for (MMG5_int i = 0; i < np; ++i)
            MMG3D_Set_scalarSol(mmgMet, targetVertexSizes[i], i + 1);
    }

    const int ier = MMG3D_mmg3dlib(mmgMesh, mmgMet);
    if (ier != MMG5_SUCCESS) {
        std::cerr << "MMG3D_mmg3dlib failed with code: " << ier << '\n';
        MMG3D_Free_all(MMG5_ARG_start, MMG5_ARG_ppMesh, &mmgMesh, MMG5_ARG_ppMet, &mmgMet, MMG5_ARG_end);
        return false;
    }

    MMG5_int outNp = 0, outNe = 0, outNprism = 0, outNt = 0, outNquad = 0, outNa = 0;
    MMG3D_Get_meshSize(mmgMesh, &outNp, &outNe, &outNprism, &outNt, &outNquad, &outNa);

    output.points.resize(static_cast<size_t>(outNp));
    for (MMG5_int i = 0; i < outNp; ++i) {
        double x = 0.0, y = 0.0, z = 0.0;
        MMG5_int ref = 0;
        int isCorner = 0, isRequired = 0;
        MMG3D_Get_vertex(mmgMesh, &x, &y, &z, &ref, &isCorner, &isRequired);
        output.points[static_cast<size_t>(i)] = Eigen::Vector3d(x, y, z);
    }

    output.tets.resize(static_cast<size_t>(outNe));
    for (MMG5_int e = 0; e < outNe; ++e) {
        MMG5_int v0 = 0, v1 = 0, v2 = 0, v3 = 0, ref = 0;
        int isRequired = 0;
        MMG3D_Get_tetrahedron(mmgMesh, &v0, &v1, &v2, &v3, &ref, &isRequired);
        output.tets[static_cast<size_t>(e)] = {
            static_cast<int>(v0 - 1),
            static_cast<int>(v1 - 1),
            static_cast<int>(v2 - 1),
            static_cast<int>(v3 - 1)
        };
    }

    output.triangles.resize(static_cast<size_t>(outNt));
    output.triangleRefs.resize(static_cast<size_t>(outNt));
    for (MMG5_int f = 0; f < outNt; ++f) {
        MMG5_int v0 = 0, v1 = 0, v2 = 0, ref = 0;
        int isRequired = 0;
        MMG3D_Get_triangle(mmgMesh, &v0, &v1, &v2, &ref, &isRequired);
        output.triangles[static_cast<size_t>(f)] = {
            static_cast<int>(v0 - 1),
            static_cast<int>(v1 - 1),
            static_cast<int>(v2 - 1)
        };
        output.triangleRefs[static_cast<size_t>(f)] = static_cast<int>(ref);
    }

    MMG3D_Free_all(MMG5_ARG_start, MMG5_ARG_ppMesh, &mmgMesh, MMG5_ARG_ppMet, &mmgMet, MMG5_ARG_end);
    return true;
}
