#include "MeshExporter.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace {

std::string toLowerAscii(std::string s)
{
    for (char& ch : s)
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

bool hasVolumeElements(const ExportMeshData& mesh)
{
    return !mesh.tets.empty() || !mesh.prisms.empty() || !mesh.hexes.empty();
}

std::string sanitizeGroupName(const std::string& raw, const std::string& fallback)
{
    std::string out;
    for (char ch : raw) {
        if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-')
            out.push_back(ch);
        else if (ch == ' ' || ch == ':')
            out.push_back('_');
    }
    return out.empty() ? fallback : out;
}

// ------------------------- 1. GMSH ASCII v2.2 (.msh) -------------------------

bool exportGmshV2(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open Gmsh output file: " + filePath;
        return false;
    }

    ofs << "$MeshFormat\n2.2 0 8\n$EndMeshFormat\n";

    // Build PhysicalNames table
    struct PhysEntry
    {
        int dim = 2;
        int tag = 1;
        std::string name;
    };
    std::vector<PhysEntry> physNames;
    if (!mesh.bars.empty())
        physNames.push_back({1, 1, "BeamEdges"});

    const int volTagBase = 100;
    if (!mesh.patches.empty()) {
        for (size_t i = 0; i < mesh.patches.size(); ++i)
            physNames.push_back({2, static_cast<int>(i + 10), sanitizeGroupName(mesh.patches[i].name, "Boundary_" + std::to_string(i + 1))});
    } else if (!mesh.shellTris.empty() || !mesh.shellQuads.empty()) {
        physNames.push_back({2, 10, "ShellSurface"});
    }
    if (hasVolumeElements(mesh))
        physNames.push_back({3, volTagBase, "VolumeDomain"});

    if (!physNames.empty()) {
        ofs << "$PhysicalNames\n" << physNames.size() << "\n";
        for (const auto& pn : physNames)
            ofs << pn.dim << " " << pn.tag << " \"" << pn.name << "\"\n";
        ofs << "$EndPhysicalNames\n";
    }

    ofs << "$Nodes\n" << mesh.points.size() << "\n";
    ofs << std::setprecision(15);
    for (size_t i = 0; i < mesh.points.size(); ++i) {
        const auto& p = mesh.points[i];
        ofs << (i + 1) << " " << p.x() << " " << p.y() << " " << p.z() << "\n";
    }
    ofs << "$EndNodes\n";

    size_t patchElems = 0;
    for (const auto& p : mesh.patches)
        patchElems += p.triangles.size() + p.quads.size();

    const bool writeRawShells = mesh.patches.empty();
    const size_t rawShellCount = writeRawShells ? (mesh.shellTris.size() + mesh.shellQuads.size()) : 0;
    const size_t totalElems = mesh.bars.size() + patchElems + rawShellCount +
                              mesh.tets.size() + mesh.prisms.size() + mesh.hexes.size();

    ofs << "$Elements\n" << totalElems << "\n";
    size_t eid = 1;

    for (const auto& b : mesh.bars)
        ofs << eid++ << " 1 2 1 1 " << (b[0] + 1) << " " << (b[1] + 1) << "\n";

    if (!mesh.patches.empty()) {
        for (size_t pi = 0; pi < mesh.patches.size(); ++pi) {
            const int pTag = static_cast<int>(pi + 10);
            for (const auto& t : mesh.patches[pi].triangles)
                ofs << eid++ << " 2 2 " << pTag << " " << (pi + 1) << " " << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << "\n";
            for (const auto& q : mesh.patches[pi].quads)
                ofs << eid++ << " 3 2 " << pTag << " " << (pi + 1) << " " << (q[0] + 1) << " " << (q[1] + 1) << " " << (q[2] + 1) << " " << (q[3] + 1) << "\n";
        }
    } else {
        for (size_t i = 0; i < mesh.shellTris.size(); ++i) {
            const int eTag = (i < mesh.shellTriFaceIds.size()) ? mesh.shellTriFaceIds[i] : 1;
            const auto& t = mesh.shellTris[i];
            ofs << eid++ << " 2 2 10 " << eTag << " " << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << "\n";
        }
        for (size_t i = 0; i < mesh.shellQuads.size(); ++i) {
            const int eTag = (i < mesh.shellQuadFaceIds.size()) ? mesh.shellQuadFaceIds[i] : 1;
            const auto& q = mesh.shellQuads[i];
            ofs << eid++ << " 3 2 10 " << eTag << " " << (q[0] + 1) << " " << (q[1] + 1) << " " << (q[2] + 1) << " " << (q[3] + 1) << "\n";
        }
    }

    for (const auto& t : mesh.tets)
        ofs << eid++ << " 4 2 " << volTagBase << " 1 " << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << " " << (t[3] + 1) << "\n";
    for (const auto& p : mesh.prisms)
        ofs << eid++ << " 6 2 " << volTagBase << " 1 " << (p[0] + 1) << " " << (p[1] + 1) << " " << (p[2] + 1)
            << " " << (p[3] + 1) << " " << (p[4] + 1) << " " << (p[5] + 1) << "\n";
    for (const auto& h : mesh.hexes)
        ofs << eid++ << " 5 2 " << volTagBase << " 1 " << (h[0] + 1) << " " << (h[1] + 1) << " " << (h[2] + 1) << " " << (h[3] + 1)
            << " " << (h[4] + 1) << " " << (h[5] + 1) << " " << (h[6] + 1) << " " << (h[7] + 1) << "\n";

    ofs << "$EndElements\n";
    return ofs.good();
}

// ------------------------- 2. NASTRAN / OPTISTRUCT (.bdf / .fem / .nas) -------------------------

bool exportNastranBulk(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open NASTRAN/OptiStruct file: " + filePath;
        return false;
    }

    ofs << "$ Exported by Mesher_mani\nSOL 101\nCEND\nBEGIN BULK\n";
    ofs << std::setprecision(12);

    for (size_t i = 0; i < mesh.points.size(); ++i) {
        const auto& p = mesh.points[i];
        ofs << "GRID," << (i + 1) << ",," << p.x() << "," << p.y() << "," << p.z() << "\n";
    }

    size_t eid = 1;
    const int beamPid = 1;
    const int shellPid = 2;
    const int solidPid = 3;

    if (!mesh.bars.empty()) {
        ofs << "PBAR," << beamPid << ",1,1.0,1.0,1.0,1.0\n";
        for (const auto& b : mesh.bars)
            ofs << "CBAR," << eid++ << "," << beamPid << "," << (b[0] + 1) << "," << (b[1] + 1) << ",0.0,0.0,1.0\n";
    }

    const bool writeSurface = !mesh.shellTris.empty() || !mesh.shellQuads.empty();
    if (writeSurface) {
        ofs << "PSHELL," << shellPid << ",1,1.0\n";
        for (size_t i = 0; i < mesh.shellTris.size(); ++i) {
            const auto& t = mesh.shellTris[i];
            ofs << "CTRIA3," << eid++ << "," << shellPid << "," << (t[0] + 1) << "," << (t[1] + 1) << "," << (t[2] + 1) << "\n";
        }
        for (size_t i = 0; i < mesh.shellQuads.size(); ++i) {
            const auto& q = mesh.shellQuads[i];
            ofs << "CQUAD4," << eid++ << "," << shellPid << "," << (q[0] + 1) << "," << (q[1] + 1) << "," << (q[2] + 1) << "," << (q[3] + 1) << "\n";
        }
    }

    if (hasVolumeElements(mesh)) {
        ofs << "PSOLID," << solidPid << ",1\n";
        for (const auto& t : mesh.tets)
            ofs << "CTETRA," << eid++ << "," << solidPid << "," << (t[0] + 1) << "," << (t[1] + 1) << "," << (t[2] + 1) << "," << (t[3] + 1) << "\n";
        for (const auto& p : mesh.prisms)
            ofs << "CPENTA," << eid++ << "," << solidPid << "," << (p[0] + 1) << "," << (p[1] + 1) << "," << (p[2] + 1)
                << "," << (p[3] + 1) << "," << (p[4] + 1) << "," << (p[5] + 1) << "\n";
        for (const auto& h : mesh.hexes)
            ofs << "CHEXA," << eid++ << "," << solidPid << "," << (h[0] + 1) << "," << (h[1] + 1) << "," << (h[2] + 1) << "," << (h[3] + 1)
                << "," << (h[4] + 1) << "," << (h[5] + 1) << ",+H" << (eid - 1) << "\n+H" << (eid - 1)
                << "," << (h[6] + 1) << "," << (h[7] + 1) << "\n";
    }

    ofs << "MAT1,1,2.1E5,,0.3,7.85E-9\n";
    ofs << "ENDDATA\n";
    return ofs.good();
}

// ------------------------- 3. SU2 (.su2) -------------------------

bool exportSu2File(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open SU2 output file: " + filePath;
        return false;
    }

    const bool hasVol = hasVolumeElements(mesh);
    const bool hasShell = !mesh.shellTris.empty() || !mesh.shellQuads.empty();

    ofs << "NDIME= 3\n";

    size_t elemCount = 0;
    if (hasVol) {
        elemCount = mesh.tets.size() + mesh.prisms.size() + mesh.hexes.size();
    } else if (hasShell) {
        elemCount = mesh.shellTris.size() + mesh.shellQuads.size();
    } else {
        elemCount = mesh.bars.size();
    }

    ofs << "NELEM= " << elemCount << "\n";
    size_t eid = 0;
    if (hasVol) {
        for (const auto& t : mesh.tets)
            ofs << "10 " << t[0] << " " << t[1] << " " << t[2] << " " << t[3] << " " << eid++ << "\n";
        for (const auto& p : mesh.prisms)
            ofs << "13 " << p[0] << " " << p[1] << " " << p[2] << " " << p[3] << " " << p[4] << " " << p[5] << " " << eid++ << "\n";
        for (const auto& h : mesh.hexes)
            ofs << "12 " << h[0] << " " << h[1] << " " << h[2] << " " << h[3] << " " << h[4] << " " << h[5] << " " << h[6] << " " << h[7] << " " << eid++ << "\n";
    } else if (hasShell) {
        for (const auto& t : mesh.shellTris)
            ofs << "5 " << t[0] << " " << t[1] << " " << t[2] << " " << eid++ << "\n";
        for (const auto& q : mesh.shellQuads)
            ofs << "9 " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << " " << eid++ << "\n";
    } else {
        for (const auto& b : mesh.bars)
            ofs << "3 " << b[0] << " " << b[1] << " " << eid++ << "\n";
    }

    ofs << "NPOIN= " << mesh.points.size() << "\n";
    ofs << std::setprecision(15);
    for (size_t i = 0; i < mesh.points.size(); ++i) {
        const auto& p = mesh.points[i];
        ofs << p.x() << " " << p.y() << " " << p.z() << " " << i << "\n";
    }

    std::vector<CgnsBoundaryPatch> markers = mesh.patches;
    if (markers.empty() && hasVol && hasShell) {
        markers.push_back({"ExteriorWall", CgnsBcKind::Wall, mesh.shellTris, mesh.shellQuads});
    }

    ofs << "NMARK= " << markers.size() << "\n";
    for (size_t mi = 0; mi < markers.size(); ++mi) {
        const auto& mk = markers[mi];
        ofs << "MARKER_TAG= " << sanitizeGroupName(mk.name, "Marker_" + std::to_string(mi + 1)) << "\n";
        ofs << "MARKER_ELEMS= " << (mk.triangles.size() + mk.quads.size()) << "\n";
        for (const auto& t : mk.triangles)
            ofs << "5 " << t[0] << " " << t[1] << " " << t[2] << "\n";
        for (const auto& q : mk.quads)
            ofs << "9 " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << "\n";
    }

    return ofs.good();
}

// ------------------------- 4. ABAQUS (.inp) -------------------------

bool exportAbaqusFile(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open Abaqus output file: " + filePath;
        return false;
    }

    ofs << "*HEADING\nExported by Mesher_mani\n*NODE, NSET=ALLNODES\n";
    ofs << std::setprecision(15);
    for (size_t i = 0; i < mesh.points.size(); ++i) {
        const auto& p = mesh.points[i];
        ofs << (i + 1) << ", " << p.x() << ", " << p.y() << ", " << p.z() << "\n";
    }

    size_t eid = 1;
    if (!mesh.bars.empty()) {
        ofs << "*ELEMENT, TYPE=B31, ELSET=BEAM_1D\n";
        for (const auto& b : mesh.bars)
            ofs << eid++ << ", " << (b[0] + 1) << ", " << (b[1] + 1) << "\n";
    }

    const bool hasVol = hasVolumeElements(mesh);
    if (!hasVol && !mesh.shellTris.empty()) {
        ofs << "*ELEMENT, TYPE=S3, ELSET=SHELL_TRI\n";
        for (const auto& t : mesh.shellTris)
            ofs << eid++ << ", " << (t[0] + 1) << ", " << (t[1] + 1) << ", " << (t[2] + 1) << "\n";
    }
    if (!hasVol && !mesh.shellQuads.empty()) {
        ofs << "*ELEMENT, TYPE=S4, ELSET=SHELL_QUAD\n";
        for (const auto& q : mesh.shellQuads)
            ofs << eid++ << ", " << (q[0] + 1) << ", " << (q[1] + 1) << ", " << (q[2] + 1) << ", " << (q[3] + 1) << "\n";
    }

    if (!mesh.tets.empty()) {
        ofs << "*ELEMENT, TYPE=C3D4, ELSET=SOLID_TET\n";
        for (const auto& t : mesh.tets)
            ofs << eid++ << ", " << (t[0] + 1) << ", " << (t[1] + 1) << ", " << (t[2] + 1) << ", " << (t[3] + 1) << "\n";
    }
    if (!mesh.prisms.empty()) {
        ofs << "*ELEMENT, TYPE=C3D6, ELSET=SOLID_PRISM\n";
        for (const auto& p : mesh.prisms)
            ofs << eid++ << ", " << (p[0] + 1) << ", " << (p[1] + 1) << ", " << (p[2] + 1)
                << ", " << (p[3] + 1) << ", " << (p[4] + 1) << ", " << (p[5] + 1) << "\n";
    }
    if (!mesh.hexes.empty()) {
        ofs << "*ELEMENT, TYPE=C3D8, ELSET=SOLID_HEX\n";
        for (const auto& h : mesh.hexes)
            ofs << eid++ << ", " << (h[0] + 1) << ", " << (h[1] + 1) << ", " << (h[2] + 1) << ", " << (h[3] + 1)
                << ", " << (h[4] + 1) << ", " << (h[5] + 1) << ", " << (h[6] + 1) << ", " << (h[7] + 1) << "\n";
    }

    if (hasVol && !mesh.patches.empty()) {
        for (size_t pi = 0; pi < mesh.patches.size(); ++pi) {
            const auto& patch = mesh.patches[pi];
            const std::string pName = sanitizeGroupName(patch.name, "BC_" + std::to_string(pi + 1));
            if (!patch.triangles.empty()) {
                ofs << "*ELEMENT, TYPE=S3, ELSET=" << pName << "_SKIN\n";
                for (const auto& t : patch.triangles)
                    ofs << eid++ << ", " << (t[0] + 1) << ", " << (t[1] + 1) << ", " << (t[2] + 1) << "\n";
            }
            if (!patch.quads.empty()) {
                ofs << "*ELEMENT, TYPE=S4, ELSET=" << pName << "_QUADSKIN\n";
                for (const auto& q : patch.quads)
                    ofs << eid++ << ", " << (q[0] + 1) << ", " << (q[1] + 1) << ", " << (q[2] + 1) << ", " << (q[3] + 1) << "\n";
            }
        }
    }

    return ofs.good();
}

// ------------------------- 5. VTK XML (.vtu) -------------------------

bool exportVtuFile(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open VTU output file: " + filePath;
        return false;
    }

    const bool hasVol = hasVolumeElements(mesh);
    const size_t nShell = hasVol ? 0 : (mesh.shellTris.size() + mesh.shellQuads.size());
    const size_t nCells = mesh.bars.size() + nShell + mesh.tets.size() + mesh.prisms.size() + mesh.hexes.size();

    ofs << "<?xml version=\"1.0\"?>\n"
        << "<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
        << "<UnstructuredGrid>\n"
        << "<Piece NumberOfPoints=\"" << mesh.points.size() << "\" NumberOfCells=\"" << nCells << "\">\n"
        << "<Points>\n<DataArray type=\"Float64\" NumberOfComponents=\"3\" format=\"ascii\">\n";
    ofs << std::setprecision(15);
    for (const auto& p : mesh.points)
        ofs << p.x() << " " << p.y() << " " << p.z() << "\n";
    ofs << "</DataArray>\n</Points>\n<Cells>\n";

    std::ostringstream connOss, offOss, typeOss;
    size_t offset = 0;
    auto emitCell = [&](int vtkType, std::initializer_list<int> verts) {
        for (int v : verts)
            connOss << v << " ";
        connOss << "\n";
        offset += verts.size();
        offOss << offset << " ";
        typeOss << vtkType << " ";
    };

    for (const auto& b : mesh.bars)
        emitCell(3, {b[0], b[1]});
    if (!hasVol) {
        for (const auto& t : mesh.shellTris)
            emitCell(5, {t[0], t[1], t[2]});
        for (const auto& q : mesh.shellQuads)
            emitCell(9, {q[0], q[1], q[2], q[3]});
    }
    for (const auto& t : mesh.tets)
        emitCell(10, {t[0], t[1], t[2], t[3]});
    for (const auto& p : mesh.prisms)
        emitCell(13, {p[0], p[1], p[2], p[3], p[4], p[5]});
    for (const auto& h : mesh.hexes)
        emitCell(12, {h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7]});

    ofs << "<DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">\n" << connOss.str() << "</DataArray>\n"
        << "<DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">\n" << offOss.str() << "\n</DataArray>\n"
        << "<DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n" << typeOss.str() << "\n</DataArray>\n"
        << "</Cells>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    return ofs.good();
}

// ------------------------- 6. MEDIT / MMG (.mesh) -------------------------

bool exportMeditFile(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open Medit .mesh output file: " + filePath;
        return false;
    }

    ofs << "MeshVersionFormatted 2\nDimension 3\nVertices\n" << mesh.points.size() << "\n";
    ofs << std::setprecision(15);
    for (const auto& p : mesh.points)
        ofs << p.x() << " " << p.y() << " " << p.z() << " 1\n";

    if (!mesh.bars.empty()) {
        ofs << "Edges\n" << mesh.bars.size() << "\n";
        for (const auto& b : mesh.bars)
            ofs << (b[0] + 1) << " " << (b[1] + 1) << " 1\n";
    }
    if (!mesh.shellTris.empty()) {
        ofs << "Triangles\n" << mesh.shellTris.size() << "\n";
        for (size_t i = 0; i < mesh.shellTris.size(); ++i) {
            const int tag = (i < mesh.shellTriFaceIds.size()) ? mesh.shellTriFaceIds[i] : 1;
            const auto& t = mesh.shellTris[i];
            ofs << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << " " << tag << "\n";
        }
    }
    if (!mesh.shellQuads.empty()) {
        ofs << "Quadrilaterals\n" << mesh.shellQuads.size() << "\n";
        for (size_t i = 0; i < mesh.shellQuads.size(); ++i) {
            const int tag = (i < mesh.shellQuadFaceIds.size()) ? mesh.shellQuadFaceIds[i] : 1;
            const auto& q = mesh.shellQuads[i];
            ofs << (q[0] + 1) << " " << (q[1] + 1) << " " << (q[2] + 1) << " " << (q[3] + 1) << " " << tag << "\n";
        }
    }
    if (!mesh.tets.empty()) {
        ofs << "Tetrahedra\n" << mesh.tets.size() << "\n";
        for (const auto& t : mesh.tets)
            ofs << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << " " << (t[3] + 1) << " 1\n";
    }
    if (!mesh.prisms.empty()) {
        ofs << "Prisms\n" << mesh.prisms.size() << "\n";
        for (const auto& p : mesh.prisms)
            ofs << (p[0] + 1) << " " << (p[1] + 1) << " " << (p[2] + 1)
                << " " << (p[3] + 1) << " " << (p[4] + 1) << " " << (p[5] + 1) << " 1\n";
    }
    if (!mesh.hexes.empty()) {
        ofs << "Hexahedra\n" << mesh.hexes.size() << "\n";
        for (const auto& h : mesh.hexes)
            ofs << (h[0] + 1) << " " << (h[1] + 1) << " " << (h[2] + 1) << " " << (h[3] + 1)
                << " " << (h[4] + 1) << " " << (h[5] + 1) << " " << (h[6] + 1) << " " << (h[7] + 1) << " 1\n";
    }
    ofs << "End\n";
    return ofs.good();
}

// ------------------------- 7. STL & OBJ SURFACE -------------------------

bool exportStlAscii(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    if (mesh.shellTris.empty() && mesh.shellQuads.empty()) {
        if (errMsg)
            *errMsg = "No surface triangles or quads available to export as STL.";
        return false;
    }

    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open STL output file: " + filePath;
        return false;
    }

    ofs << "solid Mesher_mani\n" << std::setprecision(9);
    auto writeTri = [&](int i0, int i1, int i2) {
        const Eigen::Vector3d& p0 = mesh.points[static_cast<size_t>(i0)];
        const Eigen::Vector3d& p1 = mesh.points[static_cast<size_t>(i1)];
        const Eigen::Vector3d& p2 = mesh.points[static_cast<size_t>(i2)];
        Eigen::Vector3d n = (p1 - p0).cross(p2 - p0);
        const double len = n.norm();
        if (len > 1e-15)
            n /= len;
        else
            n = Eigen::Vector3d(0.0, 0.0, 1.0);
        ofs << "  facet normal " << n.x() << " " << n.y() << " " << n.z() << "\n"
            << "    outer loop\n"
            << "      vertex " << p0.x() << " " << p0.y() << " " << p0.z() << "\n"
            << "      vertex " << p1.x() << " " << p1.y() << " " << p1.z() << "\n"
            << "      vertex " << p2.x() << " " << p2.y() << " " << p2.z() << "\n"
            << "    endloop\n"
            << "  endfacet\n";
    };

    for (const auto& t : mesh.shellTris)
        writeTri(t[0], t[1], t[2]);
    for (const auto& q : mesh.shellQuads) {
        writeTri(q[0], q[1], q[2]);
        writeTri(q[0], q[2], q[3]);
    }
    ofs << "endsolid Mesher_mani\n";
    return ofs.good();
}

bool exportObjFile(const std::string& filePath, const ExportMeshData& mesh, std::string* errMsg)
{
    std::ofstream ofs(filePath);
    if (!ofs) {
        if (errMsg)
            *errMsg = "Failed to open OBJ output file: " + filePath;
        return false;
    }

    ofs << "# Exported by Mesher_mani\n" << std::setprecision(15);
    for (const auto& p : mesh.points)
        ofs << "v " << p.x() << " " << p.y() << " " << p.z() << "\n";
    for (const auto& b : mesh.bars)
        ofs << "l " << (b[0] + 1) << " " << (b[1] + 1) << "\n";
    for (const auto& t : mesh.shellTris)
        ofs << "f " << (t[0] + 1) << " " << (t[1] + 1) << " " << (t[2] + 1) << "\n";
    for (const auto& q : mesh.shellQuads)
        ofs << "f " << (q[0] + 1) << " " << (q[1] + 1) << " " << (q[2] + 1) << " " << (q[3] + 1) << "\n";
    return ofs.good();
}

} // namespace

bool MeshExporter::exportFile(
    const std::string& filePath,
    const ExportMeshData& mesh,
    std::string* errorMessage)
{
    if (mesh.points.empty()) {
        if (errorMessage)
            *errorMessage = "Cannot export empty mesh (0 nodes).";
        return false;
    }

    const std::string ext = toLowerAscii(std::filesystem::path(filePath).extension().string());
    if (ext == ".cgns") {
        CgnsMixedVolumeData vol;
        vol.bars = mesh.bars;
        vol.tets = mesh.tets;
        vol.prisms = mesh.prisms;
        vol.hexes = mesh.hexes;
        const bool hasVol = hasVolumeElements(mesh);
        if (!hasVol) {
            vol.shellTris = mesh.shellTris;
            vol.shellQuads = mesh.shellQuads;
        }
        const std::vector<CgnsBoundaryPatch> emptyPatches;
        return CgnsExporter::exportMixedMeshWithSolutions(
            filePath, "MesherMani_Base", "DomainZone", mesh.points, vol,
            hasVol ? mesh.patches : emptyPatches, mesh.solutionFields, errorMessage);
    }
    if (ext == ".msh")
        return exportGmshV2(filePath, mesh, errorMessage);
    if (ext == ".bdf" || ext == ".fem" || ext == ".nas")
        return exportNastranBulk(filePath, mesh, errorMessage);
    if (ext == ".su2")
        return exportSu2File(filePath, mesh, errorMessage);
    if (ext == ".inp")
        return exportAbaqusFile(filePath, mesh, errorMessage);
    if (ext == ".vtu")
        return exportVtuFile(filePath, mesh, errorMessage);
    if (ext == ".mesh")
        return exportMeditFile(filePath, mesh, errorMessage);
    if (ext == ".stl")
        return exportStlAscii(filePath, mesh, errorMessage);
    if (ext == ".obj")
        return exportObjFile(filePath, mesh, errorMessage);

    if (errorMessage) {
        *errorMessage = "Unsupported export extension '" + ext +
                        "'. Supported: .cgns, .msh, .fem/.bdf/.nas, .su2, .inp, .vtu, .mesh, .stl, .obj.";
    }
    return false;
}
