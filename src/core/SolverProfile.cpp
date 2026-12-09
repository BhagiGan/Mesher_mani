#include "SolverProfile.h"

namespace {

class StaticSolverProfile final : public ISolverProfile
{
public:
    explicit StaticSolverProfile(SolverProfileInfo info)
        : m_info(std::move(info))
    {
    }

    const SolverProfileInfo& info() const override { return m_info; }

private:
    SolverProfileInfo m_info;
};

} // namespace

std::vector<std::unique_ptr<ISolverProfile>> SolverProfileRegistry::createDefaultProfiles()
{
    std::vector<std::unique_ptr<ISolverProfile>> profiles;

    profiles.push_back(std::make_unique<StaticSolverProfile>(SolverProfileInfo{
        QStringLiteral("optistruct"),
        QStringLiteral("OptiStruct"),
        QStringLiteral(".fem / .h3d"),
        {QStringLiteral("MAT1"), QStringLiteral("MAT8"), QStringLiteral("MATS1"), QStringLiteral("PSHELL"), QStringLiteral("PSOLID")},
        {QStringLiteral("SPC"), QStringLiteral("FORCE"), QStringLiteral("PLOAD4"), QStringLiteral("RBE2"), QStringLiteral("CONTACT")}
    }));

    profiles.push_back(std::make_unique<StaticSolverProfile>(SolverProfileInfo{
        QStringLiteral("su2"),
        QStringLiteral("SU2"),
        QStringLiteral(".su2 / .cfg / .cgns"),
        {QStringLiteral("FLUID_IDEAL_GAS"), QStringLiteral("SUTHERLAND_VISCOSITY"), QStringLiteral("SST_TURBULENCE")},
        {QStringLiteral("MARKER_HEATFLUX"), QStringLiteral("MARKER_FAR"), QStringLiteral("MARKER_INLET"), QStringLiteral("MARKER_OUTLET"), QStringLiteral("MARKER_SYM")}
    }));

    profiles.push_back(std::make_unique<StaticSolverProfile>(SolverProfileInfo{
        QStringLiteral("fluent"),
        QStringLiteral("ANSYS Fluent"),
        QStringLiteral(".msh / .cas / .cgns"),
        {QStringLiteral("air (ideal-gas)"), QStringLiteral("water-liquid"), QStringLiteral("aluminum-solid")},
        {QStringLiteral("velocity-inlet"), QStringLiteral("pressure-outlet"), QStringLiteral("wall (coupled)"), QStringLiteral("symmetry")}
    }));

    profiles.push_back(std::make_unique<StaticSolverProfile>(SolverProfileInfo{
        QStringLiteral("radioss"),
        QStringLiteral("Radioss"),
        QStringLiteral("_0000.rad / .d3plot"),
        {QStringLiteral("/MAT/LAW2 (PLAS_JOHNS)"), QStringLiteral("/MAT/LAW36"), QStringLiteral("/PROP/SHELL")},
        {QStringLiteral("/IMPVEL"), QStringLiteral("/RWALL"), QStringLiteral("/BCS"), QStringLiteral("/INTER/TYPE7")}
    }));

    return profiles;
}
