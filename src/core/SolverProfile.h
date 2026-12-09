#pragma once

#include <QString>
#include <QStringList>
#include <memory>
#include <vector>

/**
 * @brief Metadata and capabilities for an active CAE solver profile (#1).
 */
struct SolverProfileInfo
{
    QString id;
    QString displayName;
    QString exportFormat;
    QStringList materialCards;
    QStringList boundaryConditions;
};

/**
 * @brief Strategy interface allowing solver-specific cards and export formats
 * without altering the underlying CAD/mesh model.
 */
class ISolverProfile
{
public:
    virtual ~ISolverProfile() = default;
    virtual const SolverProfileInfo& info() const = 0;
};

/**
 * @brief Registry providing built-in solver profiles (OptiStruct, SU2, Fluent, Radioss).
 */
class SolverProfileRegistry
{
public:
    static std::vector<std::unique_ptr<ISolverProfile>> createDefaultProfiles();
};
