#pragma once

#include "core/MeshingPipeline.h"
#include "core/ShipBoundaryAssigner.h"

#include <QDialog>
#include <vector>

class QCheckBox;
class QTableWidget;

class BoundaryConditionDialog final : public QDialog
{
    Q_OBJECT

public:
    explicit BoundaryConditionDialog(const MeshSceneSnapshot& scene, QWidget* parent = nullptr);

    const std::vector<ShipBoundaryGroup>& groups() const { return m_groups; }
    bool includeSampleFlowSolutions() const;

private slots:
    void onAutoClassifyShipCfd();
    void onGroupByTags();
    void onSingleShipWall();
    void onAcceptClicked();

private:
    void populateTable();
    void syncTableEditsToGroups();

    const MeshSceneSnapshot& m_scene;
    std::vector<ShipBoundaryGroup> m_groups;
    QTableWidget* m_table = nullptr;
    QCheckBox* m_includeSolutions = nullptr;
};
