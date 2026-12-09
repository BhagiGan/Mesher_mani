#include "BoundaryConditionDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

namespace {

int comboIndexForBcKind(CgnsBcKind kind)
{
    switch (kind) {
    case CgnsBcKind::Wall:
        return 0;
    case CgnsBcKind::Inflow:
        return 1;
    case CgnsBcKind::Outflow:
        return 2;
    case CgnsBcKind::Symmetry:
        return 3;
    case CgnsBcKind::Farfield:
        return 4;
    case CgnsBcKind::Interface:
        return 5;
    default:
        return 0;
    }
}

CgnsBcKind bcKindFromComboIndex(int idx)
{
    switch (idx) {
    case 1:
        return CgnsBcKind::Inflow;
    case 2:
        return CgnsBcKind::Outflow;
    case 3:
        return CgnsBcKind::Symmetry;
    case 4:
        return CgnsBcKind::Farfield;
    case 5:
        return CgnsBcKind::Interface;
    case 0:
    default:
        return CgnsBcKind::Wall;
    }
}

} // namespace

BoundaryConditionDialog::BoundaryConditionDialog(const MeshSceneSnapshot& scene, QWidget* parent)
    : QDialog(parent)
    , m_scene(scene)
{
    setWindowTitle(QStringLiteral("Ship CFD / CGNS Boundary Condition Assignment"));
    setMinimumSize(620, 420);

    m_groups = ShipBoundaryAssigner::fromCgnsPatches(
        m_scene.surfaceTriangles, m_scene.surfaceQuads, m_scene.patches);

    auto* root = new QVBoxLayout(this);

    auto* headerLbl = new QLabel(
        QStringLiteral("Source: %1  |  Boundary Surfaces: %2 TRI_3 + %3 QUAD_4")
            .arg(QString::fromStdString(m_scene.sourceLabel))
            .arg(m_scene.surfaceTriangles.size())
            .arg(m_scene.surfaceQuads.size()),
        this);
    headerLbl->setStyleSheet(QStringLiteral("font-weight: bold; color: #7dd3fc;"));
    root->addWidget(headerLbl);

    auto* btnRow = new QHBoxLayout;
    auto* autoShipBtn = new QPushButton(QStringLiteral("Auto-Classify Ship CFD"), this);
    auto* tagBtn = new QPushButton(QStringLiteral("Group by Face Tags"), this);
    auto* singleBtn = new QPushButton(QStringLiteral("Single ShipHull Wall"), this);
    btnRow->addWidget(autoShipBtn);
    btnRow->addWidget(tagBtn);
    btnRow->addWidget(singleBtn);
    btnRow->addStretch(1);
    root->addLayout(btnRow);

    m_table = new QTableWidget(this);
    m_table->setColumnCount(3);
    m_table->setHorizontalHeaderLabels({
        QStringLiteral("Boundary Name (<=32 chars)"),
        QStringLiteral("CGNS BC Type"),
        QStringLiteral("Assigned Faces")
    });
    m_table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    m_table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    root->addWidget(m_table, 1);

    m_includeSolutions = new QCheckBox(
        QStringLiteral("Attach Sample CGNS FlowSolution Fields (Pressure @ Vertex, Velocity @ CellCenter)"),
        this);
    m_includeSolutions->setChecked(!m_scene.solutionFields.empty());
    root->addWidget(m_includeSolutions);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    root->addWidget(buttons);

    connect(autoShipBtn, &QPushButton::clicked, this, &BoundaryConditionDialog::onAutoClassifyShipCfd);
    connect(tagBtn, &QPushButton::clicked, this, &BoundaryConditionDialog::onGroupByTags);
    connect(singleBtn, &QPushButton::clicked, this, &BoundaryConditionDialog::onSingleShipWall);
    connect(buttons, &QDialogButtonBox::accepted, this, &BoundaryConditionDialog::onAcceptClicked);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

    populateTable();
}

bool BoundaryConditionDialog::includeSampleFlowSolutions() const
{
    return m_includeSolutions && m_includeSolutions->isChecked();
}

void BoundaryConditionDialog::populateTable()
{
    m_table->setRowCount(static_cast<int>(m_groups.size()));
    for (int row = 0; row < static_cast<int>(m_groups.size()); ++row) {
        const auto& g = m_groups[static_cast<size_t>(row)];

        auto* nameItem = new QTableWidgetItem(QString::fromStdString(g.name));
        m_table->setItem(row, 0, nameItem);

        auto* typeCombo = new QComboBox(m_table);
        typeCombo->addItems({
            QStringLiteral("BCWall"),
            QStringLiteral("BCInflow"),
            QStringLiteral("BCOutflow"),
            QStringLiteral("BCSymmetryPlane"),
            QStringLiteral("BCFarfield"),
            QStringLiteral("BCGeneral (Interface)")
        });
        typeCombo->setCurrentIndex(comboIndexForBcKind(g.kind));
        m_table->setCellWidget(row, 1, typeCombo);

        const size_t triN = g.triIndices.size();
        const size_t quadN = g.quadIndices.size();
        auto* countItem = new QTableWidgetItem(
            QStringLiteral("%1 (%2 tri, %3 quad)").arg(triN + quadN).arg(triN).arg(quadN));
        countItem->setFlags(countItem->flags() & ~Qt::ItemIsEditable);
        m_table->setItem(row, 2, countItem);
    }
}

void BoundaryConditionDialog::syncTableEditsToGroups()
{
    const int rows = std::min(m_table->rowCount(), static_cast<int>(m_groups.size()));
    for (int row = 0; row < rows; ++row) {
        if (auto* item = m_table->item(row, 0))
            m_groups[static_cast<size_t>(row)].name = item->text().trimmed().toStdString();
        if (auto* combo = qobject_cast<QComboBox*>(m_table->cellWidget(row, 1)))
            m_groups[static_cast<size_t>(row)].kind = bcKindFromComboIndex(combo->currentIndex());
    }
}

void BoundaryConditionDialog::onAutoClassifyShipCfd()
{
    m_groups = ShipBoundaryAssigner::assignShipCfdBoundaries(
        m_scene.points,
        m_scene.surfaceTriangles,
        m_scene.surfaceFaceIds,
        m_scene.surfaceQuads,
        m_scene.surfaceQuadFaceIds);
    populateTable();
}

void BoundaryConditionDialog::onGroupByTags()
{
    m_groups = ShipBoundaryAssigner::assignByFaceTags(
        m_scene.points,
        m_scene.surfaceTriangles,
        m_scene.surfaceFaceIds,
        m_scene.surfaceQuads,
        m_scene.surfaceQuadFaceIds);
    populateTable();
}

void BoundaryConditionDialog::onSingleShipWall()
{
    m_groups = ShipBoundaryAssigner::assignSingleShipWall(
        m_scene.surfaceTriangles.size(),
        m_scene.surfaceQuads.size());
    populateTable();
}

void BoundaryConditionDialog::onAcceptClicked()
{
    syncTableEditsToGroups();
    std::string err;
    if (!ShipBoundaryAssigner::validateGroups(
            m_scene.surfaceTriangles.size(),
            m_scene.surfaceQuads.size(),
            m_groups,
            &err)) {
        QMessageBox::warning(this, QStringLiteral("Invalid Boundary Conditions"), QString::fromStdString(err));
        return;
    }
    accept();
}
