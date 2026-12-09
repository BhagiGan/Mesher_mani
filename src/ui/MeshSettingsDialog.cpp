#include "MeshSettingsDialog.h"

#include "core/BoundaryLayerMesher.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QSpinBox>
#include <QVBoxLayout>

namespace {

QDoubleSpinBox* makeDoubleSpin(double minV, double maxV, int decimals, double step, double val, QWidget* parent)
{
    auto* sb = new QDoubleSpinBox(parent);
    sb->setRange(minV, maxV);
    sb->setDecimals(decimals);
    sb->setSingleStep(step);
    sb->setValue(val);
    return sb;
}

} // namespace

MeshSettingsDialog::MeshSettingsDialog(const UserMeshConfig& initial, QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(QStringLiteral("Mesh Sizing, Local Refinement & y+ Boundary Layer Settings"));
    setMinimumWidth(520);

    auto* root = new QVBoxLayout(this);

    // 1. Global CAD / 1D / 2D / 3D / MMG Sizing
    auto* sizeGroup = new QGroupBox(QStringLiteral("Global 1D / 2D / 3D / MMG Sizing"), this);
    auto* sizeForm = new QFormLayout(sizeGroup);

    m_overrideBounds = new QCheckBox(QStringLiteral("Enforce explicit Min/Max element sizes on external CAD"), sizeGroup);
    m_overrideBounds->setChecked(initial.netgen.overrideSizeBounds);
    sizeForm->addRow(m_overrideBounds);

    m_minhSpin = makeDoubleSpin(0.001, 10000.0, 3, 0.5, initial.netgen.minh, sizeGroup);
    m_maxhSpin = makeDoubleSpin(0.01, 100000.0, 2, 2.0, initial.netgen.maxh, sizeGroup);
    m_gradingSpin = makeDoubleSpin(0.05, 0.9, 2, 0.05, initial.netgen.grading, sizeGroup);
    m_finenessSpin = makeDoubleSpin(0.1, 0.95, 2, 0.05, initial.netgen.fineness, sizeGroup);
    m_beamLenSpin = makeDoubleSpin(0.01, 50000.0, 2, 1.0, initial.beamTargetLengthMm, sizeGroup);
    m_mmgTargetSpin = makeDoubleSpin(0.0, 10000.0, 3, 0.5, initial.mmgTargetEdgeMm, sizeGroup);
    m_mmgTargetSpin->setSpecialValueText(QStringLiteral("Auto (8%/2% diag)"));

    sizeForm->addRow(QStringLiteral("Min Element Size (mm):"), m_minhSpin);
    sizeForm->addRow(QStringLiteral("Max Element Size (mm):"), m_maxhSpin);
    sizeForm->addRow(QStringLiteral("Netgen Grading:"), m_gradingSpin);
    sizeForm->addRow(QStringLiteral("Netgen Fineness:"), m_finenessSpin);
    sizeForm->addRow(QStringLiteral("1D Beam Target Length (mm):"), m_beamLenSpin);
    sizeForm->addRow(QStringLiteral("MMG3D Target Edge (mm):"), m_mmgTargetSpin);
    root->addWidget(sizeGroup);

    // 2. Local Refinement Box
    auto* boxGroup = new QGroupBox(QStringLiteral("Local Volume Refinement Box (Bow / Propeller / Wake)"), this);
    auto* boxLayout = new QVBoxLayout(boxGroup);
    m_useLocalBox = new QCheckBox(QStringLiteral("Restrict mesh size inside 3D box"), boxGroup);
    m_useLocalBox->setChecked(initial.netgen.useLocalBox);
    boxLayout->addWidget(m_useLocalBox);

    auto* boxGrid = new QFormLayout;
    m_localBoxH = makeDoubleSpin(0.01, 10000.0, 3, 0.5, initial.netgen.funnelBoxH, boxGroup);
    boxGrid->addRow(QStringLiteral("Box Element Size H (mm):"), m_localBoxH);

    auto* minRow = new QHBoxLayout;
    m_boxMinX = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMin[0], boxGroup);
    m_boxMinY = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMin[1], boxGroup);
    m_boxMinZ = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMin[2], boxGroup);
    minRow->addWidget(m_boxMinX);
    minRow->addWidget(m_boxMinY);
    minRow->addWidget(m_boxMinZ);
    boxGrid->addRow(QStringLiteral("Box Min (X, Y, Z):"), minRow);

    auto* maxRow = new QHBoxLayout;
    m_boxMaxX = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMax[0], boxGroup);
    m_boxMaxY = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMax[1], boxGroup);
    m_boxMaxZ = makeDoubleSpin(-1e6, 1e6, 2, 1.0, initial.netgen.localBoxMax[2], boxGroup);
    maxRow->addWidget(m_boxMaxX);
    maxRow->addWidget(m_boxMaxY);
    maxRow->addWidget(m_boxMaxZ);
    boxGrid->addRow(QStringLiteral("Box Max (X, Y, Z):"), maxRow);
    boxLayout->addLayout(boxGrid);
    root->addWidget(boxGroup);

    // 3. CFD y+ Boundary Layer
    auto* blGroup = new QGroupBox(QStringLiteral("CFD Boundary-Layer Prisms & Marine y+ Calculator"), this);
    auto* blForm = new QFormLayout(blGroup);
    m_rhoSpin = makeDoubleSpin(0.01, 50000.0, 2, 10.0, initial.fluidDensity, blGroup);
    m_velSpin = makeDoubleSpin(0.01, 1000.0, 2, 0.5, initial.flowVelocity, blGroup);
    m_muSpin = makeDoubleSpin(1e-7, 10.0, 6, 1e-4, initial.dynamicViscosity, blGroup);
    m_refLenSpin = makeDoubleSpin(0.01, 1000.0, 2, 0.5, initial.refLength, blGroup);
    m_yPlusSpin = makeDoubleSpin(0.1, 300.0, 2, 0.5, initial.targetYPlus, blGroup);
    m_blLayersSpin = new QSpinBox(blGroup);
    m_blLayersSpin->setRange(1, 20);
    m_blLayersSpin->setValue(initial.blLayers);
    m_blGrowthSpin = makeDoubleSpin(1.05, 1.6, 2, 0.05, initial.blGrowthRatio, blGroup);
    m_y1PreviewLabel = new QLabel(blGroup);
    m_y1PreviewLabel->setStyleSheet(QStringLiteral("color: #38bdf8; font-weight: bold;"));

    blForm->addRow(QStringLiteral("Fluid Density rho (kg/m^3):"), m_rhoSpin);
    blForm->addRow(QStringLiteral("Flow Velocity U (m/s):"), m_velSpin);
    blForm->addRow(QStringLiteral("Dynamic Viscosity mu (Pa*s):"), m_muSpin);
    blForm->addRow(QStringLiteral("Ref Waterline Length L (m):"), m_refLenSpin);
    blForm->addRow(QStringLiteral("Target y+:"), m_yPlusSpin);
    blForm->addRow(QStringLiteral("Prism Layers:"), m_blLayersSpin);
    blForm->addRow(QStringLiteral("Growth Ratio:"), m_blGrowthSpin);
    blForm->addRow(QStringLiteral("Computed First-Layer y1:"), m_y1PreviewLabel);
    root->addWidget(blGroup);

    // 4. CAD Healing / Repair / Smoothing Tolerances
    auto* repGroup = new QGroupBox(QStringLiteral("CAD Stitch, Node Equivalence & Smoothing"), this);
    auto* repForm = new QFormLayout(repGroup);
    m_cadHealTolSpin = makeDoubleSpin(1e-5, 50.0, 4, 0.01, initial.cadHealTolerance, repGroup);
    m_mergeTolSpin = makeDoubleSpin(1e-8, 10.0, 6, 1e-4, initial.mergeTolerance, repGroup);
    m_smoothIterSpin = new QSpinBox(repGroup);
    m_smoothIterSpin->setRange(1, 50);
    m_smoothIterSpin->setValue(initial.smoothIterations);
    repForm->addRow(QStringLiteral("CAD Sew / Heal Tolerance:"), m_cadHealTolSpin);
    repForm->addRow(QStringLiteral("Node Equivalence Tolerance:"), m_mergeTolSpin);
    repForm->addRow(QStringLiteral("Laplacian Smooth Iterations:"), m_smoothIterSpin);
    root->addWidget(repGroup);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    root->addWidget(buttons);

    for (auto* sb : {m_rhoSpin, m_velSpin, m_muSpin, m_refLenSpin, m_yPlusSpin})
        connect(sb, &QDoubleSpinBox::valueChanged, this, &MeshSettingsDialog::updateYPlusPreview);
    updateYPlusPreview();
}

void MeshSettingsDialog::updateYPlusPreview()
{
    const double y1 = BoundaryLayerMesher::computeFirstLayerHeight(
        m_rhoSpin->value(),
        m_velSpin->value(),
        m_muSpin->value(),
        m_refLenSpin->value(),
        m_yPlusSpin->value());
    m_y1PreviewLabel->setText(QStringLiteral("%1 mm  (%2 m)")
                                  .arg(y1 * 1000.0, 0, 'f', 5)
                                  .arg(y1, 0, 'e', 3));
}

UserMeshConfig MeshSettingsDialog::config() const
{
    UserMeshConfig cfg;
    cfg.netgen.overrideSizeBounds = m_overrideBounds->isChecked();
    cfg.netgen.minh = m_minhSpin->value();
    cfg.netgen.maxh = m_maxhSpin->value();
    cfg.netgen.grading = m_gradingSpin->value();
    cfg.netgen.fineness = m_finenessSpin->value();
    cfg.netgen.funnelBoxH = m_localBoxH->value();
    cfg.netgen.useLocalBox = m_useLocalBox->isChecked();
    cfg.netgen.localBoxMin = {m_boxMinX->value(), m_boxMinY->value(), m_boxMinZ->value()};
    cfg.netgen.localBoxMax = {m_boxMaxX->value(), m_boxMaxY->value(), m_boxMaxZ->value()};

    cfg.beamTargetLengthMm = m_beamLenSpin->value();
    cfg.mmgTargetEdgeMm = m_mmgTargetSpin->value();

    cfg.fluidDensity = m_rhoSpin->value();
    cfg.flowVelocity = m_velSpin->value();
    cfg.dynamicViscosity = m_muSpin->value();
    cfg.refLength = m_refLenSpin->value();
    cfg.targetYPlus = m_yPlusSpin->value();
    cfg.blLayers = m_blLayersSpin->value();
    cfg.blGrowthRatio = m_blGrowthSpin->value();

    cfg.cadHealTolerance = m_cadHealTolSpin->value();
    cfg.mergeTolerance = m_mergeTolSpin->value();
    cfg.smoothIterations = m_smoothIterSpin->value();
    return cfg;
}
