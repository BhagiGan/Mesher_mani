#pragma once

#include "core/MeshingPipeline.h"

#include <QDialog>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QSpinBox;

struct UserMeshConfig
{
    NetgenMeshSettings netgen;
    double beamTargetLengthMm = 10.0;
    double mmgTargetEdgeMm = 0.0; // 0 = auto 8%/2% diagnostic sizing

    // Fluid / CFD y+ boundary layer parameters (seawater defaults)
    double fluidDensity = 1025.0;
    double flowVelocity = 5.0;
    double dynamicViscosity = 1.08e-3;
    double refLength = 1.0;
    double targetYPlus = 1.0;
    int blLayers = 5;
    double blGrowthRatio = 1.2;

    double cadHealTolerance = 0.05;
    double mergeTolerance = 1e-4;
    int smoothIterations = 8;
};

class MeshSettingsDialog final : public QDialog
{
    Q_OBJECT

public:
    explicit MeshSettingsDialog(const UserMeshConfig& initial, QWidget* parent = nullptr);
    UserMeshConfig config() const;

private slots:
    void updateYPlusPreview();

private:
    QCheckBox* m_overrideBounds = nullptr;
    QDoubleSpinBox* m_minhSpin = nullptr;
    QDoubleSpinBox* m_maxhSpin = nullptr;
    QDoubleSpinBox* m_gradingSpin = nullptr;
    QDoubleSpinBox* m_finenessSpin = nullptr;
    QDoubleSpinBox* m_beamLenSpin = nullptr;
    QDoubleSpinBox* m_mmgTargetSpin = nullptr;

    QCheckBox* m_useLocalBox = nullptr;
    QDoubleSpinBox* m_localBoxH = nullptr;
    QDoubleSpinBox* m_boxMinX = nullptr;
    QDoubleSpinBox* m_boxMinY = nullptr;
    QDoubleSpinBox* m_boxMinZ = nullptr;
    QDoubleSpinBox* m_boxMaxX = nullptr;
    QDoubleSpinBox* m_boxMaxY = nullptr;
    QDoubleSpinBox* m_boxMaxZ = nullptr;

    QDoubleSpinBox* m_rhoSpin = nullptr;
    QDoubleSpinBox* m_velSpin = nullptr;
    QDoubleSpinBox* m_muSpin = nullptr;
    QDoubleSpinBox* m_refLenSpin = nullptr;
    QDoubleSpinBox* m_yPlusSpin = nullptr;
    QSpinBox* m_blLayersSpin = nullptr;
    QDoubleSpinBox* m_blGrowthSpin = nullptr;
    QLabel* m_y1PreviewLabel = nullptr;

    QDoubleSpinBox* m_cadHealTolSpin = nullptr;
    QDoubleSpinBox* m_mergeTolSpin = nullptr;
    QSpinBox* m_smoothIterSpin = nullptr;
};
