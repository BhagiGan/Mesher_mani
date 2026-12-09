#pragma once

#include <QColor>
#include <QPointF>
#include <QString>
#include <QWidget>
#include <vector>

/**
 * @brief Embedded 2D Time-History XY Plot Viewport (#10) synchronized with
 * SimulationTimelineController and 3D node picking.
 */
class XYPlotWidget final : public QWidget
{
    Q_OBJECT

public:
    explicit XYPlotWidget(QWidget* parent = nullptr);

public slots:
    void setTimelineState(int stepIndex, double normalizedTime);
    void addNodeCurve(int nodeId);

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    struct CurveSeries
    {
        QString name;
        QColor color;
        std::vector<QPointF> points; // (time_ms, value_m_s2)
    };

    void populateDefaultCurves();
    double sampleCurveAt(const CurveSeries& s, double timeMs) const;

    std::vector<CurveSeries> m_series;
    double m_normalizedTime = 0.30;
    double m_maxTimeMs = 100.0;
    double m_maxY = 600.0;
};
