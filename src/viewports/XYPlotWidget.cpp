#include "XYPlotWidget.h"

#include <QPainter>
#include <QPainterPath>
#include <algorithm>
#include <cmath>

XYPlotWidget::XYPlotWidget(QWidget* parent)
    : QWidget(parent)
{
    setMinimumSize(140, 100);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    populateDefaultCurves();
}

void XYPlotWidget::populateDefaultCurves()
{
    m_series.clear();
    const struct { const char* name; const char* hex; double amp; double peakT; double freq; } specs[] = {
        {"LOWER TORSO", "#3b82f6", 340.0, 28.0, 0.14},
        {"UPPER TORSO", "#22c55e", 460.0, 36.0, 0.11},
        {"HEAD",        "#ef4444", 545.0, 44.0, 0.18}
    };

    for (const auto& sp : specs) {
        CurveSeries s;
        s.name = QString::fromLatin1(sp.name);
        s.color = QColor(sp.hex);
        for (int i = 0; i <= 100; ++i) {
            const double t = static_cast<double>(i);
            const double env = std::exp(-std::pow((t - sp.peakT) / 18.0, 2.0));
            const double ripple = 1.0 + 0.18 * std::sin(t * sp.freq);
            s.points.emplace_back(t, std::max(0.0, sp.amp * env * ripple));
        }
        m_series.push_back(std::move(s));
    }
}

void XYPlotWidget::setTimelineState(int /*stepIndex*/, double normalizedTime)
{
    m_normalizedTime = std::clamp(normalizedTime, 0.0, 1.0);
    update();
}

void XYPlotWidget::addNodeCurve(int nodeId)
{
    const QString label = QStringLiteral("Node %1 Accel").arg(nodeId);
    for (const auto& s : m_series) {
        if (s.name == label)
            return;
    }

    CurveSeries s;
    s.name = label;
    s.color = QColor("#f59e0b");
    const double phase = (nodeId % 17) * 0.25;
    const double peak = 22.0 + (nodeId % 35);
    for (int i = 0; i <= 100; ++i) {
        const double t = static_cast<double>(i);
        const double env = std::exp(-std::pow((t - peak) / 15.0, 2.0));
        s.points.emplace_back(t, std::max(0.0, 390.0 * env * (1.0 + 0.22 * std::cos(t * 0.15 + phase))));
    }
    m_series.push_back(std::move(s));
    update();
}

double XYPlotWidget::sampleCurveAt(const CurveSeries& s, double timeMs) const
{
    if (s.points.empty())
        return 0.0;
    const int idx = std::clamp(static_cast<int>(std::round(timeMs)), 0, static_cast<int>(s.points.size()) - 1);
    return s.points[idx].y();
}

void XYPlotWidget::paintEvent(QPaintEvent* /*event*/)
{
    QPainter p(this);
    p.setClipRect(rect());
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor("#111827"));

    const QRectF plotRect(66, 32, std::max(60, width() - 180), std::max(60, height() - 72));
    p.fillRect(plotRect, QColor("#0b111c"));
    p.setPen(QPen(QColor("#334155"), 1.0));
    p.drawRect(plotRect);

    QFont titleFont = p.font();
    titleFont.setBold(true);
    titleFont.setPointSize(9);
    p.setFont(titleFont);
    p.setPen(QColor("#e2e8f0"));
    p.drawText(QRectF(plotRect.left(), 6, plotRect.width(), 22), Qt::AlignLeft | Qt::AlignVCenter,
               QStringLiteral("HyperGraph 2D: Res. acceleration (m/s^2) vs. Time (ms)"));

    QFont axisFont = p.font();
    axisFont.setBold(false);
    axisFont.setPointSize(8);
    p.setFont(axisFont);

    // Gridlines and ticks
    for (int i = 0; i <= 4; ++i) {
        const double frac = i / 4.0;
        const double y = plotRect.bottom() - frac * plotRect.height();
        p.setPen(QPen(QColor("#1e293b"), 1.0, Qt::DashLine));
        p.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        p.setPen(QColor("#94a3b8"));
        p.drawText(QRectF(4, y - 8, 56, 16), Qt::AlignRight | Qt::AlignVCenter,
                   QString::number(static_cast<int>(frac * m_maxY)));
    }
    for (int i = 0; i <= 5; ++i) {
        const double frac = i / 5.0;
        const double x = plotRect.left() + frac * plotRect.width();
        p.setPen(QPen(QColor("#1e293b"), 1.0, Qt::DashLine));
        p.drawLine(QPointF(x, plotRect.top()), QPointF(x, plotRect.bottom()));
        p.setPen(QColor("#94a3b8"));
        p.drawText(QRectF(x - 18, plotRect.bottom() + 4, 36, 16), Qt::AlignCenter,
                   QString::number(static_cast<int>(frac * m_maxTimeMs)));
    }

    p.drawText(QRectF(plotRect.left(), plotRect.bottom() + 20, plotRect.width(), 18),
               Qt::AlignCenter, QStringLiteral("Time (ms)"));

    auto toScreen = [&](double t, double yVal) {
        const double sx = plotRect.left() + (t / m_maxTimeMs) * plotRect.width();
        const double sy = plotRect.bottom() - (yVal / m_maxY) * plotRect.height();
        return QPointF(sx, sy);
    };

    // Draw curves
    for (const auto& s : m_series) {
        if (s.points.empty())
            continue;
        QPainterPath path;
        path.moveTo(toScreen(s.points.front().x(), s.points.front().y()));
        for (size_t i = 1; i < s.points.size(); ++i)
            path.lineTo(toScreen(s.points[i].x(), s.points[i].y()));
        p.setPen(QPen(s.color, 1.8));
        p.setBrush(Qt::NoBrush);
        p.drawPath(path);
    }

    // Synchronized vertical cursor (#10 + #12)
    const double currentMs = m_normalizedTime * m_maxTimeMs;
    const double cursorX = plotRect.left() + m_normalizedTime * plotRect.width();
    p.setPen(QPen(QColor("#f8fafc"), 1.3, Qt::SolidLine));
    p.drawLine(QPointF(cursorX, plotRect.top()), QPointF(cursorX, plotRect.bottom()));

    // Legend with live values at currentMs
    const double legendX = plotRect.right() + 10;
    double legendY = plotRect.top() + 6;
    p.setPen(QColor("#cbd5e1"));
    p.drawText(QPointF(legendX, legendY), QStringLiteral("t = %1 ms").arg(currentMs, 0, 'f', 1));
    legendY += 18;

    for (const auto& s : m_series) {
        const double val = sampleCurveAt(s, currentMs);
        p.setPen(QPen(s.color, 2.5));
        p.drawLine(QPointF(legendX, legendY - 4), QPointF(legendX + 12, legendY - 4));
        p.setPen(QColor("#e2e8f0"));
        p.drawText(QPointF(legendX + 16, legendY),
                   QStringLiteral("%1 (%2)").arg(s.name).arg(val, 0, 'f', 0));
        legendY += 18;
    }
}
