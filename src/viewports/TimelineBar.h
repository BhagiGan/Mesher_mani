#pragma once

#include <QWidget>

class QLabel;
class QSlider;
class QToolButton;
class SimulationTimelineController;

/**
 * @brief VCR-style animation & timeline playback bar (#12).
 */
class TimelineBar final : public QWidget
{
    Q_OBJECT

public:
    explicit TimelineBar(SimulationTimelineController* controller, QWidget* parent = nullptr);

private slots:
    void onFrameChanged(int stepIndex, double normalizedTime);
    void onPlaybackStateChanged(bool playing);

private:
    SimulationTimelineController* m_controller = nullptr;
    QToolButton* m_playPauseBtn = nullptr;
    QSlider* m_slider = nullptr;
    QLabel* m_timeLabel = nullptr;
};
