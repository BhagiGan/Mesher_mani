#pragma once

#include <QObject>

class QTimer;

/**
 * @brief Central animation/timeline controller synchronizing 3D contour panes
 * and 2D XY time-history cursors (#12).
 */
class SimulationTimelineController final : public QObject
{
    Q_OBJECT

public:
    explicit SimulationTimelineController(QObject* parent = nullptr);

    int currentStep() const { return m_currentStep; }
    int totalSteps() const { return m_totalSteps; }
    double normalizedTime() const;
    bool isPlaying() const { return m_playing; }

public slots:
    void play();
    void pause();
    void togglePlay();
    void stepForward();
    void stepBackward();
    void firstFrame();
    void lastFrame();
    void setStep(int step);

signals:
    void frameChanged(int stepIndex, double normalizedTime);
    void playbackStateChanged(bool playing);

private slots:
    void onTick();

private:
    QTimer* m_timer = nullptr;
    int m_currentStep = 15; // 15 / 50 = 0.300 / 1.000
    int m_totalSteps = 50;
    bool m_playing = false;
};
