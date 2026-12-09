#include "SimulationTimelineController.h"

#include <QTimer>
#include <algorithm>

SimulationTimelineController::SimulationTimelineController(QObject* parent)
    : QObject(parent)
    , m_timer(new QTimer(this))
{
    m_timer->setInterval(65);
    connect(m_timer, &QTimer::timeout, this, &SimulationTimelineController::onTick);
}

double SimulationTimelineController::normalizedTime() const
{
    return m_totalSteps > 0 ? static_cast<double>(m_currentStep) / static_cast<double>(m_totalSteps) : 0.0;
}

void SimulationTimelineController::play()
{
    if (m_playing)
        return;
    m_playing = true;
    m_timer->start();
    emit playbackStateChanged(true);
}

void SimulationTimelineController::pause()
{
    if (!m_playing)
        return;
    m_playing = false;
    m_timer->stop();
    emit playbackStateChanged(false);
}

void SimulationTimelineController::togglePlay()
{
    if (m_playing)
        pause();
    else
        play();
}

void SimulationTimelineController::stepForward()
{
    setStep((m_currentStep + 1) > m_totalSteps ? 0 : m_currentStep + 1);
}

void SimulationTimelineController::stepBackward()
{
    setStep((m_currentStep - 1) < 0 ? m_totalSteps : m_currentStep - 1);
}

void SimulationTimelineController::firstFrame()
{
    setStep(0);
}

void SimulationTimelineController::lastFrame()
{
    setStep(m_totalSteps);
}

void SimulationTimelineController::setStep(int step)
{
    const int clamped = std::clamp(step, 0, m_totalSteps);
    if (clamped == m_currentStep)
        return;
    m_currentStep = clamped;
    emit frameChanged(m_currentStep, normalizedTime());
}

void SimulationTimelineController::onTick()
{
    stepForward();
}
