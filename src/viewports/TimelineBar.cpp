#include "TimelineBar.h"

#include "core/SimulationTimelineController.h"

#include <QApplication>
#include <QHBoxLayout>
#include <QLabel>
#include <QSlider>
#include <QStyle>
#include <QToolButton>

TimelineBar::TimelineBar(SimulationTimelineController* controller, QWidget* parent)
    : QWidget(parent)
    , m_controller(controller)
{
    setObjectName(QStringLiteral("TimelineBar"));
    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(8, 3, 8, 3);
    layout->setSpacing(4);

    auto makeBtn = [this](QStyle::StandardPixmap icon, const QString& tip) {
        auto* btn = new QToolButton(this);
        btn->setIcon(QApplication::style()->standardIcon(icon));
        btn->setToolTip(tip);
        btn->setAutoRaise(true);
        return btn;
    };

    auto* firstBtn = makeBtn(QStyle::SP_MediaSkipBackward, QStringLiteral("First Frame"));
    auto* prevBtn = makeBtn(QStyle::SP_MediaSeekBackward, QStringLiteral("Step Backward"));
    m_playPauseBtn = makeBtn(QStyle::SP_MediaPlay, QStringLiteral("Play / Pause"));
    auto* nextBtn = makeBtn(QStyle::SP_MediaSeekForward, QStringLiteral("Step Forward"));
    auto* lastBtn = makeBtn(QStyle::SP_MediaSkipForward, QStringLiteral("Last Frame"));

    m_slider = new QSlider(Qt::Horizontal, this);
    m_slider->setRange(0, m_controller->totalSteps());
    m_slider->setValue(m_controller->currentStep());

    m_timeLabel = new QLabel(this);
    m_timeLabel->setObjectName(QStringLiteral("TimelineReadout"));
    m_timeLabel->setMinimumWidth(110);
    m_timeLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

    layout->addWidget(new QLabel(QStringLiteral("Timeline:"), this));
    layout->addWidget(firstBtn);
    layout->addWidget(prevBtn);
    layout->addWidget(m_playPauseBtn);
    layout->addWidget(nextBtn);
    layout->addWidget(lastBtn);
    layout->addWidget(m_slider, 1);
    layout->addWidget(m_timeLabel);

    connect(firstBtn, &QToolButton::clicked, m_controller, &SimulationTimelineController::firstFrame);
    connect(prevBtn, &QToolButton::clicked, m_controller, &SimulationTimelineController::stepBackward);
    connect(m_playPauseBtn, &QToolButton::clicked, m_controller, &SimulationTimelineController::togglePlay);
    connect(nextBtn, &QToolButton::clicked, m_controller, &SimulationTimelineController::stepForward);
    connect(lastBtn, &QToolButton::clicked, m_controller, &SimulationTimelineController::lastFrame);
    connect(m_slider, &QSlider::valueChanged, m_controller, &SimulationTimelineController::setStep);

    connect(m_controller, &SimulationTimelineController::frameChanged,
            this, &TimelineBar::onFrameChanged);
    connect(m_controller, &SimulationTimelineController::playbackStateChanged,
            this, &TimelineBar::onPlaybackStateChanged);

    onFrameChanged(m_controller->currentStep(), m_controller->normalizedTime());
    onPlaybackStateChanged(m_controller->isPlaying());
}

void TimelineBar::onFrameChanged(int stepIndex, double normalizedTime)
{
    if (m_slider->value() != stepIndex) {
        const QSignalBlocker blocker(m_slider);
        m_slider->setValue(stepIndex);
    }
    m_timeLabel->setText(QStringLiteral("%1 / 1.000").arg(normalizedTime, 0, 'f', 3));
}

void TimelineBar::onPlaybackStateChanged(bool playing)
{
    m_playPauseBtn->setIcon(QApplication::style()->standardIcon(
        playing ? QStyle::SP_MediaPause : QStyle::SP_MediaPlay));
}
