#include "slider_row.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>

SliderRow::SliderRow(QWidget *parent)
    : QWidget(parent)
{
    auto *layout = new QHBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);

    m_label = new QLabel(this);
    m_label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    layout->addWidget(m_label);

    m_slider = new QSlider(Qt::Horizontal, this);
    m_slider->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    layout->addWidget(m_slider, 1);

    m_spin = new QSpinBox(this);
    m_spin->setFixedWidth(56);
    m_spin->setKeyboardTracking(false); // commit on edit-finished / step, not per keystroke
    layout->addWidget(m_spin);

    // Slider -> spinbox (blocked so the spinbox cannot bounce back) and
    // spinbox -> slider (the single emitting path). No duplicate signals.
    connect(m_slider, &QSlider::valueChanged, this, [this](int v) {
        const QSignalBlocker blocker(m_spin);
        m_spin->setValue(v);
        emit valueChanged(v);
    });
    connect(m_spin, QOverload<int>::of(&QSpinBox::valueChanged), m_slider, &QSlider::setValue);
}

void SliderRow::setLabel(const QString &text)
{
    m_label->setText(text);
}

void SliderRow::setRange(int minimum, int maximum)
{
    m_slider->setRange(minimum, maximum);
    m_spin->setRange(minimum, maximum);
}

void SliderRow::setValue(int value)
{
    m_slider->setValue(value); // QSlider clamps to range; emits on change
}

void SliderRow::setValueSilent(int value)
{
    const QSignalBlocker sliderBlocker(m_slider);
    const QSignalBlocker spinBlocker(m_spin);
    m_slider->setValue(value);
    m_spin->setValue(m_slider->value());
}

int SliderRow::value() const
{
    return m_slider->value();
}

void SliderRow::setSuffix(const QString &suffix)
{
    m_spin->setSuffix(suffix);
}
