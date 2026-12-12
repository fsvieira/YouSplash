#pragma once

#include <QWidget>

class QLabel;
class QSlider;
class QSpinBox;

// One labelled slider row with an editable numeric readout:
// [label ......... slider ....] [spinbox]. The spinbox edits the slider and
// the slider drives the spinbox, through a SINGLE valueChanged signal — the
// sync is one-way (spinbox -> slider), so programmatic setValue(), preset
// application and blocked load-apply keep working exactly as with a bare
// QSlider (see ContextPanel).
class SliderRow : public QWidget
{
    Q_OBJECT
public:
    explicit SliderRow(QWidget *parent = nullptr);

    void setLabel(const QString &text);
    void setRange(int minimum, int maximum); // range-checked for both widgets
    // Emitting set (preset application): goes through the slider, so the
    // usual valueChanged path fires when the value actually changes.
    void setValue(int value);
    // Silent set (project load-apply): both widgets update with signals
    // blocked, exactly like the old QSignalBlocker-per-slider applySettings.
    void setValueSilent(int value);
    int value() const;
    void setSuffix(const QString &suffix); // "" or "%" on the spinbox

    QSlider *slider() const { return m_slider; }

signals:
    void valueChanged(int value);

private:
    QLabel *m_label = nullptr;
    QSlider *m_slider = nullptr;
    QSpinBox *m_spin = nullptr;
};
