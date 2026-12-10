#pragma once

#include <QColor>
#include <QVector>
#include <QWidget>

class QToolButton;
class QGridLayout;

// Grid of color swatches (default seed + user-saved, in-memory only) plus a
// native color picker, an eyedropper button and a "save current color" action.
// Emits colorSelected when a swatch/picker chooses a color; the window mirrors
// its brush color back via setActiveColor() to keep the active swatch in sync.
class PaletteWidget : public QWidget
{
    Q_OBJECT
public:
    explicit PaletteWidget(QWidget *parent = nullptr);

    // Highlight the active swatch / remember the current color without re-emitting.
    void setActiveColor(const QColor &c);
    QColor currentColor() const { return m_current; }

    // Retranslate all visible text when the application language changes.
    void retranslateUi();

signals:
    void colorSelected(const QColor &c);
    void eyedropperRequested();
    void saveColorRequested(const QColor &c);

private:
    void rebuildGrid();
    void addSwatch(const QColor &c);
    void chooseFromDialog();

    QVector<QColor> m_colors;     // palette contents (seed + saved)
    QColor m_current = Qt::red;
    QToolButton *m_activeButton = nullptr;
    QGridLayout *m_grid = nullptr;
    QToolButton *m_pickerBtn = nullptr;
    QToolButton *m_eyedropperBtn = nullptr;
    QToolButton *m_saveBtn = nullptr;
};
