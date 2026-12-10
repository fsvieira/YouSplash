#pragma once

#include "main_window.hpp"

#include <QWidget>
#include <QVector>

class QButtonGroup;
class QToolButton;

// Vertical strip of tool buttons (icon + tooltip) that grows downward.
// Adding a tool = adding one entry to the data table in the .cpp.
class ToolStrip : public QWidget
{
    Q_OBJECT
public:
    explicit ToolStrip(QWidget *parent = nullptr);

    // Highlight the given tool without re-emitting toolSelected.
    void setActiveTool(TriangleWindow::Tool tool);

    // Retranslate all visible text when the application language changes.
    void retranslateUi();

signals:
    void toolSelected(TriangleWindow::Tool tool);

private:
    QButtonGroup *m_group = nullptr;
    QVector<QToolButton *> m_buttons;
    QVector<TriangleWindow::Tool> m_buttonTools;
};
