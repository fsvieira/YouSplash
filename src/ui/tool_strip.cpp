#include "tool_strip.hpp"

#include <QButtonGroup>
#include <QIcon>
#include <QToolButton>
#include <QVBoxLayout>

ToolStrip::ToolStrip(QWidget *parent)
    : QWidget(parent)
{
    struct Entry {
        TriangleWindow::Tool tool;
        const char *icon;
        const char *label;
    };
    // Grow the toolset by adding one row here.
    const Entry entries[] = {
        {TriangleWindow::Tool::Splat,   ":/icons/brush.svg",        "Brush"},
        {TriangleWindow::Tool::Flatten, ":/icons/flatten.svg",        "Flatten"},
        {TriangleWindow::Tool::Smooth,  ":/icons/smooth.svg",        "Smooth"},
        {TriangleWindow::Tool::Erase,   ":/icons/eraser.svg",       "Eraser"},
    };

    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(6, 6, 6, 6);
    layout->setSpacing(6);
    layout->addStretch();

    m_group = new QButtonGroup(this);
    m_group->setExclusive(true);

    for (const Entry &e : entries) {
        auto *btn = new QToolButton(this);
        btn->setIcon(QIcon(QString::fromLatin1(e.icon)));
        btn->setIconSize(QSize(24, 24));
        btn->setToolTip(tr(e.label));
        btn->setCheckable(true);
        btn->setFixedSize(40, 40);
        btn->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        btn->setStyleSheet(QStringLiteral(
            "QToolButton { background: transparent; border: 2px solid transparent; border-radius: 8px; }"
            "QToolButton:hover { background: rgba(255,255,255,0.08); }"
            "QToolButton:checked { background: #2d3748; border: 2px solid #38bdf8; }"));
        m_group->addButton(btn, static_cast<int>(e.tool));
        connect(btn, &QToolButton::clicked, this, [this, e] {
            emit toolSelected(e.tool);
        });
        layout->addWidget(btn);
        m_buttons.append(btn);
        m_buttonTools.append(e.tool);
    }

    layout->addStretch();
    setActiveTool(TriangleWindow::Tool::Splat);
}

void ToolStrip::setActiveTool(TriangleWindow::Tool tool)
{
    if (QAbstractButton *btn = m_group->button(static_cast<int>(tool)))
        btn->setChecked(true);
}

void ToolStrip::retranslateUi()
{
    static const char *labels[] = { "Brush", "Flatten", "Smooth", "Eraser" };
    for (int i = 0; i < m_buttons.size(); ++i)
        m_buttons[i]->setToolTip(tr(labels[i]));
}
