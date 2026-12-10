#include "palette_widget.hpp"

#include <QColorDialog>
#include <QGridLayout>
#include <QToolButton>
#include <QVBoxLayout>

PaletteWidget::PaletteWidget(QWidget *parent)
    : QWidget(parent)
{
    m_colors = {
        Qt::black, Qt::white, Qt::red, Qt::green,
        Qt::blue, Qt::yellow, Qt::cyan, Qt::magenta,
    };

    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);

    auto *gridWrap = new QWidget(this);
    m_grid = new QGridLayout(gridWrap);
    m_grid->setContentsMargins(0, 0, 0, 0);
    m_grid->setSpacing(4);
    layout->addWidget(gridWrap);

    auto *actions = new QHBoxLayout;
    actions->setSpacing(6);

    m_pickerBtn = new QToolButton(this);
    m_pickerBtn->setText(tr("Choose..."));
    m_pickerBtn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(m_pickerBtn, &QToolButton::clicked, this, &PaletteWidget::chooseFromDialog);
    actions->addWidget(m_pickerBtn);

    m_eyedropperBtn = new QToolButton(this);
    m_eyedropperBtn->setText(tr("Eyedropper"));
    m_eyedropperBtn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(m_eyedropperBtn, &QToolButton::clicked, this,
            &PaletteWidget::eyedropperRequested);
    actions->addWidget(m_eyedropperBtn);

    m_saveBtn = new QToolButton(this);
    m_saveBtn->setText(tr("Save color"));
    m_saveBtn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(m_saveBtn, &QToolButton::clicked, this, [this] {
        if (!m_colors.contains(m_current)) {
            m_colors.append(m_current);
            rebuildGrid();
        }
        emit saveColorRequested(m_current);
    });
    actions->addWidget(m_saveBtn);

    layout->addLayout(actions);
    layout->addStretch();

    rebuildGrid();
    setActiveColor(m_current);
}

void PaletteWidget::rebuildGrid()
{
    // Clear existing buttons.
    while (m_grid->count()) {
        QLayoutItem *item = m_grid->takeAt(0);
        if (QWidget *w = item->widget())
            w->deleteLater();
        delete item;
    }
    m_activeButton = nullptr;

    for (int i = 0; i < m_colors.size(); ++i)
        addSwatch(m_colors[i]);
}

void PaletteWidget::addSwatch(const QColor &c)
{
    auto *btn = new QToolButton(this);
    btn->setFixedSize(30, 30);
    btn->setToolTip(c.name());
    const bool active = (c.rgb() == m_current.rgb());
    const QString border = active ? QStringLiteral("2px solid #ffffff")
                                  : QStringLiteral("1px solid #555555");
    btn->setStyleSheet(QStringLiteral(
        "QToolButton { background-color: %1; border: %2; border-radius: 4px; }"
        "QToolButton:hover { border: 2px solid #9cdcfe; }")
        .arg(c.name(), border));
    connect(btn, &QToolButton::clicked, this, [this, c] {
        m_current = c;
        emit colorSelected(c);
        setActiveColor(c);
    });
    const int idx = m_grid->count();
    m_grid->addWidget(btn, idx / 4, idx % 4);
    if (active)
        m_activeButton = btn;
}

void PaletteWidget::setActiveColor(const QColor &c)
{
    m_current = c;
    // Rebuild to refresh the active border (palette is small; cheap).
    rebuildGrid();
}

void PaletteWidget::chooseFromDialog()
{
    const QColor chosen = QColorDialog::getColor(m_current, this, tr("Choose color"));
    if (chosen.isValid()) {
        m_current = chosen;
        emit colorSelected(chosen);
        setActiveColor(chosen);
    }
}

void PaletteWidget::retranslateUi()
{
    m_pickerBtn->setText(tr("Choose..."));
    m_eyedropperBtn->setText(tr("Eyedropper"));
    m_saveBtn->setText(tr("Save color"));
}
