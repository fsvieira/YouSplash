#include "layers_panel.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QToolButton>
#include <QVBoxLayout>

LayersPanel::LayersPanel(QWidget *parent)
    : QWidget(parent)
{
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(8, 8, 8, 8);
    outer->setSpacing(4);

    m_titleLabel = new QLabel(tr("Layers"), this);
    m_titleLabel->setStyleSheet(QStringLiteral("QLabel { font-weight: 600; }"));
    outer->addWidget(m_titleLabel);

    m_list = new QListWidget(this);
    m_list->setSelectionMode(QAbstractItemView::SingleSelection);
    m_list->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::EditKeyPressed);
    m_list->setUniformItemSizes(true);
    outer->addWidget(m_list, 1);

    auto *buttons = new QHBoxLayout;
    buttons->setContentsMargins(0, 0, 0, 0);
    buttons->setSpacing(2);
    auto mkButton = [this](const QString &text, const QString &tip) {
        auto *b = new QToolButton(this);
        b->setText(text);
        b->setToolTip(tip);
        b->setAutoRaise(true);
        return b;
    };
    m_add = mkButton(QStringLiteral("+"), tr("Add layer"));
    m_remove = mkButton(QStringLiteral("\u2212"), tr("Remove layer"));
    m_up = mkButton(QStringLiteral("\u25B2"), tr("Move layer up"));
    m_down = mkButton(QStringLiteral("\u25BC"), tr("Move layer down"));
    buttons->addWidget(m_add);
    buttons->addWidget(m_remove);
    buttons->addWidget(m_up);
    buttons->addWidget(m_down);
    buttons->addStretch(1);
    outer->addLayout(buttons);

    connect(m_list, &QListWidget::itemChanged, this, &LayersPanel::onItemChanged);
    connect(m_list, &QListWidget::currentRowChanged, this, &LayersPanel::onRowChanged);
    connect(m_add, &QToolButton::clicked, this, &LayersPanel::addRequested);
    connect(m_remove, &QToolButton::clicked, this, [this] {
        const int row = m_list->currentRow();
        if (row >= 0)
            emit removeRequested(row);
    });
    connect(m_up, &QToolButton::clicked, this, [this] {
        const int row = m_list->currentRow();
        if (row > 0)
            emit moveRequested(row, row - 1);
    });
    connect(m_down, &QToolButton::clicked, this, [this] {
        const int row = m_list->currentRow();
        if (row >= 0 && row + 1 < m_list->count())
            emit moveRequested(row, row + 1);
    });

    updateButtons();
}

void LayersPanel::refresh(const QStringList &names, const QList<bool> &visible, int active)
{
    m_updating = true;
    m_names = names;
    m_visible = visible;
    m_active = active;

    m_list->clear();
    for (int i = 0; i < names.size(); ++i) {
        auto *item = new QListWidgetItem(names.at(i), m_list);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsEditable);
        item->setCheckState((i < visible.size() && visible.at(i)) ? Qt::Checked : Qt::Unchecked);
    }
    if (active >= 0 && active < m_list->count())
        m_list->setCurrentRow(active);
    m_updating = false;
    updateButtons();
}

void LayersPanel::onItemChanged(QListWidgetItem *item)
{
    if (m_updating || !item)
        return;
    const int row = m_list->row(item);
    if (row < 0)
        return;

    const bool vis = item->checkState() == Qt::Checked;
    const QString name = item->text();

    if (row < m_visible.size() && vis != m_visible.at(row)) {
        m_visible[row] = vis;
        emit visibilityChanged(row, vis);
        return;
    }
    if (row < m_names.size() && name != m_names.at(row)) {
        m_names[row] = name;
        emit renameChanged(row, name);
    }
}

void LayersPanel::onRowChanged(int row)
{
    if (m_updating || row < 0)
        return;
    updateButtons();
    if (row != m_active)
        emit activeChanged(row);
}

void LayersPanel::updateButtons()
{
    const int n = m_list->count();
    const int row = m_list->currentRow();
    if (m_remove)
        m_remove->setEnabled(n > 1);
    if (m_up)
        m_up->setEnabled(row > 0);
    if (m_down)
        m_down->setEnabled(row >= 0 && row + 1 < n);
}

void LayersPanel::retranslateUi()
{
    m_titleLabel->setText(tr("Layers"));
    m_add->setToolTip(tr("Add layer"));
    m_remove->setToolTip(tr("Remove layer"));
    m_up->setToolTip(tr("Move layer up"));
    m_down->setToolTip(tr("Move layer down"));
}
