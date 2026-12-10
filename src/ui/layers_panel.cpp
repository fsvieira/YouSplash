#include "layers_panel.hpp"

#include <QEvent>
#include <QHBoxLayout>
#include <QMouseEvent>
#include <QLabel>
#include <QLineEdit>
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
    // Checked row toggles (eye / hit) get a tinted background.
    m_list->setStyleSheet(
        QStringLiteral("QToolButton:checked { background: rgba(0, 120, 215, 0.40); }"));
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

void LayersPanel::refresh(const QStringList &names, const QList<bool> &visible,
                          const QList<bool> &hit, int active)
{
    m_updating = true;
    m_names = names;
    m_visible = visible;
    m_hit = hit;
    m_active = active;

    m_list->clear();
    m_rowWidgets.clear();
    m_eyeButtons.clear();
    m_hitButtons.clear();
    m_nameEdits.clear();

    for (int i = 0; i < names.size(); ++i) {
        auto *item = new QListWidgetItem(names.at(i), m_list);
        item->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled);

        auto *rowWidget = new QWidget(m_list);
        auto *layout = new QHBoxLayout(rowWidget);
        layout->setContentsMargins(4, 2, 4, 2);
        layout->setSpacing(4);

        auto *eye = new QToolButton(rowWidget);
        eye->setCheckable(true);
        eye->setChecked(i < visible.size() && visible.at(i));
        eye->setText(QString(QChar(0xD83D)) + QChar(0xDC41)); // eye glyph (U+1F441)
        eye->setToolTip(tr("Show/hide layer"));
        eye->setFixedSize(22, 22);

        auto *hitButton = new QToolButton(rowWidget);
        hitButton->setCheckable(true);
        hitButton->setChecked(i < hit.size() && hit.at(i));
        hitButton->setText(QStringLiteral("\u2316")); // target glyph
        hitButton->setToolTip(tr("Glue hit surface"));
        hitButton->setFixedSize(22, 22);

        auto *edit = new QLineEdit(rowWidget);
        edit->setText(names.at(i));
        edit->setReadOnly(true);
        edit->setFrame(false);

        layout->addWidget(eye);
        layout->addWidget(hitButton);
        layout->addWidget(edit, 1);

        rowWidget->installEventFilter(this);
        eye->installEventFilter(this);
        hitButton->installEventFilter(this);
        edit->installEventFilter(this);

        const int row = i;
        connect(eye, &QToolButton::clicked, this, [this, row](bool checked) {
            if (m_updating)
                return;
            // Clicking anywhere on the row activates it (the press already
            // selected the row via the event filter; this covers keyboard
            // activation and is a no-op when already current).
            activateRowDeferred(row);
            if (row < m_visible.size() && checked != m_visible.at(row)) {
                m_visible[row] = checked;
                emit visibilityChanged(row, checked);
            }
        });
        connect(hitButton, &QToolButton::clicked, this, [this, row](bool checked) {
            if (m_updating)
                return;
            activateRowDeferred(row);
            if (row < m_hit.size() && checked != m_hit.at(row)) {
                m_hit[row] = checked;
                emit hitChanged(row, checked);
            }
        });
        connect(edit, &QLineEdit::editingFinished, this, [this, row, edit] {
            edit->setReadOnly(true);
            if (m_updating)
                return;
            const QString name = edit->text();
            if (row < m_names.size() && name != m_names.at(row)) {
                m_names[row] = name;
                emit renameChanged(row, name);
            }
        });

        m_list->setItemWidget(item, rowWidget);
        item->setSizeHint(rowWidget->sizeHint());
        m_rowWidgets.append(rowWidget);
        m_eyeButtons.append(eye);
        m_hitButtons.append(hitButton);
        m_nameEdits.append(edit);
    }
    if (active >= 0 && active < m_list->count())
        m_list->setCurrentRow(active);
    m_updating = false;
    updateButtons();
}

int LayersPanel::rowForObject(QObject *object) const
{
    for (QObject *o = object; o; o = o->parent()) {
        for (int i = 0; i < m_rowWidgets.size(); ++i)
            if (o == m_rowWidgets.at(i))
                return i;
        if (o == m_list)
            break;
    }
    return -1;
}

void LayersPanel::activateRowDeferred(int row)
{
    if (row < 0 || row >= m_list->count() || row == m_list->currentRow())
        return;
    // Select visually now, but emit activeChanged queued: emitting it here
    // would synchronously rebuild the list (layersChanged -> refresh())
    // and delete the very widgets Qt is still delivering this gesture to.
    m_updating = true;
    m_list->setCurrentRow(row);
    m_updating = false;
    updateButtons();
    QMetaObject::invokeMethod(
        this,
        [this, row] {
            if (row < m_list->count() && row != m_active) {
                m_active = row;
                emit activeChanged(row);
            }
        },
        Qt::QueuedConnection);
}

bool LayersPanel::eventFilter(QObject *watched, QEvent *event)
{
    if (event->type() == QEvent::MouseButtonPress &&
        static_cast<QMouseEvent *>(event)->button() == Qt::LeftButton) {
        // Any click inside a row makes it current/active, exactly as clicking
        // the old checkbox row did. The event is not consumed, so buttons
        // still toggle and the name field still receives the click.
        activateRowDeferred(rowForObject(watched));
    } else if (event->type() == QEvent::MouseButtonDblClick) {
        // Double-click the name to rename (the edit is read-only until then).
        for (QLineEdit *edit : m_nameEdits) {
            if (watched == edit) {
                edit->setReadOnly(false);
                edit->selectAll();
                edit->setFocus();
                break;
            }
        }
    }
    return QWidget::eventFilter(watched, event);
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
    for (QToolButton *b : m_eyeButtons)
        b->setToolTip(tr("Show/hide layer"));
    for (QToolButton *b : m_hitButtons)
        b->setToolTip(tr("Glue hit surface"));
}
