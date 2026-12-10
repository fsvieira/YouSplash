#pragma once

#include <QList>
#include <QString>
#include <QStringList>
#include <QWidget>

class QLabel;
class QLineEdit;
class QListWidget;
class QToolButton;

// Right-column layer list: one row per splat layer, each row a per-row widget
// with a visibility toggle (the eye), a glue-hit-surface toggle and an
// editable name (double-click to rename). Selecting a row makes that layer
// active (any click inside the row, including on the buttons/name field).
// Add/remove/move buttons sit below the list.
//
// The panel only emits signals; main.cpp wires them to TriangleWindow and calls
// refresh() from TriangleWindow::layersChanged (state lives in the renderer).
class LayersPanel : public QWidget
{
    Q_OBJECT
public:
    explicit LayersPanel(QWidget *parent = nullptr);

    // Rebuild the list from the current renderer state without emitting signals.
    // `visible` and `hit` are parallel to `names`; `active` is the selected row.
    void refresh(const QStringList &names, const QList<bool> &visible, const QList<bool> &hit,
                 int active);

    // Retranslate all visible text when the application language changes.
    void retranslateUi();

signals:
    void addRequested();
    void removeRequested(int index);
    void visibilityChanged(int index, bool visible);
    void hitChanged(int index, bool hit);
    void activeChanged(int index);
    void renameChanged(int index, const QString &name);
    void moveRequested(int from, int to);

protected:
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    void onRowChanged(int row);
    void updateButtons();
    // Make `row` current and emit activeChanged for it once the current
    // gesture event has settled (queued), so the layersChanged -> refresh()
    // rebuild triggered by the activation cannot delete the row widgets
    // (button / name edit) while Qt is still delivering the press to them.
    void activateRowDeferred(int row);
    // Row index of the row widget containing `object`, or -1.
    int rowForObject(QObject *object) const;

    QListWidget *m_list = nullptr;
    QToolButton *m_add = nullptr;
    QToolButton *m_remove = nullptr;
    QToolButton *m_up = nullptr;
    QToolButton *m_down = nullptr;
    QLabel *m_titleLabel = nullptr;

    // Per-row widgets, parallel to the rows (rebuilt by refresh()).
    QList<QWidget *> m_rowWidgets;
    QList<QToolButton *> m_eyeButtons;
    QList<QToolButton *> m_hitButtons;
    QList<QLineEdit *> m_nameEdits;

    QStringList m_names;
    QList<bool> m_visible;
    QList<bool> m_hit;
    int m_active = 0;
    bool m_updating = false;
};
