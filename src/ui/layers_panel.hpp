#pragma once

#include <QList>
#include <QString>
#include <QStringList>
#include <QWidget>

class QLabel;
class QListWidget;
class QListWidgetItem;
class QToolButton;

// Right-column layer list: one row per splat layer with a visibility checkbox
// (the eye) and an editable name (double-click to rename). Selecting a row makes
// that layer active. Add/remove/move buttons sit below the list.
//
// The panel only emits signals; main.cpp wires them to TriangleWindow and calls
// refresh() from TriangleWindow::layersChanged (state lives in the renderer).
class LayersPanel : public QWidget
{
    Q_OBJECT
public:
    explicit LayersPanel(QWidget *parent = nullptr);

    // Rebuild the list from the current renderer state without emitting signals.
    // `visible` is parallel to `names`; `active` is the selected row.
    void refresh(const QStringList &names, const QList<bool> &visible, int active);

    // Retranslate all visible text when the application language changes.
    void retranslateUi();

signals:
    void addRequested();
    void removeRequested(int index);
    void visibilityChanged(int index, bool visible);
    void activeChanged(int index);
    void renameChanged(int index, const QString &name);
    void moveRequested(int from, int to);

private:
    void onItemChanged(QListWidgetItem *item);
    void onRowChanged(int row);
    void updateButtons();

    QListWidget *m_list = nullptr;
    QToolButton *m_add = nullptr;
    QToolButton *m_remove = nullptr;
    QToolButton *m_up = nullptr;
    QToolButton *m_down = nullptr;
    QLabel *m_titleLabel = nullptr;

    QStringList m_names;
    QList<bool> m_visible;
    int m_active = 0;
    bool m_updating = false;
};
