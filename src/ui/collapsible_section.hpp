#pragma once

#include <QWidget>

class QToolButton;
class QVBoxLayout;

// Reusable titled group whose content can be shown/hidden by clicking the header.
// Used for the "Cola" / "Renderização + Overlay" sections.
class CollapsibleSection : public QWidget
{
    Q_OBJECT
public:
    explicit CollapsibleSection(const QString &title, QWidget *parent = nullptr);

    // Install the content layout (ownership transferred to the inner content widget).
    void setContentLayout(QLayout *layout);
    // Convenience: wrap a single widget in a content layout.
    void setContentWidget(QWidget *widget);

    // Retranslate the header title when the application language changes.
    void retranslateUi();

    void setExpanded(bool expanded);
    bool isExpanded() const { return m_expanded; }

private:
    QToolButton *m_toggle = nullptr;
    QWidget *m_content = nullptr;
    bool m_expanded = true;
    QString m_title;
};
