#include "collapsible_section.hpp"

#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>

CollapsibleSection::CollapsibleSection(const QString &title, QWidget *parent)
    : QWidget(parent)
    , m_title(title)
{
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    outer->setSpacing(4);

    m_toggle = new QToolButton(this);
    m_toggle->setText(tr(m_title.toLatin1().constData()));
    m_toggle->setCheckable(true);
    m_toggle->setChecked(true);
    m_toggle->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_toggle->setArrowType(Qt::DownArrow);
    m_toggle->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    m_toggle->setStyleSheet(QStringLiteral("QToolButton { font-weight: 600; }"));

    m_content = new QWidget(this);
    auto *contentLayout = new QVBoxLayout(m_content);
    contentLayout->setContentsMargins(12, 0, 0, 0);

    outer->addWidget(m_toggle);
    outer->addWidget(m_content);

    connect(m_toggle, &QToolButton::toggled, this, [this](bool on) {
        m_expanded = on;
        m_toggle->setArrowType(on ? Qt::DownArrow : Qt::RightArrow);
        m_content->setVisible(on);
    });

    m_content->setVisible(m_expanded);
}

void CollapsibleSection::setContentLayout(QLayout *layout)
{
    if (auto *inner = m_content->layout())
        delete inner;
    m_content->setLayout(layout);
}

void CollapsibleSection::setContentWidget(QWidget *widget)
{
    auto *l = new QVBoxLayout;
    l->setContentsMargins(0, 0, 0, 0);
    l->addWidget(widget);
    setContentLayout(l);
}

void CollapsibleSection::setExpanded(bool expanded)
{
    m_toggle->setChecked(expanded);
}

void CollapsibleSection::retranslateUi()
{
    m_toggle->setText(tr(m_title.toLatin1().constData()));
}
