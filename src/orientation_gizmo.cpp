#include "orientation_gizmo.hpp"

#include "main_window.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QQuaternion>
#include <QVector3D>

#include <algorithm>

OrientationGizmo::OrientationGizmo(TriangleWindow *w, QWidget *parent)
    : QWidget(parent)
    , m_window(w)
{
    setAttribute(Qt::WA_TranslucentBackground);
    setAttribute(Qt::WA_AlwaysStackOnTop);
    setFixedSize(sizeHint());
    if (m_window)
        connect(m_window, &TriangleWindow::rotationChanged, this, [this] { update(); });
}

void OrientationGizmo::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);

    const QPointF c(width() / 2.0, height() / 2.0);
    const float len = std::min(width(), height()) * 0.35f;

    struct Axis
    {
        QVector3D dir;
        QColor color;
        const char *label;
    };
    const Axis axes[3] = {
        { QVector3D(1.0f, 0.0f, 0.0f), QColor(220, 60, 60), "X" },
        { QVector3D(0.0f, 1.0f, 0.0f), QColor(60, 200, 60), "Y" },
        { QVector3D(0.0f, 0.0f, 1.0f), QColor(60, 120, 220), "Z" },
    };

    QQuaternion rot;
    if (m_window)
        rot = m_window->viewRotation();

    // Draw the axes pointing away from the camera first (dashed), then the ones
    // pointing toward it (solid), so the front axes read on top.
    for (int pass = 0; pass < 2; ++pass) {
        for (const Axis &a : axes) {
            const QVector3D v = rot.rotatedVector(a.dir);
            const bool front = v.z() >= 0.0f;
            if (front != (pass == 1))
                continue;

            const QPointF tip(c.x() + v.x() * len, c.y() - v.y() * len);

            QPen pen(a.color, front ? 2.5 : 1.5);
            if (!front)
                pen.setStyle(Qt::DashLine);
            p.setPen(pen);
            p.drawLine(c, tip);

            p.setPen(a.color);
            p.drawText(tip + QPointF(4.0, -4.0), a.label);
        }
    }

    p.setPen(Qt::NoPen);
    p.setBrush(QColor(200, 200, 200));
    p.drawEllipse(c, 3.0, 3.0);
}

void OrientationGizmo::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        m_dragging = true;
        m_lastPos = event->position();
    }
}

void OrientationGizmo::mouseMoveEvent(QMouseEvent *event)
{
    if (m_dragging && m_window) {
        m_window->rotateBy(event->position() - m_lastPos);
        m_lastPos = event->position();
        update();
    }
}

void OrientationGizmo::mouseReleaseEvent(QMouseEvent *)
{
    m_dragging = false;
}