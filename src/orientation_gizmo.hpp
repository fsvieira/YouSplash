#pragma once

#include <QPointF>
#include <QSize>
#include <QWidget>

class TriangleWindow;

// Corner orientation gizmo: a translucent Qt overlay that draws the three world
// axes projected through the current rotation. Dragging it rotates the view by
// reusing TriangleWindow::rotateBy (the same arcball logic as the main view).
class OrientationGizmo : public QWidget
{
    Q_OBJECT
public:
    explicit OrientationGizmo(TriangleWindow *w, QWidget *parent = nullptr);

    QSize sizeHint() const override { return QSize(96, 96); }

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    TriangleWindow *m_window = nullptr;
    QPointF m_lastPos;
    bool m_dragging = false;
};