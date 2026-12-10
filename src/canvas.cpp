#include "canvas.hpp"

#include <QtGlobal>

#include <cmath>

// GLSL-style smoothstep with a guard for edge0 == edge1 (hard disk).
static float smoothstep(float e0, float e1, float x)
{
    if (e0 == e1)
        return x < e0 ? 0.0f : 1.0f;
    const float t = qBound(0.0f, (x - e0) / (e1 - e0), 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

Canvas::Canvas()
    : m_image(1, 1, QImage::Format_RGBA8888)
    , m_dirty(true)
{
    m_image.fill(Qt::transparent);
}

void Canvas::resize(int width, int height)
{
    if (width < 1)
        width = 1;
    if (height < 1)
        height = 1;
    if (width == m_width && height == m_height)
        return;
    m_width = width;
    m_height = height;
    m_image = QImage(width, height, QImage::Format_RGBA8888);
    clear();
}

void Canvas::stamp(int cx, int cy, int radius, const QColor &color, float hardness,
                   sdf::BrushTip tip, bool maxComposite)
{
    if (radius < 1)
        radius = 1;

    const int sr = color.red();
    const int sg = color.green();
    const int sb = color.blue();
    const int sa = color.alpha();
    if (sa <= 0)
        return;

    hardness = qBound(0.0f, hardness, 1.0f);

    // Soft brush: coverage is 1 inside `hardness` of the radius and feathers to 0
    // at the rim (d/r = 1) with a smoothstep. hardness = 1 gives a hard disk (1px
    // AA via the smoothstep guard). The coverage distance is the Euclidean radius
    // for Circle/Sphere and the Chebyshev (max) metric for Cube, which turns the
    // disk into a square of side 2*radius.
    const bool square = tip == sdf::BrushTip::Cube;
    const float r  = static_cast<float>(radius);
    const float r2 = r * r;
    const int x0 = qMax(0, cx - radius);
    const int x1 = qMin(m_width - 1, cx + radius);
    const int y0 = qMax(0, cy - radius);
    const int y1 = qMin(m_height - 1, cy + radius);
    for (int y = y0; y <= y1; ++y) {
        uchar *line = m_image.scanLine(y);
        const float dy = static_cast<float>(y - cy);
        for (int x = x0; x <= x1; ++x) {
            const float dx = static_cast<float>(x - cx);
            const float d2 = dx * dx + dy * dy;
            if (d2 > r2)
                continue;
            const float dist = square ? qMax(std::fabs(dx), std::fabs(dy)) : std::sqrt(d2);
            const float q   = dist / r; // 0 center .. 1 rim
            const float cov = 1.0f - smoothstep(hardness, 1.0f, q);
            const int   ea  = static_cast<int>(sa * cov + 0.5f);
            if (ea <= 0)
                continue;
            uchar *px = line + x * 4;
            if (maxComposite) {
                // Flat/max fill: the stamp wins only where its (premultiplied)
                // alpha beats the destination, so repeated stamps over the
                // same pixel keep the same uniform alpha/colour instead of
                // accumulating toward opaque (source-over would saturate).
                if (ea > px[3]) {
                    px[0] = static_cast<uchar>((sr * ea) / 255);
                    px[1] = static_cast<uchar>((sg * ea) / 255);
                    px[2] = static_cast<uchar>((sb * ea) / 255);
                    px[3] = static_cast<uchar>(ea);
                }
                continue;
            }
            // Premultiplied source-over (all terms normalized by 255):
            //   outRGB = srcRGB*ea + dstRGB*(255-ea)
            //   outA   = ea + dstA*(255-ea)/255
            const int ia = 255 - ea;
            px[0] = static_cast<uchar>((sr * ea + px[0] * ia) / 255);
            px[1] = static_cast<uchar>((sg * ea + px[1] * ia) / 255);
            px[2] = static_cast<uchar>((sb * ea + px[2] * ia) / 255);
            px[3] = static_cast<uchar>(ea + (px[3] * ia) / 255);
        }
    }
    m_dirty = true;
    m_hasContent = true;
}

void Canvas::clear()
{
    m_image.fill(Qt::transparent);
    m_dirty = true;
    m_hasContent = false;
}