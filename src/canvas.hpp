#pragma once

#include "sdf.hpp"

#include <QColor>
#include <QImage>

// CPU-side painting surface for the *active* stroke. Holds an RGBA8 image with a
// transparent background, a round soft brush and a dirty flag that the renderer
// polls to decide when to re-upload the texture. The image is sized to the
// framebuffer in device pixels (resized on window resize) so the preview maps
// 1:1 to the screen with no stretching or blur.
//
// Compositing is PREMULTIPLIED: the stored RGB is already multiplied by alpha.
// The `tex` pipeline therefore blends with ONE / ONE_MINUS_SRC_ALPHA.
class Canvas
{
public:
    Canvas();

    // Resize the surface (device pixels). Content is cleared.
    void resize(int width, int height);

    int width() const { return m_width; }
    int height() const { return m_height; }

    // Soft-brush stamp. (x, y) is the center in image pixels; radius in pixels;
    // hardness in [0,1] (1 = hard disk with a 1px feather, 0 = very soft). Color
    // alpha is the brush opacity. `tip` selects the preview shape: Cube draws a
    // square (side = diameter); Circle/Sphere draw a round disk.
    // `maxComposite` (default off = classic Glue behaviour) selects flat/max
    // compositing instead of premultiplied source-over: the output alpha is
    // max(dst, stampAlpha * coverage) and the colour is replaced when the
    // stamp wins, so overlapping stamps keep a uniform translucent fill
    // instead of saturating to opaque. The two-phase modifier strokes use it.
    void stamp(int x, int y, int radius, const QColor &color, float hardness,
               sdf::BrushTip tip = sdf::BrushTip::Circle, bool maxComposite = false);
    void clear();

    bool isDirty() const { return m_dirty; }
    void clearDirty() { m_dirty = false; }

    bool hasContent() const { return m_hasContent; }

    const QImage &image() const { return m_image; }

private:
    QImage m_image;
    int m_width = 1;
    int m_height = 1;
    bool m_dirty = false;
    bool m_hasContent = false;
};