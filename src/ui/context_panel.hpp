#pragma once

#include "main_window.hpp"

#include <QColor>
#include <QList>
#include <QWidget>
#include <QVector>
#include <QStringList>

class QStackedWidget;
class PaletteWidget;
class QAbstractButton;
class QButtonGroup;
class QComboBox;
class QCheckBox;
class QLabel;
class SliderRow;
class QToolButton;
class CollapsibleSection;

// Right-hand options panel. A QStackedWidget shows one page per active tool;
// a collapsible "Rendering + Overlay" section sits at the bottom.
// Widgets only emit signals; main.cpp wires them to TriangleWindow.
class ContextPanel : public QWidget
{
    Q_OBJECT
public:
    explicit ContextPanel(QWidget *parent = nullptr);

    // Show the page for the given tool (does not emit toolChanged).
    void showPage(TriangleWindow::Tool tool);
    // Mirror the window brush color into the palette (active swatch) silently.
    void setActiveColor(const QColor &c);
    // Push project settings into every control with signals blocked (load
    // apply): sliders, glue combo/section, overlay + render + background
    // controls and the palette active color. Preset selection is cleared
    // (the loaded values are the source of truth).
    void applySettings(const ProjectSettings &settings);

    // Retranslate all visible text when the application language changes.
    void retranslateUi();

signals:
    // Received from the tool strip / external callers.
    void toolChanged(TriangleWindow::Tool tool);
    // Emitted when the user changes the glue kind via the page dropdown
    // (NoGlue / Classic; classic shows the Glue section).
    void glueModeChanged(GlueKind kind);

    // Brush controls (Splats page).
    void brushColorChanged(const QColor &c);
    void brushSizeChanged(int radius);
    void brushHardnessChanged(float hardness);
    void brushAlphaChanged(int alpha);
    // Splats page: cloud depth ("Profundidade", 0..100 half-thickness in Size units).
    void brushDepthChanged(int depth);

    // SplatPaint page: spray density (Densidade). Size/depth follow the Draw
    // Tamanho/Profundidade controls.
    void splatDensityChanged(float density);
    // SplatPaint page: fill (Preenchimento, r = fill*refHalfWidth), 0..1.
    void splatFillChanged(float fill);
    // SplatPaint page: flow (Fluxo, per-dab opacity), 0..1.
    void splatFlowChanged(float flow);
    // SplatPaint page: relief (Relevo, per-dab surface-normal dome), 0..1.
    void splatReliefChanged(float relief);
    // SplatGlue page (shares the Splats page): glue reach (1/mu scale);
    // 1.0 = neutral.
    void splatGlueChanged(float strength);
    // SplatGlue page: dilution (sink depth; 0 = stack, 1 = densify).
    void splatDilutionChanged(float dilution);
    // Flatten page: strength (fraction of the distance to the plane per pass).
    void flattenStrengthChanged(float strength);
    // Smooth page: strength (fraction of the step toward the neighbour average).
    void smoothStrengthChanged(float strength);
    // Smooth page: fill (Preenchimento, 0 = off, >0 densifies sparse areas).
    void smoothFillChanged(float fill);
    // Eraser page: strength (per-pass opacity cut) and depth (band = depth*R).
    void eraseStrengthChanged(float strength);
    void eraseDepthChanged(float depth);

    // Render + overlay section.
    void renderModeChanged(RenderMode mode);
    void lightStrengthChanged(float strength);
    void overlayToggled(bool on);
    void overlayColorChanged(const QColor &c);
    void overlayAlphaChanged(float alpha);
    // Render + overlay section: background color (true = white, false = black).
    void backgroundWhiteChanged(bool white);

private:
    // Uncheck the splat preset buttons (enter the "Personalizado" state) unless a
    // preset is currently being applied (setValue fires valueChanged in a loop).
    void clearPresetSelection();
    // Enable the Light slider only where it has an effect (Diffuse /
    // MatCap color); disabled for MatCap no color and No light.
    void updateLightSliderEnabled(RenderMode mode);

    QStackedWidget *m_stack = nullptr;
    QList<PaletteWidget *> m_palettes;
    QButtonGroup *m_splatPresetGroup = nullptr;
    CollapsibleSection *m_glueSection = nullptr;
    CollapsibleSection *m_renderSection = nullptr;
    bool m_applyingPreset = false;

    // Cached widget pointers for retranslation. Slider rows carry their own
    // labels (set via SliderRow::setLabel in retranslateUi).
    QLabel *m_colorLabel = nullptr;
    QLabel *m_glueModeLabel = nullptr;
    QLabel *m_splatHintLabel = nullptr;
    QLabel *m_bgLabel = nullptr;
    QComboBox *m_glueModeCombo = nullptr;
    QCheckBox *m_overlayCheck = nullptr;
    QToolButton *m_overlayWhiteBtn = nullptr;
    QToolButton *m_overlayDarkBtn = nullptr;
    QToolButton *m_overlayPickerBtn = nullptr;
    QToolButton *m_bgBlackBtn = nullptr;
    QToolButton *m_bgWhiteBtn = nullptr;
    SliderRow *m_depthSlider = nullptr;
    SliderRow *m_fillSlider = nullptr;
    SliderRow *m_densitySlider = nullptr;
    SliderRow *m_flowSlider = nullptr;
    SliderRow *m_reliefSlider = nullptr;
    SliderRow *m_glueSlider = nullptr;
    SliderRow *m_dilutionSlider = nullptr;
    SliderRow *m_sizeSlider = nullptr;
    SliderRow *m_hardnessSlider = nullptr;
    SliderRow *m_alphaSlider = nullptr;
    SliderRow *m_overlayAlphaSlider = nullptr;
    SliderRow *m_lightSlider = nullptr;
    SliderRow *m_flattenSizeSlider = nullptr;
    SliderRow *m_smoothSizeSlider = nullptr;
    SliderRow *m_eraseSizeSlider = nullptr;
    QButtonGroup *m_renderGroup = nullptr;
    QButtonGroup *m_bgGroup = nullptr;
    SliderRow *m_flattenStrengthSlider = nullptr;
    SliderRow *m_smoothStrengthSlider = nullptr;
    SliderRow *m_smoothFillSlider = nullptr;
    SliderRow *m_eraseStrengthSlider = nullptr;
    SliderRow *m_eraseDepthSlider = nullptr;

    // Splat preset buttons + their English source text/tips for retranslation.
    QVector<QToolButton *> m_presetButtons;
    QStringList m_presetLabels;
    QStringList m_presetTips;

    // Render mode buttons + their English source tips for retranslation.
    QVector<QToolButton *> m_renderButtons;
    QStringList m_renderTips;
};
