#include "context_panel.hpp"
#include "collapsible_section.hpp"
#include "palette_widget.hpp"
#include "slider_row.hpp"
#include "splat_config.hpp"

#include <QButtonGroup>
#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QSignalBlocker>
#include <QStackedWidget>
#include <QToolButton>
#include <QVBoxLayout>

#include <cmath>

ContextPanel::ContextPanel(QWidget *parent)
    : QWidget(parent)
{
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(8, 8, 8, 8);
    layout->setSpacing(8);

    m_stack = new QStackedWidget(this);

    // --- Brush controls helper (shared by Draw and SurfacePaint pages) ---
    // Returns the sliders it creates so callers (e.g. the Splat presets) can set
    // their values; behaviour and layout are unchanged.
    struct BrushSliders
    {
        SliderRow *size = nullptr;
        SliderRow *hardness = nullptr;
        SliderRow *alpha = nullptr;
    };
    auto addBrushControls = [this](QWidget *page, QVBoxLayout *lay) -> BrushSliders {
        m_colorLabel = new QLabel(tr("Color"), page);
        lay->addWidget(m_colorLabel);
        auto *palette = new PaletteWidget(page);
        lay->addWidget(palette);
        m_palettes.append(palette);
        connect(palette, &PaletteWidget::colorSelected, this, &ContextPanel::brushColorChanged);

        auto *sizeSlider = new SliderRow(page);
        sizeSlider->setLabel(tr("Size"));
        sizeSlider->setRange(1, 50);
        sizeSlider->setValue(8);
        connect(sizeSlider, &SliderRow::valueChanged, this, &ContextPanel::brushSizeChanged);
        m_sizeSlider = sizeSlider;
        lay->addWidget(sizeSlider);

        auto *hardnessSlider = new SliderRow(page);
        hardnessSlider->setLabel(tr("Hardness"));
        hardnessSlider->setRange(0, 100);
        hardnessSlider->setValue(70);
        connect(hardnessSlider, &SliderRow::valueChanged, this, [this](int v) {
            emit brushHardnessChanged(v / 100.0f);
            clearPresetSelection();
        });
        m_hardnessSlider = hardnessSlider;
        lay->addWidget(hardnessSlider);

        auto *alphaSlider = new SliderRow(page);
        alphaSlider->setLabel(tr("Alpha"));
        alphaSlider->setRange(0, 255);
        alphaSlider->setValue(255);
        connect(alphaSlider, &SliderRow::valueChanged, this, [this](int v) {
            emit brushAlphaChanged(v);
            clearPresetSelection();
        });
        m_alphaSlider = alphaSlider;
        lay->addWidget(alphaSlider);

        return { sizeSlider, hardnessSlider, alphaSlider };
    };

    // --- SplatPaint page (3DGS persistent splats) ------------------------
    auto *splatPage = new QWidget(m_stack);
    auto *splatLayout = new QVBoxLayout(splatPage);
    splatLayout->setContentsMargins(0, 0, 0, 0);
    splatLayout->setSpacing(6);
    const BrushSliders splatBrush = addBrushControls(splatPage, splatLayout);

    // Depth (was Thickness): cloud half-thickness in Size units, independent
    // of Size. Slider 0..100, default 8 (preserves the old default look:
    // radius 8 x thickness 0.5). Converted with one helper at commit.
    m_depthSlider = new SliderRow(splatPage);
    m_depthSlider->setLabel(tr("Depth"));
    m_depthSlider->setRange(0, 100);
    m_depthSlider->setValue(8);
    m_depthSlider->setToolTip(tr("Depth of the splat cloud (Spray thickness)."));
    connect(m_depthSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit brushDepthChanged(v); // 0..100 logical px, Size-independent
        clearPresetSelection();
    });
    splatLayout->addWidget(m_depthSlider);

    // Fill: splat radius = fill * refHalfWidth (soft-capped in absolute px at
    // large Sizes by the executor — see splat_config.hpp). Slider 5..70 ->
    // 0.05..0.70, default 10 (0.10). Replaces the old fixed kSplatRadiusFactor.
    m_fillSlider = new SliderRow(splatPage);
    m_fillSlider->setLabel(tr("Fill"));
    m_fillSlider->setRange(5, 70);
    m_fillSlider->setValue(10);
    m_fillSlider->setToolTip(tr(
        "Splat fill (radius = fill * size, soft-capped at large sizes). Low = dots; "
        "high = solid stroke."));
    connect(m_fillSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatFillChanged(v / 100.0f); // 5..70 -> 0.05..0.70
        clearPresetSelection();
    });
    splatLayout->addWidget(m_fillSlider);

    // Density: spray spacing / fuse. Slider 0..100 -> 0..1, default 50.
    m_densitySlider = new SliderRow(splatPage);
    m_densitySlider->setLabel(tr("Density"));
    m_densitySlider->setRange(0, 100);
    m_densitySlider->setValue(50);
    m_densitySlider->setToolTip(tr(
        "Splat cloud density (0 = distinct; 100 = fuse/solidify)."));
    connect(m_densitySlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatDensityChanged(v / 100.0f); // 0..100 -> 0..1
        clearPresetSelection();
    });
    splatLayout->addWidget(m_densitySlider);

    // Flow: per-dab opacity (opacity = alpha * flow). Slider 0..100 -> 0..1,
    // default 100 (1.0).
    m_flowSlider = new SliderRow(splatPage);
    m_flowSlider->setLabel(tr("Flow"));
    m_flowSlider->setRange(0, 100);
    m_flowSlider->setValue(100);
    m_flowSlider->setToolTip(tr(
        "Ink flow per dab (opacity = alpha * flow)."));
    connect(m_flowSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatFlowChanged(v / 100.0f); // 0..100 -> 0..1
        clearPresetSelection();
    });
    splatLayout->addWidget(m_flowSlider);

    // Relief: per-dab surface-normal dome for forward shading. Slider 0..100 ->
    // 0..1, default 25 (0.25). 0 = flat disk (shades the mass face); >0 = rounded
    // dab that reads as paint relief under the light. Baked per splat at
    // emission: changing it afterwards only affects new dabs.
    m_reliefSlider = new SliderRow(splatPage);
    m_reliefSlider->setLabel(tr("Relief"));
    m_reliefSlider->setRange(0, 100);
    m_reliefSlider->setValue(25);
    m_reliefSlider->setToolTip(tr(
        "Paint relief: 0 = smooth surface (disk); high = rounded dab. Applies to new dabs only."));
    connect(m_reliefSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatReliefChanged(v / 100.0f); // 0..100 -> 0..1
    });
    splatLayout->addWidget(m_reliefSlider);

    // Glue mode: "No glue" / "With glue" (classic), default classic.
    // Changing it shows/hides the "Glue" section and notifies the window
    // via glueModeChanged.
    m_glueModeLabel = new QLabel(tr("Glue mode"), splatPage);
    splatLayout->addWidget(m_glueModeLabel);
    m_glueModeCombo = new QComboBox(splatPage);
    m_glueModeCombo->addItem(tr("No glue"), int(GlueKind::NoGlue));
    m_glueModeCombo->addItem(tr("With glue"), int(GlueKind::Classic));
    m_glueModeCombo->setCurrentIndex(1);
    connect(m_glueModeCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this] {
        const int kind = m_glueModeCombo->itemData(m_glueModeCombo->currentIndex()).toInt();
        emit glueModeChanged(GlueKind(kind));
        if (m_glueSection)
            m_glueSection->setVisible(kind != int(GlueKind::NoGlue));
    });
    splatLayout->addWidget(m_glueModeCombo);

    // Glue depth + Dilution: only visible in glue mode, inside the collapsible
    // "Glue" section.
    m_glueSection = new CollapsibleSection(tr("Glue"), splatPage);
    auto *glueContent = new QVBoxLayout;
    glueContent->setSpacing(6);

    m_glueSlider = new SliderRow(splatPage);
    m_glueSlider->setLabel(tr("Glue depth"));
    m_glueSlider->setRange(0, 200);
    m_glueSlider->setValue(100);
    m_glueSlider->setToolTip(tr(
        "Glue reach: keeps volume near surface longer. Low returns quickly to camera plane."));
    connect(m_glueSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatGlueChanged(v / 100.0f); // 0..200 -> 0..2 (100 = neutral)
    });
    glueContent->addWidget(m_glueSlider);

    m_dilutionSlider = new SliderRow(splatPage);
    m_dilutionSlider->setLabel(tr("Dilution"));
    m_dilutionSlider->setRange(0, 100);
    m_dilutionSlider->setValue(0);
    m_dilutionSlider->setToolTip(tr(
        "Glue dilution: 0 = stacks on top (current); high = sinks and densifies existing instead of growing silhouette."));
    connect(m_dilutionSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit splatDilutionChanged(v / 100.0f); // 0..100 -> 0..1
        clearPresetSelection();
    });
    glueContent->addWidget(m_dilutionSlider);

    m_glueSection->setContentLayout(glueContent);
    // Default = glue on, so the section starts visible and expanded.
    m_glueSection->setVisible(true);
    splatLayout->addWidget(m_glueSection);

    // Style presets (Points / Mist / Watercolor / Solid): each button applies a combination
    // of the sliders above via setValue() (which emits the existing signals and
    // keeps the renderer in sync). Size/Color are left to the user. The guard
    // m_applyingPreset stops the valueChanged handlers from clearing the selection
    // while the preset is being applied.
    // Recalibrated for the executor semantics (brush_executor.hpp): Fill is now
    // the VISUAL dab radius fraction (hardness-normalized), and Depth is the
    // TOTAL cloud half-thickness. Fill preserves the old rendered grain size
    // (oldFill * visualRadiusFactor(oldHardness) at reference Size 8, clamped
    // to the 5..70 slider; Solid's old 1.72x visual overshoot was capped by
    // the footprint fit, so 70 — visual 0.70x brush — restores a fitting disk
    // with a centre band to sample in, plus tangential elongation on drags).
    // Depth preserves the old perceived total at Size 8 (old jitter depth +
    // old visual radius, Solid's visual capped at the footprint radius):
    // Points 8+1.7=10, Mist 6+4.1=10, Watercolor 2+5.3=7, Solid 5+8=13.
    // Hardness/Alpha/Density/Flow are unchanged (edge/opacity/count intents).
    {
        const struct {
            const char *label;
            const char *tip;
            int hardness;   // 0..100 (Hardness)
            int alpha;      // 0..255 (Alpha)
            int depth;      // 0..100 (Depth TOTAL half-thickness, Size units)
            int density;    // 0..100 (Density)
            int fill;       // 5..70 (Fill = visual radius fraction of Size)
            int flow;       // 0..100 (Flow)
        } presets[] = {
            {"Points",   "Sharp dots (discrete disk).",                   80, 255, 10, 50, 21,  50},
            {"Mist",    "Translucent 3D mist (overlapping diffuse patches).",  30,  89, 10, 35, 51,  35},
            {"Watercolor", "Translucent watercolor film (thin diffuse layer).",  20,  64, 7, 60, 67,  25},
            {"Solid",   "Solid sharp stroke (large overlapping splats).",   95, 255, 13, 90, 70, 100},
        };
        auto *presetGroup = new QButtonGroup(splatPage);
        presetGroup->setExclusive(true);
        m_splatPresetGroup = presetGroup;
        auto *presetRow = new QHBoxLayout;
        int presetId = 0;
        for (const auto &p : presets) {
            auto *btn = new QToolButton(splatPage);
            btn->setText(tr(p.label));
            btn->setToolTip(tr(p.tip));
            btn->setCheckable(true);
            btn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
            presetGroup->addButton(btn, presetId);
            connect(btn, &QToolButton::clicked, this,
                     [this, p, splatBrush] {
                m_applyingPreset = true;
                if (splatBrush.hardness)
                    splatBrush.hardness->setValue(p.hardness);
                if (splatBrush.alpha)
                    splatBrush.alpha->setValue(p.alpha);
                m_depthSlider->setValue(p.depth);
                m_densitySlider->setValue(p.density);
                m_fillSlider->setValue(p.fill);
                m_flowSlider->setValue(p.flow);
                m_applyingPreset = false;
            });
            presetRow->addWidget(btn);
            m_presetButtons.append(btn);
            m_presetLabels.append(QString::fromLatin1(p.label));
            m_presetTips.append(QString::fromLatin1(p.tip));
            ++presetId;
        }
        presetRow->addStretch();
        // Insert at the very top of the page (above the brush controls).
        splatLayout->insertLayout(0, presetRow);
        if (QAbstractButton *b = presetGroup->button(0))
            b->setChecked(true); // default = Points
    }

    m_splatHintLabel = new QLabel(
        tr("Paints persistent splats (3DGS). Drag to paint; the cloud is emitted on commit. "
           "Tile-based render with alpha-blend (no depth buffer)."),
        splatPage);
    m_splatHintLabel->setWordWrap(true);
    splatLayout->addWidget(m_splatHintLabel);
    splatLayout->addStretch();

    m_stack->addWidget(splatPage);

    // --- Flatten page (planarize existing splats) ----------------------
    auto *flattenPage = new QWidget(m_stack);
    auto *flattenLayout = new QVBoxLayout(flattenPage);
    flattenLayout->setContentsMargins(0, 0, 0, 0);
    flattenLayout->setSpacing(6);

    auto *flattenSizeSlider = new SliderRow(flattenPage);
    flattenSizeSlider->setLabel(tr("Size"));
    flattenSizeSlider->setRange(1, 50);
    flattenSizeSlider->setValue(8);
    connect(flattenSizeSlider, &SliderRow::valueChanged, this, &ContextPanel::brushSizeChanged);
    m_flattenSizeSlider = flattenSizeSlider;
    flattenLayout->addWidget(flattenSizeSlider);

    m_flattenStrengthSlider = new SliderRow(flattenPage);
    m_flattenStrengthSlider->setLabel(tr("Strength"));
    m_flattenStrengthSlider->setRange(0, 100);
    m_flattenStrengthSlider->setValue(50);
    m_flattenStrengthSlider->setToolTip(tr(
        "Flatten strength: fraction of distance to plane applied per stroke."));
    connect(m_flattenStrengthSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit flattenStrengthChanged(v / 100.0f); // 0..100 -> 0..1
    });
    flattenLayout->addWidget(m_flattenStrengthSlider);

    auto *flattenHint = new QLabel(
        tr(
            "Paint a region, then release: moves the centers of the front-layer "
            "splats inside it toward one plane per stroke (PCA of the affected "
            "splats), once. Does not create splats or change color/scale/rotation."),
        flattenPage);
    flattenHint->setWordWrap(true);
    flattenLayout->addWidget(flattenHint);
    flattenLayout->addStretch();

    m_stack->addWidget(flattenPage);

    // --- Smooth page (Laplacian-smooth existing splats) -----------------
    auto *smoothPage = new QWidget(m_stack);
    auto *smoothLayout = new QVBoxLayout(smoothPage);
    smoothLayout->setContentsMargins(0, 0, 0, 0);
    smoothLayout->setSpacing(6);

    auto *smoothSizeSlider = new SliderRow(smoothPage);
    smoothSizeSlider->setLabel(tr("Size"));
    smoothSizeSlider->setRange(1, 50);
    smoothSizeSlider->setValue(8);
    connect(smoothSizeSlider, &SliderRow::valueChanged, this, &ContextPanel::brushSizeChanged);
    m_smoothSizeSlider = smoothSizeSlider;
    smoothLayout->addWidget(smoothSizeSlider);

    m_smoothStrengthSlider = new SliderRow(smoothPage);
    m_smoothStrengthSlider->setLabel(tr("Strength"));
    m_smoothStrengthSlider->setRange(0, 100);
    m_smoothStrengthSlider->setValue(50);
    m_smoothStrengthSlider->setToolTip(tr(
        "Smooth strength: fraction of the step toward the local plane, applied once per stroke."));
    connect(m_smoothStrengthSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit smoothStrengthChanged(v / 100.0f); // 0..100 -> 0..1
    });
    smoothLayout->addWidget(m_smoothStrengthSlider);

    m_smoothFillSlider = new SliderRow(smoothPage);
    m_smoothFillSlider->setLabel(tr("Fill"));
    m_smoothFillSlider->setRange(0, 100);
    m_smoothFillSlider->setValue(0);
    m_smoothFillSlider->setToolTip(tr(
        "Fill: creates new splats where local density is low (0 = off)."));
    connect(m_smoothFillSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit smoothFillChanged(v / 100.0f); // 0..100 -> 0..1
    });
    smoothLayout->addWidget(m_smoothFillSlider);

    auto *smoothHint = new QLabel(
        tr(
            "Paint a region, then release: pulls the centers of the front-layer "
            "splats inside it toward the local plane of neighbours (reduces "
            "layers/noise) with a gentle tangential relaxation, in one snapshot "
            "step. Does not remove or merge splats; Fill > 0 adds splats in sparse areas."),
        smoothPage);
    smoothHint->setWordWrap(true);
    smoothLayout->addWidget(smoothHint);
    smoothLayout->addStretch();

    m_stack->addWidget(smoothPage);

    // --- Eraser page (Eraser: erases visible splats) ----------------
    auto *erasePage = new QWidget(m_stack);
    auto *eraseLayout = new QVBoxLayout(erasePage);
    eraseLayout->setContentsMargins(0, 0, 0, 0);
    eraseLayout->setSpacing(6);

    auto *eraseSizeSlider = new SliderRow(erasePage);
    eraseSizeSlider->setLabel(tr("Size"));
    eraseSizeSlider->setRange(1, 50);
    eraseSizeSlider->setValue(8);
    connect(eraseSizeSlider, &SliderRow::valueChanged, this, &ContextPanel::brushSizeChanged);
    m_eraseSizeSlider = eraseSizeSlider;
    eraseLayout->addWidget(eraseSizeSlider);

    m_eraseStrengthSlider = new SliderRow(erasePage);
    m_eraseStrengthSlider->setLabel(tr("Strength"));
    m_eraseStrengthSlider->setRange(0, 100);
    m_eraseStrengthSlider->setValue(100);
    m_eraseStrengthSlider->setToolTip(tr(
        "Eraser strength: opacity removed per stroke (scaled by the region feather)."));
    connect(m_eraseStrengthSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit eraseStrengthChanged(v / 100.0f); // 0..100 -> 0..1
    });
    eraseLayout->addWidget(m_eraseStrengthSlider);

    m_eraseDepthSlider = new SliderRow(erasePage);
    m_eraseDepthSlider->setLabel(tr("Depth"));
    m_eraseDepthSlider->setRange(0, 100);
    m_eraseDepthSlider->setValue(100);
    m_eraseDepthSlider->setToolTip(tr(
        "Eraser depth along the view (0 = surface only; 100 = up to ~R inward)."));
    connect(m_eraseDepthSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit eraseDepthChanged(v / 100.0f); // 0..100 -> 0..1
    });
    eraseLayout->addWidget(m_eraseDepthSlider);

    auto *eraseHint = new QLabel(
        tr(
            "Paint a region, then release: carves that far behind the visible front "
            "(Depth), reducing opacity once per stroke. Nearly invisible splats are "
            "removed and the scene shrinks; repeat the stroke to carve deeper."),
        erasePage);
    eraseHint->setWordWrap(true);
    eraseLayout->addWidget(eraseHint);
    eraseLayout->addStretch();

    m_stack->addWidget(erasePage);
    layout->addWidget(m_stack, 1);

    // --- Collapsible Rendering + Overlay ------------------------------
    m_renderSection = new CollapsibleSection(tr("Rendering + Overlay"), this);
    auto *content = new QVBoxLayout;
    content->setSpacing(6);

    auto *renderGroup = new QButtonGroup(m_renderSection);
    m_renderGroup = renderGroup;
    renderGroup->setExclusive(true);
    const struct { const char *icon; const char *tip; RenderMode mode; } renderModes[] = {
        {":/icons/render_splat.svg",           "Diffuse",           RenderMode::Splat},
        {":/icons/render_matcap.svg",          "MatCap color",       RenderMode::MatCapColor},
        {":/icons/render_matcap_nocolor.svg",  "MatCap no color",   RenderMode::MatCapNoColor},
        {":/icons/render_splat.svg",           "No light",          RenderMode::Unlit},
        {":/icons/render_neutral.svg",         "Neutral light",     RenderMode::Neutral},
    };
    auto *renderRow = new QHBoxLayout;
    for (const auto &m : renderModes) {
        auto *btn = new QToolButton(m_renderSection);
        btn->setIcon(QIcon(QString::fromLatin1(m.icon)));
        btn->setIconSize(QSize(22, 22));
        btn->setToolTip(tr(m.tip));
        btn->setCheckable(true);
        btn->setFixedSize(36, 36);
        renderGroup->addButton(btn, static_cast<int>(m.mode));
        connect(btn, &QToolButton::clicked, this, [this, m] {
            emit renderModeChanged(m.mode);
            updateLightSliderEnabled(m.mode);
        });
        renderRow->addWidget(btn);
        m_renderButtons.append(btn);
        m_renderTips.append(QString::fromLatin1(m.tip));
    }
    renderRow->addStretch();
    content->addLayout(renderRow);
    if (QAbstractButton *b = renderGroup->button(static_cast<int>(RenderMode::Splat)))
        b->setChecked(true);

    // Light strength (0..100% -> 0..1): diffuse floor / MatCap-color contrast.
    // No effect in MatCap-no-color, No light or Neutral light (slider disabled).
    m_lightSlider = new SliderRow(m_renderSection);
    m_lightSlider->setLabel(tr("Light"));
    m_lightSlider->setRange(0, 100);
    m_lightSlider->setSuffix(QStringLiteral("%"));
    m_lightSlider->setValue(int(std::lround(splatcfg::kLightStrengthDefault * 100.0f)));
    m_lightSlider->setToolTip(tr(
        "Modelling light strength for Diffuse and MatCap color (0 = soft, 100 = high contrast). "
        "Neutral light is a fixed mid/solar reference and is not affected by this slider. "
        "No light always shows the true colour."));
    connect(m_lightSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit lightStrengthChanged(v / 100.0f); // 0..100 -> 0..1
    });
    content->addWidget(m_lightSlider);

    m_overlayCheck = new QCheckBox(tr("Overlay on"), m_renderSection);
    connect(m_overlayCheck, &QCheckBox::toggled, this, &ContextPanel::overlayToggled);
    content->addWidget(m_overlayCheck);

    auto *overlayColorRow = new QHBoxLayout;
    m_overlayWhiteBtn = new QToolButton(m_renderSection);
    m_overlayWhiteBtn->setText(tr("White"));
    connect(m_overlayWhiteBtn, &QToolButton::clicked, this, [this] { emit overlayColorChanged(Qt::white); });
    overlayColorRow->addWidget(m_overlayWhiteBtn);
    m_overlayDarkBtn = new QToolButton(m_renderSection);
    m_overlayDarkBtn->setText(tr("Dark"));
    connect(m_overlayDarkBtn, &QToolButton::clicked, this, [this] { emit overlayColorChanged(Qt::black); });
    overlayColorRow->addWidget(m_overlayDarkBtn);
    m_overlayPickerBtn = new QToolButton(m_renderSection);
    m_overlayPickerBtn->setText(tr("..."));
    connect(m_overlayPickerBtn, &QToolButton::clicked, this, [this] {
        const QColor c = QColorDialog::getColor(Qt::white, this, tr("Choose color"));
        if (c.isValid())
            emit overlayColorChanged(c);
    });
    overlayColorRow->addWidget(m_overlayPickerBtn);
    overlayColorRow->addStretch();
    content->addLayout(overlayColorRow);

    auto *overlayAlphaSlider = new SliderRow(m_renderSection);
    overlayAlphaSlider->setLabel(tr("Alpha"));
    overlayAlphaSlider->setRange(0, 100);
    overlayAlphaSlider->setValue(50);
    connect(overlayAlphaSlider, &SliderRow::valueChanged, this, [this](int v) {
        emit overlayAlphaChanged(v / 100.0f);
    });
    m_overlayAlphaSlider = overlayAlphaSlider;
    content->addWidget(overlayAlphaSlider);

    // Background color (Black / White, default White). White makes the splat
    // translucency visible (alpha blends over white instead of empty black).
    auto *bgRow = new QHBoxLayout;
    m_bgLabel = new QLabel(tr("Background"), m_renderSection);
    bgRow->addWidget(m_bgLabel);
    auto *bgGroup = new QButtonGroup(m_renderSection);
    m_bgGroup = bgGroup;
    bgGroup->setExclusive(true);
    m_bgBlackBtn = new QToolButton(m_renderSection);
    m_bgBlackBtn->setText(tr("Black"));
    m_bgBlackBtn->setCheckable(true);
    m_bgBlackBtn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    bgGroup->addButton(m_bgBlackBtn, 0);
    connect(m_bgBlackBtn, &QToolButton::clicked, this, [this] { emit backgroundWhiteChanged(false); });
    bgRow->addWidget(m_bgBlackBtn);
    m_bgWhiteBtn = new QToolButton(m_renderSection);
    m_bgWhiteBtn->setText(tr("White"));
    m_bgWhiteBtn->setCheckable(true);
    m_bgWhiteBtn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    bgGroup->addButton(m_bgWhiteBtn, 1);
    connect(m_bgWhiteBtn, &QToolButton::clicked, this, [this] { emit backgroundWhiteChanged(true); });
    bgRow->addWidget(m_bgWhiteBtn);
    bgRow->addStretch();
    content->addLayout(bgRow);
    if (QAbstractButton *b = bgGroup->button(1))
        b->setChecked(true); // default = White

    m_renderSection->setContentLayout(content);
    layout->addWidget(m_renderSection);

    showPage(TriangleWindow::Tool::Splat);
}

void ContextPanel::showPage(TriangleWindow::Tool tool)
{
    int index = 0;
    switch (tool) {
    case TriangleWindow::Tool::Splat:   index = 0; break;
    case TriangleWindow::Tool::Flatten: index = 1; break;
    case TriangleWindow::Tool::Smooth:  index = 2; break;
    case TriangleWindow::Tool::Erase:   index = 3; break;
    }
    m_stack->setCurrentIndex(index);
}

void ContextPanel::setActiveColor(const QColor &c)
{
    for (PaletteWidget *p : m_palettes)
        p->setActiveColor(c);
}

void ContextPanel::applySettings(const ProjectSettings &s)
{
    // Silent per-row apply: SliderRow blocks both inner widgets (load must
    // not emit, exactly like the old QSignalBlocker-per-slider path).
    auto setSlider = [](SliderRow *slider, int v) {
        if (!slider)
            return;
        slider->setValueSilent(v);
    };
    auto pct = [](float v) { return int(std::lround(v * 100.0f)); };

    // Brush size is shown on every tool page; keep all of them in sync.
    setSlider(m_sizeSlider, s.brushRadius);
    setSlider(m_flattenSizeSlider, s.brushRadius);
    setSlider(m_smoothSizeSlider, s.brushRadius);
    setSlider(m_eraseSizeSlider, s.brushRadius);
    setSlider(m_hardnessSlider, pct(s.hardness));
    setSlider(m_alphaSlider, s.colorA);
    setActiveColor(QColor(s.colorR, s.colorG, s.colorB, s.colorA));

    // Splats page.
    setSlider(m_depthSlider, s.brushDepth);
    setSlider(m_fillSlider, pct(s.fill));
    setSlider(m_densitySlider, pct(s.density));
    setSlider(m_flowSlider, pct(s.flow));
    setSlider(m_reliefSlider, pct(s.relief));
    setSlider(m_glueSlider, pct(s.glueStrength));
    setSlider(m_dilutionSlider, pct(s.dilution));
    if (m_glueModeCombo) {
        const QSignalBlocker blocker(m_glueModeCombo);
        const int kind = std::max(int(GlueKind::NoGlue), std::min(int(GlueKind::Classic), s.glueKind));
        m_glueModeCombo->setCurrentIndex(kind); // combo order matches GlueKind values (0, 1)
    }
    if (m_glueSection)
        m_glueSection->setVisible(s.glueKind != int(GlueKind::NoGlue));

    // Flatten / Smooth / Erase pages.
    setSlider(m_flattenStrengthSlider, pct(s.flattenStrength));
    setSlider(m_smoothStrengthSlider, pct(s.smoothStrength));
    setSlider(m_smoothFillSlider, pct(s.smoothFill));
    setSlider(m_eraseStrengthSlider, pct(s.eraseStrength));
    setSlider(m_eraseDepthSlider, pct(s.eraseDepth));

    // Rendering + Overlay section.
    if (m_renderGroup) {
        const QSignalBlocker blocker(m_renderGroup);
        if (QAbstractButton *b = m_renderGroup->button(s.renderMode))
            b->setChecked(true);
    }
    if (m_overlayCheck) {
        const QSignalBlocker blocker(m_overlayCheck);
        m_overlayCheck->setChecked(s.overlayOn);
    }
    setSlider(m_overlayAlphaSlider, pct(s.overlayAlpha));
    setSlider(m_lightSlider, pct(s.lightStrength));
    updateLightSliderEnabled(RenderMode(s.renderMode));
    if (m_bgGroup) {
        const QSignalBlocker blocker(m_bgGroup);
        if (m_bgWhiteBtn)
            m_bgWhiteBtn->setChecked(s.bgWhite);
        if (m_bgBlackBtn)
            m_bgBlackBtn->setChecked(!s.bgWhite);
    }

    // Loaded values are the source of truth; no preset button stays selected.
    m_applyingPreset = false;
    clearPresetSelection();
}

void ContextPanel::updateLightSliderEnabled(RenderMode mode)
{
    if (m_lightSlider)
        m_lightSlider->setEnabled(mode == RenderMode::Splat || mode == RenderMode::MatCapColor);
}

void ContextPanel::clearPresetSelection()
{
    if (m_applyingPreset || !m_splatPresetGroup)
        return;
    for (QAbstractButton *b : m_splatPresetGroup->buttons())
        b->setChecked(false);
}

void ContextPanel::retranslateUi()
{
    // Brush control labels (slider rows carry their own labels).
    m_colorLabel->setText(tr("Color"));
    m_sizeSlider->setLabel(tr("Size"));
    m_hardnessSlider->setLabel(tr("Hardness"));
    m_alphaSlider->setLabel(tr("Alpha"));

    // Splat page labels.
    m_depthSlider->setLabel(tr("Depth"));
    m_fillSlider->setLabel(tr("Fill"));
    m_densitySlider->setLabel(tr("Density"));
    m_flowSlider->setLabel(tr("Flow"));
    m_reliefSlider->setLabel(tr("Relief"));

    // Splat slider tooltips.
    m_depthSlider->setToolTip(tr("Depth of the splat cloud (Spray thickness)."));
    m_fillSlider->setToolTip(tr(
        "Splat fill (radius = fill * size, soft-capped at large sizes). Low = dots; "
        "high = solid stroke."));
    m_densitySlider->setToolTip(tr("Splat cloud density (0 = distinct; 100 = fuse/solidify)."));
    m_flowSlider->setToolTip(tr("Ink flow per dab (opacity = alpha * flow)."));
    m_reliefSlider->setToolTip(tr("Paint relief: 0 = smooth surface (disk); high = rounded dab. Applies to new dabs only."));

    m_glueModeLabel->setText(tr("Glue mode"));
    m_glueModeLabel->adjustSize();
    m_glueSlider->setLabel(tr("Glue depth"));
    m_dilutionSlider->setLabel(tr("Dilution"));

    // Glue mode combo items.
    m_glueModeCombo->setItemText(0, tr("No glue"));
    m_glueModeCombo->setItemText(1, tr("With glue"));

    // Glue slider tooltips.
    m_glueSlider->setToolTip(tr("Glue reach: keeps volume near surface longer. Low returns quickly to camera plane."));
    m_dilutionSlider->setToolTip(tr("Glue dilution: 0 = stacks on top (current); high = sinks and densifies existing instead of growing silhouette."));

    // Collapsible sections.
    m_glueSection->retranslateUi();
    m_renderSection->retranslateUi();

    // Splat preset buttons.
    for (int i = 0; i < m_presetButtons.size(); ++i) {
        m_presetButtons[i]->setText(tr(m_presetLabels[i].toLatin1().constData()));
        m_presetButtons[i]->setToolTip(tr(m_presetTips[i].toLatin1().constData()));
    }

    // Splat hint.
    m_splatHintLabel->setText(
        tr("Paints persistent splats (3DGS). Drag to paint; the cloud is emitted on commit. "
           "Tile-based render with alpha-blend (no depth buffer)."));
    m_splatHintLabel->adjustSize();

    // Flatten / Smooth / Erase row labels + slider tooltips.
    m_flattenSizeSlider->setLabel(tr("Size"));
    m_flattenStrengthSlider->setLabel(tr("Strength"));
    m_flattenStrengthSlider->setToolTip(tr("Flatten strength: fraction of distance to plane applied per stroke."));
    m_smoothSizeSlider->setLabel(tr("Size"));
    m_smoothStrengthSlider->setLabel(tr("Strength"));
    m_smoothStrengthSlider->setToolTip(tr("Smooth strength: fraction of the step toward the local plane, applied once per stroke."));
    m_smoothFillSlider->setLabel(tr("Fill"));
    m_smoothFillSlider->setToolTip(tr("Fill: creates new splats where local density is low (0 = off)."));
    m_eraseSizeSlider->setLabel(tr("Size"));
    m_eraseStrengthSlider->setLabel(tr("Strength"));
    m_eraseStrengthSlider->setToolTip(tr("Eraser strength: opacity removed per stroke (scaled by the region feather)."));
    m_eraseDepthSlider->setLabel(tr("Depth"));
    m_eraseDepthSlider->setToolTip(tr("Eraser depth along the view (0 = surface only; 100 = up to ~R inward)."));
    m_overlayAlphaSlider->setLabel(tr("Alpha"));
    m_lightSlider->setLabel(tr("Light"));
    m_lightSlider->setToolTip(tr(
        "Modelling light strength for Diffuse and MatCap color (0 = soft, 100 = high contrast). "
        "Neutral light is a fixed mid/solar reference and is not affected by this slider. "
        "No light always shows the true colour."));

    // Render mode button tooltips.
    for (int i = 0; i < m_renderButtons.size(); ++i) {
        m_renderButtons[i]->setToolTip(tr(m_renderTips[i].toLatin1().constData()));
    }

    // Overlay section.
    m_overlayCheck->setText(tr("Overlay on"));
    m_overlayWhiteBtn->setText(tr("White"));
    m_overlayDarkBtn->setText(tr("Dark"));
    m_overlayPickerBtn->setText(tr("..."));

    // Background.
    m_bgLabel->setText(tr("Background"));
    m_bgLabel->adjustSize();
    m_bgBlackBtn->setText(tr("Black"));
    m_bgWhiteBtn->setText(tr("White"));
}
