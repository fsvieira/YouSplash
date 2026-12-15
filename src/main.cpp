#include "main_window.hpp"
#include "ply_export.hpp"
#include "ui/context_panel.hpp"
#include "ui/layers_panel.hpp"
#include "ui/tool_strip.hpp"

#include <QApplication>
#include <QAction>
#include <QCheckBox>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFrame>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QIcon>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QScrollArea>
#include <QShortcut>
#include <QStandardPaths>
#include <QTranslator>
#include <QVBoxLayout>
#include <QVulkanInstance>
#include <QWidget>

#include <cmath>
#include <filesystem>
#include <functional>
#include <optional>

namespace {

// Close-event filter on the main widget: prompt Save/Discard/Cancel when the
// project is dirty and veto the close on Cancel (or a failed Save).
class ProjectCloseFilter : public QObject
{
public:
    explicit ProjectCloseFilter(QObject *parent = nullptr) : QObject(parent) {}
    std::function<bool()> confirmDiscard;
protected:
    bool eventFilter(QObject *watched, QEvent *event) override
    {
        if (event->type() == QEvent::Close && confirmDiscard)
        {
            if (!confirmDiscard())
            {
                static_cast<QCloseEvent *>(event)->ignore();
                return true;
            }
        }
        return QObject::eventFilter(watched, event);
    }
};

QJsonArray floatArray3(float a, float b, float c)
{
    return QJsonArray{double(a), double(b), double(c)};
}

// Build the metadata JSON stored (opaque to the codec) in a `.yousplash` file.
QByteArray buildProjectMetadataJson(const TriangleWindow &window, const ProjectData &data)
{
    QJsonObject root;
    root[QStringLiteral("activeLayer")] = int(data.activeLayer);
    root[QStringLiteral("nextLayerId")] = int(data.nextLayerId);
    root[QStringLiteral("splatSeed")] = double(data.splatSeed);
    root[QStringLiteral("layerCount")] = int(data.layers.size());

    const QQuaternion q = window.rotation();
    root[QStringLiteral("quat")] =
        QJsonArray{double(q.scalar()), double(q.x()), double(q.y()), double(q.z())};
    root[QStringLiteral("camDist")] = double(window.camDist());
    const QVector3D pan = window.pan();
    root[QStringLiteral("pan")] = floatArray3(pan.x(), pan.y(), pan.z());
    const QVector3D cursor = window.cursorModel();
    root[QStringLiteral("cursor")] = floatArray3(cursor.x(), cursor.y(), cursor.z());
    root[QStringLiteral("sphereVisible")] = window.sphereVisible();
    root[QStringLiteral("tool")] = int(window.tool());
    root[QStringLiteral("glueKind")] = int(window.glueKind());

    const QColor c = window.brushColor();
    QJsonObject brush;
    brush[QStringLiteral("colorRGBA")] =
        QJsonArray{c.red(), c.green(), c.blue(), c.alpha()};
    brush[QStringLiteral("radius")] = window.brushRadius();
    brush[QStringLiteral("alpha")] = window.brushAlpha();
    brush[QStringLiteral("hardness")] = double(window.brushHardness());
    brush[QStringLiteral("depth")] = window.brushDepth();
    brush[QStringLiteral("tip")] = int(window.brushTip());
    root[QStringLiteral("brush")] = brush;

    QJsonObject splat;
    splat[QStringLiteral("density")] = double(window.splatDensity());
    splat[QStringLiteral("fill")] = double(window.splatFill());
    splat[QStringLiteral("flow")] = double(window.splatFlow());
    splat[QStringLiteral("relief")] = double(window.splatRelief());
    splat[QStringLiteral("glueStrength")] = double(window.splatGlueStrength());
    splat[QStringLiteral("dilution")] = double(window.splatDilution());
    root[QStringLiteral("splat")] = splat;

    QJsonObject flatten;
    flatten[QStringLiteral("strength")] = double(window.flattenStrength());
    root[QStringLiteral("flatten")] = flatten;
    QJsonObject smooth;
    smooth[QStringLiteral("strength")] = double(window.smoothStrength());
    smooth[QStringLiteral("fill")] = double(window.smoothFill());
    root[QStringLiteral("smooth")] = smooth;
    QJsonObject erase;
    erase[QStringLiteral("strength")] = double(window.eraseStrength());
    erase[QStringLiteral("depth")] = double(window.eraseDepth());
    root[QStringLiteral("erase")] = erase;

    root[QStringLiteral("renderMode")] = int(window.renderMode());
    root[QStringLiteral("lightStrength")] = double(window.lightStrength());
    QJsonObject overlay;
    overlay[QStringLiteral("on")] = window.overlayOn();
    const QVector3D oc = window.overlayColor();
    overlay[QStringLiteral("color")] = floatArray3(oc.x(), oc.y(), oc.z());
    overlay[QStringLiteral("alpha")] = double(window.overlayAlpha());
    root[QStringLiteral("overlay")] = overlay;
    root[QStringLiteral("bgWhite")] = window.backgroundWhite();

    root[QStringLiteral("kCellSize")] = double(splatcfg::kCellSize);
    root[QStringLiteral("kVoxelSize")] = double(sdfcfg::kVoxelSize);
    root[QStringLiteral("kBrick")] = int(sdfcfg::kBrick);

    return QJsonDocument(root).toJson(QJsonDocument::Compact);
}

// Validate + decode the metadata JSON. Everything must be present, finite
// and in its slider/enum range (files written by this app always satisfy
// this). On failure returns false with an English detail message and leaves
// `out` untouched.
bool parseProjectMetadata(const ProjectData &data, ProjectSettings &out, QString &error)
{
    auto fail = [&error](const char *msg) {
        error = QString::fromLatin1(msg);
        return false;
    };
    if (data.metadataBytes.empty())
        return fail("metadata section is empty");
    const QByteArray json(reinterpret_cast<const char *>(data.metadataBytes.data()),
                          qsizetype(data.metadataBytes.size()));
    QJsonParseError parseErr;
    const QJsonDocument doc = QJsonDocument::fromJson(json, &parseErr);
    if (doc.isNull() || !doc.isObject())
        return fail("metadata is not a JSON object");
    const QJsonObject root = doc.object();

    auto getNumber = [&root](const QString &key, double &v) -> bool {
        const QJsonValue val = root.value(key);
        if (!val.isDouble() || !std::isfinite(val.toDouble()))
            return false;
        v = val.toDouble();
        return true;
    };
    auto getObjectNumber = [](const QJsonObject &obj, const QString &key, double &v) -> bool {
        const QJsonValue val = obj.value(key);
        if (!val.isDouble() || !std::isfinite(val.toDouble()))
            return false;
        v = val.toDouble();
        return true;
    };
    auto getBool = [&root](const QString &key, bool &v) -> bool {
        const QJsonValue val = root.value(key);
        if (!val.isBool())
            return false;
        v = val.toBool();
        return true;
    };
    auto getArray = [&root](const QString &key, QJsonArray &v) -> bool {
        const QJsonValue val = root.value(key);
        if (!val.isArray())
            return false;
        v = val.toArray();
        return true;
    };
    auto inRange = [](double v, double lo, double hi) { return v >= lo && v <= hi; };
    auto isIntegral = [](double v) { return std::floor(v) == v; };

    ProjectSettings s;
    double num = 0.0;

    // Cross-checks against the codec-owned metadata prefix fields.
    if (!getNumber(QStringLiteral("activeLayer"), num) || !isIntegral(num) ||
        num != double(data.activeLayer))
        return fail("activeLayer does not match the project metadata");
    if (!getNumber(QStringLiteral("nextLayerId"), num) || !isIntegral(num) ||
        num != double(data.nextLayerId))
        return fail("nextLayerId does not match the project metadata");
    if (!getNumber(QStringLiteral("splatSeed"), num) || !isIntegral(num) || num < 0.0 ||
        num > 4294967295.0 || num != double(data.splatSeed))
        return fail("splatSeed does not match the project metadata");

    // Grid constants: v2 requires exact equality (future versions migrate).
    if (!getNumber(QStringLiteral("kCellSize"), num) ||
        std::fabs(num - double(splatcfg::kCellSize)) > 1e-6)
        return fail("kCellSize does not match this build");
    if (!getNumber(QStringLiteral("kVoxelSize"), num) ||
        std::fabs(num - double(sdfcfg::kVoxelSize)) > 1e-9)
        return fail("kVoxelSize does not match this build");
    if (!getNumber(QStringLiteral("kBrick"), num) || !isIntegral(num) ||
        num != double(sdfcfg::kBrick))
        return fail("kBrick does not match this build");

    QJsonArray arr;
    if (!getArray(QStringLiteral("quat"), arr) || arr.size() != 4)
        return fail("camera quat is missing or malformed");
    double len2 = 0.0;
    for (int i = 0; i < 4; ++i) {
        if (!arr[i].isDouble() || !std::isfinite(arr[i].toDouble()))
            return fail("camera quat contains a non-finite value");
        s.quat[i] = float(arr[i].toDouble());
        len2 += double(s.quat[i]) * double(s.quat[i]);
    }
    if (len2 <= 1e-12)
        return fail("camera quat is zero");
    if (!getNumber(QStringLiteral("camDist"), num) || !(num > 0.0) || num > 1e6)
        return fail("camera distance is invalid");
    s.camDist = float(num);
    auto getVec3 = [&](const QString &key, float v[3]) -> bool {
        QJsonArray a;
        if (!getArray(key, a) || a.size() != 3)
            return false;
        for (int i = 0; i < 3; ++i) {
            if (!a[i].isDouble() || !std::isfinite(a[i].toDouble()))
                return false;
            v[i] = float(a[i].toDouble());
        }
        return true;
    };
    if (!getVec3(QStringLiteral("pan"), s.pan))
        return fail("camera pan is invalid");
    if (!getVec3(QStringLiteral("cursor"), s.cursor))
        return fail("3D cursor position is invalid");
    if (!getBool(QStringLiteral("sphereVisible"), s.sphereVisible))
        return fail("sphere visibility is invalid");

    if (!getNumber(QStringLiteral("tool"), num) || !isIntegral(num) || !inRange(num, 0, 3))
        return fail("tool is out of range");
    s.tool = int(num);
    // Glue kind: new files carry the int enum "glueKind" (0..2; 2 was the
    // removed film algorithm and loads as Classic). Legacy files carry the
    // bool "glueMode" (true -> Classic, false -> NoGlue); a file with
    // neither key defaults to Classic.
    if (!root.value(QStringLiteral("glueKind")).isUndefined()) {
        if (!getNumber(QStringLiteral("glueKind"), num) || !isIntegral(num) ||
            !inRange(num, 0, 2))
            return fail("glue mode is invalid");
        s.glueKind = int(num) == int(GlueKind::Film) ? int(GlueKind::Classic) : int(num);
    } else if (!root.value(QStringLiteral("glueMode")).isUndefined()) {
        bool legacyGlue = false;
        if (!getBool(QStringLiteral("glueMode"), legacyGlue))
            return fail("glue mode is invalid");
        s.glueKind = legacyGlue ? int(GlueKind::Classic) : int(GlueKind::NoGlue);
    } else {
        s.glueKind = int(GlueKind::Classic);
    }

    const QJsonValue brushVal = root.value(QStringLiteral("brush"));
    if (!brushVal.isObject())
        return fail("brush settings are missing");
    const QJsonObject brush = brushVal.toObject();
    const QJsonValue colorVal = brush.value(QStringLiteral("colorRGBA"));
    if (!colorVal.isArray() || colorVal.toArray().size() != 4)
        return fail("brush color is missing or malformed");
    const QJsonArray colors = colorVal.toArray();
    int rgba[4] = {0, 0, 0, 255};
    for (int i = 0; i < 4; ++i) {
        if (!colors[i].isDouble() || !std::isfinite(colors[i].toDouble()) ||
            !isIntegral(colors[i].toDouble()) || !inRange(colors[i].toDouble(), 0, 255))
            return fail("brush color is out of range");
        rgba[i] = int(colors[i].toDouble());
    }
    s.colorR = rgba[0]; s.colorG = rgba[1]; s.colorB = rgba[2]; s.colorA = rgba[3];
    double hardness = 0, thickness = 0;
    if (!getObjectNumber(brush, QStringLiteral("radius"), num) || !isIntegral(num) ||
        !inRange(num, 1, 50))
        return fail("brush radius is out of range");
    s.brushRadius = int(num);
    if (!getObjectNumber(brush, QStringLiteral("alpha"), num) || !isIntegral(num) ||
        !inRange(num, 0, 255) || int(num) != s.colorA)
        return fail("brush alpha is invalid");
    if (!getObjectNumber(brush, QStringLiteral("hardness"), hardness) || !inRange(hardness, 0, 1))
        return fail("brush hardness is out of range");
    s.hardness = float(hardness);
    // Brush Depth: new files carry the absolute int "depth" (0..100 logical
    // px, Size-independent). Legacy files carry the 0..1 "thickness" fraction
    // of Size; radius was parsed above, so migrate losslessly
    // (depth = clamp(round(2*thickness*radius)) always lands in 0..100).
    // Neither key -> the default (already in `s`).
    if (!brush.value(QStringLiteral("depth")).isUndefined()) {
        if (!getObjectNumber(brush, QStringLiteral("depth"), num) || !isIntegral(num) ||
            !inRange(num, 0, 100))
            return fail("brush depth is out of range");
        s.brushDepth = int(num);
    } else if (!brush.value(QStringLiteral("thickness")).isUndefined()) {
        if (!getObjectNumber(brush, QStringLiteral("thickness"), thickness) ||
            !inRange(thickness, 0, 1))
            return fail("brush thickness is out of range");
        s.brushDepth = splatcfg::legacyThicknessToDepth(float(thickness), s.brushRadius);
    }
    if (!getObjectNumber(brush, QStringLiteral("tip"), num) || !isIntegral(num) ||
        !inRange(num, 0, 2))
        return fail("brush tip is out of range");
    s.tip = int(num);

    const QJsonValue splatVal = root.value(QStringLiteral("splat"));
    if (!splatVal.isObject())
        return fail("splat settings are missing");
    const QJsonObject splat = splatVal.toObject();
    auto splatParam = [&](const char *key, float &dst, double lo, double hi) -> bool {
        double v = 0;
        if (!getObjectNumber(splat, QString::fromLatin1(key), v) || !inRange(v, lo, hi))
            return false;
        dst = float(v);
        return true;
    };
    if (!splatParam("density", s.density, 0, 1) || !splatParam("fill", s.fill, 0.05, 0.70) ||
        !splatParam("flow", s.flow, 0, 1) || !splatParam("relief", s.relief, 0, 1) ||
        !splatParam("glueStrength", s.glueStrength, 0, 2) ||
        !splatParam("dilution", s.dilution, 0, 1))
        return fail("splat settings are out of range");

    auto sectionParam = [&](const char *section, const char *key, float &dst) -> bool {
        const QJsonValue v = root.value(QString::fromLatin1(section));
        if (!v.isObject())
            return false;
        double d = 0;
        if (!getObjectNumber(v.toObject(), QString::fromLatin1(key), d) || !inRange(d, 0, 1))
            return false;
        dst = float(d);
        return true;
    };
    if (!sectionParam("flatten", "strength", s.flattenStrength) ||
        !sectionParam("smooth", "strength", s.smoothStrength) ||
        !sectionParam("smooth", "fill", s.smoothFill) ||
        !sectionParam("erase", "strength", s.eraseStrength) ||
        !sectionParam("erase", "depth", s.eraseDepth))
        return fail("tool settings are out of range");

    if (!getNumber(QStringLiteral("renderMode"), num) || !isIntegral(num) ||
        !inRange(num, 0, 4))
        return fail("render mode is out of range");
    s.renderMode = int(num);

    // Optional key (old files predate the Light slider): absent -> default;
    // present but non-finite/out of [0,1] -> hard failure (strict load).
    if (root.contains(QStringLiteral("lightStrength"))) {
        if (!getNumber(QStringLiteral("lightStrength"), num) || !inRange(num, 0, 1))
            return fail("light strength is out of range");
        s.lightStrength = float(num);
    }

    const QJsonValue overlayVal = root.value(QStringLiteral("overlay"));
    if (!overlayVal.isObject())
        return fail("overlay settings are missing");
    const QJsonObject overlay = overlayVal.toObject();
    if (!overlay.value(QStringLiteral("on")).isBool())
        return fail("overlay toggle is invalid");
    s.overlayOn = overlay.value(QStringLiteral("on")).toBool();
    const QJsonValue ocVal = overlay.value(QStringLiteral("color"));
    if (!ocVal.isArray() || ocVal.toArray().size() != 3)
        return fail("overlay color is missing or malformed");
    for (int i = 0; i < 3; ++i) {
        const double v = ocVal.toArray()[i].toDouble();
        if (!ocVal.toArray()[i].isDouble() || !std::isfinite(v) || !inRange(v, 0, 1))
            return fail("overlay color is out of range");
        s.overlayColor[i] = float(v);
    }
    double oa = 0;
    if (!getObjectNumber(overlay, QStringLiteral("alpha"), oa) || !inRange(oa, 0, 1))
        return fail("overlay alpha is out of range");
    s.overlayAlpha = float(oa);
    if (!getBool(QStringLiteral("bgWhite"), s.bgWhite))
        return fail("background setting is invalid");

    out = s;
    return true;
}

} // namespace

int main(int argc, char *argv[])
{
    QApplication app(argc, argv);
    // Identity: executable/desktop/icon share the `yousplash` basename so
    // Wayland docks and taskbars group the window with the .desktop entry.
    app.setApplicationName(QStringLiteral("yousplash"));
    app.setDesktopFileName(QStringLiteral("yousplash.desktop"));
    app.setWindowIcon(QIcon(QStringLiteral(":/icons/yousplash.png")));

#ifdef YOUSPLASH_PORTABLE
    // Portable build: resolve the relative shader dir next to the executable,
    // regardless of the working directory the app was launched from.
    QDir::setCurrent(QCoreApplication::applicationDirPath());
#endif

    QVulkanInstance inst;
    inst.setApiVersion(QVersionNumber(1, 0, 0));
#ifndef YOUSPLASH_PORTABLE
    // The validation layer is a developer aid; a portable build must not require
    // it to be installed on the target machine.
    inst.setLayers(QByteArrayList() << "VK_LAYER_KHRONOS_validation");
#endif
    if (!inst.create())
        qFatal("Failed to create Vulkan instance: %d", inst.errorCode());

    // Heap-allocated: createWindowContainer() reparents and takes ownership.
    TriangleWindow *window = new TriangleWindow;
    window->setVulkanInstance(&inst);
    window->resize(1024, 768);
    window->setBrushColor(Qt::red);
    window->setBrushRadius(8);

    QWidget *viewContainer = QWidget::createWindowContainer(window);

    auto *toolStrip = new ToolStrip;
    auto *contextPanel = new ContextPanel;
    auto *layersPanel = new LayersPanel;

    // Switching tool updates the window, the context page and the strip highlight.
    auto selectTool = [window, contextPanel, toolStrip](TriangleWindow::Tool tool) {
        window->setTool(tool);
        contextPanel->showPage(tool);
        toolStrip->setActiveTool(tool);
    };
    QObject::connect(toolStrip, &ToolStrip::toolSelected, selectTool);

    // Context panel -> window.
    QObject::connect(contextPanel, &ContextPanel::brushColorChanged,
                     window, &TriangleWindow::setBrushColor);
    QObject::connect(contextPanel, &ContextPanel::brushSizeChanged,
                     window, &TriangleWindow::setBrushRadius);
    QObject::connect(contextPanel, &ContextPanel::brushHardnessChanged,
                     window, &TriangleWindow::setBrushHardness);
    QObject::connect(contextPanel, &ContextPanel::brushDepthChanged,
                     window, &TriangleWindow::setBrushDepth);
    QObject::connect(contextPanel, &ContextPanel::brushAlphaChanged,
                     window, &TriangleWindow::setBrushAlpha);
    QObject::connect(contextPanel, &ContextPanel::splatDensityChanged,
                     window, &TriangleWindow::setSplatDensity);
    QObject::connect(contextPanel, &ContextPanel::splatFillChanged,
                     window, &TriangleWindow::setSplatFill);
    QObject::connect(contextPanel, &ContextPanel::splatFlowChanged,
                     window, &TriangleWindow::setSplatFlow);
    QObject::connect(contextPanel, &ContextPanel::splatReliefChanged,
                     window, &TriangleWindow::setSplatRelief);
    QObject::connect(contextPanel, &ContextPanel::splatGlueChanged,
                     window, &TriangleWindow::setSplatGlueStrength);
    QObject::connect(contextPanel, &ContextPanel::splatDilutionChanged,
                     window, &TriangleWindow::setSplatDilution);
    QObject::connect(contextPanel, &ContextPanel::flattenStrengthChanged,
                     window, &TriangleWindow::setFlattenStrength);
    QObject::connect(contextPanel, &ContextPanel::smoothStrengthChanged,
                     window, &TriangleWindow::setSmoothStrength);
    QObject::connect(contextPanel, &ContextPanel::smoothFillChanged,
                     window, &TriangleWindow::setSmoothFill);
    QObject::connect(contextPanel, &ContextPanel::eraseStrengthChanged,
                     window, &TriangleWindow::setEraseStrength);
    QObject::connect(contextPanel, &ContextPanel::eraseDepthChanged,
                     window, &TriangleWindow::setEraseDepth);
    QObject::connect(contextPanel, &ContextPanel::glueModeChanged,
                     window, &TriangleWindow::setGlueKind);
    QObject::connect(contextPanel, &ContextPanel::renderModeChanged,
                     window, &TriangleWindow::setRenderMode);
    QObject::connect(contextPanel, &ContextPanel::lightStrengthChanged,
                     window, &TriangleWindow::setLightStrength);
    QObject::connect(contextPanel, &ContextPanel::overlayToggled,
                     window, &TriangleWindow::setOverlay);
    QObject::connect(contextPanel, &ContextPanel::overlayColorChanged,
                     window, &TriangleWindow::setOverlayColor);
    QObject::connect(contextPanel, &ContextPanel::overlayAlphaChanged,
                     window, &TriangleWindow::setOverlayAlpha);
    QObject::connect(contextPanel, &ContextPanel::backgroundWhiteChanged,
                     window, &TriangleWindow::setBackgroundWhite);

    // Window -> context panel (keep the palette's active swatch in sync).
    QObject::connect(window, &TriangleWindow::brushColorChanged,
                     contextPanel, &ContextPanel::setActiveColor);

    // Layers panel <-> window. The panel only requests; the window mutates the
    // renderer and re-emits layersChanged, which drives the refresh (the renderer
    // remains the single source of truth).
    auto refreshLayers = [window, layersPanel]() {
        QStringList names;
        QList<bool> visible;
        QList<bool> hit;
        const int n = window->layerCount();
        for (int i = 0; i < n; ++i) {
            names << window->layerName(i);
            visible << window->layerVisible(i);
            hit << window->layerHit(i);
        }
        layersPanel->refresh(names, visible, hit, window->activeLayerIndex());
    };
    QObject::connect(layersPanel, &LayersPanel::addRequested, window, &TriangleWindow::addLayer);
    QObject::connect(layersPanel, &LayersPanel::removeRequested, window,
                     &TriangleWindow::removeLayer);
    QObject::connect(layersPanel, &LayersPanel::moveRequested, window, &TriangleWindow::moveLayer);
    QObject::connect(layersPanel, &LayersPanel::visibilityChanged, window,
                     &TriangleWindow::setLayerVisible);
    QObject::connect(layersPanel, &LayersPanel::hitChanged, window, &TriangleWindow::setLayerHit);
    QObject::connect(layersPanel, &LayersPanel::activeChanged, window,
                     &TriangleWindow::setActiveLayer);
    QObject::connect(layersPanel, &LayersPanel::renameChanged, window,
                     &TriangleWindow::renameLayer);
    QObject::connect(window, &TriangleWindow::layersChanged, layersPanel, refreshLayers);

    QWidget mainWindow;
    auto *menuBar = new QMenuBar(&mainWindow);
    auto *fileMenu = menuBar->addMenu(QCoreApplication::tr("File"));

    // Translations submenu: English (no translator) / Português (qm loaded).
    auto *transMenu = fileMenu->addMenu(QCoreApplication::tr("Translations"));
    auto *enAction = transMenu->addAction(QCoreApplication::tr("English"));
    auto *ptAction = transMenu->addAction(QCoreApplication::tr("Português"));

    // --- i18n: QTranslator for runtime language switching ------------------
    QTranslator translator;
    auto applyLanguage = [&](const QString &qmFile) {
        app.removeTranslator(&translator);
        bool ok = false;
        if (!qmFile.isEmpty())
            ok = translator.load(qmFile);
        if (!qmFile.isEmpty() && ok)
            app.installTranslator(&translator);
        toolStrip->retranslateUi();
        contextPanel->retranslateUi();
        layersPanel->retranslateUi();
    };

    QObject::connect(enAction, &QAction::triggered, [&]() {
        applyLanguage(QString());
    });
    QObject::connect(ptAction, &QAction::triggered, [&]() {
        applyLanguage(QStringLiteral(":/yousplash_pt.qm"));
    });

    // --- Project files (.yousplash): Save / Save As / Open / New ----------------
    const auto projectFilter =
        QCoreApplication::tr("YouSplash project (*.yousplash);;All files (*)");
    auto updateProjectTitle = [&mainWindow, window]() {
        const QString path = window->projectPath();
        const QString name = path.isEmpty() ? QCoreApplication::tr("Untitled")
                                            : QFileInfo(path).fileName();
        mainWindow.setWindowTitle(
            QCoreApplication::tr("YouSplash — %1%2").arg(name, window->projectDirty() ? QStringLiteral("*") : QString()));
    };
    QObject::connect(window, &TriangleWindow::projectStateChanged, &mainWindow,
                     [&updateProjectTitle](const QString &, bool) { updateProjectTitle(); });

    auto defaultDialogDir = [window]() -> QString {
        const QString path = window->projectPath();
        if (!path.isEmpty())
            return QFileInfo(path).absolutePath();
        const QString home = QStandardPaths::writableLocation(QStandardPaths::HomeLocation);
        return home.isEmpty() ? QStringLiteral(".") : home;
    };

    std::function<QString()> promptSaveAsPath =
        [&mainWindow, &defaultDialogDir, &projectFilter]() -> QString {
        QString chosen = QFileDialog::getSaveFileName(
            &mainWindow, QCoreApplication::tr("Save project"),
            QDir(defaultDialogDir()).filePath(QStringLiteral("Untitled.yousplash")), projectFilter);
        if (chosen.isEmpty())
            return chosen;
        if (!chosen.toLower().endsWith(QStringLiteral(".yousplash")))
            chosen += QStringLiteral(".yousplash");
        return chosen;
    };

    std::function<bool(const QString &)> saveProjectToPath =
        [&mainWindow, window](const QString &path) -> bool {
        const QString absPath = QFileInfo(path).absoluteFilePath();
        bool ok = false;
        QString detail;
        {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            ProjectData data = window->collectProjectData();
            const QByteArray json = buildProjectMetadataJson(*window, data);
            data.metadataBytes.assign(json.begin(), json.end());
            const std::vector<uint8_t> bytes = serializeProject(data);

            // Atomic save: write + close a temp file in the target directory,
            // then rename over the destination (previous file intact on failure).
            const QString tmpPath = absPath + QStringLiteral(".tmp");
            QFile tmpFile(tmpPath);
            if (!tmpFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
            {
                detail = tmpFile.errorString();
            }
            else
            {
                const qint64 written =
                    tmpFile.write(reinterpret_cast<const char *>(bytes.data()),
                                  qsizetype(bytes.size()));
                const bool flushed = written == qsizetype(bytes.size()) && tmpFile.flush();
                tmpFile.close();
                const bool closedOk = tmpFile.error() == QFileDevice::NoError;
                if (!flushed || !closedOk)
                {
                    detail = tmpFile.errorString();
                    QFile::remove(tmpPath);
                }
                else
                {
                    std::error_code ec;
                    std::filesystem::rename(std::filesystem::path(tmpPath.toStdString()),
                                            std::filesystem::path(absPath.toStdString()), ec);
                    if (ec)
                    {
                        detail = QString::fromStdString(ec.message());
                        QFile::remove(tmpPath);
                    }
                    else
                        ok = true;
                }
            }
            QApplication::restoreOverrideCursor();
        }
        if (!ok)
        {
            QMessageBox::critical(
                &mainWindow, QCoreApplication::tr("Failed to save project"),
                QCoreApplication::tr("Could not write the project file. The previous file (if any) "
                                     "was left unchanged.") +
                    QStringLiteral("\n\n") + detail);
            return false;
        }
        window->setProjectPath(absPath);
        return true;
    };

    // --- PLY export (3DGS): visible splats only, not a project save ----------
    const auto plyFilter = QCoreApplication::tr("PLY gaussian splat (*.ply)");

    // Export-session options dialog (bake unchecked / raw colour by default,
    // profile compensation checked; never persisted in the project or
    // ProjectSettings). Rz(180 deg) orientation for the standard
    // PLY/SuperSplat convention is always applied and only explained here.
    // Cancel -> no file dialog, no file.
    std::function<std::optional<PlyExportOptions>()> promptExportPlyOptions =
        [&mainWindow]() -> std::optional<PlyExportOptions> {
        QDialog dialog(&mainWindow);
        dialog.setWindowTitle(QCoreApplication::tr("Export PLY…"));
        auto *layout = new QVBoxLayout(&dialog);
        auto *bakeCheck =
            new QCheckBox(QCoreApplication::tr("Bake shading/AO into colour"), &dialog);
        bakeCheck->setChecked(false);
        auto *profileCheck =
            new QCheckBox(QCoreApplication::tr("Compensate splat alpha profile"), &dialog);
        profileCheck->setChecked(true);
        auto *caption = new QLabel(
            QCoreApplication::tr("Orientation for the standard PLY convention "
                                 "(SuperSplat) is applied automatically. Without "
                                 "baked shading, colour is exported raw for "
                                 "engines that apply their own lighting."),
            &dialog);
        caption->setWordWrap(true);
        auto *buttons = new QDialogButtonBox(
            QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
        QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        layout->addWidget(bakeCheck);
        layout->addWidget(profileCheck);
        layout->addWidget(caption);
        layout->addWidget(buttons);
        if (dialog.exec() != QDialog::Accepted)
            return std::nullopt;
        PlyExportOptions options;
        options.bakeShading = bakeCheck->isChecked();
        options.compensateProfile = profileCheck->isChecked();
        return options;
    };

    std::function<QString()> promptExportPlyPath =
        [&mainWindow, window, &defaultDialogDir, &plyFilter]() -> QString {
        QString defaultName = QStringLiteral("Untitled.ply");
        const QString projPath = window->projectPath();
        if (!projPath.isEmpty())
        {
            const QString base = QFileInfo(projPath).baseName();
            if (!base.isEmpty())
                defaultName = base + QStringLiteral(".ply");
        }
        QString chosen = QFileDialog::getSaveFileName(
            &mainWindow, QCoreApplication::tr("Export PLY…"),
            QDir(defaultDialogDir()).filePath(defaultName), plyFilter);
        if (chosen.isEmpty())
            return chosen;
        if (!chosen.toLower().endsWith(QStringLiteral(".ply")))
            chosen += QStringLiteral(".ply");
        return chosen;
    };

    std::function<bool(const QString &, const std::vector<Splat> &, const PlyExportOptions &)>
        exportPlyToPath =
            [&mainWindow](const QString &path, const std::vector<Splat> &visible,
                          const PlyExportOptions &options) -> bool {
        const QString absPath = QFileInfo(path).absoluteFilePath();
        bool ok = false;
        QString detail;
        {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            const std::vector<uint8_t> bytes = serializePly(visible, options);

            // Atomic save: write + close a temp file in the target directory,
            // then rename over the destination (previous file intact on failure).
            const QString tmpPath = absPath + QStringLiteral(".tmp");
            QFile tmpFile(tmpPath);
            if (!tmpFile.open(QIODevice::WriteOnly | QIODevice::Truncate))
            {
                detail = tmpFile.errorString();
            }
            else
            {
                const qint64 written =
                    tmpFile.write(reinterpret_cast<const char *>(bytes.data()),
                                  qsizetype(bytes.size()));
                const bool flushed = written == qsizetype(bytes.size()) && tmpFile.flush();
                tmpFile.close();
                const bool closedOk = tmpFile.error() == QFileDevice::NoError;
                if (!flushed || !closedOk)
                {
                    detail = tmpFile.errorString();
                    QFile::remove(tmpPath);
                }
                else
                {
                    std::error_code ec;
                    std::filesystem::rename(std::filesystem::path(tmpPath.toStdString()),
                                            std::filesystem::path(absPath.toStdString()), ec);
                    if (ec)
                    {
                        detail = QString::fromStdString(ec.message());
                        QFile::remove(tmpPath);
                    }
                    else
                        ok = true;
                }
            }
            QApplication::restoreOverrideCursor();
        }
        if (!ok)
        {
            QMessageBox::critical(
                &mainWindow, QCoreApplication::tr("Failed to export PLY"),
                QCoreApplication::tr("Could not write the PLY file. The previous file (if any) "
                                     "was left unchanged.") +
                    QStringLiteral("\n\n") + detail);
            return false;
        }
        // Not a project save: project path, dirty state and title are untouched.
        return true;
    };

    std::function<bool()> saveProject = [&window, &promptSaveAsPath, &saveProjectToPath]() -> bool {
        QString path = window->projectPath();
        if (path.isEmpty())
            path = promptSaveAsPath();
        if (path.isEmpty())
            return false;
        return saveProjectToPath(path);
    };

    std::function<bool()> confirmDiscardIfDirty = [&mainWindow, window, &saveProject]() -> bool {
        if (!window->projectDirty())
            return true;
        QMessageBox box(&mainWindow);
        box.setWindowTitle(QCoreApplication::tr("Unsaved changes"));
        box.setText(QCoreApplication::tr("The current project has unsaved changes."));
        box.setInformativeText(
            QCoreApplication::tr("Do you want to save them before continuing?"));
        box.setIcon(QMessageBox::Question);
        box.setStandardButtons(QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
        box.setDefaultButton(QMessageBox::Save);
        const int result = box.exec();
        if (result == int(QMessageBox::Save))
            return saveProject(); // a failed save aborts the pending operation
        return result == int(QMessageBox::Discard);
    };

    std::function<bool(const QString &)> loadProjectFromPath =
        [&mainWindow, window, &selectTool, contextPanel, &refreshLayers](const QString &path) -> bool {
        const QString absPath = QFileInfo(path).absoluteFilePath();
        ProjectData data;
        ProjectSettings settings;
        QString errorText;
        QString detail;
        bool ok = false;
        {
            QApplication::setOverrideCursor(Qt::WaitCursor);
            QFile file(absPath);
            if (!file.open(QIODevice::ReadOnly))
            {
                detail = file.errorString();
                errorText = QCoreApplication::tr("Failed to open project");
            }
            else
            {
                const QByteArray content = file.readAll();
                if (file.error() != QFileDevice::NoError)
                {
                    detail = file.errorString();
                    errorText = QCoreApplication::tr("Failed to open project");
                }
                else
                {
                    ProjectErrorInfo codecError;
                    const bool decoded = deserializeProject(
                        std::span<const uint8_t>(
                            reinterpret_cast<const uint8_t *>(content.constData()),
                            size_t(content.size())),
                        data, codecError);
                    if (!decoded)
                    {
                        detail = QString::fromStdString(codecError.message);
                        switch (codecError.code)
                        {
                        case ProjectError::UnsupportedVersion:
                            errorText = QCoreApplication::tr(
                                "This project has an unsupported file format version.");
                            break;
                        case ProjectError::BadMagic:
                            errorText = QCoreApplication::tr("This file is not a YouSplash project.");
                            break;
                        case ProjectError::BadHeaderCrc:
                        case ProjectError::BadSectionCrc:
                            errorText = QCoreApplication::tr(
                                "The project file is corrupted (checksum mismatch).");
                            break;
                        case ProjectError::Truncated:
                            errorText = QCoreApplication::tr(
                                "The project file is truncated or incomplete.");
                            break;
                        default:
                            errorText = QCoreApplication::tr(
                                "The project file contains invalid data.");
                            break;
                        }
                    }
                    else if (!parseProjectMetadata(data, settings, detail))
                    {
                        errorText = QCoreApplication::tr(
                            "The project file contains invalid settings.");
                    }
                    else
                        ok = true;
                }
            }
            QApplication::restoreOverrideCursor();
        }
        if (!ok)
        {
            QMessageBox::critical(&mainWindow, QCoreApplication::tr("Failed to open project"),
                                  errorText + QStringLiteral("\n\n") + detail);
            return false;
        }
        // Full success only now: swap layers/settings (transactional inside).
        if (!window->applyProjectData(data, settings))
        {
            QMessageBox::critical(&mainWindow, QCoreApplication::tr("Failed to open project"),
                                  QCoreApplication::tr("The project file contains invalid data."));
            return false;
        }
        selectTool(TriangleWindow::Tool(settings.tool));
        contextPanel->applySettings(settings);
        refreshLayers();
        // Any dirty marks from the programmatic apply are cleared by the new
        // path, leaving the loaded project clean.
        window->setProjectPath(absPath);
        return true;
    };

    auto *openProjectAction = fileMenu->addAction(QCoreApplication::tr("Open…"));
    openProjectAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_O));
    QObject::connect(openProjectAction, &QAction::triggered, &mainWindow,
                     [&mainWindow, &defaultDialogDir, &projectFilter, &confirmDiscardIfDirty,
                      &loadProjectFromPath]() {
        if (!confirmDiscardIfDirty())
            return;
        const QString chosen = QFileDialog::getOpenFileName(
            &mainWindow, QCoreApplication::tr("Open project"), defaultDialogDir(), projectFilter);
        if (!chosen.isEmpty())
            loadProjectFromPath(chosen);
    });

    auto *saveAction = fileMenu->addAction(QCoreApplication::tr("Save"));
    saveAction->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_S));
    QObject::connect(saveAction, &QAction::triggered, &mainWindow,
                     [&saveProject]() { saveProject(); });

    auto *saveAsAction = fileMenu->addAction(QCoreApplication::tr("Save As…"));
    saveAsAction->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+S")));
    QObject::connect(saveAsAction, &QAction::triggered, &mainWindow,
                     [&promptSaveAsPath, &saveProjectToPath]() {
        const QString path = promptSaveAsPath();
        if (!path.isEmpty())
            saveProjectToPath(path);
    });

    auto *exportPlyAction = fileMenu->addAction(QCoreApplication::tr("Export PLY…"));
    QObject::connect(exportPlyAction, &QAction::triggered, &mainWindow,
                     [window, &mainWindow, &promptExportPlyOptions, &promptExportPlyPath,
                      &exportPlyToPath]() {
        const std::vector<Splat> visible = collectVisibleSplatsForPly(window->layers());
        if (visible.empty())
        {
            QMessageBox::warning(&mainWindow, QCoreApplication::tr("Export PLY…"),
                                   QCoreApplication::tr("No visible splats to export"));
            return;
        }
        // Empty-set warning first (above); options dialog before file
        // selection. Cancelling either stage creates no file.
        const std::optional<PlyExportOptions> options = promptExportPlyOptions();
        if (!options)
            return;
        const QString path = promptExportPlyPath();
        if (!path.isEmpty())
            exportPlyToPath(path, visible, *options);
    });

    auto *newProject = fileMenu->addAction(QCoreApplication::tr("New project"));
    newProject->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_N));
    QObject::connect(newProject, &QAction::triggered, &mainWindow,
                     [window, &confirmDiscardIfDirty]() {
        if (!confirmDiscardIfDirty())
            return;
        window->clearCanvas();
        window->setProjectPath(QString()); // fresh untitled project, clean
    });

    // Close guard: prompt when dirty instead of losing unsaved work.
    auto *closeFilter = new ProjectCloseFilter(&mainWindow);
    closeFilter->confirmDiscard = confirmDiscardIfDirty;
    mainWindow.installEventFilter(closeFilter);

    // The initial brush setup above marked the project dirty; a fresh launch
    // starts clean and untitled.
    window->clearProjectDirty();
    updateProjectTitle();

    auto *mainLayout = new QVBoxLayout(&mainWindow);
    mainLayout->setContentsMargins(0, 0, 0, 0);
    mainLayout->setSpacing(0);
    mainLayout->addWidget(menuBar, 0);

    auto *contentLayout = new QHBoxLayout;
    contentLayout->setContentsMargins(0, 0, 0, 0);
    contentLayout->setSpacing(0);
    contentLayout->addWidget(toolStrip, 0);
    contentLayout->addWidget(viewContainer, 1);

    // Right column: the layers panel sits above the per-tool context panel.
    auto *rightColumn = new QWidget;
    auto *rightLayout = new QVBoxLayout(rightColumn);
    rightLayout->setContentsMargins(0, 0, 0, 0);
    rightLayout->setSpacing(0);
    rightLayout->addWidget(layersPanel, 0);
    rightLayout->addWidget(contextPanel, 1);

    // The stacked panels are tall (the context panel alone needs >900 px); wrapping
    // them in a scroll area keeps the window's minimum height small so it stays
    // resizable/maximizable (otherwise the combined minimum can exceed the screen
    // and the window manager drops the maximize button). The panels scroll when
    // the window is shorter than their natural height.
    auto *rightScroll = new QScrollArea;
    rightScroll->setWidgetResizable(true);
    rightScroll->setFrameShape(QFrame::NoFrame);
    rightScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    rightScroll->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
    rightScroll->setWidget(rightColumn);
    rightScroll->setMinimumWidth(rightColumn->minimumSizeHint().width());
    contentLayout->addWidget(rightScroll, 0);
    mainLayout->addLayout(contentLayout, 1);

    mainWindow.resize(1280, 800);
    mainWindow.show();

    // Populate the layer list from the (default single-layer) renderer state.
    refreshLayers();

    // Q: toggle the navigation sphere (focus-independent).
    auto *qSphere = new QShortcut(QKeySequence(Qt::Key_Q), &mainWindow);
    QObject::connect(qSphere, &QShortcut::activated, window,
                     &TriangleWindow::toggleSphere);

    return app.exec();
}
