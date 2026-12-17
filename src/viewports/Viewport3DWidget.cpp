#include "Viewport3DWidget.h"

#include <QButtonGroup>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMatrix3x3>
#include <QMouseEvent>
#include <QPainter>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QtMath>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

namespace {

QColor colorForFaceTag(int faceId)
{
    static const QColor kPalette[] = {
        QColor("#f97316"), // Tag 1: inlet / orange
        QColor("#38bdf8"), // Tag 2: outlet / cyan
        QColor("#22c55e"), // Tag 3: wall / green
        QColor("#4ea8de"), // Tag 4: wall / blue
        QColor("#eab308"), // Tag 5: wall / gold
        QColor("#a855f7"), // Tag 6: wall / purple
        QColor("#14b8a6")  // Tag 7+: teal
    };
    const int idx = std::max(0, faceId - 1) % 7;
    return kPalette[idx];
}

const char* kTriVertexShader = R"GLSL(
#version 120
attribute vec3 aPos;
attribute vec3 aNormal;
attribute vec3 aColor;
attribute float aStress;
attribute float aQuality;

uniform mat4 uMvp;
uniform mat4 uView;
uniform float uPostMode;
uniform float uDeformTime;
uniform float uCustomMesh;

varying vec3 vLocalPos;
varying vec3 vViewNormal;
varying vec3 vColor;
varying float vStress;
varying float vQuality;

void main()
{
    vec3 p = aPos;
    if (uPostMode > 0.5 && p.x < -1.3) {
        float factor = (uCustomMesh > 0.5) ? 0.12 : 0.34;
        float crush = uDeformTime * (-1.3 - p.x) * factor;
        p.x += crush;
        p.z += crush * 0.16;
    }
    vLocalPos = p;
    vViewNormal = mat3(uView) * aNormal;
    vColor = aColor;
    vStress = aStress;
    vQuality = aQuality;
    gl_Position = uMvp * vec4(p, 1.0);
}
)GLSL";

const char* kTriFragmentShader = R"GLSL(
#version 120
uniform float uPostMode;
uniform float uQualityMode;
uniform float uDeformTime;
uniform float uClipEnabled;
uniform float uClipY;
uniform float uAlpha;

varying vec3 vLocalPos;
varying vec3 vViewNormal;
varying vec3 vColor;
varying float vStress;
varying float vQuality;

vec3 heatmapColor(float value, float maxScale)
{
    float t = clamp(value / max(1e-6, maxScale), 0.0, 1.0);
    if (t < 0.25)
        return vec3(0.0, t / 0.25, 1.0);
    if (t < 0.50)
        return vec3(0.0, 1.0, 1.0 - (t - 0.25) / 0.25);
    if (t < 0.75)
        return vec3((t - 0.50) / 0.25, 1.0, 0.0);
    return vec3(1.0, 1.0 - (t - 0.75) / 0.25, 0.0);
}

void main()
{
    if (uClipEnabled > 0.5 && vLocalPos.y > uClipY)
        discard;

    vec3 baseCol = vColor;
    if (uPostMode > 0.5) {
        float dynamicStress = vStress * (0.25 + 0.85 * uDeformTime);
        baseCol = heatmapColor(dynamicStress, 225.0);
    } else if (uQualityMode > 0.5) {
        baseCol = heatmapColor(vQuality, 1.0);
    }

    vec3 n = normalize(vViewNormal);
    if (!gl_FrontFacing)
        n = -n;

    vec3 keyDir = normalize(vec3(0.45, 0.75, 0.65));
    vec3 fillDir = normalize(vec3(-0.60, -0.35, 0.45));
    float diffKey = max(dot(n, keyDir), 0.0);
    float diffFill = max(dot(n, fillDir), 0.0);
    vec3 halfVec = normalize(keyDir + vec3(0.0, 0.0, 1.0));
    float spec = pow(max(dot(n, halfVec), 0.0), 28.0);

    float lightIntensity = 0.34 + 0.58 * diffKey + 0.22 * diffFill;
    vec3 shaded = baseCol * lightIntensity + vec3(0.14) * spec;
    gl_FragColor = vec4(clamp(shaded, 0.0, 1.0), uAlpha);
}
)GLSL";

const char* kLineVertexShader = R"GLSL(
#version 120
attribute vec3 aPos;
attribute float aStress;

uniform mat4 uMvp;
uniform float uPostMode;
uniform float uDeformTime;
uniform float uCustomMesh;

varying vec3 vLocalPos;

void main()
{
    vec3 p = aPos;
    if (uPostMode > 0.5 && p.x < -1.3) {
        float factor = (uCustomMesh > 0.5) ? 0.12 : 0.34;
        float crush = uDeformTime * (-1.3 - p.x) * factor;
        p.x += crush;
        p.z += crush * 0.16;
    }
    vLocalPos = p;
    gl_Position = uMvp * vec4(p, 1.0);
}
)GLSL";

const char* kLineFragmentShader = R"GLSL(
#version 120
uniform vec4 uLineColor;
uniform float uClipEnabled;
uniform float uClipY;

varying vec3 vLocalPos;

void main()
{
    if (uClipEnabled > 0.5 && vLocalPos.y > uClipY)
        discard;
    gl_FragColor = uLineColor;
}
)GLSL";

uint64_t canonicalEdgeKey(int a, int b)
{
    const uint32_t u0 = static_cast<uint32_t>(std::min(a, b));
    const uint32_t u1 = static_cast<uint32_t>(std::max(a, b));
    return (static_cast<uint64_t>(u0) << 32) | u1;
}

} // namespace

void Viewport3DWidget::appendBox(
    std::vector<QVector3D>& verts,
    std::vector<FacePoly>& faces,
    const QVector3D& minP,
    const QVector3D& maxP,
    const QColor& color,
    int compId,
    double stress)
{
    const int base = static_cast<int>(verts.size());
    verts.push_back({minP.x(), minP.y(), minP.z()});
    verts.push_back({maxP.x(), minP.y(), minP.z()});
    verts.push_back({maxP.x(), maxP.y(), minP.z()});
    verts.push_back({minP.x(), maxP.y(), minP.z()});
    verts.push_back({minP.x(), minP.y(), maxP.z()});
    verts.push_back({maxP.x(), minP.y(), maxP.z()});
    verts.push_back({maxP.x(), maxP.y(), maxP.z()});
    verts.push_back({minP.x(), maxP.y(), maxP.z()});

    const int quads[6][4] = {
        {0, 1, 2, 3},
        {4, 5, 6, 7},
        {0, 1, 5, 4},
        {2, 3, 7, 6},
        {0, 3, 7, 4},
        {1, 2, 6, 5}
    };
    for (const auto& q : quads)
        faces.push_back({4, {base + q[0], base + q[1], base + q[2], base + q[3]}, color, compId, stress});
}

Viewport3DWidget::Viewport3DWidget(Mode mode, const QString& title, QWidget* parent)
    : QOpenGLWidget(parent)
    , m_mode(mode)
    , m_title(title)
{
    setMinimumSize(180, 140);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setMouseTracking(true);
    buildTruckAssembly();
    createFloatingToolbars();
}

Viewport3DWidget::~Viewport3DWidget()
{
    if (!m_glInitialized)
        return;
    makeCurrent();
    m_triVbo.destroy();
    m_wireVbo.destroy();
    m_beamVbo.destroy();
    m_freeEdgeVbo.destroy();
    m_nonManifoldVbo.destroy();
    m_triShader.reset();
    m_lineShader.reset();
    doneCurrent();
}

void Viewport3DWidget::buildTruckAssembly()
{
    m_usingCustomMesh = false;
    m_modelCenter = {0.0, 0.0, 0.0};
    m_normScale = 1.0;
    m_vertices.clear();
    m_faces.clear();
    m_edges.clear();
    m_freeEdges.clear();
    m_nonManifoldEdges.clear();
    m_vertexQuality.clear();

    appendBox(m_vertices, m_faces, {-2.6f, -0.75f, -0.35f}, {2.6f, 0.75f, -0.10f}, QColor("#4ea8de"), 1, 140.0);
    appendBox(m_vertices, m_faces, {-2.95f, -0.82f, -0.38f}, {-2.60f, 0.82f, -0.02f}, QColor("#f97316"), 2, 495.0);
    appendBox(m_vertices, m_faces, {-2.55f, -0.78f, -0.08f}, {-1.45f, 0.78f, 0.42f}, QColor("#eab308"), 3, 310.0);
    appendBox(m_vertices, m_faces, {-1.45f, -0.80f, -0.08f}, {-0.25f, 0.80f, 1.15f}, QColor("#22c55e"), 4, 185.0);
    appendBox(m_vertices, m_faces, {-1.42f, -0.70f, 0.45f}, {-0.95f, 0.70f, 1.05f}, QColor("#38bdf8"), 5, 95.0);
    appendBox(m_vertices, m_faces, {-0.15f, -0.85f, -0.08f}, {2.55f, 0.85f, 0.82f}, QColor("#ef4444"), 6, 45.0);
    appendBox(m_vertices, m_faces, {-2.10f, -0.90f, -0.68f}, {-1.50f, -0.68f, -0.18f}, QColor("#94a3b8"), 7, 120.0);
    appendBox(m_vertices, m_faces, {-2.10f, 0.68f, -0.68f}, {-1.50f, 0.90f, -0.18f}, QColor("#94a3b8"), 8, 120.0);
    appendBox(m_vertices, m_faces, {1.45f, -0.90f, -0.68f}, {2.05f, -0.68f, -0.18f}, QColor("#94a3b8"), 9, 60.0);
    appendBox(m_vertices, m_faces, {1.45f, 0.68f, -0.68f}, {2.05f, 0.90f, -0.18f}, QColor("#94a3b8"), 10, 60.0);

    m_gpuDirty = true;
}

void Viewport3DWidget::normalizeVertices(const std::vector<std::array<double, 3>>& points)
{
    m_vertices.clear();
    if (points.empty())
        return;

    std::array<double, 3> minP = points[0];
    std::array<double, 3> maxP = points[0];
    for (const auto& pt : points) {
        for (int k = 0; k < 3; ++k) {
            minP[k] = std::min(minP[k], pt[k]);
            maxP[k] = std::max(maxP[k], pt[k]);
        }
    }

    m_modelCenter = {
        0.5 * (minP[0] + maxP[0]),
        0.5 * (minP[1] + maxP[1]),
        0.5 * (minP[2] + maxP[2])
    };
    const double maxSpan = std::max({
        1e-6,
        maxP[0] - minP[0],
        maxP[1] - minP[1],
        maxP[2] - minP[2]
    });
    m_normScale = 5.6 / maxSpan;

    m_vertices.reserve(points.size());
    for (const auto& pt : points) {
        m_vertices.emplace_back(
            static_cast<float>((pt[0] - m_modelCenter[0]) * m_normScale),
            static_cast<float>((pt[1] - m_modelCenter[1]) * m_normScale),
            static_cast<float>((pt[2] - m_modelCenter[2]) * m_normScale));
    }
}

void Viewport3DWidget::setSurfaceMesh(
    const std::vector<std::array<double, 3>>& points,
    const std::vector<std::array<int, 3>>& triangles,
    const std::vector<int>& faceIds)
{
    setSurfaceElements(points, triangles, faceIds, {}, {});
}

void Viewport3DWidget::setSurfaceElements(
    const std::vector<std::array<double, 3>>& points,
    const std::vector<std::array<int, 3>>& triangles,
    const std::vector<int>& triFaceIds,
    const std::vector<std::array<int, 4>>& quads,
    const std::vector<int>& quadFaceIds)
{
    if (points.empty() || (triangles.empty() && quads.empty()))
        return;

    m_usingCustomMesh = true;
    m_faces.clear();
    m_edges.clear();
    m_freeEdges.clear();
    m_nonManifoldEdges.clear();
    m_vertexQuality.clear();
    normalizeVertices(points);

    m_faces.reserve(triangles.size() + quads.size());
    for (size_t i = 0; i < triangles.size(); ++i) {
        const int faceId = (i < triFaceIds.size()) ? triFaceIds[i] : 1;
        const auto& tri = triangles[i];
        const QVector3D c = (m_vertices[tri[0]] + m_vertices[tri[1]] + m_vertices[tri[2]]) / 3.0f;
        const double normalizedPos = std::clamp((2.8 - c.x()) / 5.6, 0.0, 1.0);
        const double stress = 35.0 + 190.0 * normalizedPos;
        m_faces.push_back({3, {tri[0], tri[1], tri[2], 0}, colorForFaceTag(faceId), faceId, stress});
    }

    for (size_t i = 0; i < quads.size(); ++i) {
        const int faceId = (i < quadFaceIds.size()) ? quadFaceIds[i] : 1;
        const auto& q = quads[i];
        const QVector3D c = (m_vertices[q[0]] + m_vertices[q[1]] + m_vertices[q[2]] + m_vertices[q[3]]) * 0.25f;
        const double normalizedPos = std::clamp((2.8 - c.x()) / 5.6, 0.0, 1.0);
        const double stress = 35.0 + 190.0 * normalizedPos;
        m_faces.push_back({4, {q[0], q[1], q[2], q[3]}, colorForFaceTag(faceId), faceId, stress});
    }

    m_gpuDirty = true;
    fitView();
}

void Viewport3DWidget::setEdgeMesh(
    const std::vector<std::array<double, 3>>& points,
    const std::vector<std::array<int, 2>>& bars)
{
    if (points.empty() || bars.empty())
        return;

    m_usingCustomMesh = true;
    m_faces.clear();
    m_edges = bars;
    m_freeEdges.clear();
    m_nonManifoldEdges.clear();
    m_vertexQuality.clear();
    normalizeVertices(points);
    m_gpuDirty = true;
    fitView();
}

void Viewport3DWidget::setHighlightEdges(
    const std::vector<std::array<int, 2>>& freeEdges,
    const std::vector<std::array<int, 2>>& nonManifoldEdges)
{
    m_freeEdges = freeEdges;
    m_nonManifoldEdges = nonManifoldEdges;
    m_gpuDirty = true;
    update();
}

void Viewport3DWidget::setQualityHeatmap(const std::vector<double>& vertexBadness)
{
    m_vertexQuality = vertexBadness;
    m_gpuDirty = true;
    update();
}

void Viewport3DWidget::setQualityHeatmapEnabled(bool enabled)
{
    m_qualityMode = enabled;
    if (m_qualToggleBtn && m_qualToggleBtn->isChecked() != enabled)
        m_qualToggleBtn->setChecked(enabled);
    update();
}

void Viewport3DWidget::setShowFreeEdgesEnabled(bool enabled)
{
    m_showFreeEdges = enabled;
    if (m_freeToggleBtn && m_freeToggleBtn->isChecked() != enabled)
        m_freeToggleBtn->setChecked(enabled);
    update();
}

void Viewport3DWidget::createFloatingToolbars()
{
    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(8, 8, 8, 8);

    auto* topBar = new QWidget(this);
    topBar->setObjectName(QStringLiteral("ViewportFloatingBar"));
    auto* topLayout = new QHBoxLayout(topBar);
    topLayout->setContentsMargins(6, 3, 6, 3);
    topLayout->setSpacing(4);

    auto* titleLbl = new QLabel(m_title, topBar);
    titleLbl->setObjectName(QStringLiteral("ViewportTitleLabel"));
    topLayout->addWidget(titleLbl);
    topLayout->addSpacing(8);

    if (m_mode == Mode::PreProcessing) {
        auto* filterGroup = new QButtonGroup(this);
        filterGroup->setExclusive(true);
        const QStringList filters = {
            QStringLiteral("Nodes"),
            QStringLiteral("Elements"),
            QStringLiteral("Surfaces"),
            QStringLiteral("Solids"),
            QStringLiteral("Components")
        };
        for (const QString& f : filters) {
            auto* btn = new QToolButton(topBar);
            btn->setText(f);
            btn->setCheckable(true);
            btn->setChecked(f == m_activeFilter);
            btn->setAutoRaise(true);
            filterGroup->addButton(btn);
            topLayout->addWidget(btn);
            connect(btn, &QToolButton::clicked, this, [this, f]() {
                m_activeFilter = f;
                emit selectionFilterChanged(f);
                update();
            });
        }
    } else {
        auto* hint = new QLabel(QStringLiteral("Click a node to plot XY curve"), topBar);
        hint->setStyleSheet(QStringLiteral("color: #94a3b8; font-size: 11px;"));
        topLayout->addWidget(hint);
    }

    auto* topRow = new QHBoxLayout;
    topRow->addWidget(topBar);
    topRow->addStretch(1);

    auto* bottomBar = new QWidget(this);
    bottomBar->setObjectName(QStringLiteral("ViewportFloatingBar"));
    auto* bottomLayout = new QHBoxLayout(bottomBar);
    bottomLayout->setContentsMargins(6, 3, 6, 3);
    bottomLayout->setSpacing(3);

    auto addToggle = [&](const QString& text, bool initial, auto setter) -> QToolButton* {
        auto* btn = new QToolButton(bottomBar);
        btn->setText(text);
        btn->setCheckable(true);
        btn->setChecked(initial);
        btn->setAutoRaise(true);
        bottomLayout->addWidget(btn);
        connect(btn, &QToolButton::toggled, this, [this, setter](bool checked) {
            setter(checked);
            update();
        });
        return btn;
    };

    addToggle(QStringLiteral("Wire"), m_wireframe, [this](bool v) { m_wireframe = v; });
    addToggle(QStringLiteral("Shaded"), m_shaded, [this](bool v) { m_shaded = v; });
    addToggle(QStringLiteral("Edges"), m_featureEdges, [this](bool v) { m_featureEdges = v; });
    addToggle(QStringLiteral("Alpha"), m_transparent, [this](bool v) { m_transparent = v; });
    addToggle(QStringLiteral("Cut"), m_sectionCut, [this](bool v) { m_sectionCut = v; });
    if (m_mode == Mode::PreProcessing) {
        m_qualToggleBtn = addToggle(QStringLiteral("Qual"), m_qualityMode, [this](bool v) { m_qualityMode = v; });
        m_freeToggleBtn = addToggle(QStringLiteral("Free"), m_showFreeEdges, [this](bool v) { m_showFreeEdges = v; });
    }

    auto* sep = new QFrame(bottomBar);
    sep->setFrameShape(QFrame::VLine);
    sep->setStyleSheet(QStringLiteral("color: #475569;"));
    bottomLayout->addWidget(sep);

    auto addViewPreset = [&](const QString& label, float yaw, float pitch) {
        auto* btn = new QToolButton(bottomBar);
        btn->setText(label);
        btn->setAutoRaise(true);
        connect(btn, &QToolButton::clicked, this, [this, yaw, pitch]() { setViewPreset(yaw, pitch); });
        bottomLayout->addWidget(btn);
    };
    addViewPreset(QStringLiteral("Iso"), -38.0f, 22.0f);
    addViewPreset(QStringLiteral("Bow"), -90.0f, 0.0f);
    addViewPreset(QStringLiteral("Side"), 0.0f, 0.0f);
    addViewPreset(QStringLiteral("Top"), 0.0f, 89.0f);

    auto* fitBtn = new QToolButton(bottomBar);
    fitBtn->setText(QStringLiteral("Fit"));
    fitBtn->setAutoRaise(true);
    connect(fitBtn, &QToolButton::clicked, this, &Viewport3DWidget::fitView);
    bottomLayout->addWidget(fitBtn);

    auto* bottomRow = new QHBoxLayout;
    if (m_mode == Mode::PreProcessing)
        bottomRow->addSpacing(84);
    bottomRow->addWidget(bottomBar);
    bottomRow->addStretch(1);

    outer->addLayout(topRow);
    outer->addStretch(1);
    outer->addLayout(bottomRow);
}

void Viewport3DWidget::fitView()
{
    m_yawDeg = -38.0f;
    m_pitchDeg = 22.0f;
    m_zoom = 1.0f;
    m_panOffset = QPointF(0.0, 0.0);
    update();
}

void Viewport3DWidget::setViewPreset(float yawDeg, float pitchDeg)
{
    m_yawDeg = yawDeg;
    m_pitchDeg = pitchDeg;
    update();
}

void Viewport3DWidget::setTimelineState(int /*stepIndex*/, double normalizedTime)
{
    m_normalizedTime = normalizedTime;
    update();
}

void Viewport3DWidget::initializeGL()
{
    initializeOpenGLFunctions();

    m_triShader = std::make_unique<QOpenGLShaderProgram>();
    m_triShader->addShaderFromSourceCode(QOpenGLShader::Vertex, kTriVertexShader);
    m_triShader->addShaderFromSourceCode(QOpenGLShader::Fragment, kTriFragmentShader);
    m_triShader->bindAttributeLocation("aPos", 0);
    m_triShader->bindAttributeLocation("aNormal", 1);
    m_triShader->bindAttributeLocation("aColor", 2);
    m_triShader->bindAttributeLocation("aStress", 3);
    m_triShader->bindAttributeLocation("aQuality", 4);
    m_triShader->link();

    m_lineShader = std::make_unique<QOpenGLShaderProgram>();
    m_lineShader->addShaderFromSourceCode(QOpenGLShader::Vertex, kLineVertexShader);
    m_lineShader->addShaderFromSourceCode(QOpenGLShader::Fragment, kLineFragmentShader);
    m_lineShader->bindAttributeLocation("aPos", 0);
    m_lineShader->bindAttributeLocation("aStress", 1);
    m_lineShader->link();

    m_triVbo.create();
    m_wireVbo.create();
    m_beamVbo.create();
    m_freeEdgeVbo.create();
    m_nonManifoldVbo.create();
    m_glInitialized = true;
    m_gpuDirty = true;
}

void Viewport3DWidget::resizeGL(int /*w*/, int /*h*/)
{
    rebuildMatrices();
}

void Viewport3DWidget::uploadGpuBuffersIfNeeded()
{
    if (!m_gpuDirty || !m_glInitialized)
        return;
    m_gpuDirty = false;

    std::vector<GpuTriVertex> triVerts;
    std::vector<GpuLineVertex> wireVerts;
    std::unordered_set<uint64_t> seenEdges;

    triVerts.reserve(m_faces.size() * 6);
    wireVerts.reserve(m_faces.size() * 8);
    seenEdges.reserve(m_faces.size() * 4);

    const size_t vCount = m_vertices.size();
    auto vQual = [&](int idx) -> float {
        return (idx >= 0 && static_cast<size_t>(idx) < m_vertexQuality.size())
            ? static_cast<float>(m_vertexQuality[static_cast<size_t>(idx)])
            : 0.0f;
    };

    auto emitTri = [&](int i0, int i1, int i2, const QVector3D& col, float stress) {
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= vCount ||
            static_cast<size_t>(i1) >= vCount ||
            static_cast<size_t>(i2) >= vCount) {
            return;
        }
        const QVector3D& p0 = m_vertices[i0];
        const QVector3D& p1 = m_vertices[i1];
        const QVector3D& p2 = m_vertices[i2];
        QVector3D n = QVector3D::crossProduct(p1 - p0, p2 - p0);
        if (n.lengthSquared() > 1e-12f)
            n.normalize();
        else
            n = QVector3D(0.0f, 0.0f, 1.0f);

        triVerts.push_back({p0.x(), p0.y(), p0.z(), n.x(), n.y(), n.z(), col.x(), col.y(), col.z(), stress, vQual(i0)});
        triVerts.push_back({p1.x(), p1.y(), p1.z(), n.x(), n.y(), n.z(), col.x(), col.y(), col.z(), stress, vQual(i1)});
        triVerts.push_back({p2.x(), p2.y(), p2.z(), n.x(), n.y(), n.z(), col.x(), col.y(), col.z(), stress, vQual(i2)});
    };

    auto emitEdge = [&](int a, int b) {
        if (a < 0 || b < 0 || static_cast<size_t>(a) >= vCount || static_cast<size_t>(b) >= vCount)
            return;
        if (!seenEdges.insert(canonicalEdgeKey(a, b)).second)
            return;
        const QVector3D& pa = m_vertices[a];
        const QVector3D& pb = m_vertices[b];
        wireVerts.push_back({pa.x(), pa.y(), pa.z(), 0.0f});
        wireVerts.push_back({pb.x(), pb.y(), pb.z(), 0.0f});
    };

    for (const auto& face : m_faces) {
        const QVector3D col(
            static_cast<float>(face.baseColor.redF()),
            static_cast<float>(face.baseColor.greenF()),
            static_cast<float>(face.baseColor.blueF()));
        const float stress = static_cast<float>(face.baseStress);

        if (face.count == 3) {
            emitTri(face.indices[0], face.indices[1], face.indices[2], col, stress);
            emitEdge(face.indices[0], face.indices[1]);
            emitEdge(face.indices[1], face.indices[2]);
            emitEdge(face.indices[2], face.indices[0]);
        } else {
            emitTri(face.indices[0], face.indices[1], face.indices[2], col, stress);
            emitTri(face.indices[0], face.indices[2], face.indices[3], col, stress);
            emitEdge(face.indices[0], face.indices[1]);
            emitEdge(face.indices[1], face.indices[2]);
            emitEdge(face.indices[2], face.indices[3]);
            emitEdge(face.indices[3], face.indices[0]);
        }
    }

    m_gpuTriVertCount = static_cast<int>(triVerts.size());
    m_triVbo.bind();
    m_triVbo.allocate(triVerts.data(), static_cast<int>(triVerts.size() * sizeof(GpuTriVertex)));
    m_triVbo.release();

    m_gpuWireVertCount = static_cast<int>(wireVerts.size());
    m_wireVbo.bind();
    m_wireVbo.allocate(wireVerts.data(), static_cast<int>(wireVerts.size() * sizeof(GpuLineVertex)));
    m_wireVbo.release();

    auto uploadEdgeList = [&](const std::vector<std::array<int, 2>>& list, QOpenGLBuffer& vbo, int& outCount) {
        std::vector<GpuLineVertex> verts;
        verts.reserve(list.size() * 2);
        for (const auto& e : list) {
            if (e[0] < 0 || e[1] < 0 ||
                static_cast<size_t>(e[0]) >= vCount ||
                static_cast<size_t>(e[1]) >= vCount) {
                continue;
            }
            const QVector3D& pa = m_vertices[e[0]];
            const QVector3D& pb = m_vertices[e[1]];
            verts.push_back({pa.x(), pa.y(), pa.z(), 0.0f});
            verts.push_back({pb.x(), pb.y(), pb.z(), 0.0f});
        }
        outCount = static_cast<int>(verts.size());
        vbo.bind();
        vbo.allocate(verts.data(), static_cast<int>(verts.size() * sizeof(GpuLineVertex)));
        vbo.release();
    };

    uploadEdgeList(m_edges, m_beamVbo, m_gpuBeamVertCount);
    uploadEdgeList(m_freeEdges, m_freeEdgeVbo, m_gpuFreeVertCount);
    uploadEdgeList(m_nonManifoldEdges, m_nonManifoldVbo, m_gpuNonManifoldVertCount);
}

void Viewport3DWidget::rebuildMatrices()
{
    const float w = static_cast<float>(std::max(1, width()));
    const float h = static_cast<float>(std::max(1, height()));
    const float aspect = w / h;

    const float camDist = 11.2f / std::max(0.15f, m_zoom);
    const float fovDeg = 36.0f;
    const float nearPlane = std::max(0.004f, camDist * 0.015f);
    const float farPlane = camDist + 32.0f;

    m_projMatrix.setToIdentity();
    m_projMatrix.perspective(fovDeg, aspect, nearPlane, farPlane);

    const float halfHeightAtDist = camDist * std::tan(qDegreesToRadians(fovDeg * 0.5f));
    const float worldPerPixel = (2.0f * halfHeightAtDist) / h;

    m_viewMatrix.setToIdentity();
    m_viewMatrix.translate(
        static_cast<float>(m_panOffset.x()) * worldPerPixel,
        -static_cast<float>(m_panOffset.y()) * worldPerPixel,
        -camDist);
    m_viewMatrix.rotate(-90.0f, 1.0f, 0.0f, 0.0f);
    m_viewMatrix.rotate(m_pitchDeg, 1.0f, 0.0f, 0.0f);
    m_viewMatrix.rotate(m_yawDeg, 0.0f, 0.0f, 1.0f);

    m_mvp = m_projMatrix * m_viewMatrix;
}

QVector3D Viewport3DWidget::deformedPoint(int idx) const
{
    QVector3D p = m_vertices[idx];
    if (m_mode == Mode::PostContour && p.x() < -1.3f) {
        const float crushFactor = static_cast<float>(m_normalizedTime) * (-1.3f - p.x()) * (m_usingCustomMesh ? 0.12f : 0.34f);
        p.setX(p.x() + crushFactor);
        p.setZ(p.z() + crushFactor * 0.16f);
    }
    return p;
}

QPointF Viewport3DWidget::projectPoint(const QVector3D& p, double& outDepth) const
{
    const QVector4D clip = m_mvp * QVector4D(p, 1.0f);
    if (clip.w() <= 1e-5f) {
        outDepth = 1e6;
        return QPointF(-1000.0, -1000.0);
    }
    const QVector3D ndc = clip.toVector3DAffine();
    outDepth = ndc.z();
    return QPointF(
        (ndc.x() * 0.5f + 0.5f) * width(),
        (1.0f - (ndc.y() * 0.5f + 0.5f)) * height());
}

void Viewport3DWidget::paintGL()
{
    uploadGpuBuffersIfNeeded();
    rebuildMatrices();

    QPainter painter(this);
    painter.setClipRect(rect());
    painter.setRenderHint(QPainter::Antialiasing, true);

    painter.beginNativePainting();

    const float dpr = static_cast<float>(devicePixelRatioF());
    const int fbW = std::max(1, static_cast<int>(width() * dpr));
    const int fbH = std::max(1, static_cast<int>(height() * dpr));
    glViewport(0, 0, fbW, fbH);
    glEnable(GL_SCISSOR_TEST);
    glScissor(0, 0, fbW, fbH);
    glClearColor(0.078f, 0.106f, 0.149f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_CULL_FACE);

    const float postMode = (m_mode == Mode::PostContour) ? 1.0f : 0.0f;
    const float qualityMode = (m_mode == Mode::PreProcessing && m_qualityMode) ? 1.0f : 0.0f;
    const float deformTime = static_cast<float>(m_normalizedTime);
    const float customFlag = m_usingCustomMesh ? 1.0f : 0.0f;
    const float clipFlag = m_sectionCut ? 1.0f : 0.0f;
    const float clipY = 0.05f;

    if (m_shaded && m_gpuTriVertCount > 0 && m_triShader && m_triShader->isLinked()) {
        m_triShader->bind();
        m_triShader->setUniformValue("uMvp", m_mvp);
        m_triShader->setUniformValue("uView", m_viewMatrix);
        m_triShader->setUniformValue("uPostMode", postMode);
        m_triShader->setUniformValue("uQualityMode", qualityMode);
        m_triShader->setUniformValue("uDeformTime", deformTime);
        m_triShader->setUniformValue("uCustomMesh", customFlag);
        m_triShader->setUniformValue("uClipEnabled", clipFlag);
        m_triShader->setUniformValue("uClipY", clipY);
        m_triShader->setUniformValue("uAlpha", m_transparent ? 0.45f : 1.0f);

        if (m_transparent) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
        }

        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 1.0f);

        m_triVbo.bind();
        m_triShader->enableAttributeArray(0);
        m_triShader->setAttributeBuffer(0, GL_FLOAT, offsetof(GpuTriVertex, x), 3, sizeof(GpuTriVertex));
        m_triShader->enableAttributeArray(1);
        m_triShader->setAttributeBuffer(1, GL_FLOAT, offsetof(GpuTriVertex, nx), 3, sizeof(GpuTriVertex));
        m_triShader->enableAttributeArray(2);
        m_triShader->setAttributeBuffer(2, GL_FLOAT, offsetof(GpuTriVertex, r), 3, sizeof(GpuTriVertex));
        m_triShader->enableAttributeArray(3);
        m_triShader->setAttributeBuffer(3, GL_FLOAT, offsetof(GpuTriVertex, stress), 1, sizeof(GpuTriVertex));
        m_triShader->enableAttributeArray(4);
        m_triShader->setAttributeBuffer(4, GL_FLOAT, offsetof(GpuTriVertex, quality), 1, sizeof(GpuTriVertex));

        glDrawArrays(GL_TRIANGLES, 0, m_gpuTriVertCount);

        m_triShader->disableAttributeArray(0);
        m_triShader->disableAttributeArray(1);
        m_triShader->disableAttributeArray(2);
        m_triShader->disableAttributeArray(3);
        m_triShader->disableAttributeArray(4);
        m_triVbo.release();
        m_triShader->release();

        glDisable(GL_POLYGON_OFFSET_FILL);
        if (m_transparent) {
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);
        }
    }

    auto drawLineBuffer = [&](QOpenGLBuffer& vbo, int count, const QColor& col, float lineWidthPx) {
        if (count <= 0 || !m_lineShader || !m_lineShader->isLinked())
            return;
        m_lineShader->bind();
        m_lineShader->setUniformValue("uMvp", m_mvp);
        m_lineShader->setUniformValue("uPostMode", postMode);
        m_lineShader->setUniformValue("uDeformTime", deformTime);
        m_lineShader->setUniformValue("uCustomMesh", customFlag);
        m_lineShader->setUniformValue("uClipEnabled", clipFlag);
        m_lineShader->setUniformValue("uClipY", clipY);
        m_lineShader->setUniformValue("uLineColor", QVector4D(
            static_cast<float>(col.redF()),
            static_cast<float>(col.greenF()),
            static_cast<float>(col.blueF()),
            1.0f));

        glLineWidth(lineWidthPx);
        vbo.bind();
        m_lineShader->enableAttributeArray(0);
        m_lineShader->setAttributeBuffer(0, GL_FLOAT, offsetof(GpuLineVertex, x), 3, sizeof(GpuLineVertex));
        m_lineShader->enableAttributeArray(1);
        m_lineShader->setAttributeBuffer(1, GL_FLOAT, offsetof(GpuLineVertex, stress), 1, sizeof(GpuLineVertex));

        glDrawArrays(GL_LINES, 0, count);

        m_lineShader->disableAttributeArray(0);
        m_lineShader->disableAttributeArray(1);
        vbo.release();
        m_lineShader->release();
    };

    if ((m_wireframe || m_featureEdges) && m_gpuWireVertCount > 0) {
        const QColor edgeColor = (m_wireframe && !m_shaded)
            ? QColor("#7dd3fc")
            : (m_wireframe ? QColor("#e2e8f0") : QColor("#0b111a"));
        drawLineBuffer(m_wireVbo, m_gpuWireVertCount, edgeColor, m_wireframe ? 1.2f : 1.0f);
    }

    if (m_gpuBeamVertCount > 0) {
        const QColor beamCol = (m_mode == Mode::PostContour) ? QColor("#f59e0b") : QColor("#38bdf8");
        drawLineBuffer(m_beamVbo, m_gpuBeamVertCount, beamCol, 2.2f);
    }

    // Highlight free / naked edges (red) and non-manifold edges (yellow) on ship surfaces
    if (m_mode == Mode::PreProcessing && m_showFreeEdges) {
        glDepthRangef(0.0f, 0.999f);
        if (m_gpuFreeVertCount > 0)
            drawLineBuffer(m_freeEdgeVbo, m_gpuFreeVertCount, QColor("#ef4444"), 2.8f);
        if (m_gpuNonManifoldVertCount > 0)
            drawLineBuffer(m_nonManifoldVbo, m_gpuNonManifoldVertCount, QColor("#eab308"), 2.8f);
        glDepthRangef(0.0f, 1.0f);
    }

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_SCISSOR_TEST);
    glLineWidth(1.0f);
    painter.endNativePainting();

    m_lastProjectedNodes.clear();
    const bool drawNodes = !m_edges.empty() || (m_mode == Mode::PostContour) || (m_activeFilter == QLatin1String("Nodes"));
    const int stride = std::max(1, static_cast<int>(m_vertices.size()) / 120);
    for (int i = 0; i < static_cast<int>(m_vertices.size()); i += stride) {
        double d = 0.0;
        const QPointF pt = projectPoint(deformedPoint(i), d);
        const int nodeId = m_usingCustomMesh ? (i + 1) : ((i == 8) ? 30 : (i == 44 ? 35663 : 100 + i * 7));
        m_lastProjectedNodes.push_back({nodeId, pt, d});
        if (drawNodes && d >= -1.0 && d <= 1.0) {
            const bool isSelected = (nodeId == m_selectedNodeId && (m_mode == Mode::PostContour || m_activeFilter == QLatin1String("Nodes")));
            painter.setBrush(isSelected ? QColor("#ffffff") : QColor("#38bdf8"));
            painter.setPen(QPen(QColor("#0f172a"), 1.0));
            painter.drawEllipse(pt, isSelected ? 4.5 : 2.3, isSelected ? 4.5 : 2.3);
        }
    }

    if (m_mode == Mode::PreProcessing) {
        drawViewCube(painter);
        if (m_qualityMode)
            drawQualityLegend(painter);
    } else {
        drawScalarLegend(painter);
    }
}

void Viewport3DWidget::drawViewCube(QPainter& p) const
{
    const QRectF cubeRect(14, height() - 78, 62, 62);
    p.setBrush(QColor("#1e293b"));
    p.setPen(QPen(QColor("#64748b"), 1.2));
    p.drawRoundedRect(cubeRect, 6, 6);

    p.setPen(QColor("#e2e8f0"));
    QFont f = p.font();
    f.setPointSize(8);
    f.setBold(true);
    p.setFont(f);
    p.drawText(cubeRect.adjusted(0, 4, 0, -24), Qt::AlignCenter, QStringLiteral("ISO"));

    const QPointF origin(cubeRect.left() + 18, cubeRect.bottom() - 16);
    p.setPen(QPen(QColor("#ef4444"), 1.8));
    p.drawLine(origin, origin + QPointF(22, 0));
    p.drawText(origin + QPointF(24, 4), QStringLiteral("X"));

    p.setPen(QPen(QColor("#22c55e"), 1.8));
    p.drawLine(origin, origin + QPointF(-9, -11));
    p.drawText(origin + QPointF(-16, -13), QStringLiteral("Y"));

    p.setPen(QPen(QColor("#38bdf8"), 1.8));
    p.drawLine(origin, origin + QPointF(0, -18));
    p.drawText(origin + QPointF(-4, -20), QStringLiteral("Z"));
}

void Viewport3DWidget::drawScalarLegend(QPainter& p) const
{
    const QRect barRect(14, 52, 16, 145);
    QLinearGradient grad(barRect.topLeft(), barRect.bottomLeft());
    grad.setColorAt(0.00, QColor("#ef4444"));
    grad.setColorAt(0.25, QColor("#eab308"));
    grad.setColorAt(0.50, QColor("#22c55e"));
    grad.setColorAt(0.75, QColor("#06b6d4"));
    grad.setColorAt(1.00, QColor("#2563eb"));

    p.setBrush(grad);
    p.setPen(QPen(QColor("#94a3b8"), 1.0));
    p.drawRect(barRect);

    QFont f = p.font();
    f.setPointSize(8);
    p.setFont(f);
    p.setPen(QColor("#e2e8f0"));

    p.drawText(14, 44, QStringLiteral("Von Mises Stress"));
    const char* labels[] = {"2.250E+02", "1.688E+02", "1.125E+02", "5.625E+01", "0.000E+00"};
    for (int i = 0; i < 5; ++i) {
        const int y = barRect.top() + (barRect.height() * i) / 4 + 4;
        p.drawText(36, y, QString::fromLatin1(labels[i]));
    }

    p.setPen(QColor("#fca5a5"));
    p.drawText(14, barRect.bottom() + 18, QStringLiteral("Max = 5.050E+02 (Node 30)"));
    p.setPen(QColor("#93c5fd"));
    p.drawText(14, barRect.bottom() + 33, QStringLiteral("Min = 0.000E+00 (Node 35663)"));
}

void Viewport3DWidget::drawQualityLegend(QPainter& p) const
{
    const QRect barRect(14, 52, 14, 130);
    QLinearGradient grad(barRect.topLeft(), barRect.bottomLeft());
    grad.setColorAt(0.00, QColor("#ef4444"));
    grad.setColorAt(0.35, QColor("#eab308"));
    grad.setColorAt(0.70, QColor("#22c55e"));
    grad.setColorAt(1.00, QColor("#2563eb"));

    p.setBrush(grad);
    p.setPen(QPen(QColor("#94a3b8"), 1.0));
    p.drawRect(barRect);

    QFont f = p.font();
    f.setPointSize(8);
    p.setFont(f);
    p.setPen(QColor("#e2e8f0"));
    p.drawText(14, 44, QStringLiteral("Mesh Quality Distortion"));
    p.drawText(34, barRect.top() + 8, QStringLiteral("1.00 (Poor)"));
    p.drawText(34, barRect.center().y() + 4, QStringLiteral("0.50"));
    p.drawText(34, barRect.bottom(), QStringLiteral("0.00 (Ideal)"));
}

void Viewport3DWidget::mousePressEvent(QMouseEvent* event)
{
    m_lastMousePos = event->pos();
    if (m_mode == Mode::PreProcessing) {
        const QRectF cubeRect(14, height() - 78, 62, 62);
        if (cubeRect.contains(event->pos())) {
            fitView();
            return;
        }
    }

    if (event->button() == Qt::LeftButton)
        m_orbiting = true;
    else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton)
        m_panning = true;
}

void Viewport3DWidget::mouseMoveEvent(QMouseEvent* event)
{
    const QPoint delta = event->pos() - m_lastMousePos;
    m_lastMousePos = event->pos();

    if (m_orbiting) {
        m_yawDeg += delta.x() * 0.5f;
        m_pitchDeg = std::clamp(m_pitchDeg + delta.y() * 0.5f, -89.0f, 89.0f);
        update();
    } else if (m_panning) {
        m_panOffset += QPointF(delta.x(), delta.y());
        update();
    }

    const double scaleToWorld = 1.0 / std::max(1e-9, m_normScale);
    const double nx = ((event->pos().x() - width() * 0.5) * 0.02 / m_zoom) * scaleToWorld + m_modelCenter[0];
    const double nz = ((height() * 0.5 - event->pos().y()) * 0.02 / m_zoom) * scaleToWorld + m_modelCenter[2];
    emit cursorWorldChanged(nx, m_modelCenter[1], nz);
}

void Viewport3DWidget::mouseReleaseEvent(QMouseEvent* event)
{
    const bool allowPick = (event->button() == Qt::LeftButton) &&
                           (m_mode == Mode::PostContour || m_activeFilter == QLatin1String("Nodes"));
    if (allowPick) {
        double bestDist = 14.0;
        int bestId = -1;
        for (const auto& pn : m_lastProjectedNodes) {
            const double dist = QLineF(event->pos(), pn.screenPos).length();
            if (dist < bestDist) {
                bestDist = dist;
                bestId = pn.nodeId;
            }
        }
        if (bestId >= 0) {
            m_selectedNodeId = bestId;
            emit nodePicked(bestId);
            update();
        }
    }
    m_orbiting = false;
    m_panning = false;
}

void Viewport3DWidget::wheelEvent(QWheelEvent* event)
{
    const float factor = event->angleDelta().y() > 0 ? 1.14f : 0.88f;
    m_zoom = std::clamp(m_zoom * factor, 0.15f, 60.0f);
    update();
}
