#pragma once

#include <QColor>
#include <QMatrix4x4>
#include <QOpenGLBuffer>
#include <QOpenGLFunctions>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QString>
#include <QVector3D>
#include <array>
#include <memory>
#include <vector>

class QToolButton;

/**
 * @brief Hardware-accelerated OpenGL 3D CAD/Mesh & Post-Processing Contour Viewport.
 * Uses GPU VBO batching, hardware Z-buffer depth testing, two-sided Phong lighting,
 * shader clipping planes, and double-precision centered scaling for large ship hulls.
 */
class Viewport3DWidget final : public QOpenGLWidget, protected QOpenGLFunctions
{
    Q_OBJECT

public:
    enum class Mode
    {
        PreProcessing, // #8: Color-coded CAD/Mesh assembly + ViewCube
        PostContour    // #9: Deformed stress contour + Scalar Legend + Node pick
    };

    explicit Viewport3DWidget(Mode mode, const QString& title, QWidget* parent = nullptr);
    ~Viewport3DWidget() override;

    void fitView();
    void setViewPreset(float yawDeg, float pitchDeg);

    /// Replace the displayed 3D geometry with a real surface triangle mesh.
    void setSurfaceMesh(
        const std::vector<std::array<double, 3>>& points,
        const std::vector<std::array<int, 3>>& triangles,
        const std::vector<int>& faceIds);

    /// Display 2D mixed TRI_3 + QUAD_4 shell elements.
    void setSurfaceElements(
        const std::vector<std::array<double, 3>>& points,
        const std::vector<std::array<int, 3>>& triangles,
        const std::vector<int>& triFaceIds,
        const std::vector<std::array<int, 4>>& quads,
        const std::vector<int>& quadFaceIds);

    /// Display 1D BAR_2 beam/edge elements.
    void setEdgeMesh(
        const std::vector<std::array<double, 3>>& points,
        const std::vector<std::array<int, 2>>& bars);

    /// Highlight naked (count==1) and non-manifold (count>2) surface edges in 3D.
    void setHighlightEdges(
        const std::vector<std::array<int, 2>>& freeEdges,
        const std::vector<std::array<int, 2>>& nonManifoldEdges);

    /// Supply normalized [0..1] per-vertex quality badness for heatmap visualization.
    void setQualityHeatmap(const std::vector<double>& vertexBadness);
    void setQualityHeatmapEnabled(bool enabled);
    void setShowFreeEdgesEnabled(bool enabled);

public slots:
    void setTimelineState(int stepIndex, double normalizedTime);

signals:
    void nodePicked(int nodeId);
    void selectionFilterChanged(const QString& filterName);
    void cursorWorldChanged(double x, double y, double z);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    struct FacePoly
    {
        int count = 4;
        int indices[4] = {0, 0, 0, 0};
        QColor baseColor;
        int componentId = 0;
        double baseStress = 0.0;
    };

    struct ProjectedNode
    {
        int nodeId = 0;
        QPointF screenPos;
        double depth = 0.0;
    };

    struct GpuTriVertex
    {
        float x, y, z;
        float nx, ny, nz;
        float r, g, b;
        float stress;
        float quality;
    };

    struct GpuLineVertex
    {
        float x, y, z;
        float stress;
    };

    void buildTruckAssembly();
    void createFloatingToolbars();
    void normalizeVertices(const std::vector<std::array<double, 3>>& points);
    static void appendBox(std::vector<QVector3D>& verts, std::vector<FacePoly>& faces,
                          const QVector3D& minP, const QVector3D& maxP,
                          const QColor& color, int compId, double stress);
    void uploadGpuBuffersIfNeeded();
    QVector3D deformedPoint(int idx) const;
    QPointF projectPoint(const QVector3D& p, double& outDepth) const;
    void rebuildMatrices();
    void drawViewCube(QPainter& p) const;
    void drawScalarLegend(QPainter& p) const;
    void drawQualityLegend(QPainter& p) const;

    Mode m_mode;
    QString m_title;
    bool m_usingCustomMesh = false;
    std::vector<QVector3D> m_vertices;
    std::vector<FacePoly> m_faces;
    std::vector<std::array<int, 2>> m_edges;
    std::vector<std::array<int, 2>> m_freeEdges;
    std::vector<std::array<int, 2>> m_nonManifoldEdges;
    std::vector<double> m_vertexQuality;
    std::vector<ProjectedNode> m_lastProjectedNodes;

    // Double-precision model transform kept for real-world coordinate readout
    std::array<double, 3> m_modelCenter{0.0, 0.0, 0.0};
    double m_normScale = 1.0;

    // GPU resources
    bool m_glInitialized = false;
    bool m_gpuDirty = true;
    std::unique_ptr<QOpenGLShaderProgram> m_triShader;
    std::unique_ptr<QOpenGLShaderProgram> m_lineShader;
    QOpenGLBuffer m_triVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_wireVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_beamVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_freeEdgeVbo{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer m_nonManifoldVbo{QOpenGLBuffer::VertexBuffer};
    int m_gpuTriVertCount = 0;
    int m_gpuWireVertCount = 0;
    int m_gpuBeamVertCount = 0;
    int m_gpuFreeVertCount = 0;
    int m_gpuNonManifoldVertCount = 0;

    QMatrix4x4 m_mvp;
    QMatrix4x4 m_viewMatrix;
    QMatrix4x4 m_projMatrix;

    float m_yawDeg = -38.0f;
    float m_pitchDeg = 22.0f;
    float m_zoom = 1.0f;
    QPointF m_panOffset{0.0, 0.0};
    QPoint m_lastMousePos;
    bool m_orbiting = false;
    bool m_panning = false;

    double m_normalizedTime = 0.30;
    int m_selectedNodeId = 30;
    QString m_activeFilter = QStringLiteral("Components");

    bool m_wireframe = false;
    bool m_shaded = true;
    bool m_featureEdges = true;
    bool m_transparent = false;
    bool m_sectionCut = false;
    bool m_qualityMode = false;
    bool m_showFreeEdges = true;
    QToolButton* m_qualToggleBtn = nullptr;
    QToolButton* m_freeToggleBtn = nullptr;
};
