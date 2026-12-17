#include "mainwindow.h"
#include "ui_mainwindow.h"

#include "core/ModelBrowserModel.h"
#include "core/SimulationTimelineController.h"
#include "core/SolverProfile.h"
#include "ui/GlobalSearchBar.h"
#include "ui/RibbonBar.h"
#include "viewports/TimelineBar.h"
#include "viewports/Viewport3DWidget.h"
#include "viewports/XYPlotWidget.h"

#ifdef MESHER_HAS_BACKEND
#include "core/MeshingPipeline.h"
#include "core/ShipBoundaryAssigner.h"
#include "ui/BoundaryConditionDialog.h"
#include "ui/MeshSettingsDialog.h"
#else
struct MeshSceneSnapshot {};
struct UserMeshConfig {};
#endif

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMetaObject>
#include <QPointer>
#include <QShortcut>
#include <QSortFilterProxyModel>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QStatusBar>
#include <QTabWidget>
#include <QToolButton>
#include <QTreeView>
#include <QVBoxLayout>
#include <thread>

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , m_profiles(SolverProfileRegistry::createDefaultProfiles())
    , m_timeline(new SimulationTimelineController(this))
    , m_meshConfig(std::make_unique<UserMeshConfig>())
{
    ui->setupUi(this);
    resize(1460, 900);

    auto* centralHost = new QWidget(this);
    auto* centralLayout = new QVBoxLayout(centralHost);
    centralLayout->setContentsMargins(0, 0, 0, 0);
    centralLayout->setSpacing(0);
    setCentralWidget(centralHost);

    buildMenus();
    buildHeaderAndRibbon(centralHost);
    buildModelBrowserDock();
    buildCentralViewports(centralHost);
    buildStatusControls();
    applyCaeStyleSheet();

    onSolverProfileChanged(0);
    onPageLayoutChanged(0);
    refreshGlobalSearchIndex();

    m_preViewport->setTimelineState(m_timeline->currentStep(), m_timeline->normalizedTime());
    m_postViewport->setTimelineState(m_timeline->currentStep(), m_timeline->normalizedTime());
    m_xyPlot->setTimelineState(m_timeline->currentStep(), m_timeline->normalizedTime());
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::buildMenus()
{
    auto* fileMenu = menuBar()->addMenu(QStringLiteral("&File"));
    fileMenu->addAction(QStringLiteral("Import CAD (STEP, IGES, BREP, STL)..."), this, &MainWindow::onImportStepTriggered);
    fileMenu->addAction(QStringLiteral("Import External Mesh (CGNS, Gmsh, BDF/FEM, SU2, INP, VTK, VOL, STL, OBJ)..."), this, &MainWindow::onImportMeshTriggered);
    fileMenu->addAction(QStringLiteral("Export Solver / Mesh Deck (CGNS, Gmsh, FEM/BDF, SU2, INP, VTU, MESH, STL, OBJ)..."), this, &MainWindow::onExportCgnsTriggered);
    fileMenu->addSeparator();
    fileMenu->addAction(QStringLiteral("E&xit"), this, &QWidget::close);

    auto* editMenu = menuBar()->addMenu(QStringLiteral("&Edit"));
    editMenu->addAction(QStringLiteral("Find Tool / Entity (Ctrl+K)"), this, [this]() {
        m_searchBar->focusSearch();
    });

    auto* viewMenu = menuBar()->addMenu(QStringLiteral("&View"));
    viewMenu->addAction(QStringLiteral("Fit All Viewports"), this, [this]() {
        m_preViewport->fitView();
        m_postViewport->fitView();
    });
    viewMenu->addAction(QStringLiteral("Reset 3-Pane Comparison Layout"), this, [this]() {
        m_pageCombo->setCurrentIndex(0);
    });
    viewMenu->addSeparator();
    viewMenu->addAction(QStringLiteral("Bow View (+X)"), this, [this]() { m_preViewport->setViewPreset(-90.0f, 0.0f); });
    viewMenu->addAction(QStringLiteral("Stern View (-X)"), this, [this]() { m_preViewport->setViewPreset(90.0f, 0.0f); });
    viewMenu->addAction(QStringLiteral("Side / Port View"), this, [this]() { m_preViewport->setViewPreset(0.0f, 0.0f); });
    viewMenu->addAction(QStringLiteral("Top / Plan View (+Z)"), this, [this]() { m_preViewport->setViewPreset(0.0f, 89.0f); });

    auto* mesherMenu = menuBar()->addMenu(QStringLiteral("&Mesher"));
    mesherMenu->addAction(QStringLiteral("Mesh & y+ Parameters..."), this, &MainWindow::onMeshSettingsTriggered);
    mesherMenu->addAction(QStringLiteral("Heal & Stitch CAD Surfaces (OCCT Sew)..."), this, &MainWindow::onHealAndSewCadTriggered);
    mesherMenu->addSeparator();
    mesherMenu->addAction(QStringLiteral("Generate 1D Beam / Edge Mesh (BAR_2)"), this, &MainWindow::onRun1dBeamTriggered);
    mesherMenu->addAction(QStringLiteral("Generate 2D Shell Mesh (Quad-Dominant)"), this, [this]() {
        onRun2dShellTriggered(true);
    });
    mesherMenu->addAction(QStringLiteral("Generate 2D Shell Mesh (Triangle TRI_3)"), this, [this]() {
        onRun2dShellTriggered(false);
    });
    mesherMenu->addSeparator();
    mesherMenu->addAction(QStringLiteral("Run 3D Surface + Volume Mesh (Netgen)"), this, &MainWindow::onRunNetgenTriggered);
    mesherMenu->addAction(QStringLiteral("Adapt 3D Mesh with MMG3D"), this, &MainWindow::onRunMmgAdaptTriggered);
    mesherMenu->addAction(QStringLiteral("Extrude Boundary-Layer Prisms (y+)"), this, &MainWindow::onRunBoundaryLayerTriggered);
    mesherMenu->addAction(QStringLiteral("Generate Structured TFI CHT Duct (Hexa)"), this, &MainWindow::onRunStructuredTfiTriggered);
    mesherMenu->addSeparator();
    mesherMenu->addAction(QStringLiteral("Smooth 2D Surface Mesh (Laplacian)"), this, &MainWindow::onSmoothSurfaceTriggered);
    mesherMenu->addAction(QStringLiteral("Check Free Edges & Watertightness"), this, &MainWindow::onCheckFreeEdgesTriggered);
    mesherMenu->addAction(QStringLiteral("Merge Coincident Nodes (Equivalence)..."), this, &MainWindow::onMergeDuplicateNodesTriggered);
    mesherMenu->addAction(QStringLiteral("Check Quality Metrics (Eigen)"), this, &MainWindow::onCheckQualityTriggered);
    mesherMenu->addAction(QStringLiteral("Assign Ship CFD Boundary Conditions..."), this, &MainWindow::onAssignBoundaryConditionsTriggered);
    mesherMenu->addAction(QStringLiteral("Measure Bounding Box & Distance..."), this, &MainWindow::onMeasureTriggered);
}

void MainWindow::buildHeaderAndRibbon(QWidget* centralHost)
{
    auto* headerStrip = new QWidget(centralHost);
    headerStrip->setObjectName(QStringLiteral("HeaderStrip"));
    auto* hLayout = new QHBoxLayout(headerStrip);
    hLayout->setContentsMargins(8, 4, 8, 4);
    hLayout->setSpacing(10);

    auto* solverLbl = new QLabel(QStringLiteral("Solver Profile:"), headerStrip);
    m_solverCombo = new QComboBox(headerStrip);
    for (const auto& p : m_profiles)
        m_solverCombo->addItem(p->info().displayName, p->info().id);
    m_exportBadge = new QLabel(headerStrip);
    m_exportBadge->setObjectName(QStringLiteral("BadgeLabel"));

    auto* prevPageBtn = new QToolButton(headerStrip);
    prevPageBtn->setText(QStringLiteral("<"));
    prevPageBtn->setAutoRaise(true);
    m_pageCombo = new QComboBox(headerStrip);
    m_pageCombo->addItems({
        QStringLiteral("Crash comparison: Simulation to Physical Test | 1 of 3"),
        QStringLiteral("Pre-Processing: CAD & Mesh Assembly | 2 of 3"),
        QStringLiteral("Post-Processing: Contour & Sensor XY | 3 of 3")
    });
    m_pageCombo->setMinimumWidth(330);
    auto* nextPageBtn = new QToolButton(headerStrip);
    nextPageBtn->setText(QStringLiteral(">"));
    nextPageBtn->setAutoRaise(true);

    m_searchBar = new GlobalSearchBar(headerStrip);

    hLayout->addWidget(solverLbl);
    hLayout->addWidget(m_solverCombo);
    hLayout->addWidget(m_exportBadge);
    hLayout->addSpacing(12);
    hLayout->addWidget(prevPageBtn);
    hLayout->addWidget(m_pageCombo);
    hLayout->addWidget(nextPageBtn);
    hLayout->addStretch(1);
    hLayout->addWidget(m_searchBar);

    m_ribbon = new RibbonBar(centralHost);

    auto* parentLayout = qobject_cast<QVBoxLayout*>(centralHost->layout());
    parentLayout->addWidget(headerStrip);
    parentLayout->addWidget(m_ribbon);

    connect(m_solverCombo, &QComboBox::currentIndexChanged, this, &MainWindow::onSolverProfileChanged);
    connect(m_pageCombo, &QComboBox::currentIndexChanged, this, &MainWindow::onPageLayoutChanged);
    connect(prevPageBtn, &QToolButton::clicked, this, [this]() {
        const int next = (m_pageCombo->currentIndex() - 1 + m_pageCombo->count()) % m_pageCombo->count();
        m_pageCombo->setCurrentIndex(next);
    });
    connect(nextPageBtn, &QToolButton::clicked, this, [this]() {
        const int next = (m_pageCombo->currentIndex() + 1) % m_pageCombo->count();
        m_pageCombo->setCurrentIndex(next);
    });
    connect(m_searchBar, &GlobalSearchBar::itemActivated, this, &MainWindow::onGlobalSearchActivated);
    connect(m_ribbon, &RibbonBar::toolTriggered, this, &MainWindow::onRibbonToolTriggered);

    auto* searchShortcut = new QShortcut(QKeySequence(QStringLiteral("Ctrl+K")), this);
    connect(searchShortcut, &QShortcut::activated, m_searchBar, &GlobalSearchBar::focusSearch);
}

void MainWindow::buildModelBrowserDock()
{
    m_browserDock = new QDockWidget(QStringLiteral("Model / Session Browser"), this);
    m_browserDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    m_browserDock->setMinimumWidth(285);

    auto* container = new QWidget(m_browserDock);
    auto* vLayout = new QVBoxLayout(container);
    vLayout->setContentsMargins(6, 6, 6, 6);
    vLayout->setSpacing(6);

    m_browserFilter = new QLineEdit(container);
    m_browserFilter->setPlaceholderText(QStringLiteral("Filter browser entities..."));
    m_browserFilter->setClearButtonEnabled(true);

    auto* tabs = new QTabWidget(container);

    m_sessionTreeModel = new ModelBrowserModel(ModelBrowserModel::Mode::Session, this);
    m_sessionProxy = new QSortFilterProxyModel(this);
    m_sessionProxy->setSourceModel(m_sessionTreeModel);
    m_sessionProxy->setRecursiveFilteringEnabled(true);
    m_sessionProxy->setFilterCaseSensitivity(Qt::CaseInsensitive);

    m_sessionTreeView = new QTreeView(tabs);
    m_sessionTreeView->setModel(m_sessionProxy);
    m_sessionTreeView->setUniformRowHeights(true);
    m_sessionTreeView->header()->setStretchLastSection(true);
    m_sessionTreeView->setColumnWidth(0, 200);
    m_sessionTreeView->expandAll();

    m_modelTreeModel = new ModelBrowserModel(ModelBrowserModel::Mode::Model, this);
    m_modelProxy = new QSortFilterProxyModel(this);
    m_modelProxy->setSourceModel(m_modelTreeModel);
    m_modelProxy->setRecursiveFilteringEnabled(true);
    m_modelProxy->setFilterCaseSensitivity(Qt::CaseInsensitive);

    m_modelTreeView = new QTreeView(tabs);
    m_modelTreeView->setModel(m_modelProxy);
    m_modelTreeView->setUniformRowHeights(true);
    m_modelTreeView->header()->setStretchLastSection(true);
    m_modelTreeView->setColumnWidth(0, 200);

    tabs->addTab(m_sessionTreeView, QStringLiteral("Session"));
    tabs->addTab(m_modelTreeView, QStringLiteral("Model"));
    tabs->setCurrentIndex(1);

    vLayout->addWidget(m_browserFilter);
    vLayout->addWidget(tabs, 1);

    m_browserDock->setWidget(container);
    addDockWidget(Qt::LeftDockWidgetArea, m_browserDock);

    connect(m_browserFilter, &QLineEdit::textChanged, this, &MainWindow::onBrowserFilterChanged);
}

void MainWindow::buildCentralViewports(QWidget* centralHost)
{
    m_mainSplitter = new QSplitter(Qt::Horizontal, centralHost);
    m_rightSplitter = new QSplitter(Qt::Vertical, m_mainSplitter);

    m_preViewport = new Viewport3DWidget(
        Viewport3DWidget::Mode::PreProcessing,
        QStringLiteral("Pre-Processing 3D Assembly"),
        m_mainSplitter);

    m_postViewport = new Viewport3DWidget(
        Viewport3DWidget::Mode::PostContour,
        QStringLiteral("HyperView 3D Contour"),
        m_rightSplitter);

    m_xyPlot = new XYPlotWidget(m_rightSplitter);

    m_rightSplitter->addWidget(m_postViewport);
    m_rightSplitter->addWidget(m_xyPlot);
    m_rightSplitter->setCollapsible(0, false);
    m_rightSplitter->setCollapsible(1, false);
    m_rightSplitter->setStretchFactor(0, 2);
    m_rightSplitter->setStretchFactor(1, 1);

    m_mainSplitter->addWidget(m_preViewport);
    m_mainSplitter->addWidget(m_rightSplitter);
    m_mainSplitter->setCollapsible(0, false);
    m_mainSplitter->setCollapsible(1, false);
    m_mainSplitter->setStretchFactor(0, 3);
    m_mainSplitter->setStretchFactor(1, 2);

    m_timelineBar = new TimelineBar(m_timeline, centralHost);

    auto* parentLayout = qobject_cast<QVBoxLayout*>(centralHost->layout());
    parentLayout->addWidget(m_mainSplitter, 1);
    parentLayout->addWidget(m_timelineBar);

    connect(m_timeline, &SimulationTimelineController::frameChanged,
            m_postViewport, &Viewport3DWidget::setTimelineState);
    connect(m_timeline, &SimulationTimelineController::frameChanged,
            m_xyPlot, &XYPlotWidget::setTimelineState);

    connect(m_postViewport, &Viewport3DWidget::nodePicked, this, [this](int nodeId) {
        m_xyPlot->addNodeCurve(nodeId);
        m_pickedNodeB = m_pickedNodeA;
        m_pickedNodeA = nodeId;
        m_statusLabel->setText(QStringLiteral("Picked Node %1 — plotted time-history curve").arg(nodeId));
    });

    connect(m_preViewport, &Viewport3DWidget::nodePicked, this, [this](int nodeId) {
        m_pickedNodeB = m_pickedNodeA;
        m_pickedNodeA = nodeId;
#ifdef MESHER_HAS_BACKEND
        if (m_activeScene && nodeId >= 1 && nodeId <= static_cast<int>(m_activeScene->points.size())) {
            const auto& p = m_activeScene->points[static_cast<size_t>(nodeId - 1)];
            m_statusLabel->setText(QStringLiteral("Pre Node #%1 (%2, %3, %4)")
                                       .arg(nodeId)
                                       .arg(p.x(), 0, 'f', 3)
                                       .arg(p.y(), 0, 'f', 3)
                                       .arg(p.z(), 0, 'f', 3));
            return;
        }
#endif
        m_statusLabel->setText(QStringLiteral("Selected Node %1").arg(nodeId));
    });

    connect(m_preViewport, &Viewport3DWidget::selectionFilterChanged, this, [this](const QString& filter) {
        m_statusLabel->setText(QStringLiteral("Selection filter: %1").arg(filter));
    });

    connect(m_preViewport, &Viewport3DWidget::cursorWorldChanged, this, &MainWindow::onCursorWorldChanged);
    connect(m_postViewport, &Viewport3DWidget::cursorWorldChanged, this, &MainWindow::onCursorWorldChanged);
}

void MainWindow::buildStatusControls()
{
    m_statusLabel = new QLabel(QStringLiteral("Ready"), this);
    m_taskLabel = new QLabel(QStringLiteral("Tasks: Idle"), this);
    m_coordLabel = new QLabel(QStringLiteral("X: 0.00  Y: 0.00  Z: 0.00"), this);

    statusBar()->addWidget(m_statusLabel, 1);
    statusBar()->addPermanentWidget(m_taskLabel);

    for (const char* snap : {"Snap: Node", "Snap: Grid", "Snap: Edge"}) {
        auto* btn = new QToolButton(this);
        btn->setText(QString::fromLatin1(snap));
        btn->setCheckable(true);
        btn->setChecked(QString::fromLatin1(snap) == QLatin1String("Snap: Node"));
        btn->setAutoRaise(true);
        statusBar()->addPermanentWidget(btn);
    }

    auto* unitsCombo = new QComboBox(this);
    unitsCombo->addItems({QStringLiteral("mm / t / s / N"), QStringLiteral("m / kg / s / N")});
    statusBar()->addPermanentWidget(unitsCombo);
    statusBar()->addPermanentWidget(m_coordLabel);
}

void MainWindow::runBackgroundTask(const QString& taskName, std::function<bool(MeshSceneSnapshot&, QString&)> work)
{
    if (m_meshBusy) {
        m_statusLabel->setText(QStringLiteral("Kernel busy — please wait for current meshing step to finish"));
        return;
    }

    m_meshBusy = true;
    m_taskLabel->setText(QStringLiteral("Tasks: %1...").arg(taskName));
    m_statusLabel->setText(QStringLiteral("Running %1...").arg(taskName));

    QPointer<MainWindow> self(this);
    std::thread([self, taskName, work = std::move(work)]() mutable {
        auto resultScene = std::make_shared<MeshSceneSnapshot>();
        QString errMsg;
        const bool ok = work(*resultScene, errMsg);

        QMetaObject::invokeMethod(qApp, [self, taskName, ok, resultScene, errMsg]() {
            if (!self)
                return;
            self->m_meshBusy = false;
            self->m_taskLabel->setText(QStringLiteral("Tasks: Idle"));
            if (!ok) {
                self->m_statusLabel->setText(QStringLiteral("%1 failed: %2").arg(taskName, errMsg));
                QMessageBox::warning(self, taskName, errMsg);
                return;
            }
            self->m_activeScene = std::make_unique<MeshSceneSnapshot>(*resultScene);
            self->applySceneToViewports(*self->m_activeScene);
        }, Qt::QueuedConnection);
    }).detach();
}

void MainWindow::applySceneToViewports(const MeshSceneSnapshot& scene)
{
#ifdef MESHER_HAS_BACKEND
    std::vector<std::array<double, 3>> pts(scene.points.size());
    for (size_t i = 0; i < scene.points.size(); ++i)
        pts[i] = {scene.points[i].x(), scene.points[i].y(), scene.points[i].z()};

    if (scene.is1DMesh) {
        m_preViewport->setEdgeMesh(pts, scene.bars);
        m_postViewport->setEdgeMesh(pts, scene.bars);
    } else {
        m_preViewport->setSurfaceElements(
            pts, scene.surfaceTriangles, scene.surfaceFaceIds, scene.surfaceQuads, scene.surfaceQuadFaceIds);
        m_postViewport->setSurfaceElements(
            pts, scene.surfaceTriangles, scene.surfaceFaceIds, scene.surfaceQuads, scene.surfaceQuadFaceIds);
        m_preViewport->setHighlightEdges(scene.topology.freeEdges, scene.topology.nonManifoldEdges);
        m_preViewport->setQualityHeatmap(scene.vertexQualityBadness);
    }

    QStringList tags;
    for (const auto& lbl : scene.faceLabels)
        tags << QString::fromStdString(lbl);

    const int elemTotal = scene.is1DMesh
        ? static_cast<int>(scene.bars.size())
        : (scene.is2DShellMesh
               ? static_cast<int>(scene.surfaceTriangles.size() + scene.surfaceQuads.size())
               : static_cast<int>(scene.tets.size() + scene.prisms.size() + scene.hexes.size()));
    m_modelTreeModel->updateMeshStats(static_cast<int>(scene.points.size()), elemTotal, tags);
    refreshGlobalSearchIndex();
    m_statusLabel->setText(QString::fromStdString(scene.summaryText));
#else
    (void)scene;
#endif
}

QString MainWindow::ensureActiveCadPath()
{
#ifdef MESHER_HAS_BACKEND
    if (m_activeStepPath.isEmpty()) {
        const QString defaultPath = QDir(QStandardPaths::writableLocation(QStandardPaths::TempLocation))
                                        .filePath(QStringLiteral("mesher_mani_duct.step"));
        std::string err;
        if (!MeshingPipeline::createDefaultDuctStep(defaultPath.toStdString(), &err)) {
            QMessageBox::warning(this, QStringLiteral("STEP Generation Error"), QString::fromStdString(err));
            return {};
        }
        m_activeStepPath = defaultPath;
    }
    return m_activeStepPath;
#else
    return {};
#endif
}

void MainWindow::onImportStepTriggered()
{
#ifdef MESHER_HAS_BACKEND
    const QString selected = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Import CAD / Surface File"),
        QDir::currentPath(),
        QStringLiteral(
            "CAD & Surface Files (*.step *.stp *.igs *.iges *.brep *.stl);;"
            "STEP Files (*.step *.stp);;"
            "IGES Files (*.igs *.iges);;"
            "OpenCASCADE BREP (*.brep);;"
            "STL Surface Mesh (*.stl);;"
            "All Files (*)"));
    if (selected.isEmpty())
        return;

    m_activeStepPath = selected;
    const std::string stdPath = selected.toStdString();
    runBackgroundTask(QStringLiteral("Import CAD Geometry"), [stdPath](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::importCadPreview(stdPath, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable OCCT/Netgen."));
#endif
}

void MainWindow::onImportMeshTriggered()
{
#ifdef MESHER_HAS_BACKEND
    const QString selected = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Import External Mesh"),
        QDir::currentPath(),
        QStringLiteral(
            "All Supported Meshes (*.cgns *.msh *.bdf *.fem *.nas *.dat *.su2 *.inp *.vtk *.vtu *.mesh *.vol *.stl *.obj);;"
            "CGNS Mesh (*.cgns);;"
            "Gmsh ASCII Mesh (*.msh);;"
            "NASTRAN / OptiStruct / HyperMesh Bulk (*.bdf *.fem *.nas *.dat);;"
            "SU2 Mesh (*.su2);;"
            "Abaqus Input Mesh (*.inp);;"
            "VTK / ParaView Mesh (*.vtk *.vtu);;"
            "MMG / Medit Mesh (*.mesh);;"
            "Netgen VOL Mesh (*.vol);;"
            "STL / OBJ Surface Mesh (*.stl *.obj);;"
            "All Files (*)"));
    if (selected.isEmpty())
        return;

    const std::string stdPath = selected.toStdString();
    runBackgroundTask(QStringLiteral("Import External Mesh"), [stdPath](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::importExternalMesh(stdPath, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable external mesh import."));
#endif
}

void MainWindow::onRun1dBeamTriggered()
{
#ifdef MESHER_HAS_BACKEND
    const QString cadPath = ensureActiveCadPath();
    if (cadPath.isEmpty())
        return;

    const std::string stdPath = cadPath.toStdString();
    const double beamLen = m_meshConfig ? m_meshConfig->beamTargetLengthMm : 10.0;
    runBackgroundTask(QStringLiteral("1D Beam/Edge Mesh (BAR_2)"), [stdPath, beamLen](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runCadTo1dBeamMesh(stdPath, beamLen, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable 1D meshing."));
#endif
}

void MainWindow::onRun2dShellTriggered(bool quadDominated)
{
#ifdef MESHER_HAS_BACKEND
    const QString cadPath = ensureActiveCadPath();
    if (cadPath.isEmpty())
        return;

    const std::string stdPath = cadPath.toStdString();
    const NetgenMeshSettings settings = m_meshConfig ? m_meshConfig->netgen : NetgenMeshSettings{};
    const QString label = quadDominated
        ? QStringLiteral("2D Shell Mesh (Quad-Dominant)")
        : QStringLiteral("2D Shell Mesh (Triangle TRI_3)");
    runBackgroundTask(label, [stdPath, quadDominated, settings](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runCadTo2dShellMesh(stdPath, quadDominated, settings, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable 2D shell meshing."));
#endif
}

void MainWindow::onRunNetgenTriggered()
{
#ifdef MESHER_HAS_BACKEND
    const QString cadPath = ensureActiveCadPath();
    if (cadPath.isEmpty())
        return;

    const std::string stdPath = cadPath.toStdString();
    const NetgenMeshSettings settings = m_meshConfig ? m_meshConfig->netgen : NetgenMeshSettings{};
    runBackgroundTask(QStringLiteral("Netgen 3D Volume Mesh"), [stdPath, settings](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runCadToNetgen(stdPath, settings, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable Netgen."));
#endif
}

void MainWindow::onRunMmgAdaptTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || m_activeScene->tets.empty()) {
        onRunNetgenTriggered();
        return;
    }
    const MeshSceneSnapshot inputCopy = *m_activeScene;
    const double targetSize = m_meshConfig ? m_meshConfig->mmgTargetEdgeMm : 0.0;
    runBackgroundTask(QStringLiteral("MMG3D Adaptation"), [inputCopy, targetSize](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runMmgAdaptationWithTarget(inputCopy, targetSize, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onRunBoundaryLayerTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || m_activeScene->surfaceTriangles.empty()) {
        QMessageBox::information(this, QStringLiteral("Boundary Layer"),
                                 QStringLiteral("Run Netgen STEP Mesh first so wall surface triangles exist."));
        return;
    }
    const MeshSceneSnapshot inputCopy = *m_activeScene;
    const UserMeshConfig cfg = m_meshConfig ? *m_meshConfig : UserMeshConfig{};
    runBackgroundTask(QStringLiteral("BL Prism Extrusion"), [inputCopy, cfg](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runBoundaryLayerPrismsWithSettings(
            inputCopy,
            cfg.fluidDensity,
            cfg.flowVelocity,
            cfg.dynamicViscosity,
            cfg.refLength,
            cfg.targetYPlus,
            cfg.blLayers,
            cfg.blGrowthRatio,
            out,
            &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onRunStructuredTfiTriggered()
{
#ifdef MESHER_HAS_BACKEND
    runBackgroundTask(QStringLiteral("Structured TFI CHT"), [](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runStructuredTfiCht(out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onCheckQualityTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene) {
        QMessageBox::information(this, QStringLiteral("Quality Metrics"),
                                 QStringLiteral("Generate a mesh first via Mesher → Run Surface + Volume Mesh."));
        return;
    }
    if (m_activeScene->is1DMesh) {
        const auto& q = m_activeScene->quality1D;
        QMessageBox::information(
            this,
            QStringLiteral("1D Beam / Edge Quality Report"),
            QStringLiteral(
                "Source: %1\n"
                "BAR_2 Elements: %2  (zero-length: %3)\n\n"
                "Min Length : %4 mm\n"
                "Max Length : %5 mm\n"
                "Avg Length : %6 mm\n"
                "Length Ratio (max/min): %7")
                .arg(QString::fromStdString(m_activeScene->sourceLabel))
                .arg(q.barCount)
                .arg(q.zeroLengthCount)
                .arg(q.minLength, 0, 'f', 4)
                .arg(q.maxLength, 0, 'f', 4)
                .arg(q.avgLength, 0, 'f', 4)
                .arg(q.lengthRatio, 0, 'f', 3));
    } else if (m_activeScene->is2DShellMesh) {
        const auto& q = m_activeScene->quality2D;
        QMessageBox::information(
            this,
            QStringLiteral("2D Shell Quality Report"),
            QStringLiteral(
                "Source: %1\n"
                "QUAD_4: %2 | TRI_3: %3 | Degenerate: %4\n\n"
                "Min Area       : %5 mm^2\n"
                "Aspect Ratio   : max = %6, avg = %7  (ideal 1.0)\n"
                "Skewness       : max = %8, avg = %9  (ideal 0.0)\n"
                "Max Quad Warpage: %10 deg")
                .arg(QString::fromStdString(m_activeScene->sourceLabel))
                .arg(q.quadCount)
                .arg(q.triCount)
                .arg(q.degenerateCount)
                .arg(q.minArea, 0, 'f', 4)
                .arg(q.maxAspectRatio, 0, 'f', 3)
                .arg(q.avgAspectRatio, 0, 'f', 3)
                .arg(q.maxSkewness, 0, 'f', 4)
                .arg(q.avgSkewness, 0, 'f', 4)
                .arg(q.maxWarpageDeg, 0, 'f', 2));
    } else if (!m_activeScene->tets.empty()) {
        const auto& q = m_activeScene->qualityReport;
        QMessageBox::information(
            this,
            QStringLiteral("Eigen Tetrahedron Quality Report"),
            QStringLiteral(
                "Source: %1\n"
                "Tetrahedra: %2\n"
                "Inverted (det J <= 0): %3\n\n"
                "Scaled Jacobian : min = %4, avg = %5  (ideal 1.0)\n"
                "Aspect Ratio    : max = %6, avg = %7  (ideal 1.0)\n"
                "Skewness        : max = %8, avg = %9  (ideal 0.0)\n"
                "Orthogonality   : min = %10, avg = %11  (%12 interior faces)")
                .arg(QString::fromStdString(m_activeScene->sourceLabel))
                .arg(q.tetCount)
                .arg(q.invertedCount)
                .arg(q.minScaledJacobian, 0, 'f', 4)
                .arg(q.avgScaledJacobian, 0, 'f', 4)
                .arg(q.maxAspectRatio, 0, 'f', 3)
                .arg(q.avgAspectRatio, 0, 'f', 3)
                .arg(q.maxSkewness, 0, 'f', 4)
                .arg(q.avgSkewness, 0, 'f', 4)
                .arg(q.minOrthogonality, 0, 'f', 4)
                .arg(q.avgOrthogonality, 0, 'f', 4)
                .arg(q.interiorFaceCount));
    } else {
        QMessageBox::information(
            this,
            QStringLiteral("Structured / Prism Quality Report"),
            QString::fromStdString(m_activeScene->summaryText));
    }
#endif
}

void MainWindow::onExportCgnsTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene) {
        QMessageBox::information(this, QStringLiteral("Export Mesh"),
                                 QStringLiteral("Generate or import a mesh first before exporting."));
        return;
    }

    const QString cgnsFilter = QStringLiteral("CGNS Mesh (*.cgns)");
    const QString gmshFilter = QStringLiteral("Gmsh ASCII Mesh (*.msh)");
    const QString nastranFilter = QStringLiteral("NASTRAN / OptiStruct Bulk Data (*.fem *.bdf *.nas)");
    const QString su2Filter = QStringLiteral("SU2 Mesh (*.su2)");
    const QString abaqusFilter = QStringLiteral("Abaqus Input Mesh (*.inp)");
    const QString vtuFilter = QStringLiteral("VTK XML Unstructured Grid (*.vtu)");
    const QString meditFilter = QStringLiteral("MMG / Medit Mesh (*.mesh)");
    const QString stlFilter = QStringLiteral("STL Surface Mesh (*.stl)");
    const QString objFilter = QStringLiteral("Wavefront OBJ Surface Mesh (*.obj)");

    QString defaultExt = QStringLiteral("cgns");
    QString selectedFilter = cgnsFilter;
    const QString profileId = m_solverCombo ? m_solverCombo->currentData().toString() : QString();
    if (profileId == QLatin1String("optistruct")) {
        defaultExt = QStringLiteral("fem");
        selectedFilter = nastranFilter;
    } else if (profileId == QLatin1String("su2")) {
        defaultExt = QStringLiteral("su2");
        selectedFilter = su2Filter;
    }

    const QString allFilters = QStringList{
        cgnsFilter, gmshFilter, nastranFilter, su2Filter,
        abaqusFilter, vtuFilter, meditFilter, stlFilter, objFilter
    }.join(QStringLiteral(";;"));

    const QString savePath = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("Export Solver / Mesh Deck"),
        QDir::currentPath() + QStringLiteral("/mesher_mani_export.") + defaultExt,
        allFilters,
        &selectedFilter);
    if (savePath.isEmpty())
        return;

    std::string err;
    if (!MeshingPipeline::exportMesh(*m_activeScene, savePath.toStdString(), &err)) {
        QMessageBox::warning(this, QStringLiteral("Mesh Export Failed"), QString::fromStdString(err));
        return;
    }
    m_statusLabel->setText(QStringLiteral("Exported Mesh: %1").arg(savePath));
#else
    QMessageBox::information(this, QStringLiteral("Backend Disabled"),
                             QStringLiteral("Rebuild with -DENABLE_MESH_SPIKE=ON to enable mesh export."));
#endif
}

void MainWindow::onMeshSettingsTriggered()
{
#ifdef MESHER_HAS_BACKEND
    MeshSettingsDialog dlg(m_meshConfig ? *m_meshConfig : UserMeshConfig{}, this);
    if (dlg.exec() == QDialog::Accepted) {
        *m_meshConfig = dlg.config();
        m_statusLabel->setText(
            QStringLiteral("Updated Mesh Settings: min=%1, max=%2, y+=%3, L=%4 m")
                .arg(m_meshConfig->netgen.minh, 0, 'f', 2)
                .arg(m_meshConfig->netgen.maxh, 0, 'f', 2)
                .arg(m_meshConfig->targetYPlus, 0, 'f', 1)
                .arg(m_meshConfig->refLength, 0, 'f', 2));
    }
#endif
}

void MainWindow::onCheckFreeEdgesTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene) {
        QMessageBox::information(this, QStringLiteral("Free Edges Check"),
                                 QStringLiteral("Generate or import a mesh first."));
        return;
    }
    const auto& topo = m_activeScene->topology;
    m_preViewport->setHighlightEdges(topo.freeEdges, topo.nonManifoldEdges);
    m_preViewport->setShowFreeEdgesEnabled(true);

    const QString msg = QStringLiteral(
        "Surface Topology Check (%1):\n\n"
        "Unique Edges      : %2\n"
        "Manifold (2-face) : %3\n"
        "Free / Naked (Red): %4\n"
        "Non-Manifold (Yel): %5\n"
        "Connected Shells  : %6\n"
        "Watertight Solid  : %7")
        .arg(QString::fromStdString(m_activeScene->sourceLabel))
        .arg(topo.uniqueEdgeCount)
        .arg(topo.manifoldEdgeCount)
        .arg(topo.freeEdgeCount)
        .arg(topo.nonManifoldEdgeCount)
        .arg(topo.connectedComponents)
        .arg(topo.watertight ? QStringLiteral("YES") : QStringLiteral("NO"));

    if (topo.freeEdgeCount > 0) {
        const auto ans = QMessageBox::question(
            this,
            QStringLiteral("Free / Open Edges Detected"),
            msg + QStringLiteral("\n\nFree edges are highlighted in red in the 3D viewport.\n"
                                 "Run Duplicate Node Equivalence Merge now?"));
        if (ans == QMessageBox::Yes)
            onMergeDuplicateNodesTriggered();
    } else {
        QMessageBox::information(this, QStringLiteral("Watertight Surface Check"), msg);
    }
#endif
}

void MainWindow::onMergeDuplicateNodesTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || m_activeScene->points.empty()) {
        QMessageBox::information(this, QStringLiteral("Equivalence Nodes"),
                                 QStringLiteral("Generate or import a mesh first."));
        return;
    }

    bool okTol = false;
    const double defaultTol = m_meshConfig ? m_meshConfig->mergeTolerance : 1e-4;
    const double tol = QInputDialog::getDouble(
        this,
        QStringLiteral("Merge Coincident Nodes (Equivalence)"),
        QStringLiteral("Search Tolerance:"),
        defaultTol,
        1e-8,
        100.0,
        6,
        &okTol);
    if (!okTol)
        return;
    if (m_meshConfig)
        m_meshConfig->mergeTolerance = tol;

    const MeshSceneSnapshot inputCopy = *m_activeScene;
    runBackgroundTask(QStringLiteral("Node Equivalence Merge"), [inputCopy, tol](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        int merged = 0;
        const bool ok = MeshingPipeline::mergeCoincidentNodes(inputCopy, tol, out, merged, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onHealAndSewCadTriggered()
{
#ifdef MESHER_HAS_BACKEND
    const QString cadPath = ensureActiveCadPath();
    if (cadPath.isEmpty())
        return;
    if (cadPath.endsWith(QStringLiteral(".stl"), Qt::CaseInsensitive)) {
        QMessageBox::information(this, QStringLiteral("CAD Stitch & Heal"),
                                 QStringLiteral("STL has no B-Rep CAD topology. Use Check Free Edges + Merge Coincident Nodes for STL repair."));
        return;
    }

    bool okTol = false;
    const double defaultTol = m_meshConfig ? m_meshConfig->cadHealTolerance : 0.05;
    const double tol = QInputDialog::getDouble(
        this,
        QStringLiteral("OCCT CAD Heal & Surface Sewing"),
        QStringLiteral("Stitching Tolerance:"),
        defaultTol,
        1e-5,
        50.0,
        4,
        &okTol);
    if (!okTol)
        return;
    if (m_meshConfig)
        m_meshConfig->cadHealTolerance = tol;

    const QString healedBrepPath = QDir(QStandardPaths::writableLocation(QStandardPaths::TempLocation))
                                       .filePath(QStringLiteral("mesher_mani_healed.brep"));
    const std::string inStd = cadPath.toStdString();
    const std::string outStd = healedBrepPath.toStdString();
    const NetgenMeshSettings ngSettings = m_meshConfig ? m_meshConfig->netgen : NetgenMeshSettings{};

    std::string healSummary;
    std::string healErr;
    if (!MeshingPipeline::healAndSewCad(inStd, outStd, tol, healSummary, &healErr)) {
        QMessageBox::warning(this, QStringLiteral("CAD Heal Failed"), QString::fromStdString(healErr));
        return;
    }

    m_activeStepPath = healedBrepPath;
    QMessageBox::information(
        this,
        QStringLiteral("CAD Heal & Stitch Complete"),
        QString::fromStdString(healSummary) + QStringLiteral("\n\nActive CAD updated to stitched BREP; re-meshing 2D/3D surface preview..."));

    runBackgroundTask(QStringLiteral("Remesh Stitched CAD"), [outStd, ngSettings](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        const bool ok = MeshingPipeline::runCadTo2dShellMesh(outStd, false, ngSettings, out, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onSmoothSurfaceTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || (m_activeScene->surfaceTriangles.empty() && m_activeScene->surfaceQuads.empty())) {
        QMessageBox::information(this, QStringLiteral("Laplacian Smooth"),
                                 QStringLiteral("Generate or import a 2D/3D surface mesh first."));
        return;
    }
    const MeshSceneSnapshot inputCopy = *m_activeScene;
    const int iters = m_meshConfig ? m_meshConfig->smoothIterations : 8;
    runBackgroundTask(QStringLiteral("Laplacian Surface Smoothing"), [inputCopy, iters](MeshSceneSnapshot& out, QString& errOut) {
        std::string err;
        int smoothed = 0;
        const bool ok = MeshingPipeline::smoothSurfaceScene(inputCopy, iters, 0.45, out, smoothed, &err);
        errOut = QString::fromStdString(err);
        return ok;
    });
#endif
}

void MainWindow::onMeasureTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || m_activeScene->points.empty()) {
        QMessageBox::information(this, QStringLiteral("Measure Bounds & Distance"),
                                 QStringLiteral("Generate or import a mesh first to measure dimensions."));
        return;
    }

    const auto& pts = m_activeScene->points;
    const auto& b = m_activeScene->bounds;
    const int nPts = static_cast<int>(pts.size());

    QDialog dlg(this);
    dlg.setWindowTitle(QStringLiteral("Model Bounds & Node-to-Node Distance"));
    auto* lay = new QVBoxLayout(&dlg);

    auto* summary = new QLabel(
        QStringLiteral(
            "Source: %1\n"
            "Nodes: %2   |   Free Edges: %3\n"
            "Bounding Box Span (Lx x Ly x Lz): %4 x %5 x %6\n"
            "Min: (%7, %8, %9)\n"
            "Max: (%10, %11, %12)")
            .arg(QString::fromStdString(m_activeScene->sourceLabel))
            .arg(nPts)
            .arg(m_activeScene->topology.freeEdgeCount)
            .arg(b.span.x(), 0, 'f', 3)
            .arg(b.span.y(), 0, 'f', 3)
            .arg(b.span.z(), 0, 'f', 3)
            .arg(b.minCorner.x(), 0, 'f', 3)
            .arg(b.minCorner.y(), 0, 'f', 3)
            .arg(b.minCorner.z(), 0, 'f', 3)
            .arg(b.maxCorner.x(), 0, 'f', 3)
            .arg(b.maxCorner.y(), 0, 'f', 3)
            .arg(b.maxCorner.z(), 0, 'f', 3),
        &dlg);
    lay->addWidget(summary);

    auto* form = new QFormLayout;
    auto* spinA = new QSpinBox(&dlg);
    auto* spinB = new QSpinBox(&dlg);
    spinA->setRange(1, nPts);
    spinB->setRange(1, nPts);
    spinA->setValue(std::clamp(m_pickedNodeA, 1, nPts));
    spinB->setValue(std::clamp(m_pickedNodeB, 1, nPts));
    auto* distLbl = new QLabel(&dlg);
    distLbl->setStyleSheet(QStringLiteral("color: #38bdf8; font-weight: bold;"));

    form->addRow(QStringLiteral("Node A ID (1..N):"), spinA);
    form->addRow(QStringLiteral("Node B ID (1..N):"), spinB);
    form->addRow(QStringLiteral("Measured Distance:"), distLbl);
    lay->addLayout(form);

    auto updateDist = [&]() {
        const auto& pA = pts[static_cast<size_t>(spinA->value() - 1)];
        const auto& pB = pts[static_cast<size_t>(spinB->value() - 1)];
        const auto d = pB - pA;
        distLbl->setText(QStringLiteral("%1  (dX=%2, dY=%3, dZ=%4)")
                             .arg(d.norm(), 0, 'f', 4)
                             .arg(d.x(), 0, 'f', 4)
                             .arg(d.y(), 0, 'f', 4)
                             .arg(d.z(), 0, 'f', 4));
    };
    connect(spinA, &QSpinBox::valueChanged, &dlg, updateDist);
    connect(spinB, &QSpinBox::valueChanged, &dlg, updateDist);
    updateDist();

    auto* okBtn = new QDialogButtonBox(QDialogButtonBox::Close, &dlg);
    connect(okBtn, &QDialogButtonBox::rejected, &dlg, &QDialog::accept);
    lay->addWidget(okBtn);
    dlg.exec();
#endif
}

void MainWindow::onAssignBoundaryConditionsTriggered()
{
#ifdef MESHER_HAS_BACKEND
    if (!m_activeScene || (m_activeScene->surfaceTriangles.empty() && m_activeScene->surfaceQuads.empty())) {
        QMessageBox::information(this, QStringLiteral("Boundary Conditions"),
                                 QStringLiteral("Generate or import a 2D/3D mesh first before assigning boundary conditions."));
        return;
    }

    BoundaryConditionDialog dlg(*m_activeScene, this);
    if (dlg.exec() != QDialog::Accepted)
        return;

    m_activeScene->patches = ShipBoundaryAssigner::toCgnsPatches(
        m_activeScene->surfaceTriangles,
        m_activeScene->surfaceQuads,
        dlg.groups(),
        &m_activeScene->surfaceFaceIds,
        &m_activeScene->surfaceQuadFaceIds);

    m_activeScene->faceLabels.clear();
    for (size_t i = 0; i < m_activeScene->patches.size(); ++i) {
        const auto& p = m_activeScene->patches[i];
        m_activeScene->faceLabels.push_back(
            "BC #" + std::to_string(i + 1) + ": " + p.name + " (" +
            ShipBoundaryAssigner::bcKindDisplayName(p.kind) + ")");
    }

    if (dlg.includeSampleFlowSolutions()) {
        const size_t primElems = !m_activeScene->tets.empty() || !m_activeScene->prisms.empty() || !m_activeScene->hexes.empty()
            ? (m_activeScene->tets.size() + m_activeScene->prisms.size() + m_activeScene->hexes.size())
            : (m_activeScene->surfaceTriangles.size() + m_activeScene->surfaceQuads.size());
        const double vel = m_meshConfig ? m_meshConfig->flowVelocity : 5.0;
        m_activeScene->solutionFields = ShipBoundaryAssigner::buildSampleFlowSolutions(
            m_activeScene->points, primElems, vel);
    } else {
        m_activeScene->solutionFields.clear();
    }

    applySceneToViewports(*m_activeScene);
    m_statusLabel->setText(
        QStringLiteral("Assigned %1 boundary condition groups (%2 flow solution fields)")
            .arg(m_activeScene->patches.size())
            .arg(m_activeScene->solutionFields.size()));
#endif
}

void MainWindow::onSolverProfileChanged(int index)
{
    if (index < 0 || index >= static_cast<int>(m_profiles.size()))
        return;

    const auto& info = m_profiles[index]->info();
    setWindowTitle(QStringLiteral("Mesher_mani 2026 - %1 | Crash comparison: Simulation to Physical Test")
                       .arg(info.displayName));
    m_exportBadge->setText(QStringLiteral("Export: %1").arg(info.exportFormat));
    m_modelTreeModel->updateSolverProfileCards(info.displayName, info.materialCards, info.boundaryConditions);
    refreshGlobalSearchIndex();
    m_statusLabel->setText(QStringLiteral("Active Solver Profile: %1 (%2)").arg(info.displayName, info.exportFormat));
}

void MainWindow::onPageLayoutChanged(int index)
{
    if (index == 0) {
        m_preViewport->show();
        m_rightSplitter->show();
        m_postViewport->show();
        m_xyPlot->show();
    } else if (index == 1) {
        m_preViewport->show();
        m_rightSplitter->hide();
    } else if (index == 2) {
        m_preViewport->hide();
        m_rightSplitter->show();
        m_postViewport->show();
        m_xyPlot->show();
    }
}

void MainWindow::onGlobalSearchActivated(const QString& entry)
{
    if (entry.contains(QStringLiteral(" > "))) {
        m_ribbon->activateToolByName(entry);
        return;
    }
    m_browserFilter->setText(entry);
    m_statusLabel->setText(QStringLiteral("Located entity: %1").arg(entry));
}

void MainWindow::onRibbonToolTriggered(const QString& tab, const QString& group, const QString& tool)
{
    if (tool == QLatin1String("Files"))
        onImportStepTriggered();
    else if (tool == QLatin1String("Import Mesh"))
        onImportMeshTriggered();
    else if (tab == QLatin1String("1D") &&
             (tool == QLatin1String("Bar2") || tool == QLatin1String("Beam") ||
              tool == QLatin1String("Rigids (RBE2)") || tool == QLatin1String("CBUSH") ||
              tool == QLatin1String("Spotweld")))
        onRun1dBeamTriggered();
    else if (tab == QLatin1String("2D") && tool == QLatin1String("Automesh"))
        onRun2dShellTriggered(true);
    else if (tab == QLatin1String("2D") &&
             (tool == QLatin1String("BatchMesher") || tool == QLatin1String("Ruled")))
        onRun2dShellTriggered(false);
    else if (tool == QLatin1String("Tetra (Netgen)"))
        onRunNetgenTriggered();
    else if (tool == QLatin1String("MMG Adapt"))
        onRunMmgAdaptTriggered();
    else if (tool == QLatin1String("Local Size"))
        onMeshSettingsTriggered();
    else if (tool == QLatin1String("AutoCleanup") || tool == QLatin1String("Stitch"))
        onHealAndSewCadTriggered();
    else if (tool == QLatin1String("Smooth"))
        onSmoothSurfaceTriggered();
    else if (tool == QLatin1String("Free Edges") || tool == QLatin1String("Model Checker"))
        onCheckFreeEdgesTriggered();
    else if (tool == QLatin1String("Penetration"))
        onMergeDuplicateNodesTriggered();
    else if (tool == QLatin1String("Measure"))
        onMeasureTriggered();
    else if (tool == QLatin1String("Boundary Groups"))
        onAssignBoundaryConditionsTriggered();
    else if (tool == QLatin1String("CFD Boundary Layer"))
        onRunBoundaryLayerTriggered();
    else if (tool == QLatin1String("Hexa Map"))
        onRunStructuredTfiTriggered();
    else if (tool == QLatin1String("Check Jacobian") || tool == QLatin1String("Quality Index"))
        onCheckQualityTriggered();
    else if (tool == QLatin1String("Export CGNS") || tool == QLatin1String("Solver Deck"))
        onExportCgnsTriggered();
    else
        m_statusLabel->setText(QStringLiteral("Tool [%1 / %2]: %3").arg(tab, group, tool));
}

void MainWindow::onBrowserFilterChanged(const QString& text)
{
    m_modelProxy->setFilterFixedString(text);
    m_sessionProxy->setFilterFixedString(text);
    if (!text.isEmpty())
        m_modelTreeView->expandAll();
}

void MainWindow::onCursorWorldChanged(double x, double y, double z)
{
    m_coordLabel->setText(QStringLiteral("X: %1  Y: %2  Z: %3")
                              .arg(x, 0, 'f', 2)
                              .arg(y, 0, 'f', 2)
                              .arg(z, 0, 'f', 2));
}

void MainWindow::refreshGlobalSearchIndex()
{
    QStringList all = m_ribbon->searchableTools();
    all << m_modelTreeModel->searchableEntries();
    all << m_sessionTreeModel->searchableEntries();
    all.removeDuplicates();
    m_searchBar->setSearchItems(all);
}

void MainWindow::applyCaeStyleSheet()
{
    setStyleSheet(QStringLiteral(R"(
        QMainWindow, QWidget {
            background-color: #161b22;
            color: #e2e8f0;
            font-size: 12px;
        }
        QMenuBar, QStatusBar {
            background-color: #0d1117;
            border-bottom: 1px solid #30363d;
        }
        #HeaderStrip {
            background-color: #1c222b;
            border-bottom: 1px solid #30363d;
        }
        #BadgeLabel {
            background-color: #1e293b;
            border: 1px solid #38bdf8;
            border-radius: 3px;
            padding: 2px 6px;
            color: #7dd3fc;
            font-size: 11px;
        }
        #RibbonTabs::pane {
            border-top: 1px solid #30363d;
            border-bottom: 1px solid #30363d;
            background-color: #1b212a;
        }
        #RibbonTabs QTabBar::tab {
            padding: 5px 10px;
            background-color: #161b22;
            color: #94a3b8;
            border-right: 1px solid #262c36;
        }
        #RibbonTabs QTabBar::tab:selected {
            background-color: #212834;
            color: #f8fafc;
            border-bottom: 2px solid #38bdf8;
        }
        #RibbonGroup {
            background-color: #202733;
            border: 1px solid #2d3748;
            border-radius: 4px;
        }
        #RibbonGroupCaption {
            color: #94a3b8;
            font-size: 10px;
            border-top: 1px solid #2d3748;
            padding-top: 1px;
        }
        #RibbonToolButton {
            padding: 2px 4px;
            border-radius: 3px;
            font-size: 11px;
        }
        #RibbonToolButton:hover {
            background-color: #2d3748;
        }
        #ViewportFloatingBar {
            background-color: rgba(15, 23, 42, 210);
            border: 1px solid #334155;
            border-radius: 4px;
        }
        #ViewportTitleLabel {
            color: #7dd3fc;
            font-weight: bold;
            font-size: 11px;
        }
        #TimelineBar {
            background-color: #11161d;
            border-top: 1px solid #30363d;
        }
        #TimelineReadout {
            color: #38bdf8;
            font-weight: bold;
        }
        QDockWidget::title {
            background-color: #1c222b;
            padding: 5px;
            font-weight: bold;
        }
        QTreeView, QLineEdit, QComboBox {
            background-color: #0d1117;
            border: 1px solid #30363d;
            border-radius: 3px;
            padding: 2px 5px;
        }
        QToolButton:checked {
            background-color: #1d4ed8;
            color: #ffffff;
            border-radius: 3px;
        }
    )"));
}
