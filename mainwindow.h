#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QString>
#include <functional>
#include <memory>
#include <vector>

class GlobalSearchBar;
class ISolverProfile;
class ModelBrowserModel;
class QComboBox;
class QDockWidget;
class QLabel;
class QLineEdit;
class QSortFilterProxyModel;
class QSplitter;
class QTreeView;
class RibbonBar;
class SimulationTimelineController;
class TimelineBar;
class Viewport3DWidget;
class XYPlotWidget;
struct MeshSceneSnapshot;
struct UserMeshConfig;

QT_BEGIN_NAMESPACE
namespace Ui {
class MainWindow;
}
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

private slots:
    void onSolverProfileChanged(int index);
    void onPageLayoutChanged(int index);
    void onGlobalSearchActivated(const QString& entry);
    void onRibbonToolTriggered(const QString& tab, const QString& group, const QString& tool);
    void onBrowserFilterChanged(const QString& text);
    void onCursorWorldChanged(double x, double y, double z);

    void onImportStepTriggered();
    void onImportMeshTriggered();
    void onRun1dBeamTriggered();
    void onRun2dShellTriggered(bool quadDominated);
    void onRunNetgenTriggered();
    void onRunMmgAdaptTriggered();
    void onRunBoundaryLayerTriggered();
    void onRunStructuredTfiTriggered();
    void onCheckQualityTriggered();
    void onMeshSettingsTriggered();
    void onCheckFreeEdgesTriggered();
    void onMergeDuplicateNodesTriggered();
    void onHealAndSewCadTriggered();
    void onSmoothSurfaceTriggered();
    void onMeasureTriggered();
    void onAssignBoundaryConditionsTriggered();
    void onExportCgnsTriggered();

private:
    QString ensureActiveCadPath();
    void buildMenus();
    void buildHeaderAndRibbon(QWidget* centralHost);
    void buildModelBrowserDock();
    void buildCentralViewports(QWidget* centralHost);
    void buildStatusControls();
    void refreshGlobalSearchIndex();
    void applyCaeStyleSheet();
    void applySceneToViewports(const MeshSceneSnapshot& scene);
    void runBackgroundTask(const QString& taskName, std::function<bool(MeshSceneSnapshot&, QString&)> work);

    Ui::MainWindow* ui = nullptr;

    std::vector<std::unique_ptr<ISolverProfile>> m_profiles;
    SimulationTimelineController* m_timeline = nullptr;
    std::unique_ptr<MeshSceneSnapshot> m_activeScene;
    std::unique_ptr<UserMeshConfig> m_meshConfig;
    QString m_activeStepPath;
    bool m_meshBusy = false;
    int m_pickedNodeA = 1;
    int m_pickedNodeB = 2;

    QComboBox* m_solverCombo = nullptr;
    QLabel* m_exportBadge = nullptr;
    QComboBox* m_pageCombo = nullptr;
    GlobalSearchBar* m_searchBar = nullptr;
    RibbonBar* m_ribbon = nullptr;

    QDockWidget* m_browserDock = nullptr;
    QLineEdit* m_browserFilter = nullptr;
    ModelBrowserModel* m_modelTreeModel = nullptr;
    ModelBrowserModel* m_sessionTreeModel = nullptr;
    QSortFilterProxyModel* m_modelProxy = nullptr;
    QSortFilterProxyModel* m_sessionProxy = nullptr;
    QTreeView* m_modelTreeView = nullptr;
    QTreeView* m_sessionTreeView = nullptr;

    QSplitter* m_mainSplitter = nullptr;
    QSplitter* m_rightSplitter = nullptr;
    Viewport3DWidget* m_preViewport = nullptr;
    Viewport3DWidget* m_postViewport = nullptr;
    XYPlotWidget* m_xyPlot = nullptr;
    TimelineBar* m_timelineBar = nullptr;

    QLabel* m_statusLabel = nullptr;
    QLabel* m_taskLabel = nullptr;
    QLabel* m_coordLabel = nullptr;
};

#endif // MAINWINDOW_H
