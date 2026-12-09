#include <QtTest/QtTest>

#include "core/BoundaryLayerMesher.h"
#include "core/MeshingPipeline.h"
#include "core/ModelBrowserModel.h"
#include "core/ShipBoundaryAssigner.h"
#include "core/SimulationTimelineController.h"
#include "core/SolverProfile.h"
#include "mainwindow.h"

#include <BRepPrimAPI_MakeBox.hxx>
#include <STEPControl_Writer.hxx>

#include <QDir>
#include <QTemporaryDir>
#include "ui/BoundaryConditionDialog.h"
#include "ui/GlobalSearchBar.h"
#include "ui/MeshSettingsDialog.h"
#include "ui/RibbonBar.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalSpy>
#include <QSpinBox>
#include <QTableWidget>
#include <set>

class UiQtTests : public QObject
{
    Q_OBJECT

private slots:
    void ribbonBarEmitsExpectedToolSignals();
    void globalSearchBarActivatesFilteredEntry();
    void timelineControllerUpdatesStepsAndSignals();
    void modelBrowserLazyLoadsAndUpdatesSolverCards();
    void meshSettingsDialogCalculatesYPlusAndPersistsConfig();
    void boundaryConditionDialogAutoClassifiesShipCfd();
    void mainWindowConstructsAndSwitchesSolverProfiles();
    void cadImportPreviewAndScaledStepMeshingSucceed();
    void d1DuctBoundaryPatchesInvariantToFaceOrderRotationTranslation();
    void d2BoundaryLayerPreservesCoreCapsLabelsAndRejectsUntagged();
};

void UiQtTests::ribbonBarEmitsExpectedToolSignals()
{
    RibbonBar ribbon;
    QSignalSpy toolSpy(&ribbon, &RibbonBar::toolTriggered);
    QSignalSpy tabSpy(&ribbon, &RibbonBar::tabChanged);

    const QStringList tools = ribbon.searchableTools();
    QVERIFY(tools.contains(QStringLiteral("Model > Tags > Boundary Groups")));
    QVERIFY(tools.contains(QStringLiteral("Assembly > Home > Import Mesh")));
    QVERIFY(tools.contains(QStringLiteral("3D > Refine > Local Size")));

    ribbon.activateToolByName(QStringLiteral("Model > Tags > Boundary Groups"));
    QCOMPARE(toolSpy.count(), 1);
    const QList<QVariant> args = toolSpy.takeFirst();
    QCOMPARE(args.at(0).toString(), QStringLiteral("Model"));
    QCOMPARE(args.at(1).toString(), QStringLiteral("Tags"));
    QCOMPARE(args.at(2).toString(), QStringLiteral("Boundary Groups"));
    QVERIFY(tabSpy.count() >= 1);
}

void UiQtTests::globalSearchBarActivatesFilteredEntry()
{
    GlobalSearchBar bar;
    bar.setSearchItems({
        QStringLiteral("Model > Tags > Boundary Groups"),
        QStringLiteral("3D > Refine > Local Size")
    });

    auto* edit = bar.findChild<QLineEdit*>();
    QVERIFY(edit != nullptr);

    QSignalSpy activatedSpy(&bar, &GlobalSearchBar::itemActivated);
    QTest::keyClicks(edit, QStringLiteral("Model > Tags > Boundary Groups"));
    QTest::keyClick(edit, Qt::Key_Return);

    QCOMPARE(activatedSpy.count(), 1);
    QCOMPARE(activatedSpy.takeFirst().at(0).toString(), QStringLiteral("Model > Tags > Boundary Groups"));
}

void UiQtTests::timelineControllerUpdatesStepsAndSignals()
{
    SimulationTimelineController ctrl;
    QCOMPARE(ctrl.currentStep(), 15);
    QCOMPARE(ctrl.totalSteps(), 50);
    QVERIFY(qAbs(ctrl.normalizedTime() - 0.3) < 1e-6);

    QSignalSpy frameSpy(&ctrl, &SimulationTimelineController::frameChanged);
    QSignalSpy playSpy(&ctrl, &SimulationTimelineController::playbackStateChanged);

    ctrl.stepForward();
    QCOMPARE(ctrl.currentStep(), 16);
    QCOMPARE(frameSpy.count(), 1);

    ctrl.setStep(50);
    QCOMPARE(ctrl.currentStep(), 50);
    QVERIFY(qAbs(ctrl.normalizedTime() - 1.0) < 1e-6);

    ctrl.play();
    QVERIFY(ctrl.isPlaying());
    ctrl.pause();
    QVERIFY(!ctrl.isPlaying());
    QCOMPARE(playSpy.count(), 2);
}

void UiQtTests::modelBrowserLazyLoadsAndUpdatesSolverCards()
{
    const auto profiles = SolverProfileRegistry::createDefaultProfiles();
    QCOMPARE(profiles.size(), size_t(4));

    ModelBrowserModel model(ModelBrowserModel::Mode::Model);
    const auto& su2 = profiles[1]->info();
    model.updateSolverProfileCards(su2.displayName, su2.materialCards, su2.boundaryConditions);
    model.updateMeshStats(5000, 12000, {QStringLiteral("BC #1: ShipHull (BCWall)")});

    const QStringList searchable = model.searchableEntries();
    QVERIFY(!searchable.isEmpty());

    // Verify lazy loading (fetchMore) on root/category items does not crash
    const int topRows = model.rowCount();
    QVERIFY(topRows > 0);
    for (int r = 0; r < topRows; ++r) {
        const QModelIndex idx = model.index(r, 0);
        if (model.canFetchMore(idx))
            model.fetchMore(idx);
    }
}

void UiQtTests::meshSettingsDialogCalculatesYPlusAndPersistsConfig()
{
    UserMeshConfig init;
    init.netgen.overrideSizeBounds = false;
    init.netgen.maxh = 20.0;
    init.beamTargetLengthMm = 15.0;
    init.targetYPlus = 1.0;

    MeshSettingsDialog dlg(init);
    const auto checkBoxes = dlg.findChildren<QCheckBox*>();
    QVERIFY(!checkBoxes.isEmpty());
    checkBoxes.first()->setChecked(true);

    const auto spins = dlg.findChildren<QDoubleSpinBox*>();
    QVERIFY(spins.size() >= 2);
    spins[1]->setValue(42.5); // maxh

    const UserMeshConfig out = dlg.config();
    QVERIFY(out.netgen.overrideSizeBounds);
    QCOMPARE(out.netgen.maxh, 42.5);
    QCOMPARE(out.beamTargetLengthMm, 15.0);
}

void UiQtTests::boundaryConditionDialogAutoClassifiesShipCfd()
{
    MeshSceneSnapshot scene;
    scene.sourceLabel = "ship_domain_test";
    scene.points = {
        {0.0, 0.0, 0.0}, {10.0, 0.0, 0.0}, {10.0, 4.0, 0.0}, {0.0, 4.0, 0.0},
        {0.0, 0.0, 4.0}, {10.0, 0.0, 4.0}, {10.0, 4.0, 4.0}, {0.0, 4.0, 4.0},
        {3.0, 1.0, 1.5}, {6.0, 1.8, 1.0}, {4.0, 1.2, 2.5}
    };
    scene.surfaceTriangles = {
        {0, 3, 7}, {0, 7, 4},
        {1, 5, 6}, {1, 6, 2},
        {8, 9, 10}
    };
    scene.surfaceQuads = {
        {0, 1, 5, 4},
        {0, 1, 2, 3},
        {4, 5, 6, 7}
    };

    BoundaryConditionDialog dlg(scene);
    auto* table = dlg.findChild<QTableWidget*>();
    QVERIFY(table != nullptr);

    const auto buttons = dlg.findChildren<QPushButton*>();
    QPushButton* autoBtn = nullptr;
    for (auto* b : buttons) {
        if (b->text().contains(QStringLiteral("Auto-Classify Ship CFD"))) {
            autoBtn = b;
            break;
        }
    }
    QVERIFY(autoBtn != nullptr);
    QTest::mouseClick(autoBtn, Qt::LeftButton);

    QVERIFY(dlg.groups().size() >= 4);
    QCOMPARE(table->rowCount(), static_cast<int>(dlg.groups().size()));

    auto* solCheck = dlg.findChild<QCheckBox*>();
    QVERIFY(solCheck != nullptr);
    QVERIFY(!dlg.includeSampleFlowSolutions());
    QTest::mouseClick(solCheck, Qt::LeftButton);
    QVERIFY(dlg.includeSampleFlowSolutions());
}

void UiQtTests::mainWindowConstructsAndSwitchesSolverProfiles()
{
    MainWindow win;
    win.resize(1280, 720);

    auto* badge = win.findChild<QLabel*>(QStringLiteral("BadgeLabel"));
    QVERIFY(badge != nullptr);

    const auto combos = win.findChildren<QComboBox*>();
    QComboBox* solverCombo = nullptr;
    for (auto* cb : combos) {
        if (cb->findText(QStringLiteral("OptiStruct")) >= 0) {
            solverCombo = cb;
            break;
        }
    }
    QVERIFY(solverCombo != nullptr);
    QCOMPARE(solverCombo->count(), 4);

    solverCombo->setCurrentIndex(1); // SU2
    QVERIFY(badge->text().contains(QStringLiteral(".su2")));
    QVERIFY(win.windowTitle().contains(QStringLiteral("SU2")));

    solverCombo->setCurrentIndex(0); // OptiStruct
    QVERIFY(badge->text().contains(QStringLiteral(".fem")));
}

void UiQtTests::cadImportPreviewAndScaledStepMeshingSucceed()
{
    QTemporaryDir tmpDir;
    QVERIFY(tmpDir.isValid());

    const QString stepPath = QDir(tmpDir.path()).filePath(QStringLiteral("micro_hull.step"));
    TopoDS_Shape smallBox = BRepPrimAPI_MakeBox(0.08, 0.03, 0.02).Shape();
    STEPControl_Writer writer;
    QCOMPARE(writer.Transfer(smallBox, STEPControl_AsIs), IFSelect_RetDone);
    QCOMPARE(writer.Write(stepPath.toStdString().c_str()), IFSelect_RetDone);

    MeshSceneSnapshot preview;
    std::string err;
    QVERIFY2(MeshingPipeline::importCadPreview(stepPath.toStdString(), preview, &err), err.c_str());
    QVERIFY(!preview.points.empty());
    QVERIFY(!preview.surfaceTriangles.empty());
    QCOMPARE(preview.faceLabels.size(), size_t(6));
    QVERIFY(preview.topology.watertight);

    NetgenMeshSettings defaults;
    MeshSceneSnapshot shellScene;
    QVERIFY2(MeshingPipeline::runCadTo2dShellMesh(stepPath.toStdString(), false, defaults, shellScene, &err), err.c_str());
    QVERIFY(shellScene.is2DShellMesh);
    QVERIFY(!shellScene.surfaceTriangles.empty());

    MeshSceneSnapshot volScene;
    QVERIFY2(MeshingPipeline::runCadToNetgen(stepPath.toStdString(), defaults, volScene, &err), err.c_str());
    QVERIFY(!volScene.tets.empty());
    QCOMPARE(volScene.qualityReport.invertedCount, 0);
}

void UiQtTests::d1DuctBoundaryPatchesInvariantToFaceOrderRotationTranslation()
{
    QTemporaryDir tmpDir;
    QVERIFY(tmpDir.isValid());
    const QString ductStep = QDir(tmpDir.path()).filePath(QStringLiteral("mesher_mani_duct.step"));
    std::string err;
    QVERIFY2(MeshingPipeline::createDefaultDuctStep(ductStep.toStdString(), &err), err.c_str());

    MeshSceneSnapshot baseScene;
    QVERIFY2(MeshingPipeline::runCadToNetgen(ductStep.toStdString(), NetgenMeshSettings{}, baseScene, &err), err.c_str());
    QCOMPARE(baseScene.patches.size(), size_t(3));

    auto patchTrisByName = [](const std::vector<CgnsBoundaryPatch>& patches, const std::string& name) {
        std::vector<std::array<int, 3>> out;
        for (const auto& p : patches) {
            if (p.name == name) {
                out = p.triangles;
                std::sort(out.begin(), out.end());
                break;
            }
        }
        return out;
    };

    const auto baseInlet = patchTrisByName(baseScene.patches, "inlet");
    const auto baseOutlet = patchTrisByName(baseScene.patches, "outlet");
    const auto baseWall = patchTrisByName(baseScene.patches, "duct_wall");
    QVERIFY(!baseInlet.empty());
    QVERIFY(!baseOutlet.empty());
    QVERIFY(!baseWall.empty());

    // Permute arbitrary OCC faceIds + rotate 35 deg + translate (45, -30, 18)
    std::vector<int> permutedIds(baseScene.surfaceFaceIds.size(), 1);
    for (size_t i = 0; i < baseScene.surfaceFaceIds.size(); ++i) {
        const int f = baseScene.surfaceFaceIds[i];
        permutedIds[i] = (f == 1) ? 5 : (f == 2 ? 1 : (f == 3 ? 2 : f));
    }

    const Eigen::AngleAxisd rot(0.61, Eigen::Vector3d(0.2, 0.3, 0.93).normalized());
    const Eigen::Vector3d shift(45.0, -30.0, 18.0);
    std::vector<Eigen::Vector3d> xformedPts = baseScene.points;
    for (auto& p : xformedPts)
        p = rot * p + shift;

    const auto permutedPatches = MeshingPipeline::classifyBoundaryPatches(
        xformedPts, baseScene.surfaceTriangles, permutedIds, true);

    QCOMPARE(permutedPatches.size(), size_t(3));
    QCOMPARE(patchTrisByName(permutedPatches, "inlet"), baseInlet);
    QCOMPARE(patchTrisByName(permutedPatches, "outlet"), baseOutlet);
    QCOMPARE(patchTrisByName(permutedPatches, "duct_wall"), baseWall);
}

void UiQtTests::d2BoundaryLayerPreservesCoreCapsLabelsAndRejectsUntagged()
{
    QTemporaryDir tmpDir;
    QVERIFY(tmpDir.isValid());
    const QString ductStep = QDir(tmpDir.path()).filePath(QStringLiteral("mesher_mani_duct.step"));
    std::string err;
    QVERIFY2(MeshingPipeline::createDefaultDuctStep(ductStep.toStdString(), &err), err.c_str());

    MeshSceneSnapshot tetScene;
    QVERIFY2(MeshingPipeline::runCadToNetgen(ductStep.toStdString(), NetgenMeshSettings{}, tetScene, &err), err.c_str());

    size_t origInletCount = 0, origOutletCount = 0;
    for (const auto& p : tetScene.patches) {
        if (p.kind == CgnsBcKind::Inflow)
            origInletCount += p.triangles.size();
        else if (p.kind == CgnsBcKind::Outflow)
            origOutletCount += p.triangles.size();
    }
    QVERIFY(origInletCount > 0);
    QVERIFY(origOutletCount > 0);

    // 1. Check single-label surface with no explicit wall tag fails loudly (D2c)
    MeshSceneSnapshot singleLabelScene;
    singleLabelScene.points = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    singleLabelScene.surfaceTriangles = {{0, 1, 2}};
    singleLabelScene.surfaceFaceIds = {1};
    singleLabelScene.faceLabels = {"Tag #1: STL_Surface"};
    MeshSceneSnapshot badOut;
    QVERIFY(!MeshingPipeline::runBoundaryLayerPrismsWithSettings(
        singleLabelScene, 1025.0, 5.0, 1.08e-3, 1.0, 1.0, 4, 1.2, badOut, &err));
    QVERIFY(!err.empty());

    // 2. Run BL extrusion with seawater defaults where y1 ~ 0.00466 mm < 0.02 mm clamp (D2a, b, d)
    MeshSceneSnapshot blScene;
    QVERIFY2(MeshingPipeline::runBoundaryLayerPrismsWithSettings(
        tetScene, 1025.0, 5.0, 1.08e-3, 1.0, 1.0, 4, 1.2, blScene, &err), err.c_str());

    // D2a: Core tets, inlet and outlet preserved + conformal interface at prism cap
    QCOMPARE(blScene.tets.size(), tetScene.tets.size());
    QVERIFY(!blScene.prisms.empty());
    size_t blInletCount = 0, blOutletCount = 0;
    std::vector<std::array<int, 3>> capPatchTris;
    for (const auto& p : blScene.patches) {
        if (p.kind == CgnsBcKind::Inflow)
            blInletCount += p.triangles.size();
        else if (p.kind == CgnsBcKind::Outflow)
            blOutletCount += p.triangles.size();
        else if (p.kind == CgnsBcKind::Interface)
            capPatchTris = p.triangles;
    }
    QCOMPARE(blInletCount, origInletCount);
    QCOMPARE(blOutletCount, origOutletCount);
    QVERIFY(!capPatchTris.empty());

    auto triKey = [](std::array<int, 3> t) {
        std::sort(t.begin(), t.end());
        return t;
    };
    std::set<std::array<int, 3>> tetFaceSet;
    for (const auto& t : blScene.tets) {
        tetFaceSet.insert(triKey({t[0], t[1], t[2]}));
        tetFaceSet.insert(triKey({t[0], t[1], t[3]}));
        tetFaceSet.insert(triKey({t[1], t[2], t[3]}));
        tetFaceSet.insert(triKey({t[0], t[2], t[3]}));
    }
    for (const auto& ct : capPatchTris) {
        QVERIFY(tetFaceSet.count(triKey(ct)) > 0);
    }

    // D2b: physicalYPlusHeightMm reports the actually used (clamped) height and warning
    const double unclampedMm = BoundaryLayerMesher::computeFirstLayerHeight(1025.0, 5.0, 1.08e-3, 1.0, 1.0) * 1000.0;
    const double expectedAch = 1.0 * (0.02 / unclampedMm);
    QVERIFY(std::abs(blScene.physicalYPlusHeightMm - 0.02) < 1e-6);
    QVERIFY(blScene.yPlusClamped);
    QCOMPARE(blScene.requestedYPlus, 1.0);
    QVERIFY(std::abs(blScene.achievedYPlus - expectedAch) < 1e-6);
    QVERIFY(blScene.achievedYPlus > 3.0);
    QCOMPARE(blScene.qualityReport.invertedCount, 0);
    QVERIFY(blScene.summaryText.find("WARNING") != std::string::npos);

    // Configurable limits disable clamping when lowered to 0.001 mm
    MeshSceneSnapshot blUnclamped;
    QVERIFY2(MeshingPipeline::runBoundaryLayerPrismsWithSettings(
        tetScene, 1025.0, 5.0, 1.08e-3, 1.0, 1.0, 4, 1.2, blUnclamped, &err, 0.001, 5.0), err.c_str());
    QVERIFY(!blUnclamped.yPlusClamped);
    QVERIFY(blUnclamped.physicalYPlusHeightMm < 0.01);
    QVERIFY(std::abs(blUnclamped.achievedYPlus - 1.0) < 1e-6);

    // D2d: Every faceId maps consistently to faceLabels (1-based) and tags match patch roles
    QCOMPARE(blScene.surfaceFaceIds.size(), blScene.surfaceTriangles.size());
    QVERIFY(blScene.faceLabels.size() >= 4);
    QVERIFY(blScene.faceLabels[0].find("Wall Base") != std::string::npos);
    QVERIFY(blScene.faceLabels[1].find("Prism Cap") != std::string::npos);
    for (int fid : blScene.surfaceFaceIds) {
        QVERIFY(fid >= 1 && static_cast<size_t>(fid) <= blScene.faceLabels.size());
    }
}

QTEST_MAIN(UiQtTests)
#include "UiQtTests.moc"
