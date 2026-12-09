#include "RibbonBar.h"

#include <QApplication>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QStyle>
#include <QTabWidget>
#include <QToolButton>
#include <QVBoxLayout>
#include <vector>

namespace {

struct ToolSpec
{
    const char* name;
    QStyle::StandardPixmap icon;
};

struct GroupSpec
{
    const char* title;
    std::vector<ToolSpec> tools;
};

struct TabSpec
{
    const char* title;
    std::vector<GroupSpec> groups;
};

QWidget* createGroupWidget(
    const QString& tabTitle,
    const GroupSpec& group,
    RibbonBar* owner,
    QStringList& outSearchable)
{
    auto* box = new QFrame;
    box->setObjectName(QStringLiteral("RibbonGroup"));
    auto* vLayout = new QVBoxLayout(box);
    vLayout->setContentsMargins(6, 4, 6, 2);
    vLayout->setSpacing(2);

    auto* row = new QHBoxLayout;
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(3);

    const QString groupTitle = QString::fromLatin1(group.title);
    for (const auto& tool : group.tools) {
        const QString toolName = QString::fromLatin1(tool.name);
        outSearchable << QStringLiteral("%1 > %2 > %3").arg(tabTitle, groupTitle, toolName);

        auto* btn = new QToolButton;
        btn->setObjectName(QStringLiteral("RibbonToolButton"));
        btn->setText(toolName);
        btn->setIcon(QApplication::style()->standardIcon(tool.icon));
        btn->setIconSize(QSize(18, 18));
        btn->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        btn->setAutoRaise(true);
        btn->setMinimumWidth(54);
        btn->setToolTip(QStringLiteral("%1 (%2 / %3)").arg(toolName, tabTitle, groupTitle));

        QObject::connect(btn, &QToolButton::clicked, owner, [owner, tabTitle, groupTitle, toolName]() {
            emit owner->toolTriggered(tabTitle, groupTitle, toolName);
        });
        row->addWidget(btn);
    }

    auto* caption = new QLabel(groupTitle);
    caption->setObjectName(QStringLiteral("RibbonGroupCaption"));
    caption->setAlignment(Qt::AlignCenter);

    vLayout->addLayout(row);
    vLayout->addWidget(caption);
    return box;
}

} // namespace

RibbonBar::RibbonBar(QWidget* parent)
    : QWidget(parent)
    , m_tabs(new QTabWidget(this))
{
    m_tabs->setObjectName(QStringLiteral("RibbonTabs"));
    m_tabs->setDocumentMode(true);
    m_tabs->setMaximumHeight(104);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);
    root->addWidget(m_tabs);

    buildTabs();

    connect(m_tabs, &QTabWidget::currentChanged, this, [this](int idx) {
        if (idx >= 0)
            emit tabChanged(m_tabs->tabText(idx));
    });
}

void RibbonBar::buildTabs()
{
    const std::vector<TabSpec> specs = {
        {"Sketch", {
            {"Draw", {{"Line", QStyle::SP_FileIcon}, {"Arc", QStyle::SP_BrowserReload}, {"Spline", QStyle::SP_ArrowRight}}},
            {"Constrain", {{"Dimensions", QStyle::SP_DialogApplyButton}, {"Symmetry", QStyle::SP_FileDialogListView}}}
        }},
        {"Topology", {
            {"Cleanup", {{"AutoCleanup", QStyle::SP_DialogResetButton}, {"Stitch", QStyle::SP_DialogOkButton}, {"Suppress", QStyle::SP_DialogCancelButton}}},
            {"Features", {{"Midsurface", QStyle::SP_FileDialogDetailedView}, {"Defeature", QStyle::SP_TrashIcon}, {"Split", QStyle::SP_ArrowForward}}}
        }},
        {"1D", {
            {"Lines", {{"Bar2", QStyle::SP_ArrowRight}, {"Beam", QStyle::SP_FileDialogListView}, {"Rigids (RBE2)", QStyle::SP_DialogYesButton}}},
            {"Springs", {{"CBUSH", QStyle::SP_BrowserReload}, {"Spotweld", QStyle::SP_DialogApplyButton}}}
        }},
        {"2D", {
            {"Surface Mesh", {{"Automesh", QStyle::SP_MediaPlay}, {"BatchMesher", QStyle::SP_FileDialogContentsView}, {"Ruled", QStyle::SP_ArrowForward}}},
            {"Quality", {{"Quality Index", QStyle::SP_MessageBoxInformation}, {"Smooth", QStyle::SP_BrowserReload}, {"Rebuild", QStyle::SP_DialogResetButton}}}
        }},
        {"3D", {
            {"Volume Mesh", {{"Tetra (Netgen)", QStyle::SP_MediaPlay}, {"CFD Boundary Layer", QStyle::SP_FileDialogDetailedView}, {"Hexa Map", QStyle::SP_FileDialogListView}}},
            {"Refine", {{"Local Size", QStyle::SP_ArrowUp}, {"MMG Adapt", QStyle::SP_BrowserReload}, {"Check Jacobian", QStyle::SP_DialogApplyButton}}}
        }},
        {"Assembly", {
            {"Home", {{"Files", QStyle::SP_DirOpenIcon}, {"Import Mesh", QStyle::SP_FileDialogContentsView}, {"Measure", QStyle::SP_FileDialogInfoView}, {"Move", QStyle::SP_ArrowRight}}},
            {"Organize", {{"Organize", QStyle::SP_FileDialogListView}, {"Libraries", QStyle::SP_DriveHDIcon}, {"Renumber", QStyle::SP_BrowserReload}, {"ID Manager", QStyle::SP_FileDialogDetailedView}}},
            {"AI/ML", {{"Mask", QStyle::SP_DialogDiscardButton}, {"Classify", QStyle::SP_ComputerIcon}}},
            {"Manage", {{"Parts", QStyle::SP_DirIcon}, {"Subsystems", QStyle::SP_FileDialogContentsView}, {"Mechanism", QStyle::SP_MediaSeekForward}}},
            {"Build", {{"Reps", QStyle::SP_DialogSaveButton}, {"Controls", QStyle::SP_FileDialogInfoView}, {"Scenario", QStyle::SP_MediaPlay}, {"Model Update", QStyle::SP_BrowserReload}}},
            {"Compare", {{"Verification", QStyle::SP_DialogApplyButton}, {"Comparison", QStyle::SP_FileDialogDetailedView}}}
        }},
        {"Connectors", {
            {"Create", {{"Spot", QStyle::SP_DialogYesButton}, {"Bolt", QStyle::SP_DialogOkButton}, {"Seam", QStyle::SP_ArrowRight}}},
            {"Realize", {{"Realize All", QStyle::SP_MediaPlay}, {"Unrealize", QStyle::SP_DialogCancelButton}}}
        }},
        {"Morph", {
            {"Freehand", {{"Morph Volume", QStyle::SP_FileDialogDetailedView}, {"Handles", QStyle::SP_ArrowUp}, {"Symmetry", QStyle::SP_BrowserReload}}}
        }},
        {"Model", {
            {"Setup", {{"Materials", QStyle::SP_FileIcon}, {"Properties", QStyle::SP_FileDialogInfoView}, {"Sets", QStyle::SP_FileDialogListView}}},
            {"Tags", {{"OCCT Face Map", QStyle::SP_DialogApplyButton}, {"Boundary Groups", QStyle::SP_DirIcon}}}
        }},
        {"Validate", {
            {"Checks", {{"Penetration", QStyle::SP_MessageBoxWarning}, {"Free Edges", QStyle::SP_MessageBoxInformation}, {"Model Checker", QStyle::SP_DialogApplyButton}}}
        }},
        {"Analyze", {
            {"Run", {{"Export CGNS", QStyle::SP_DialogSaveButton}, {"Solver Deck", QStyle::SP_FileDialogStart}, {"Launch Solve", QStyle::SP_MediaPlay}}}
        }},
        {"Post", {
            {"Results", {{"Contour", QStyle::SP_FileDialogDetailedView}, {"Deformed", QStyle::SP_ArrowForward}, {"Section Cut", QStyle::SP_DialogDiscardButton}}},
            {"Plot", {{"XY Curve", QStyle::SP_FileDialogInfoView}, {"Sync Frames", QStyle::SP_BrowserReload}}}
        }},
        {"PhysicsAI", {
            {"Surrogate", {{"Train Model", QStyle::SP_ComputerIcon}, {"Predict Field", QStyle::SP_MediaPlay}, {"Confidence", QStyle::SP_MessageBoxInformation}}}
        }}
    };

    int assemblyIndex = 0;
    for (int i = 0; i < static_cast<int>(specs.size()); ++i) {
        const auto& tab = specs[i];
        const QString tabTitle = QString::fromLatin1(tab.title);
        if (tabTitle == QLatin1String("Assembly"))
            assemblyIndex = i;

        auto* page = new QWidget;
        auto* hLayout = new QHBoxLayout(page);
        hLayout->setContentsMargins(6, 3, 6, 3);
        hLayout->setSpacing(6);

        for (const auto& group : tab.groups)
            hLayout->addWidget(createGroupWidget(tabTitle, group, this, m_searchableTools));

        hLayout->addStretch(1);
        m_tabs->addTab(page, tabTitle);
    }

    m_tabs->setCurrentIndex(assemblyIndex);
}

void RibbonBar::activateToolByName(const QString& qualifiedName)
{
    const QStringList parts = qualifiedName.split(QStringLiteral(" > "));
    if (parts.size() != 3)
        return;

    for (int i = 0; i < m_tabs->count(); ++i) {
        if (m_tabs->tabText(i) == parts[0]) {
            m_tabs->setCurrentIndex(i);
            break;
        }
    }
    emit toolTriggered(parts[0], parts[1], parts[2]);
}
