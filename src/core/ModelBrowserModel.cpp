#include "ModelBrowserModel.h"

#include <QLocale>
#include <QPixmap>
#include <algorithm>

namespace {
constexpr int kLazyBatchSize = 50;
} // namespace

ModelBrowserModel::ModelBrowserModel(Mode mode, QObject* parent)
    : QAbstractItemModel(parent)
    , m_mode(mode)
    , m_root(std::make_unique<Node>())
{
    m_root->label = QStringLiteral("Root");
    if (m_mode == Mode::Model)
        populateModelTree();
    else
        populateSessionTree();
}

ModelBrowserModel::Node* ModelBrowserModel::addCategory(
    Node* parent,
    const QString& name,
    int count,
    const QString& typeTag,
    const QString& childPrefix,
    const QColor& swatch)
{
    auto node = std::make_unique<Node>();
    node->label = name;
    node->totalCount = count;
    node->typeTag = typeTag;
    node->childPrefix = childPrefix;
    node->swatch = swatch;
    node->parent = parent;
    Node* raw = node.get();
    parent->children.push_back(std::move(node));
    return raw;
}

void ModelBrowserModel::populateModelTree()
{
    Node* blocks = addCategory(m_root.get(), QStringLiteral("Blocks"), 2, QStringLiteral("Domain"), QStringLiteral("Block"));
    addCategory(blocks, QStringLiteral("Fluid_Domain_Exterior"), 0, QStringLiteral("Block"), {}, QColor("#38bdf8"));
    addCategory(blocks, QStringLiteral("Cab_Structural_Domain"), 0, QStringLiteral("Block"), {}, QColor("#f59e0b"));
    blocks->materializedChildren = 2;

    m_cardsCategory = addCategory(m_root.get(), QStringLiteral("Cards"), 16, QStringLiteral("Solver Card"), QStringLiteral("CARD"));

    Node* comps = addCategory(m_root.get(), QStringLiteral("Components"), 313, QStringLiteral("Component"), QStringLiteral("Part_Comp"));
    const struct { const char* name; const char* hex; } sampleComps[] = {
        {"Chassis_Frame_Rail", "#4ea8de"},
        {"Front_Bumper_Beam", "#f97316"},
        {"Cab_Shell_Outer", "#22c55e"},
        {"Hood_Assembly", "#eab308"},
        {"Windshield_Frame", "#38bdf8"},
        {"A_Pillar_Left", "#a855f7"},
        {"Cargo_Bed_Deck", "#ef4444"},
        {"Front_Axle_Subframe", "#14b8a6"},
    };
    for (const auto& c : sampleComps)
        addCategory(comps, QString::fromLatin1(c.name), 0, QStringLiteral("Component"), {}, QColor(c.hex));
    comps->materializedChildren = static_cast<int>(comps->children.size());

    Node* curves = addCategory(m_root.get(), QStringLiteral("Curves"), 13, QStringLiteral("Time Curve"), QStringLiteral("Sensor_Curve"));
    addCategory(curves, QStringLiteral("LOWER TORSO - Res. Accel"), 0, QStringLiteral("Curve"), {}, QColor("#3b82f6"));
    addCategory(curves, QStringLiteral("UPPER TORSO - Res. Accel"), 0, QStringLiteral("Curve"), {}, QColor("#22c55e"));
    addCategory(curves, QStringLiteral("HEAD - Res. Accel"), 0, QStringLiteral("Curve"), {}, QColor("#ef4444"));
    curves->materializedChildren = 3;

    // Large entity categories use lazy loading via canFetchMore()/fetchMore()
    m_elementsCategory = addCategory(m_root.get(), QStringLiteral("Elements"), 212416, QStringLiteral("Element"), QStringLiteral("ELEM"));
    addCategory(m_root.get(), QStringLiteral("Groups"), 2, QStringLiteral("Contact Group"), QStringLiteral("Group"));
    m_loadCollectorsCategory = addCategory(m_root.get(), QStringLiteral("Load Collectors"), 2, QStringLiteral("Boundary"), QStringLiteral("BC"));
    m_nodesCategory = addCategory(m_root.get(), QStringLiteral("Nodes"), 212138, QStringLiteral("Node"), QStringLiteral("NODE"));
    addCategory(m_root.get(), QStringLiteral("Sets"), 587, QStringLiteral("Entity Set"), QStringLiteral("Set"));

    m_tagsCategory = addCategory(m_root.get(), QStringLiteral("Tags"), 3, QStringLiteral("OCCT Face Tag"), QStringLiteral("Tag"));
    addCategory(m_tagsCategory, QStringLiteral("Tag #1: Impact_Bumper_Face"), 0, QStringLiteral("Tag"), {}, QColor("#f97316"));
    addCategory(m_tagsCategory, QStringLiteral("Tag #2: Firewall_Interface"), 0, QStringLiteral("Tag"), {}, QColor("#38bdf8"));
    addCategory(m_tagsCategory, QStringLiteral("Tag #3: Ground_Symmetry"), 0, QStringLiteral("Tag"), {}, QColor("#94a3b8"));
    m_tagsCategory->materializedChildren = 3;
}

void ModelBrowserModel::populateSessionTree()
{
    Node* pages = addCategory(m_root.get(), QStringLiteral("Pages"), 3, QStringLiteral("Session Page"));
    addCategory(pages, QStringLiteral("Page 1: Crash comparison: Simulation to Physical Test"), 0, QStringLiteral("Page"), {}, QColor("#38bdf8"));
    addCategory(pages, QStringLiteral("Page 2: CAD / Mesh Pre-Processing"), 0, QStringLiteral("Page"), {}, QColor("#22c55e"));
    addCategory(pages, QStringLiteral("Page 3: Post Contour & Sensor XY"), 0, QStringLiteral("Page"), {}, QColor("#f59e0b"));
    pages->materializedChildren = 3;

    Node* windows = addCategory(m_root.get(), QStringLiteral("Viewports"), 3, QStringLiteral("Window"));
    addCategory(windows, QStringLiteral("Win 1: Primary 3D Assembly (Pre)"), 0, QStringLiteral("3D"), {}, QColor("#38bdf8"));
    addCategory(windows, QStringLiteral("Win 2: HyperView Contour (Von Mises)"), 0, QStringLiteral("3D Post"), {}, QColor("#ef4444"));
    addCategory(windows, QStringLiteral("Win 3: HyperGraph 2D Sensor XY"), 0, QStringLiteral("2D Plot"), {}, QColor("#22c55e"));
    windows->materializedChildren = 3;

    Node* results = addCategory(m_root.get(), QStringLiteral("Result Sources"), 2, QStringLiteral("File"));
    addCategory(results, QStringLiteral("truck_frontal_impact.h3d (t=0..1.0)"), 0, QStringLiteral("Result"), {}, QColor("#a855f7"));
    addCategory(results, QStringLiteral("physical_test_sensors.csv"), 0, QStringLiteral("Test Data"), {}, QColor("#eab308"));
    results->materializedChildren = 2;
}

void ModelBrowserModel::updateSolverProfileCards(const QString& solverName, const QStringList& cards, const QStringList& bcs)
{
    if (m_mode != Mode::Model || !m_cardsCategory || !m_loadCollectorsCategory)
        return;

    auto rebuildChildren = [this](Node* cat, const QStringList& entries, const QString& tag, const QColor& color) {
        const QModelIndex catIdx = createIndex(
            static_cast<int>(std::distance(m_root->children.begin(),
                std::find_if(m_root->children.begin(), m_root->children.end(),
                             [cat](const auto& p) { return p.get() == cat; }))),
            0, cat);
        if (!cat->children.empty()) {
            beginRemoveRows(catIdx, 0, static_cast<int>(cat->children.size()) - 1);
            cat->children.clear();
            cat->materializedChildren = 0;
            endRemoveRows();
        }
        if (!entries.isEmpty()) {
            beginInsertRows(catIdx, 0, entries.size() - 1);
            for (const QString& item : entries)
                addCategory(cat, item, 0, tag, {}, color);
            cat->materializedChildren = static_cast<int>(cat->children.size());
            endInsertRows();
        }
        emit dataChanged(catIdx, catIdx);
    };

    QStringList labeledCards;
    for (const QString& c : cards)
        labeledCards << QStringLiteral("%1 (%2)").arg(c, solverName);
    rebuildChildren(m_cardsCategory, labeledCards, QStringLiteral("Solver Card"), QColor("#38bdf8"));
    rebuildChildren(m_loadCollectorsCategory, bcs, QStringLiteral("Boundary"), QColor("#f97316"));
}

void ModelBrowserModel::updateMeshStats(int nodeCount, int elementCount, const QStringList& tagLabels)
{
    if (m_mode != Mode::Model)
        return;

    auto resetCategoryCount = [this](Node* cat, int newCount) {
        if (!cat)
            return;
        const int row = static_cast<int>(std::distance(
            m_root->children.begin(),
            std::find_if(m_root->children.begin(), m_root->children.end(),
                         [cat](const auto& p) { return p.get() == cat; })));
        const QModelIndex catIdx = createIndex(row, 0, cat);
        if (!cat->children.empty()) {
            beginRemoveRows(catIdx, 0, static_cast<int>(cat->children.size()) - 1);
            cat->children.clear();
            cat->materializedChildren = 0;
            endRemoveRows();
        }
        cat->totalCount = newCount;
        emit dataChanged(catIdx, catIdx);
    };

    resetCategoryCount(m_nodesCategory, nodeCount);
    resetCategoryCount(m_elementsCategory, elementCount);

    if (m_tagsCategory) {
        const int row = static_cast<int>(std::distance(
            m_root->children.begin(),
            std::find_if(m_root->children.begin(), m_root->children.end(),
                         [this](const auto& p) { return p.get() == m_tagsCategory; })));
        const QModelIndex tagsIdx = createIndex(row, 0, m_tagsCategory);
        if (!m_tagsCategory->children.empty()) {
            beginRemoveRows(tagsIdx, 0, static_cast<int>(m_tagsCategory->children.size()) - 1);
            m_tagsCategory->children.clear();
            m_tagsCategory->materializedChildren = 0;
            endRemoveRows();
        }
        m_tagsCategory->totalCount = tagLabels.size();
        if (!tagLabels.isEmpty()) {
            static const char* kColors[] = {"#f97316", "#38bdf8", "#22c55e", "#4ea8de", "#eab308", "#a855f7"};
            beginInsertRows(tagsIdx, 0, tagLabels.size() - 1);
            for (int i = 0; i < tagLabels.size(); ++i)
                addCategory(m_tagsCategory, tagLabels[i], 0, QStringLiteral("OCCT Tag"), {}, QColor(kColors[i % 6]));
            m_tagsCategory->materializedChildren = tagLabels.size();
            endInsertRows();
        }
        emit dataChanged(tagsIdx, tagsIdx);
    }
}

QStringList ModelBrowserModel::searchableEntries() const
{
    QStringList entries;
    for (const auto& cat : m_root->children) {
        entries << cat->label;
        for (const auto& child : cat->children)
            entries << child->label;
    }
    return entries;
}

ModelBrowserModel::Node* ModelBrowserModel::nodeFromIndex(const QModelIndex& index) const
{
    if (!index.isValid())
        return m_root.get();
    return static_cast<Node*>(index.internalPointer());
}

QModelIndex ModelBrowserModel::index(int row, int column, const QModelIndex& parent) const
{
    if (!hasIndex(row, column, parent))
        return {};
    Node* parentNode = nodeFromIndex(parent);
    if (row < 0 || row >= static_cast<int>(parentNode->children.size()))
        return {};
    return createIndex(row, column, parentNode->children[row].get());
}

QModelIndex ModelBrowserModel::parent(const QModelIndex& child) const
{
    if (!child.isValid())
        return {};
    Node* childNode = nodeFromIndex(child);
    Node* parentNode = childNode->parent;
    if (!parentNode || parentNode == m_root.get())
        return {};
    Node* grandParent = parentNode->parent;
    if (!grandParent)
        return {};
    for (int i = 0; i < static_cast<int>(grandParent->children.size()); ++i) {
        if (grandParent->children[i].get() == parentNode)
            return createIndex(i, 0, parentNode);
    }
    return {};
}

int ModelBrowserModel::rowCount(const QModelIndex& parent) const
{
    if (parent.column() > 0)
        return 0;
    return static_cast<int>(nodeFromIndex(parent)->children.size());
}

int ModelBrowserModel::columnCount(const QModelIndex& /*parent*/) const
{
    return 2;
}

QVariant ModelBrowserModel::data(const QModelIndex& index, int role) const
{
    if (!index.isValid())
        return {};
    const Node* node = nodeFromIndex(index);

    if (role == Qt::DisplayRole) {
        if (index.column() == 0) {
            if (node->totalCount > 0)
                return QStringLiteral("%1 (%2)").arg(node->label, QLocale::c().toString(node->totalCount));
            return node->label;
        }
        return node->typeTag;
    }

    if (role == Qt::DecorationRole && index.column() == 0 && node->swatch.isValid()) {
        QPixmap px(10, 10);
        px.fill(node->swatch);
        return px;
    }

    return {};
}

QVariant ModelBrowserModel::headerData(int section, Qt::Orientation orientation, int role) const
{
    if (orientation != Qt::Horizontal || role != Qt::DisplayRole)
        return {};
    return section == 0 ? QStringLiteral("Entity") : QStringLiteral("Type");
}

bool ModelBrowserModel::hasChildren(const QModelIndex& parent) const
{
    const Node* node = nodeFromIndex(parent);
    return !node->children.empty() || node->totalCount > static_cast<int>(node->children.size());
}

bool ModelBrowserModel::canFetchMore(const QModelIndex& parent) const
{
    if (!parent.isValid())
        return false;
    const Node* node = nodeFromIndex(parent);
    return node->totalCount > static_cast<int>(node->children.size()) && !node->childPrefix.isEmpty();
}

void ModelBrowserModel::fetchMore(const QModelIndex& parent)
{
    if (!parent.isValid())
        return;
    Node* node = nodeFromIndex(parent);
    const int current = static_cast<int>(node->children.size());
    const int remaining = node->totalCount - current;
    if (remaining <= 0)
        return;

    const int toFetch = std::min(kLazyBatchSize, remaining);
    beginInsertRows(parent, current, current + toFetch - 1);
    for (int i = 0; i < toFetch; ++i) {
        const int entityId = current + i + 1;
        addCategory(node,
                    QStringLiteral("%1_%2").arg(node->childPrefix).arg(entityId),
                    0,
                    node->typeTag,
                    {},
                    node->swatch);
    }
    node->materializedChildren = static_cast<int>(node->children.size());
    endInsertRows();
}
