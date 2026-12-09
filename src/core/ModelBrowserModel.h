#pragma once

#include <QAbstractItemModel>
#include <QColor>
#include <QString>
#include <QStringList>
#include <memory>
#include <vector>

/**
 * @brief Lazy-loading hierarchical item model backing the left Model/Session Browser (#6).
 * Uses canFetchMore()/fetchMore() so 200k+ nodes/elements remain responsive.
 */
class ModelBrowserModel final : public QAbstractItemModel
{
    Q_OBJECT

public:
    enum class Mode
    {
        Model,
        Session
    };

    struct Node
    {
        QString label;
        QString typeTag;
        int totalCount = 0; // Reported live count for category rows
        int materializedChildren = 0;
        QColor swatch;
        Node* parent = nullptr;
        std::vector<std::unique_ptr<Node>> children;
        QString childPrefix;
    };

    explicit ModelBrowserModel(Mode mode, QObject* parent = nullptr);

    QModelIndex index(int row, int column, const QModelIndex& parent = {}) const override;
    QModelIndex parent(const QModelIndex& child) const override;
    int rowCount(const QModelIndex& parent = {}) const override;
    int columnCount(const QModelIndex& parent = {}) const override;
    QVariant data(const QModelIndex& index, int role = Qt::DisplayRole) const override;
    QVariant headerData(int section, Qt::Orientation orientation, int role = Qt::DisplayRole) const override;
    bool hasChildren(const QModelIndex& parent = {}) const override;
    bool canFetchMore(const QModelIndex& parent) const override;
    void fetchMore(const QModelIndex& parent) override;

    void updateSolverProfileCards(const QString& solverName, const QStringList& cards, const QStringList& bcs);
    void updateMeshStats(int nodeCount, int elementCount, const QStringList& tagLabels);
    QStringList searchableEntries() const;

private:
    void populateModelTree();
    void populateSessionTree();
    Node* nodeFromIndex(const QModelIndex& index) const;
    Node* addCategory(Node* parent, const QString& name, int count, const QString& typeTag,
                      const QString& childPrefix = {}, const QColor& swatch = {});

    Mode m_mode;
    std::unique_ptr<Node> m_root;
    Node* m_cardsCategory = nullptr;
    Node* m_loadCollectorsCategory = nullptr;
    Node* m_elementsCategory = nullptr;
    Node* m_nodesCategory = nullptr;
    Node* m_tagsCategory = nullptr;
};
