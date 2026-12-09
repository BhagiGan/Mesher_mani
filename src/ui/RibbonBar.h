#pragma once

#include <QString>
#include <QStringList>
#include <QWidget>

class QTabWidget;

/**
 * @brief Domain-driven workflow ribbon (#2, #5) with grouped QToolButton actions.
 */
class RibbonBar final : public QWidget
{
    Q_OBJECT

public:
    explicit RibbonBar(QWidget* parent = nullptr);

    QStringList searchableTools() const { return m_searchableTools; }
    void activateToolByName(const QString& qualifiedName);

signals:
    void toolTriggered(const QString& tabName, const QString& groupName, const QString& toolName);
    void tabChanged(const QString& tabName);

private:
    void buildTabs();

    QTabWidget* m_tabs = nullptr;
    QStringList m_searchableTools;
};
