#pragma once

#include <QStringList>
#include <QWidget>

class QCompleter;
class QLineEdit;
class QStringListModel;

/**
 * @brief Quick-search command palette (#4) for ribbon tools, solver cards, and entities.
 */
class GlobalSearchBar final : public QWidget
{
    Q_OBJECT

public:
    explicit GlobalSearchBar(QWidget* parent = nullptr);

    void setSearchItems(const QStringList& items);
    void focusSearch();

signals:
    void itemActivated(const QString& item);

private:
    QLineEdit* m_edit = nullptr;
    QStringListModel* m_model = nullptr;
    QCompleter* m_completer = nullptr;
};
