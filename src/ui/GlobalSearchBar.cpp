#include "GlobalSearchBar.h"

#include <QCompleter>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QStringListModel>

GlobalSearchBar::GlobalSearchBar(QWidget* parent)
    : QWidget(parent)
    , m_edit(new QLineEdit(this))
    , m_model(new QStringListModel(this))
    , m_completer(new QCompleter(m_model, this))
{
    m_edit->setObjectName(QStringLiteral("GlobalSearchEdit"));
    m_edit->setPlaceholderText(QStringLiteral("Search tools, solver cards, or entities... (Ctrl+K)"));
    m_edit->setClearButtonEnabled(true);
    m_edit->setMinimumWidth(280);

    m_completer->setCaseSensitivity(Qt::CaseInsensitive);
    m_completer->setFilterMode(Qt::MatchContains);
    m_completer->setCompletionMode(QCompleter::PopupCompletion);
    m_edit->setCompleter(m_completer);

    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(m_edit);

    connect(m_completer, QOverload<const QString&>::of(&QCompleter::activated),
            this, [this](const QString& text) {
        emit itemActivated(text);
        m_edit->clear();
    });

    connect(m_edit, &QLineEdit::returnPressed, this, [this]() {
        const QString text = m_edit->text().trimmed();
        if (!text.isEmpty()) {
            emit itemActivated(text);
            m_edit->clear();
        }
    });
}

void GlobalSearchBar::setSearchItems(const QStringList& items)
{
    m_model->setStringList(items);
}

void GlobalSearchBar::focusSearch()
{
    m_edit->setFocus();
    m_edit->selectAll();
}
