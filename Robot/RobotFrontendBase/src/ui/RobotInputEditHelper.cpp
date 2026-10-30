#include "ui/RobotInputEditHelper.h"

#include <QAbstractItemView>
#include <QAbstractSpinBox>
#include <QAction>
#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QContextMenuEvent>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QKeyEvent>
#include <QLineEdit>
#include <QMenu>
#include <QPlainTextEdit>
#include <QSpinBox>
#include <QTableWidget>
#include <QTextEdit>

#include <functional>

namespace
{
    QLineEdit* lineEditOfSpinBox(QAbstractSpinBox* spinBox)
    {
        if (!spinBox)
        {
            return nullptr;
        }

        if (QLineEdit* lineEdit = spinBox->findChild<QLineEdit*>())
        {
            return lineEdit;
        }
        return nullptr;
    }

    bool isSpinBoxInnerLineEdit(const QLineEdit* lineEdit)
    {
        return lineEdit && qobject_cast<const QAbstractSpinBox*>(lineEdit->parent());
    }

    void copyTableSelection(QTableWidget* table)
    {
        if (!table)
        {
            return;
        }

        const auto ranges = table->selectedRanges();
        if (ranges.isEmpty())
        {
            return;
        }

        QStringList lines;
        for (const QTableWidgetSelectionRange& range : ranges)
        {
            for (int row = range.topRow(); row <= range.bottomRow(); ++row)
            {
                QStringList cells;
                for (int column = range.leftColumn(); column <= range.rightColumn(); ++column)
                {
                    QTableWidgetItem* item = table->item(row, column);
                    cells << (item ? item->text() : QString());
                }
                lines << cells.join(QLatin1Char('\t'));
            }
        }

        if (QClipboard* clipboard = QApplication::clipboard())
        {
            clipboard->setText(lines.join(QLatin1Char('\n')));
        }
    }

    void populateEditMenu(
        QMenu& menu,
        bool canCut,
        bool canCopy,
        bool canPaste,
        bool canSelectAll,
        const std::function<void()>& cutAction,
        const std::function<void()>& copyAction,
        const std::function<void()>& pasteAction,
        const std::function<void()>& selectAllAction)
    {
        if (canCut)
        {
            QAction* cut = menu.addAction(QObject::tr("剪切"));
            QObject::connect(cut, &QAction::triggered, cutAction);
        }
        if (canCopy)
        {
            QAction* copy = menu.addAction(QObject::tr("复制"));
            QObject::connect(copy, &QAction::triggered, copyAction);
        }
        if (canPaste)
        {
            QAction* paste = menu.addAction(QObject::tr("粘贴"));
            QObject::connect(paste, &QAction::triggered, pasteAction);
        }
        if (canSelectAll)
        {
            if (!menu.isEmpty())
            {
                menu.addSeparator();
            }
            QAction* selectAll = menu.addAction(QObject::tr("全选"));
            QObject::connect(selectAll, &QAction::triggered, selectAllAction);
        }
    }

    void showLineEditMenu(QLineEdit* lineEdit, const QPoint& globalPos)
    {
        if (!lineEdit)
        {
            return;
        }

        QMenu menu;
        populateEditMenu(
            menu,
            !lineEdit->isReadOnly() && lineEdit->hasSelectedText(),
            lineEdit->hasSelectedText() || !lineEdit->text().isEmpty(),
            !lineEdit->isReadOnly(),
            true,
            [lineEdit]() { lineEdit->cut(); },
            [lineEdit]() { lineEdit->copy(); },
            [lineEdit]() { lineEdit->paste(); },
            [lineEdit]() { lineEdit->selectAll(); });
        if (!menu.isEmpty())
        {
            menu.exec(globalPos);
        }
    }

    void showTextEditMenu(QTextEdit* textEdit, const QPoint& globalPos)
    {
        if (!textEdit)
        {
            return;
        }

        QMenu menu;
        populateEditMenu(
            menu,
            !textEdit->isReadOnly() && textEdit->textCursor().hasSelection(),
            textEdit->textCursor().hasSelection() || !textEdit->toPlainText().isEmpty(),
            !textEdit->isReadOnly(),
            true,
            [textEdit]() { textEdit->cut(); },
            [textEdit]() { textEdit->copy(); },
            [textEdit]() { textEdit->paste(); },
            [textEdit]() { textEdit->selectAll(); });
        if (!menu.isEmpty())
        {
            menu.exec(globalPos);
        }
    }

    void showSpinBoxMenu(QAbstractSpinBox* spinBox, const QPoint& globalPos)
    {
        QLineEdit* lineEdit = lineEditOfSpinBox(spinBox);
        if (!lineEdit)
        {
            return;
        }

        QMenu menu;
        populateEditMenu(
            menu,
            !spinBox->isReadOnly() && lineEdit->hasSelectedText(),
            lineEdit->hasSelectedText() || !lineEdit->text().isEmpty(),
            !spinBox->isReadOnly(),
            true,
            [lineEdit]() { lineEdit->cut(); },
            [lineEdit]() { lineEdit->copy(); },
            [lineEdit]() { lineEdit->paste(); },
            [lineEdit]() { lineEdit->selectAll(); });
        if (!menu.isEmpty())
        {
            menu.exec(globalPos);
        }
    }

    void showTableMenu(QTableWidget* table, const QPoint& globalPos)
    {
        if (!table)
        {
            return;
        }

        QMenu menu;
        const bool hasSelection = !table->selectedRanges().isEmpty();
        if (hasSelection)
        {
            QAction* copy = menu.addAction(QObject::tr("复制"));
            QObject::connect(copy, &QAction::triggered, [table]() {
                copyTableSelection(table);
            });
        }
        if (!menu.isEmpty())
        {
            menu.exec(globalPos);
        }
    }

    bool handleLineEditKeyPress(QLineEdit* lineEdit, QKeyEvent* keyEvent)
    {
        if (!lineEdit || !keyEvent)
        {
            return false;
        }

        if (keyEvent->matches(QKeySequence::Copy))
        {
            lineEdit->copy();
            return true;
        }
        if (keyEvent->matches(QKeySequence::Paste))
        {
            if (!lineEdit->isReadOnly())
            {
                lineEdit->paste();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::Cut))
        {
            if (!lineEdit->isReadOnly())
            {
                lineEdit->cut();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::SelectAll))
        {
            lineEdit->selectAll();
            return true;
        }
        return false;
    }

    bool handleTextEditKeyPress(QTextEdit* textEdit, QKeyEvent* keyEvent)
    {
        if (!textEdit || !keyEvent)
        {
            return false;
        }

        if (keyEvent->matches(QKeySequence::Copy))
        {
            textEdit->copy();
            return true;
        }
        if (keyEvent->matches(QKeySequence::Paste))
        {
            if (!textEdit->isReadOnly())
            {
                textEdit->paste();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::Cut))
        {
            if (!textEdit->isReadOnly())
            {
                textEdit->cut();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::SelectAll))
        {
            textEdit->selectAll();
            return true;
        }
        return false;
    }

    QAbstractSpinBox* spinBoxForLineEdit(QLineEdit* lineEdit)
    {
        if (!lineEdit)
        {
            return nullptr;
        }
        return qobject_cast<QAbstractSpinBox*>(lineEdit->parent());
    }

    void showPlainTextMenu(QPlainTextEdit* textEdit, const QPoint& globalPos)
    {
        if (!textEdit)
        {
            return;
        }

        QMenu menu;
        populateEditMenu(
            menu,
            !textEdit->isReadOnly() && textEdit->textCursor().hasSelection(),
            textEdit->textCursor().hasSelection() || !textEdit->toPlainText().isEmpty(),
            !textEdit->isReadOnly(),
            true,
            [textEdit]() { textEdit->cut(); },
            [textEdit]() { textEdit->copy(); },
            [textEdit]() { textEdit->paste(); },
            [textEdit]() { textEdit->selectAll(); });
        if (!menu.isEmpty())
        {
            menu.exec(globalPos);
        }
    }

    bool handlePlainTextKeyPress(QPlainTextEdit* textEdit, QKeyEvent* keyEvent)
    {
        if (!textEdit || !keyEvent)
        {
            return false;
        }

        if (keyEvent->matches(QKeySequence::Copy))
        {
            textEdit->copy();
            return true;
        }
        if (keyEvent->matches(QKeySequence::Paste))
        {
            if (!textEdit->isReadOnly())
            {
                textEdit->paste();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::Cut))
        {
            if (!textEdit->isReadOnly())
            {
                textEdit->cut();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::SelectAll))
        {
            textEdit->selectAll();
            return true;
        }
        return false;
    }

    bool handleSpinBoxKeyPress(QAbstractSpinBox* spinBox, QKeyEvent* keyEvent)
    {
        QLineEdit* lineEdit = lineEditOfSpinBox(spinBox);
        if (!lineEdit)
        {
            return false;
        }

        if (keyEvent->matches(QKeySequence::Copy))
        {
            lineEdit->copy();
            return true;
        }
        if (keyEvent->matches(QKeySequence::Paste))
        {
            if (!spinBox->isReadOnly())
            {
                lineEdit->paste();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::Cut))
        {
            if (!spinBox->isReadOnly())
            {
                lineEdit->cut();
            }
            return true;
        }
        if (keyEvent->matches(QKeySequence::SelectAll))
        {
            lineEdit->selectAll();
            return true;
        }
        return false;
    }

    bool handleTableKeyPress(QTableWidget* table, QKeyEvent* keyEvent)
    {
        if (!table || !keyEvent)
        {
            return false;
        }

        if (keyEvent->matches(QKeySequence::Copy))
        {
            copyTableSelection(table);
            return true;
        }
        if (keyEvent->matches(QKeySequence::SelectAll))
        {
            table->selectAll();
            return true;
        }
        return false;
    }

    class RobotGlobalInputEditFilter : public QObject
    {
    public:
        explicit RobotGlobalInputEditFilter(QObject* parent = nullptr)
            : QObject(parent)
        {
        }

        bool eventFilter(QObject* watched, QEvent* event) override
        {
            if (!event)
            {
                return false;
            }

            if (event->type() == QEvent::Show)
            {
                if (auto* widget = qobject_cast<QWidget*>(watched))
                {
                    if (widget->isWindow())
                    {
                        RobotInputEditHelper::installForWidgetTree(widget);
                    }
                }
                return false;
            }

            if (event->type() == QEvent::ContextMenu)
            {
                auto* contextEvent = static_cast<QContextMenuEvent*>(event);
                if (auto* lineEdit = qobject_cast<QLineEdit*>(watched))
                {
                    if (QAbstractSpinBox* spinBox = spinBoxForLineEdit(lineEdit))
                    {
                        showSpinBoxMenu(spinBox, contextEvent->globalPos());
                        return true;
                    }
                    showLineEditMenu(lineEdit, contextEvent->globalPos());
                    return true;
                }
                if (auto* spinBox = qobject_cast<QAbstractSpinBox*>(watched))
                {
                    showSpinBoxMenu(spinBox, contextEvent->globalPos());
                    return true;
                }
                if (auto* plainText = qobject_cast<QPlainTextEdit*>(watched))
                {
                    showPlainTextMenu(plainText, contextEvent->globalPos());
                    return true;
                }
                if (auto* textEdit = qobject_cast<QTextEdit*>(watched))
                {
                    showTextEditMenu(textEdit, contextEvent->globalPos());
                    return true;
                }
                if (auto* table = qobject_cast<QTableWidget*>(watched))
                {
                    showTableMenu(table, contextEvent->globalPos());
                    return true;
                }
                return false;
            }

            if (event->type() != QEvent::KeyPress)
            {
                return false;
            }

            auto* keyEvent = static_cast<QKeyEvent*>(event);
            if (!(keyEvent->modifiers() & Qt::ControlModifier))
            {
                return false;
            }

            if (auto* lineEdit = qobject_cast<QLineEdit*>(watched))
            {
                if (QAbstractSpinBox* spinBox = spinBoxForLineEdit(lineEdit))
                {
                    return handleSpinBoxKeyPress(spinBox, keyEvent);
                }
                return handleLineEditKeyPress(lineEdit, keyEvent);
            }
            if (auto* spinBox = qobject_cast<QAbstractSpinBox*>(watched))
            {
                return handleSpinBoxKeyPress(spinBox, keyEvent);
            }
            if (auto* plainText = qobject_cast<QPlainTextEdit*>(watched))
            {
                return handlePlainTextKeyPress(plainText, keyEvent);
            }
            if (auto* textEdit = qobject_cast<QTextEdit*>(watched))
            {
                return handleTextEditKeyPress(textEdit, keyEvent);
            }
            if (auto* table = qobject_cast<QTableWidget*>(watched))
            {
                return handleTableKeyPress(table, keyEvent);
            }
            if (auto* comboBox = qobject_cast<QComboBox*>(watched))
            {
                if (comboBox->isEditable())
                {
                    return handleLineEditKeyPress(comboBox->lineEdit(), keyEvent);
                }
            }
            return false;
        }
    };

    void prepareLineEdit(QLineEdit* lineEdit)
    {
        if (!lineEdit || isSpinBoxInnerLineEdit(lineEdit))
        {
            return;
        }

        lineEdit->setFocusPolicy(Qt::StrongFocus);
        if (lineEdit->contextMenuPolicy() == Qt::NoContextMenu)
        {
            lineEdit->setContextMenuPolicy(Qt::DefaultContextMenu);
        }
    }

    void prepareSpinBox(QAbstractSpinBox* spinBox)
    {
        if (!spinBox)
        {
            return;
        }

        spinBox->setFocusPolicy(Qt::StrongFocus);
        spinBox->setKeyboardTracking(false);
        if (QLineEdit* lineEdit = lineEditOfSpinBox(spinBox))
        {
            lineEdit->setFocusPolicy(Qt::StrongFocus);
        }
    }

    void preparePlainTextEdit(QPlainTextEdit* textEdit)
    {
        if (!textEdit)
        {
            return;
        }

        textEdit->setFocusPolicy(Qt::StrongFocus);
        textEdit->setTextInteractionFlags(
            textEdit->textInteractionFlags()
            | Qt::TextSelectableByMouse
            | Qt::TextSelectableByKeyboard);
    }

    void prepareTableWidget(QTableWidget* table)
    {
        if (!table)
        {
            return;
        }

        table->setFocusPolicy(Qt::StrongFocus);
        table->setSelectionBehavior(QAbstractItemView::SelectItems);
        table->setSelectionMode(QAbstractItemView::ExtendedSelection);
    }

    void prepareTextEdit(QTextEdit* textEdit)
    {
        if (!textEdit)
        {
            return;
        }

        textEdit->setFocusPolicy(Qt::StrongFocus);
        textEdit->setTextInteractionFlags(
            textEdit->textInteractionFlags()
            | Qt::TextSelectableByMouse
            | Qt::TextSelectableByKeyboard);
    }
}

void RobotInputEditHelper::installGlobal(QApplication* app)
{
    if (!app)
    {
        return;
    }

    static RobotGlobalInputEditFilter* filter = new RobotGlobalInputEditFilter(app);
    app->installEventFilter(filter);
}

void RobotInputEditHelper::installForWidgetTree(QWidget* root)
{
    if (!root)
    {
        return;
    }

    const auto lineEdits = root->findChildren<QLineEdit*>();
    for (QLineEdit* lineEdit : lineEdits)
    {
        prepareLineEdit(lineEdit);
    }

    const auto spinBoxes = root->findChildren<QAbstractSpinBox*>();
    for (QAbstractSpinBox* spinBox : spinBoxes)
    {
        prepareSpinBox(spinBox);
    }

    const auto plainTextEdits = root->findChildren<QPlainTextEdit*>();
    for (QPlainTextEdit* textEdit : plainTextEdits)
    {
        preparePlainTextEdit(textEdit);
    }

    const auto textEdits = root->findChildren<QTextEdit*>();
    for (QTextEdit* textEdit : textEdits)
    {
        prepareTextEdit(textEdit);
    }

    const auto tables = root->findChildren<QTableWidget*>();
    for (QTableWidget* table : tables)
    {
        prepareTableWidget(table);
    }

    for (QComboBox* comboBox : root->findChildren<QComboBox*>())
    {
        if (comboBox && comboBox->isEditable())
        {
            prepareLineEdit(comboBox->lineEdit());
        }
    }
}
