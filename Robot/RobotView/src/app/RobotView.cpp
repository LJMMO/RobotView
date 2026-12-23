#include "app/RobotView.h"

#include "app/RobotDocument.h"
#include "app/RobotProjectFileHelper.h"
#include "msg/RobotMessageBus.h"
#include "msg/RobotMessageTopics.h"
#include "msg/RobotPropertyPayload.h"
#include "msg/RobotUndoManager.h"
#include "events/RobotCommandEvents.h"
#include "ui/RobotMenuBar.h"
#include "ui/RobotLogPanelWidget.h"
#include "app/RobotAppSettings.h"
#include "ui/RobotAppSettingsDialog.h"
#include "ui/RobotAppTheme.h"
#include "io/RobotAppLogger.h"

#include <QActionGroup>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QFileInfo>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPointer>
#include <QStatusBar>
#include <QTabWidget>

namespace
{
    QString tabTitleForDocument(const RobotDocument* document)
    {
        if (!document)
        {
            return QString();
        }
        QString title = document->displayName();
        if (document->isDirty())
        {
            title += QStringLiteral(" *");
        }
        return title;
    }
}

RobotView::RobotView(QWidget* parent)
    : QMainWindow(parent)
{
    ui.setupUi(this);
    setWindowTitle(tr("RobotView"));
    setDockNestingEnabled(true);
    setWindowState(Qt::WindowMaximized);

    // 运行信息面板由当前文档嵌套窗口底部承载（中间视口下方），不挂在外壳整窗底栏。
    logPanel_ = new RobotLogPanelWidget;
    RobotAppLogger::instance().initialize(
        {logPanel_},
        QCoreApplication::applicationDirPath() + QStringLiteral("/logs"));

    documentTabs_ = new QTabWidget(this);
    documentTabs_->setTabsClosable(true);
    documentTabs_->setDocumentMode(true);
    connect(documentTabs_, &QTabWidget::currentChanged, this, &RobotView::onDocumentTabChanged);
    connect(documentTabs_, &QTabWidget::tabCloseRequested, this, [this](int index) {
        if (index < 0 || index >= documents_.size())
        {
            return;
        }
        closeDocument(documents_.at(index));
    });
    setCentralWidget(documentTabs_);

    pageMenuBar_ = new RobotMenuBar(this, this);
    pageMenuBar_->createPage(
        tr("三维预览"),
        QStringList() << tr("属性") << tr("设备库") << tr("数据管理器"),
        0);
    connect(pageMenuBar_, &RobotMenuBar::pageActivated, this, &RobotView::onPageActivated);
    // 工作区固定为三维预览，不在菜单栏显示「三维预览」切换项。
    pageMenuBar_->installOn(ui.menuBar, false);

    createInitialDocument();

    connect(ui.actionExit, &QAction::triggered, this, &QWidget::close);
    connect(ui.actionNewProject, &QAction::triggered, this, &RobotView::onNewProject);
    connect(ui.actionOpenProject, &QAction::triggered, this, &RobotView::onOpenProject);
    connect(ui.actionSaveProject, &QAction::triggered, this, &RobotView::onSaveProject);
    connect(ui.actionSaveProjectAs, &QAction::triggered, this, &RobotView::onSaveProjectAs);
    connect(ui.actionCloseProject, &QAction::triggered, this, &RobotView::onCloseProject);
    // 菜单只路由到当前文档，避免多标签时同一 action 连到多个 viewer。
    connect(ui.actionImportPly, &QAction::triggered, this, &RobotView::onImportPointCloud);
    connect(ui.actionImportModel, &QAction::triggered, this, &RobotView::onImportCadModel);
    connect(ui.actionExportPointCloud, &QAction::triggered, this, &RobotView::onExportPointCloud);

    auto* themeGroup = new QActionGroup(this);
    themeGroup->addAction(ui.actionThemeGray);
    themeGroup->addAction(ui.actionThemeLight);
    themeGroup->addAction(ui.actionThemeBlack);
    themeGroup->setExclusive(true);

    const RobotAppTheme::ThemeId savedTheme = RobotAppTheme::loadSavedTheme();
    if (savedTheme == RobotAppTheme::ThemeId::Light)
    {
        ui.actionThemeLight->setChecked(true);
    }
    else if (savedTheme == RobotAppTheme::ThemeId::Black)
    {
        ui.actionThemeBlack->setChecked(true);
    }
    else
    {
        ui.actionThemeGray->setChecked(true);
    }

    connect(ui.actionThemeGray, &QAction::triggered, this, [this]() {
        onThemeSelected(RobotAppTheme::ThemeId::Gray);
    });
    connect(ui.actionThemeLight, &QAction::triggered, this, [this]() {
        onThemeSelected(RobotAppTheme::ThemeId::Light);
    });
    connect(ui.actionThemeBlack, &QAction::triggered, this, [this]() {
        onThemeSelected(RobotAppTheme::ThemeId::Black);
    });
    setupEditMenu();
    connect(ui.actionOpenSettings, &QAction::triggered, this, &RobotView::onOpenSettings);
    connect(
        &RobotAppSettings::instance(),
        &RobotAppSettings::sceneLightingEnabledChanged,
        this,
        [this]() {
            for (RobotDocument* document : documents_)
            {
                if (document)
                {
                    document->applyAppSettings();
                }
            }
        });
    connect(
        &RobotAppSettings::instance(),
        &RobotAppSettings::alwaysVisibleDockTitlesChanged,
        this,
        [this]() {
            for (RobotDocument* document : documents_)
            {
                if (document)
                {
                    document->applyAlwaysVisibleInterfaces();
                }
            }
        });

    applyThemeToAll();
    for (RobotDocument* document : documents_)
    {
        if (document)
        {
            document->applyAppSettings();
        }
    }

    statusBar()->showMessage(tr("就绪 - RobotView"), 8000);
}

RobotView::~RobotView() = default;

void RobotView::bindDocumentSignals(RobotDocument* document)
{
    if (!document)
    {
        return;
    }

    // QueuedConnection：导入/建模等重操作中同步刷 tab 标题会重入 Qt 布局，曾导致 dirtyChanged 崩溃。
    const QPointer<RobotDocument> guarded(document);
    connect(
        document,
        &RobotDocument::displayNameChanged,
        this,
        [this, guarded](const QString&) {
            if (guarded)
            {
                refreshDocumentTabTitle(guarded.data());
            }
        },
        Qt::QueuedConnection);
    connect(
        document,
        &RobotDocument::dirtyChanged,
        this,
        [this, guarded](bool) {
            if (!guarded)
            {
                return;
            }
            refreshDocumentTabTitle(guarded.data());
            if (currentDocument() == guarded.data())
            {
                updateWindowTitleForProject();
            }
        },
        Qt::QueuedConnection);

    if (RobotUndoManager* undo = document->undoManager())
    {
        connect(undo, &RobotUndoManager::undoRedoChanged, this, [this]() {
            updateUndoActionsForCurrentDocument();
        });
    }
}

RobotDocument* RobotView::createDocument()
{
    auto* document = new RobotDocument(this);
    documents_.push_back(document);

    documentTabs_->addTab(document->containerWidget(), tabTitleForDocument(document));
    bindDocumentSignals(document);

    document->initialize();
    document->setDirty(false);
    refreshDocumentTabTitle(document);
    return document;
}

RobotDocument* RobotView::currentDocument() const
{
    const int index = documentTabs_ ? documentTabs_->currentIndex() : -1;
    if (index < 0 || index >= documents_.size())
    {
        return nullptr;
    }
    return documents_.at(index);
}

void RobotView::attachLogPanelToDocument(RobotDocument* document)
{
    if (!document || !logPanel_)
    {
        return;
    }

    for (RobotDocument* other : documents_)
    {
        if (other && other != document)
        {
            other->detachSharedLogPanel();
        }
    }
    document->attachSharedLogPanel(logPanel_);
}

void RobotView::setupEditMenu()
{
    QMenu* editMenu = ui.menuBar->addMenu(tr("编辑"));
    undoAction_ = editMenu->addAction(tr("撤销"));
    undoAction_->setShortcut(QKeySequence::Undo);
    redoAction_ = editMenu->addAction(tr("重做"));
    redoAction_->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_Y));
    connect(undoAction_, &QAction::triggered, this, [this]() {
        if (RobotDocument* document = currentDocument())
        {
            if (RobotUndoManager* undo = document->undoManager())
            {
                undo->undo(document->messageBus());
            }
        }
    });
    connect(redoAction_, &QAction::triggered, this, [this]() {
        if (RobotDocument* document = currentDocument())
        {
            if (RobotUndoManager* undo = document->undoManager())
            {
                undo->redo(document->messageBus());
            }
        }
    });
    updateUndoActionsForCurrentDocument();
}

void RobotView::updateUndoActionsForCurrentDocument()
{
    RobotUndoManager* undo = currentDocument() ? currentDocument()->undoManager() : nullptr;
    if (undoAction_)
    {
        undoAction_->setEnabled(undo && undo->canUndo());
        if (undo && undo->canUndo())
        {
            undoAction_->setText(tr("撤销 %1").arg(undo->undoDescription()));
        }
        else
        {
            undoAction_->setText(tr("撤销"));
        }
    }
    if (redoAction_)
    {
        redoAction_->setEnabled(undo && undo->canRedo());
        if (undo && undo->canRedo())
        {
            redoAction_->setText(tr("重做 %1").arg(undo->redoDescription()));
        }
        else
        {
            redoAction_->setText(tr("重做"));
        }
    }
}

void RobotView::activateDocumentAt(int index)
{
    if (index < 0 || index >= documents_.size())
    {
        return;
    }

    for (int docIndex = 0; docIndex < documents_.size(); ++docIndex)
    {
        if (RobotDocument* document = documents_.at(docIndex))
        {
            if (docIndex == index)
            {
                pageMenuBar_->setDockWindow(document->window());
                attachLogPanelToDocument(document);
                document->activate();
            }
            else
            {
                document->deactivate();
            }
        }
    }

    updateWindowTitleForProject();
    updateUndoActionsForCurrentDocument();
}

void RobotView::setCurrentDocument(RobotDocument* document)
{
    if (!documentTabs_ || !document)
    {
        return;
    }

    const int index = documents_.indexOf(document);
    if (index < 0)
    {
        return;
    }

    if (documentTabs_->currentIndex() != index)
    {
        documentTabs_->setCurrentIndex(index);
        return;
    }

    activateDocumentAt(index);
}

void RobotView::onDocumentTabChanged(int index)
{
    activateDocumentAt(index);
}

void RobotView::onImportPointCloud()
{
    RobotDocument* document = currentDocument();
    if (!document || !document->messageBus())
    {
        return;
    }
    document->messageBus()->publish(
        RobotMessageTopics::CommandImportPointCloudRequest(),
        QStringLiteral("robotview"),
        RobotPropertyPayload::make(
            QStringLiteral("importPointCloud"),
            RobotCommandImportPointCloudRequest{}));
}

void RobotView::onImportCadModel()
{
    RobotDocument* document = currentDocument();
    if (!document || !document->messageBus())
    {
        return;
    }
    document->messageBus()->publish(
        RobotMessageTopics::CommandImportCadModelRequest(),
        QStringLiteral("robotview"),
        RobotPropertyPayload::make(
            QStringLiteral("importCadModel"),
            RobotCommandImportCadModelRequest{}));
}

void RobotView::onExportPointCloud()
{
    RobotDocument* document = currentDocument();
    if (!document || !document->messageBus())
    {
        return;
    }
    document->messageBus()->publish(
        RobotMessageTopics::CommandExportPointCloudRequest(),
        QStringLiteral("robotview"),
        RobotPropertyPayload::make(
            QStringLiteral("exportPointCloud"),
            RobotCommandExportPointCloudRequest{}));
}

void RobotView::refreshDocumentTabTitle(RobotDocument* document)
{
    const int index = documents_.indexOf(document);
    if (index >= 0)
    {
        documentTabs_->setTabText(index, tabTitleForDocument(document));
    }
}

bool RobotView::promptSaveDocumentIfNeeded(RobotDocument* document)
{
    if (!document || !document->isDirty())
    {
        return true;
    }

    const QMessageBox::StandardButton choice = QMessageBox::question(
        this,
        tr("保存工程"),
        tr("工程「%1」有未保存的更改，是否保存？").arg(document->displayName()),
        QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel,
        QMessageBox::Save);
    if (choice == QMessageBox::Cancel)
    {
        return false;
    }
    if (choice == QMessageBox::Discard)
    {
        return true;
    }

    if (document->hasProjectPath())
    {
        return saveDocument(document, document->currentProjectPath());
    }

    QString defaultPath = QDir(QCoreApplication::applicationDirPath())
                              .filePath(document->displayName() + QStringLiteral(".jun"));
    const QString filePath = QFileDialog::getSaveFileName(
        this,
        tr("保存工程"),
        defaultPath,
        tr("Robot 工程 (*.jun)"));
    if (filePath.isEmpty())
    {
        return false;
    }

    QString normalizedPath = RobotProjectFileHelper::ensureJunSuffix(filePath);
    return saveDocument(document, normalizedPath);
}

bool RobotView::saveDocument(RobotDocument* document, const QString& filePath)
{
    if (!document || filePath.isEmpty())
    {
        return false;
    }

    QString errorMessage;
    if (!document->saveProjectAs(filePath, errorMessage))
    {
        RobotAppLogger::instance().error(tr("保存工程失败：%1").arg(errorMessage));
        QMessageBox::critical(this, tr("保存工程"), errorMessage);
        return false;
    }

    document->setDisplayName(QFileInfo(filePath).completeBaseName());
    document->setDirty(false);
    refreshDocumentTabTitle(document);
    if (currentDocument() == document)
    {
        updateWindowTitleForProject();
    }
    RobotAppLogger::instance().info(tr("工程已保存到 %1").arg(filePath));
    statusBar()->showMessage(tr("工程已保存：%1").arg(filePath), 8000);
    return true;
}

bool RobotView::closeDocument(RobotDocument* document)
{
    if (!document || !documents_.contains(document))
    {
        return false;
    }

    if (!promptSaveDocumentIfNeeded(document))
    {
        return false;
    }

    // 先卸下共享日志面板，避免随文档 dock 一起析构。
    if (document->logDock() && document->logDock()->widget() == logPanel_)
    {
        document->detachSharedLogPanel();
        if (logPanel_)
        {
            logPanel_->setParent(this);
        }
    }

    const int index = documents_.indexOf(document);
    if (index >= 0)
    {
        documentTabs_->removeTab(index);
    }
    documents_.removeAll(document);
    delete document;

    if (documents_.isEmpty())
    {
        setCurrentDocument(createDocument());
    }
    else if (documentTabs_->currentIndex() >= 0)
    {
        onDocumentTabChanged(documentTabs_->currentIndex());
    }

    return true;
}

void RobotView::createInitialDocument()
{
    RobotDocument* document = createDocument();
    documentTabs_->setCurrentIndex(0);
    setCurrentDocument(document);
    pageMenuBar_->switchToPage(0);
}

void RobotView::onPageActivated(int index)
{
    Q_UNUSED(index);
    if (RobotDocument* document = currentDocument())
    {
        document->activate();
    }
}

void RobotView::applyThemeToAll()
{
    if (logPanel_)
    {
        logPanel_->applyTheme();
    }
    for (RobotDocument* document : documents_)
    {
        if (document)
        {
            document->applyTheme();
        }
    }
}

void RobotView::closeEvent(QCloseEvent* event)
{
    for (RobotDocument* document : QList<RobotDocument*>(documents_))
    {
        if (!promptSaveDocumentIfNeeded(document))
        {
            event->ignore();
            return;
        }
    }

    for (RobotDocument* document : documents_)
    {
        document->saveSettings();
    }

    if (logPanel_)
    {
        for (RobotDocument* document : documents_)
        {
            if (document)
            {
                document->detachSharedLogPanel();
            }
        }
        logPanel_->setParent(this);
    }

    while (!documents_.isEmpty())
    {
        RobotDocument* document = documents_.takeFirst();
        documentTabs_->removeTab(0);
        delete document;
    }

    RobotAppLogger::instance().shutdown();
    QMainWindow::closeEvent(event);
}

void RobotView::onThemeSelected(RobotAppTheme::ThemeId theme)
{
    RobotAppTheme::setTheme(qApp, theme);
    applyThemeToAll();
}

void RobotView::onOpenSettings()
{
    RobotAppSettingsDialog dialog(this);
    if (RobotDocument* document = currentDocument())
    {
        dialog.setInterfaceTitles(document->viewerLeftDockTitles());
    }
    dialog.exec();
}

void RobotView::onNewProject()
{
    RobotDocument* document = createDocument();
    setCurrentDocument(document);
    pageMenuBar_->switchToPage(0);
    statusBar()->showMessage(tr("已新建工程"), 5000);
}

void RobotView::onOpenProject()
{
    QString defaultDir = QCoreApplication::applicationDirPath();
    if (RobotDocument* current = currentDocument())
    {
        if (current->hasProjectPath())
        {
            defaultDir = QFileInfo(current->currentProjectPath()).absolutePath();
        }
    }

    const QString filePath = QFileDialog::getOpenFileName(
        this,
        tr("打开工程"),
        defaultDir,
        tr("Robot 工程 (*.jun)"));
    if (filePath.isEmpty())
    {
        return;
    }

    if (RobotDocument* existing = RobotProjectFileHelper::findOpenDocumentByPath(documents_, filePath))
    {
        setCurrentDocument(existing);
        pageMenuBar_->switchToPage(0);
        statusBar()->showMessage(tr("工程已打开，已切换到对应标签：%1").arg(existing->displayName()), 5000);
        return;
    }

    RobotDocument* document = createDocument();
    QString errorMessage;
    if (!document->openProject(filePath, errorMessage))
    {
        RobotAppLogger::instance().error(tr("打开工程失败：%1").arg(errorMessage));
        QMessageBox::critical(this, tr("打开工程"), errorMessage);
        closeDocument(document);
        return;
    }

    document->setDisplayName(QFileInfo(filePath).completeBaseName());
    document->setDirty(false);
    refreshDocumentTabTitle(document);
    setCurrentDocument(document);
    pageMenuBar_->switchToPage(0);
    RobotAppLogger::instance().info(tr("工程已加载：%1").arg(filePath));
    statusBar()->showMessage(tr("工程已加载：%1").arg(filePath), 8000);
}

void RobotView::onSaveProject()
{
    RobotDocument* document = currentDocument();
    if (!document)
    {
        return;
    }

    if (document->hasProjectPath())
    {
        saveDocument(document, document->currentProjectPath());
        return;
    }

    onSaveProjectAs();
}

void RobotView::onSaveProjectAs()
{
    RobotDocument* document = currentDocument();
    if (!document)
    {
        return;
    }

    QString defaultPath = document->currentProjectPath();
    if (defaultPath.isEmpty())
    {
        defaultPath = QDir(QCoreApplication::applicationDirPath())
                          .filePath(document->displayName() + QStringLiteral(".jun"));
    }

    QString filePath = QFileDialog::getSaveFileName(
        this,
        tr("保存工程"),
        defaultPath,
        tr("Robot 工程 (*.jun)"));
    if (filePath.isEmpty())
    {
        return;
    }
    saveDocument(document, RobotProjectFileHelper::ensureJunSuffix(filePath));
}

void RobotView::onCloseProject()
{
    if (RobotDocument* document = currentDocument())
    {
        closeDocument(document);
    }
}

void RobotView::updateWindowTitleForProject()
{
    RobotDocument* document = currentDocument();
    if (!document)
    {
        setWindowTitle(tr("RobotView"));
        return;
    }

    if (!document->hasProjectPath())
    {
        QString title = tr("RobotView - %1").arg(document->displayName());
        if (document->isDirty())
        {
            title += QStringLiteral(" *");
        }
        setWindowTitle(title);
        return;
    }

    QString title = tr("RobotView - %1").arg(QDir::toNativeSeparators(document->currentProjectPath()));
    if (document->isDirty())
    {
        title += QStringLiteral(" *");
    }
    setWindowTitle(title);
}
