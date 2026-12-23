#include "ui/RobotTpStrategyPanel.h"





#include "ui/RobotTpStrategyPropertyPanel.h"





#include "data/RobotDataManager.h"


#include "data/RobotDataObject.h"


#include "core/RobotTransform3d.h"


#include "model/RobotSceneModel.h"





#include <array>





#include <QComboBox>


#include <QDir>


#include <QFileDialog>


#include <QFileInfo>


#include <QFont>


#include <QHash>


#include <QHBoxLayout>


#include <QHeaderView>


#include <QJsonArray>


#include <QJsonDocument>


#include <QJsonObject>
#include <QSignalBlocker>


#include <QLabel>


#include <QMenu>


#include <QMessageBox>


#include <QPushButton>


#include <QStyle>


#include <QTableWidget>


#include <QToolButton>


#include <QVBoxLayout>





#include <algorithm>





namespace


{


bool recipeContainsPreviewStrategy(const RobotTpStrategyProcessRecipe& recipe)


{


    for (const RobotTpStrategyNodeSummary& node : recipe.nodes)


    {


        const QString name = node.displayName.isEmpty() ? node.name : node.displayName;


        if (name.contains(QStringLiteral("预显示")) || name.contains(QStringLiteral("预览")) ||


            node.operationType == RobotTpStrategyOperationType::PreDisplay)


        {


            return true;


        }


    }


    return false;


}





QString featureRowLabel(const RobotTpStrategyPanel::PickedFeature& feature, int sequenceIndex)


{


    switch (feature.kind)


    {


    case RobotTpFeatureKind::Face:


        return QObject::tr("曲面%1").arg(sequenceIndex);


    case RobotTpFeatureKind::ProjectionCurve:


        return QObject::tr("投影边%1").arg(sequenceIndex);


    case RobotTpFeatureKind::Edge:


    default:


        return QObject::tr("曲线段%1").arg(sequenceIndex);


    }


}





RobotTpFeatureKind defaultFeatureKindForProcess(const QString& processName)


{


    if (processName.contains(QStringLiteral("面")))


    {


        return RobotTpFeatureKind::Face;


    }


    if (processName.contains(QStringLiteral("投影")))


    {


        return RobotTpFeatureKind::ProjectionCurve;


    }


    return RobotTpFeatureKind::Edge;


}





QToolButton* makeIconToolButton(


    QWidget* parent,


    QStyle::StandardPixmap icon,


    const QString& toolTip)


{


    auto* button = new QToolButton(parent);


    button->setIcon(parent->style()->standardIcon(icon));


    button->setIconSize(QSize(18, 18));


    button->setToolTip(toolTip);


    button->setAutoRaise(true);


    button->setFixedSize(28, 28);


    button->setToolButtonStyle(Qt::ToolButtonIconOnly);


    return button;


}


} // namespace





RobotTpStrategyPanel::RobotTpStrategyPanel(QWidget* parent)


    : QWidget(parent)


    , catalog_(RobotTpStrategyProcessCatalog::defaultResourceRoot())


{


    auto* rootLayout = new QVBoxLayout(this);


    rootLayout->setContentsMargins(8, 8, 8, 8);


    rootLayout->setSpacing(8);





    auto* featureHeaderLayout = new QHBoxLayout;


    featureHeaderLayout->addWidget(new QLabel(tr("选中特征"), this));


    selectFeaturesButton_ = new QPushButton(tr("选择特征"), this);


    selectFeaturesButton_->setCheckable(true);


    featureHeaderLayout->addStretch(1);


    featureHeaderLayout->addWidget(selectFeaturesButton_);


    rootLayout->addLayout(featureHeaderLayout);





    featureTable_ = new QTableWidget(this);


    featureTable_->setColumnCount(1);


    featureTable_->setHorizontalHeaderLabels({tr("选中特征")});


    featureTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);


    featureTable_->verticalHeader()->setVisible(false);


    featureTable_->setMaximumHeight(200);


    featureTable_->setSelectionBehavior(QAbstractItemView::SelectRows);


    featureTable_->setSelectionMode(QAbstractItemView::ExtendedSelection);


    featureTable_->setAlternatingRowColors(true);


    featureTable_->setContextMenuPolicy(Qt::CustomContextMenu);


    connect(featureTable_, &QTableWidget::customContextMenuRequested, this, [this](const QPoint& pos) {


        QMenu menu(this);


        QAction* deleteAction = menu.addAction(tr("删除"));


        QAction* deleteAllAction = menu.addAction(tr("删除全部"));


        connect(deleteAction, &QAction::triggered, this, &RobotTpStrategyPanel::onDeleteSelectedFeatures);


        connect(deleteAllAction, &QAction::triggered, this, &RobotTpStrategyPanel::onDeleteAllFeatures);


        menu.exec(featureTable_->viewport()->mapToGlobal(pos));


    });


    rootLayout->addWidget(featureTable_);





    auto* processLayout = new QHBoxLayout;


    processLayout->addWidget(new QLabel(tr("工艺类型："), this));


    processCombo_ = new QComboBox(this);


    processLayout->addWidget(processCombo_, 1);





    saveParamsButton_ = makeIconToolButton(this, QStyle::SP_DialogSaveButton, tr("保存参数"));


    loadParamsButton_ = makeIconToolButton(this, QStyle::SP_DialogOpenButton, tr("加载"));


    saveAsParamsButton_ = makeIconToolButton(this, QStyle::SP_FileIcon, tr("另存为"));


    processLayout->addWidget(saveParamsButton_);


    processLayout->addWidget(loadParamsButton_);


    processLayout->addWidget(saveAsParamsButton_);


    rootLayout->addLayout(processLayout);





    propertyPanel_ = new RobotTpStrategyPropertyPanel(this);


    rootLayout->addWidget(propertyPanel_, 1);





    auto* bottomLayout = new QHBoxLayout;


    confirmButton_ = new QPushButton(tr("确定"), this);


    cancelButton_ = new QPushButton(tr("取消"), this);


    bottomLayout->addStretch(1);


    bottomLayout->addWidget(confirmButton_);


    bottomLayout->addWidget(cancelButton_);


    rootLayout->addLayout(bottomLayout);





    statusLabel_ = new QLabel(this);


    statusLabel_->setWordWrap(true);


    rootLayout->addWidget(statusLabel_);





    connect(processCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &RobotTpStrategyPanel::onProcessChanged);


    connect(selectFeaturesButton_, &QPushButton::toggled, this, &RobotTpStrategyPanel::onSelectFeaturesButtonToggled);


    connect(


        propertyPanel_,


        &RobotTpStrategyPropertyPanel::paramsChanged,


        this,


        &RobotTpStrategyPanel::onStrategyParamsChanged);


    connect(


        propertyPanel_,


        &RobotTpStrategyPropertyPanel::recipeStructureChanged,


        this,


        &RobotTpStrategyPanel::onRecipeStructureChanged);


    connect(confirmButton_, &QPushButton::clicked, this, &RobotTpStrategyPanel::onConfirmClicked);


    connect(cancelButton_, &QPushButton::clicked, this, &RobotTpStrategyPanel::onCancelClicked);


    connect(saveParamsButton_, &QPushButton::clicked, this, &RobotTpStrategyPanel::onSaveParamsClicked);


    connect(loadParamsButton_, &QPushButton::clicked, this, &RobotTpStrategyPanel::onLoadParamsClicked);


    connect(saveAsParamsButton_, &QPushButton::clicked, this, &RobotTpStrategyPanel::onSaveAsParamsClicked);





    reloadProcessCatalog();


}





void RobotTpStrategyPanel::setDataManager(RobotDataManager* manager)


{


    dataManager_ = manager;


}





void RobotTpStrategyPanel::setPlanningEnvironment(const RobotTpStrategyEnvironment& environment)


{


    environment_ = environment;


}





void RobotTpStrategyPanel::setPlanningEnvironmentRefresh(std::function<void()> refresh)


{


    planningEnvironmentRefresh_ = std::move(refresh);


}





void RobotTpStrategyPanel::refreshPlanningEnvironment()


{


    if (planningEnvironmentRefresh_)


    {


        planningEnvironmentRefresh_();


    }


}





void RobotTpStrategyPanel::reloadProcessCatalog()


{


    const QString previousId = processCombo_->currentData().toString();


    processCombo_->blockSignals(true);


    processCombo_->clear();


    QString errorMessage;


    if (!catalog_.reload(&errorMessage))


    {


        processCombo_->blockSignals(false);


        setStatus(errorMessage);


        return;


    }





    for (const RobotTpStrategyProcessCatalog::ProcessEntry& entry : catalog_.entries())


    {


        processCombo_->addItem(entry.displayName, entry.id);


    }





    int selectIndex = 0;


    if (!previousId.isEmpty())


    {


        const int found = processCombo_->findData(previousId);


        if (found >= 0)


        {


            selectIndex = found;


        }


    }


    processCombo_->setCurrentIndex(selectIndex);


    processCombo_->blockSignals(false);





    if (processCombo_->count() > 0)


    {


        onProcessChanged(processCombo_->currentIndex());


    }


    setStatus(tr("已加载 %1 个工艺。").arg(processCombo_->count()));


}





QString RobotTpStrategyPanel::currentProcessFlowPath() const


{


    const QString processId = processCombo_->currentData().toString();


    for (const RobotTpStrategyProcessCatalog::ProcessEntry& entry : catalog_.entries())


    {


        if (entry.id == processId)


        {


            return entry.flowPath;


        }


    }


    return currentRecipe_.sourcePath;


}





void RobotTpStrategyPanel::onProcessChanged(int index)


{


    Q_UNUSED(index);


    onStopSelectFeatures();


    pickedFeatures_.clear();


    refreshFeatureTable();


    Q_EMIT previewPathRequested({});





    QString errorMessage;


    if (!reloadCurrentRecipe(&errorMessage))


    {


        setStatus(errorMessage);


        return;


    }





    refreshPropertyPanel();


    setStatus(tr("已切换工艺，请点击「选择特征」后在视口中拾取。"));


}





bool RobotTpStrategyPanel::reloadCurrentRecipe(QString* errorMessage)


{


    currentRecipe_ = {};


    propertyPanel_->clearRecipe();





    if (processCombo_->count() <= 0)


    {


        if (errorMessage)


        {


            *errorMessage = tr("暂无可用工艺。");


        }


        return false;


    }





    const QString processId = processCombo_->currentData().toString();


    currentRecipe_ = catalog_.loadRecipe(processId, errorMessage);


    return currentRecipe_.valid;


}





void RobotTpStrategyPanel::refreshPropertyPanel()


{


    if (currentRecipe_.valid)


    {


        propertyPanel_->showRecipe(currentRecipe_);


    }


    else


    {


        propertyPanel_->clearRecipe();


    }


}





void RobotTpStrategyPanel::onStrategyParamsChanged(int nodeIndex, const QJsonObject& params)


{


    if (nodeIndex < 0 || nodeIndex >= static_cast<int>(currentRecipe_.nodes.size()))


    {


        return;


    }


    currentRecipe_.nodes.at(static_cast<size_t>(nodeIndex)).params = params;


    runPreview();


}





void RobotTpStrategyPanel::onRecipeStructureChanged(const RobotTpStrategyProcessRecipe& recipe)


{


    currentRecipe_ = recipe;


    setStatus(tr("策略管道已更新，共 %1 个节点。").arg(static_cast<int>(currentRecipe_.nodes.size())));


    runPreview();


}





RobotTpFeatureKind RobotTpStrategyPanel::pickKindForCurrentProcess() const


{


    return defaultFeatureKindForProcess(processCombo_->count() > 0 ? processCombo_->currentText() : QString());


}





int RobotTpStrategyPanel::cadPickKindForProcess(RobotTpFeatureKind kind) const


{


    if (kind == RobotTpFeatureKind::Face || kind == RobotTpFeatureKind::ProjectionCurve)


    {


        return 2;


    }


    return 1;


}





void RobotTpStrategyPanel::onSelectFeaturesButtonToggled(bool checked)


{


    if (checked)


    {


        onStartSelectFeatures();


        return;


    }





    onStopSelectFeatures();


}





void RobotTpStrategyPanel::onStartSelectFeatures()


{


    if (selectingFeatures_)


    {


        return;


    }





    selectingFeatures_ = true;


    updateSelectFeaturesButtonState();


    const int pickKind = cadPickKindForProcess(pickKindForCurrentProcess());


    Q_EMIT cadFeaturePickRequested(pickKind, true);


    setStatus(pickKind == 2 ? tr("请在视口中点击面（可连续多选，再次点击取消）。")


                            : tr("请在视口中点击边线（可连续多选，再次点击取消）。"));


}





void RobotTpStrategyPanel::onStopSelectFeatures()


{


    if (!selectingFeatures_)


    {


        updateSelectFeaturesButtonState();


        return;


    }





    selectingFeatures_ = false;


    updateSelectFeaturesButtonState();


    Q_EMIT cadFeaturePickStopRequested();


}





void RobotTpStrategyPanel::stopFeatureSelection()


{


    onStopSelectFeatures();


}





void RobotTpStrategyPanel::updateSelectFeaturesButtonState()


{


    if (!selectFeaturesButton_)


    {


        return;


    }





    selectFeaturesButton_->blockSignals(true);


    selectFeaturesButton_->setChecked(selectingFeatures_);


    selectFeaturesButton_->blockSignals(false);


}





QString RobotTpStrategyPanel::modelDisplayName(const QString& modelId) const


{


    if (!dataManager_)


    {


        return modelId;


    }


    const RobotDataObject object = dataManager_->objectById(modelId);


    return object.isValid() ? object.name : modelId;


}





void RobotTpStrategyPanel::appendOrToggleFeature(const PickedFeature& feature)


{


    auto it = std::find_if(


        pickedFeatures_.begin(),


        pickedFeatures_.end(),


        [&](const PickedFeature& existing) {


            return existing.dataObjectId == feature.dataObjectId &&


                existing.kind == feature.kind &&


                existing.featureIndex == feature.featureIndex;


        });


    if (it != pickedFeatures_.end())


    {


        pickedFeatures_.erase(it);


    }


    else


    {


        pickedFeatures_.push_back(feature);


    }


    refreshFeatureTable();


}





void RobotTpStrategyPanel::applyCadFeaturePickResult(


    const QString& modelId,


    int pickKind,


    int featureIndex)


{


    if (!selectingFeatures_)


    {


        return;


    }





    PickedFeature feature;


    feature.dataObjectId = modelId;


    feature.modelDisplayName = modelDisplayName(modelId);


    feature.featureIndex = featureIndex;





    const RobotTpFeatureKind processKind = pickKindForCurrentProcess();


    if (pickKind == 2)


    {


        feature.kind = RobotTpFeatureKind::Face;


    }


    else


    {


        feature.kind = RobotTpFeatureKind::Edge;


    }





    appendOrToggleFeature(feature);





    if (processKind == RobotTpFeatureKind::ProjectionCurve && pickKind == 2 && selectingFeatures_)


    {


        Q_EMIT cadFeaturePickRequested(1, true);


        setStatus(tr("已选面 #%1，请继续点击投影边。").arg(featureIndex));


    }


    else


    {


        setStatus(tr("已更新特征列表。"));


    }





    runPreview();


}





void RobotTpStrategyPanel::refreshFeatureTable()


{


    featureTable_->setRowCount(static_cast<int>(pickedFeatures_.size()));


    int edgeCount = 0;


    int faceCount = 0;


    for (int row = 0; row < static_cast<int>(pickedFeatures_.size()); ++row)


    {


        const PickedFeature& feature = pickedFeatures_.at(static_cast<size_t>(row));


        int sequence = 0;


        if (feature.kind == RobotTpFeatureKind::Face)


        {


            sequence = ++faceCount;


        }


        else


        {


            sequence = ++edgeCount;


        }





        const QString label = QStringLiteral("%1 (%2 #%3)")


                                  .arg(featureRowLabel(feature, sequence), feature.modelDisplayName)


                                  .arg(feature.featureIndex);


        auto* item = new QTableWidgetItem(label);


        item->setData(Qt::UserRole, row);


        featureTable_->setItem(row, 0, item);


    }


}





void RobotTpStrategyPanel::onDeleteSelectedFeatures()


{


    QList<int> rows;


    for (QTableWidgetItem* item : featureTable_->selectedItems())


    {


        rows.push_back(item->row());


    }


    std::sort(rows.begin(), rows.end());


    rows.erase(std::unique(rows.begin(), rows.end()), rows.end());


    for (auto rowIt = rows.rbegin(); rowIt != rows.rend(); ++rowIt)


    {


        if (*rowIt >= 0 && *rowIt < static_cast<int>(pickedFeatures_.size()))


        {


            pickedFeatures_.erase(pickedFeatures_.begin() + *rowIt);


        }


    }


    refreshFeatureTable();


    runPreview();


}





void RobotTpStrategyPanel::onDeleteAllFeatures()


{


    pickedFeatures_.clear();


    refreshFeatureTable();


    Q_EMIT previewPathRequested({});


}





void RobotTpStrategyPanel::runPreview()


{


    refreshPlanningEnvironment();





    QString errorMessage;


    if (!currentRecipe_.valid && !reloadCurrentRecipe(&errorMessage))


    {


        setStatus(errorMessage);


        Q_EMIT previewPathRequested({});


        return;


    }





    if (!recipeContainsPreviewStrategy(currentRecipe_))


    {


        Q_EMIT previewPathRequested({});


        setStatus(tr("工艺中无「通用预显示策略」，不生成预显示。"));


        return;


    }





    const std::vector<RobotTpStrategySelectedEntity> entities = selectedEntities();


    if (entities.empty())


    {


        Q_EMIT previewPathRequested({});


        return;


    }





    // 预显示阶段跳过 Create 节点；预显示结果仅来自「通用预显示策略」。


    const RobotTpStrategyPlanningResult result =


        runtime_.execute(currentRecipe_, entities, environment_, false);


    if (!result.success)


    {


        planningFingerprint_.clear();


        cachedPlanningResult_ = {};


        Q_EMIT previewPathRequested({});


        setStatus(result.message);


        return;


    }





    rememberPlanningResult(result);


    Q_EMIT previewPathRequested(result.previewPosesMm, result.previewDisplay);


    setStatus(tr("预显示策略输出 %1 个路径点。").arg(result.previewPosesMm.size()));


}





QString RobotTpStrategyPanel::planningFingerprint() const


{


    QJsonObject root;


    QJsonArray nodes;


    for (const RobotTpStrategyNodeSummary& node : currentRecipe_.nodes)


    {


        QJsonObject item;


        item.insert(QStringLiteral("name"), node.displayName);


        item.insert(QStringLiteral("params"), node.params);


        nodes.append(item);


    }


    root.insert(QStringLiteral("nodes"), nodes);


    root.insert(QStringLiteral("arm"), environment_.hasActiveArm);





    QJsonArray entities;


    for (const RobotTpStrategySelectedEntity& entity : selectedEntities())


    {


        QJsonObject item;


        item.insert(QStringLiteral("id"), entity.dataObjectId);


        item.insert(QStringLiteral("kind"), static_cast<int>(entity.featureKind));


        item.insert(QStringLiteral("index"), entity.primaryIndex);


        if (environment_.dataManager)


        {


            const std::shared_ptr<RobotSceneModel> model = environment_.dataManager->sceneModel(entity.dataObjectId);


            if (model)


            {


                const Pose6d pose = model->pose();


                item.insert(QStringLiteral("x"), pose.x);


                item.insert(QStringLiteral("y"), pose.y);


                item.insert(QStringLiteral("z"), pose.z);


                item.insert(QStringLiteral("rx"), pose.rx);


                item.insert(QStringLiteral("ry"), pose.ry);


                item.insert(QStringLiteral("rz"), pose.rz);


            }


        }


        const auto shapeToWorld = environment_.shapeToWorldSceneMmByModelId.constFind(entity.dataObjectId);


        if (shapeToWorld != environment_.shapeToWorldSceneMmByModelId.constEnd())


        {


            const std::array<double, 3> translation = shapeToWorld->translation();


            item.insert(QStringLiteral("wx"), translation[0]);


            item.insert(QStringLiteral("wy"), translation[1]);


            item.insert(QStringLiteral("wz"), translation[2]);


        }


        entities.append(item);


    }


    root.insert(QStringLiteral("entities"), entities);


    return QString::fromUtf8(QJsonDocument(root).toJson(QJsonDocument::Compact));


}





void RobotTpStrategyPanel::rememberPlanningResult(const RobotTpStrategyPlanningResult& result)


{


    if (!result.success || result.pathPointGroups.empty())


    {


        planningFingerprint_.clear();


        cachedPlanningResult_ = {};


        return;


    }


    planningFingerprint_ = planningFingerprint();


    cachedPlanningResult_ = result;


}





void RobotTpStrategyPanel::onConfirmClicked()


{


    onStopSelectFeatures();


    refreshPlanningEnvironment();





    QString errorMessage;


    if (!currentRecipe_.valid && !reloadCurrentRecipe(&errorMessage))


    {


        setStatus(errorMessage);


        return;


    }





    const QString fingerprint = planningFingerprint();


    const std::vector<RobotTpStrategySelectedEntity> entities = selectedEntities();


    RobotTpStrategyPlanningResult result;


    if (!planningFingerprint_.isEmpty() &&


        fingerprint == planningFingerprint_ &&


        !cachedPlanningResult_.pathPointGroups.empty())


    {


        result = runtime_.executeCreateOnly(


            currentRecipe_,


            entities,


            environment_,


            cachedPlanningResult_.pathPointGroups);


    }


    if (!result.success)


    {


        result = runtime_.execute(currentRecipe_, entities, environment_, true);


        rememberPlanningResult(result);


    }


    if (!result.success)


    {


        setStatus(result.message);


        return;


    }





    std::vector<Pose6d> allPoses;


    allPoses.insert(allPoses.end(), result.approachPosesMm.begin(), result.approachPosesMm.end());


    allPoses.insert(allPoses.end(), result.machiningPosesMm.begin(), result.machiningPosesMm.end());


    allPoses.insert(allPoses.end(), result.retractPosesMm.begin(), result.retractPosesMm.end());


    if (allPoses.empty())


    {


        setStatus(tr("规划完成，但无可用点位。"));


        return;


    }





    Q_EMIT appendPolishingTrajectoryRequested(


        result.approachPosesMm,


        result.machiningPosesMm,


        result.retractPosesMm);


    setStatus(tr("已写入 %1 个 LIN 点位。").arg(allPoses.size()));


}





void RobotTpStrategyPanel::onCancelClicked()


{


    onStopSelectFeatures();


    pickedFeatures_.clear();


    refreshFeatureTable();


    Q_EMIT previewPathRequested({});


    setStatus(tr("已取消。"));


}





void RobotTpStrategyPanel::onSaveParamsClicked()


{


    if (!currentRecipe_.valid)


    {


        setStatus(tr("当前工艺无效，无法保存。"));


        return;


    }





    const QString path = currentProcessFlowPath();


    if (path.isEmpty())


    {


        setStatus(tr("未找到当前工艺文件路径。"));


        return;


    }





    QString errorMessage;


    if (!catalog_.saveRecipe(currentRecipe_, path, &errorMessage))


    {


        QMessageBox::warning(this, tr("保存失败"), errorMessage);


        setStatus(errorMessage);


        return;


    }





    currentRecipe_.sourcePath = path;


    setStatus(tr("已保存参数到: %1").arg(QFileInfo(path).fileName()));


}





void RobotTpStrategyPanel::onLoadParamsClicked()


{


    const QString startDir = RobotTpStrategyProcessCatalog::processFlowDirectory(catalog_.resourceRoot());


    const QString path = QFileDialog::getOpenFileName(


        this,


        tr("加载加工参数文件"),


        startDir,


        tr("CSV文件 (*.csv);;所有文件 (*)"));


    if (path.isEmpty())


    {


        return;


    }





    QString errorMessage;


    RobotTpStrategyProcessRecipe recipe = catalog_.loadRecipeFromFile(path, &errorMessage);


    if (!recipe.valid)


    {


        QMessageBox::warning(this, tr("加载失败"), errorMessage);


        setStatus(errorMessage);


        return;


    }





    onStopSelectFeatures();


    pickedFeatures_.clear();


    refreshFeatureTable();


    Q_EMIT previewPathRequested({});





    currentRecipe_ = recipe;


    refreshPropertyPanel();





    const QString baseName = QFileInfo(path).completeBaseName();


    processCombo_->blockSignals(true);


    int index = processCombo_->findData(baseName);


    if (index < 0)


    {


        index = processCombo_->findText(recipe.processName);


    }


    if (index < 0)


    {


        processCombo_->addItem(recipe.processName.isEmpty() ? baseName : recipe.processName, baseName);


        index = processCombo_->count() - 1;


    }


    processCombo_->setCurrentIndex(index);


    processCombo_->blockSignals(false);





    setStatus(tr("已加载工艺: %1").arg(QFileInfo(path).fileName()));


    runPreview();


}





void RobotTpStrategyPanel::onSaveAsParamsClicked()


{


    if (!currentRecipe_.valid)


    {


        setStatus(tr("当前工艺无效，无法另存为。"));


        return;


    }





    const QString startDir = RobotTpStrategyProcessCatalog::processFlowDirectory(catalog_.resourceRoot());


    const QString defaultName = processCombo_->currentText().isEmpty()


        ? QStringLiteral("工艺.csv")


        : processCombo_->currentText() + QStringLiteral(".csv");


    const QString path = QFileDialog::getSaveFileName(


        this,


        tr("另存加工参数文件"),


        QDir(startDir).filePath(defaultName),


        tr("CSV文件 (*.csv);;所有文件 (*)"));


    if (path.isEmpty())


    {


        return;


    }





    QString errorMessage;


    if (!catalog_.saveRecipe(currentRecipe_, path, &errorMessage))


    {


        QMessageBox::warning(this, tr("保存失败"), errorMessage);


        setStatus(errorMessage);


        return;


    }





    catalog_.reload();


    const QString baseName = QFileInfo(path).completeBaseName();


    processCombo_->blockSignals(true);


    processCombo_->clear();


    for (const RobotTpStrategyProcessCatalog::ProcessEntry& entry : catalog_.entries())


    {


        processCombo_->addItem(entry.displayName, entry.id);


    }


    int index = processCombo_->findData(baseName);


    if (index < 0)


    {


        index = 0;


    }


    processCombo_->setCurrentIndex(index);


    processCombo_->blockSignals(false);





    QString reloadError;


    currentRecipe_ = catalog_.loadRecipe(processCombo_->currentData().toString(), &reloadError);


    if (currentRecipe_.valid)


    {


        refreshPropertyPanel();


    }


    setStatus(tr("已另存为: %1").arg(QFileInfo(path).fileName()));


}





std::vector<RobotTpStrategySelectedEntity> RobotTpStrategyPanel::selectedEntities() const


{


    std::vector<RobotTpStrategySelectedEntity> entities;


    const RobotTpFeatureKind processKind = pickKindForCurrentProcess();





    if (processKind == RobotTpFeatureKind::ProjectionCurve)


    {


        QHash<QString, QPair<int, int>> projectionByModel;


        for (const PickedFeature& feature : pickedFeatures_)


        {


            auto pair = projectionByModel.value(feature.dataObjectId, qMakePair(0, 0));


            if (feature.kind == RobotTpFeatureKind::Face)


            {


                pair.first = feature.featureIndex;


            }


            else


            {


                pair.second = feature.featureIndex;


            }


            projectionByModel.insert(feature.dataObjectId, pair);


        }





        for (auto it = projectionByModel.constBegin(); it != projectionByModel.constEnd(); ++it)


        {


            if (it.value().first <= 0 || it.value().second <= 0)


            {


                continue;


            }


            RobotTpStrategySelectedEntity entity;


            entity.dataObjectId = it.key();


            entity.displayName = modelDisplayName(it.key());


            entity.featureKind = RobotTpFeatureKind::ProjectionCurve;


            entity.primaryIndex = it.value().first;


            entity.secondaryIndex = it.value().second;


            entities.push_back(entity);


        }


        return entities;


    }





    for (const PickedFeature& feature : pickedFeatures_)


    {


        RobotTpStrategySelectedEntity entity;


        entity.dataObjectId = feature.dataObjectId;


        entity.displayName = feature.modelDisplayName;


        entity.featureKind = feature.kind;


        entity.primaryIndex = feature.featureIndex;


        entity.secondaryIndex = feature.featureIndex;


        entities.push_back(entity);


    }


    return entities;


}





void RobotTpStrategyPanel::setStatus(const QString& text)


{


    if (statusLabel_)


    {


        statusLabel_->setText(text);


    }


}

QJsonObject RobotTpStrategyPanel::exportProjectState() const
{
    QJsonObject root;
    root.insert(QStringLiteral("processName"), currentRecipe_.processName);
    root.insert(QStringLiteral("sourcePath"), currentRecipe_.sourcePath);
    root.insert(QStringLiteral("valid"), currentRecipe_.valid);
    if (processCombo_)
    {
        root.insert(QStringLiteral("processId"), processCombo_->currentData().toString());
    }

    QJsonArray nodes;
    for (const RobotTpStrategyNodeSummary& node : currentRecipe_.nodes)
    {
        QJsonObject item;
        item.insert(QStringLiteral("index"), node.index);
        item.insert(QStringLiteral("name"), node.name);
        item.insert(QStringLiteral("displayName"), node.displayName);
        item.insert(QStringLiteral("operationType"), static_cast<int>(node.operationType));
        item.insert(QStringLiteral("params"), node.params);
        nodes.append(item);
    }
    root.insert(QStringLiteral("nodes"), nodes);

    QJsonArray features;
    for (const PickedFeature& feature : pickedFeatures_)
    {
        QJsonObject item;
        item.insert(QStringLiteral("dataObjectId"), feature.dataObjectId);
        item.insert(QStringLiteral("modelDisplayName"), feature.modelDisplayName);
        item.insert(QStringLiteral("kind"), static_cast<int>(feature.kind));
        item.insert(QStringLiteral("featureIndex"), feature.featureIndex);
        features.append(item);
    }
    root.insert(QStringLiteral("features"), features);
    return root;
}

void RobotTpStrategyPanel::importProjectState(const QJsonObject& state)
{
    const QString processId = state.value(QStringLiteral("processId")).toString();
    if (processCombo_ && !processId.isEmpty())
    {
        const int index = processCombo_->findData(processId);
        if (index >= 0)
        {
            const QSignalBlocker blocker(processCombo_);
            processCombo_->setCurrentIndex(index);
        }
    }

    currentRecipe_ = {};
    currentRecipe_.processName = state.value(QStringLiteral("processName")).toString();
    currentRecipe_.sourcePath = state.value(QStringLiteral("sourcePath")).toString();
    currentRecipe_.valid = state.value(QStringLiteral("valid")).toBool();
    for (const QJsonValue& value : state.value(QStringLiteral("nodes")).toArray())
    {
        const QJsonObject item = value.toObject();
        RobotTpStrategyNodeSummary node;
        node.index = item.value(QStringLiteral("index")).toInt(-1);
        node.name = item.value(QStringLiteral("name")).toString();
        node.displayName = item.value(QStringLiteral("displayName")).toString();
        node.operationType = static_cast<RobotTpStrategyOperationType>(
            item.value(QStringLiteral("operationType")).toInt());
        node.params = item.value(QStringLiteral("params")).toObject();
        currentRecipe_.nodes.push_back(node);
    }

    pickedFeatures_.clear();
    for (const QJsonValue& value : state.value(QStringLiteral("features")).toArray())
    {
        const QJsonObject item = value.toObject();
        PickedFeature feature;
        feature.dataObjectId = item.value(QStringLiteral("dataObjectId")).toString();
        feature.modelDisplayName = item.value(QStringLiteral("modelDisplayName")).toString();
        feature.kind = static_cast<RobotTpFeatureKind>(item.value(QStringLiteral("kind")).toInt());
        feature.featureIndex = item.value(QStringLiteral("featureIndex")).toInt(1);
        if (!feature.dataObjectId.isEmpty())
        {
            pickedFeatures_.push_back(feature);
        }
    }

    planningFingerprint_.clear();
    cachedPlanningResult_ = {};
    refreshFeatureTable();
    refreshPropertyPanel();
}

void RobotTpStrategyPanel::clearProjectState()
{
    onStopSelectFeatures();
    pickedFeatures_.clear();
    refreshFeatureTable();
    QString errorMessage;
    reloadCurrentRecipe(&errorMessage);
    refreshPropertyPanel();
    planningFingerprint_.clear();
    cachedPlanningResult_ = {};
    Q_EMIT previewPathRequested({});
}


