#ifndef _ROBOTVIEW_SCENE_MODEL_PROPERTY_PAGE_H_
#define _ROBOTVIEW_SCENE_MODEL_PROPERTY_PAGE_H_
#include "RobotExport.h"

#include "ui/osg/RobotOsgModelInfo.h"
#include "ui/properties/RobotPropertyPage.h"

class QDoubleSpinBox;
class QFormLayout;
class QLabel;

/// 场景对象共有属性页：名称 / 类型 / 源文件 / 六自由度位姿。
/// 几何统计字段由子类通过虚函数决定是否展示（点位不展示）。
class ROBOTMODELVIEWER_API RobotSceneModelPropertyPage : public RobotPropertyPage
{
    Q_OBJECT

public:
    explicit RobotSceneModelPropertyPage(QWidget* parent = nullptr);

    void load(const RobotOsgModelInfo& info);
    void updateTransform(const RobotOsgModelInfo& info);
    void clear() override;

signals:
    void positionEdited(double x, double y, double z);
    void rotationEdited(double x, double y, double z);

protected:
    /// 子类构造末尾调用：此时虚表已指向派生类，可安全追加专有字段。
    void finalizeSpecializedUi();
    /// 子类追加专有字段（如 CAD 的包围盒/顶点数）。点位页保持空实现。
    virtual void appendSpecializedRows(QFormLayout* form) { Q_UNUSED(form); }
    virtual void loadSpecializedFields(const RobotOsgModelInfo& info) { Q_UNUSED(info); }
    virtual void clearSpecializedFields() {}

private slots:
    void onPositionSpinChanged(double value);
    void onRotationSpinChanged(double value);

private:
    void setupCommonUi();
    void setPositionSpinValues(double x, double y, double z);
    void setRotationSpinValues(double x, double y, double z);

    QFormLayout* form_ = nullptr;
    QLabel* nameValue_ = nullptr;
    QLabel* kindValue_ = nullptr;
    QLabel* sourcePathValue_ = nullptr;
    QDoubleSpinBox* positionXSpin_ = nullptr;
    QDoubleSpinBox* positionYSpin_ = nullptr;
    QDoubleSpinBox* positionZSpin_ = nullptr;
    QDoubleSpinBox* rotationXSpin_ = nullptr;
    QDoubleSpinBox* rotationYSpin_ = nullptr;
    QDoubleSpinBox* rotationZSpin_ = nullptr;
    bool loadingTransformUi_ = false;
};

/// CAD / 点云等网格模型：展示包围盒与拓扑计数。
class ROBOTMODELVIEWER_API RobotCadModelPropertyPage : public RobotSceneModelPropertyPage
{
    Q_OBJECT

public:
    explicit RobotCadModelPropertyPage(QWidget* parent = nullptr);

    QString title() const override;

protected:
    void appendSpecializedRows(QFormLayout* form) override;
    void loadSpecializedFields(const RobotOsgModelInfo& info) override;
    void clearSpecializedFields() override;

private:
    QLabel* boundsValue_ = nullptr;
    QLabel* vertexCountValue_ = nullptr;
    QLabel* triangleCountValue_ = nullptr;
};

/// 轨迹点位：仅基础信息与位姿，不含网格统计。
class ROBOTMODELVIEWER_API RobotPoseWaypointPropertyPage : public RobotSceneModelPropertyPage
{
    Q_OBJECT

public:
    explicit RobotPoseWaypointPropertyPage(QWidget* parent = nullptr);

    QString title() const override;
};

#endif // _ROBOTVIEW_SCENE_MODEL_PROPERTY_PAGE_H_
