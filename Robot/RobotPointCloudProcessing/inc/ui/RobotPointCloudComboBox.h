#ifndef _ROBOTPOINTCLOUDPROCESSING_CLOUD_COMBO_H_
#define _ROBOTPOINTCLOUDPROCESSING_CLOUD_COMBO_H_

#include <QComboBox>

#include <functional>

// 弹出列表前刷新数据，替代独立的「刷新列表」按钮。
class RobotPointCloudComboBox : public QComboBox
{
public:
    explicit RobotPointCloudComboBox(QWidget* parent = nullptr)
        : QComboBox(parent)
    {
    }

    void setAboutToPopupHandler(std::function<void()> handler)
    {
        aboutToPopup_ = std::move(handler);
    }

protected:
    void showPopup() override
    {
        if (aboutToPopup_)
        {
            aboutToPopup_();
        }
        QComboBox::showPopup();
    }

private:
    std::function<void()> aboutToPopup_;
};

#endif // _ROBOTPOINTCLOUDPROCESSING_CLOUD_COMBO_H_
