#ifndef _ROBOTFRONTENDBASE_INPUT_EDIT_HELPER_H_
#define _ROBOTFRONTENDBASE_INPUT_EDIT_HELPER_H_
#include "RobotExport.h"

class QApplication;
class QWidget;

namespace RobotInputEditHelper
{
// 为整个应用安装复制/粘贴/剪切/全选支持（含 SpinBox、表格等）。
void ROBOTFRONTENDBASE_API installGlobal(QApplication* app);

// 为某个窗口及其子控件安装（对话框创建后可选调用）。
void ROBOTFRONTENDBASE_API installForWidgetTree(QWidget* root);
}

#endif // _ROBOTFRONTENDBASE_INPUT_EDIT_HELPER_H_
