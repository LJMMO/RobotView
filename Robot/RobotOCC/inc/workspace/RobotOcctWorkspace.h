#ifndef _ROBOTOCC_WORKSPACE_H_
#define _ROBOTOCC_WORKSPACE_H_
#include "RobotExport.h"

#include "part/RobotOcctPartDocumentStore.h"
#include "solid/RobotOcctSolidStore.h"

// 一个工作区（一个 .jun 文档）内的全部 OCCT 状态。
// 每个文档持有一份，彼此隔离；进程内不存在共享实例。
class ROBOTOCC_API RobotOcctWorkspace
{
public:
    RobotOcctWorkspace() = default;

    RobotOcctWorkspace(const RobotOcctWorkspace&) = delete;
    RobotOcctWorkspace& operator=(const RobotOcctWorkspace&) = delete;

    RobotOcctSolidStore& solidStore() { return solidStore_; }
    const RobotOcctSolidStore& solidStore() const { return solidStore_; }

    RobotOcctPartDocumentStore& partStore() { return partStore_; }
    const RobotOcctPartDocumentStore& partStore() const { return partStore_; }

    // 清空本工作区的全部 CAD 状态（新建/加载工程时调用）。
    void clear();

private:
    RobotOcctSolidStore solidStore_;
    RobotOcctPartDocumentStore partStore_;
};

#endif // _ROBOTOCC_WORKSPACE_H_
