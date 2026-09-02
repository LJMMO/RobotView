#ifndef _ROBOTBACKEND_UNDO_MANAGER_H_
#define _ROBOTBACKEND_UNDO_MANAGER_H_
#include "RobotExport.h"

#include "msg/RobotPropertyPayload.h"
#include "msg/RobotUndoTypes.h"

#include <QObject>
#include <QString>
#include <QVector>

class ROBOTMESSAGEBUS_API RobotMessageBus;

/// Command �?+ 总线 inverse 发布。模块仍只认 topic + payload，重入时跳过入栈�?
class ROBOTMESSAGEBUS_API RobotUndoManager : public QObject
{
    Q_OBJECT

public:
    struct InversePublish
    {
        QString topic;
        RobotPropertyPayload payload;
    };

    explicit RobotUndoManager(QObject* parent = nullptr);

    bool canUndo() const { return !undoStack_.isEmpty(); }
    bool canRedo() const { return !redoStack_.isEmpty(); }
    QString undoDescription() const;
    QString redoDescription() const;
    int undoDepth() const { return undoStack_.size(); }

    void clear();

    /// 仅入栈，不发�?forward（forward 已由其它路径发出时）�?
    void pushRecord(
        const QString& commandId,
        const QString& topic,
        const RobotPropertyPayload& before,
        const RobotPropertyPayload& after,
        const QString& mergeKey,
        const QString& description,
        const QString& targetKey = QString(),
        const InversePublish* undoInverse = nullptr,
        const InversePublish* redoInverse = nullptr);

    /// 若非 undo/redo 来源：合并或入栈，再 publish forward(after)�?
    void recordAndPublish(
        RobotMessageBus* bus,
        const QString& commandId,
        const QString& topic,
        const QString& sourceModuleId,
        const RobotPropertyPayload& before,
        const RobotPropertyPayload& after,
        const QString& mergeKey,
        const QString& description,
        const QString& targetKey = QString(),
        const InversePublish* undoInverse = nullptr,
        const InversePublish* redoInverse = nullptr);

    /// 仅入栈并发布 after，不触发 merge（gesture-end 等离散步骤）�?
    void pushAndPublish(
        RobotMessageBus* bus,
        const QString& commandId,
        const QString& topic,
        const QString& sourceModuleId,
        const RobotPropertyPayload& before,
        const RobotPropertyPayload& after,
        const QString& mergeKey,
        const QString& description,
        const QString& targetKey = QString(),
        const InversePublish* undoInverse = nullptr,
        const InversePublish* redoInverse = nullptr);

    void undo(RobotMessageBus* bus);
    void redo(RobotMessageBus* bus);

signals:
    void undoRedoChanged();
    void mutationApplied(const QString& topic, const RobotPropertyPayload& payload);

private:
    void pushRecordEntry(const RobotUndoRecord& record);
    void trimUndoStack();
    void publishInverse(RobotMessageBus* bus, const RobotUndoRecord& record, bool redo);
    void emitMutationApplied(const QString& topic, const RobotPropertyPayload& payload);
    static void applyInverseFields(
        RobotUndoRecord& record,
        const InversePublish* undoInverse,
        const InversePublish* redoInverse);

    QVector<RobotUndoRecord> undoStack_;
    QVector<RobotUndoRecord> redoStack_;
};

#endif
