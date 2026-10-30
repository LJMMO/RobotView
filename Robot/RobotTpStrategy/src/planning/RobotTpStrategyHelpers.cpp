#include "planning/RobotTpStrategyHelpers.h"



#include "data/RobotDataManager.h"

#include "model/RobotSceneModel.h"

#include "part/RobotOcctEdgePicker.h"

#include "part/RobotOcctFacePicker.h"

#include "planning/RobotTpStrategyCoordinates.h"

#include "solid/RobotOcctEditableSolid.h"

#include "solid/RobotOcctSolidStore.h"



#include "part/RobotOcctEdgeChainBuilder.h"

#include "part/RobotOcctFaceChainBuilder.h"



#include <BRepAdaptor_Surface.hxx>

#include <BRepClass_FaceClassifier.hxx>

#include <BRepTools.hxx>

#include <BRep_Tool.hxx>

#include <GeomAPI_ProjectPointOnSurf.hxx>

#include <Geom_Surface.hxx>

#include <Precision.hxx>

#include <TopAbs.hxx>

#include <gp_Ax1.hxx>

#include <gp_Trsf.hxx>

#include <gp_Vec2d.hxx>

#include <gp_XY.hxx>



#include <QJsonObject>

#include <algorithm>

#include <cmath>

#include <memory>



#ifndef M_PI

#define M_PI 3.14159265358979323846

#endif



namespace robotTpStrategy

{



QString stripParamUnits(const QString& key)

{

    QString stripped = key;

    stripped.replace(QStringLiteral("(mm)"), QString());

    stripped.replace(QStringLiteral("(°)"), QString());

    return stripped;

}



QJsonValue findParam(const QJsonObject& object, const QStringList& keys)

{

    for (const QString& key : keys)

    {

        if (object.contains(key))

        {

            return object.value(key);

        }

        const QString stripped = stripParamUnits(key);

        if (stripped != key && object.contains(stripped))

        {

            return object.value(stripped);

        }

    }



    for (const QString& key : keys)

    {

        const QString wanted = stripParamUnits(key);

        for (auto it = object.begin(); it != object.end(); ++it)

        {

            if (stripParamUnits(it.key()) == wanted)

            {

                return it.value();

            }

        }

    }

    return QJsonValue();

}



double jsonValueToDouble(const QJsonValue& value, double fallback)

{

    if (value.isUndefined() || value.isNull())

    {

        return fallback;

    }

    if (value.isDouble())

    {

        return value.toDouble(fallback);

    }

    if (value.isString())

    {

        bool ok = false;

        const double parsed = value.toString().toDouble(&ok);

        return ok ? parsed : fallback;

    }

    if (value.isBool())

    {

        return value.toBool() ? 1.0 : 0.0;

    }

    return fallback;

}



double paramDouble(const QJsonObject& object, const QStringList& keys, double fallback)

{

    return jsonValueToDouble(findParam(object, keys), fallback);

}



int paramInt(const QJsonObject& object, const QStringList& keys, int fallback)

{

    return static_cast<int>(std::lround(paramDouble(object, keys, static_cast<double>(fallback))));

}



bool paramBool(const QJsonObject& object, const QStringList& keys, bool fallback)

{

    const QJsonValue value = findParam(object, keys);

    if (value.isUndefined() || value.isNull())

    {

        return fallback;

    }

    if (value.isBool())

    {

        return value.toBool();

    }

    if (value.isDouble())

    {

        return value.toDouble() != 0.0;

    }

    if (value.isString())

    {

        const QString text = value.toString().trimmed();

        if (text.compare(QStringLiteral("TRUE"), Qt::CaseInsensitive) == 0 || text == QStringLiteral("1"))

        {

            return true;

        }

        if (text.compare(QStringLiteral("FALSE"), Qt::CaseInsensitive) == 0 || text == QStringLiteral("0"))

        {

            return false;

        }

    }

    return fallback;

}



QString paramString(const QJsonObject& object, const QStringList& keys, const QString& fallback)

{

    const QJsonValue value = findParam(object, keys);

    if (value.isUndefined() || value.isNull())

    {

        return fallback;

    }

    if (value.isString())

    {

        return value.toString();

    }

    if (value.isDouble())

    {

        return QString::number(value.toDouble());

    }

    if (value.isBool())

    {

        return value.toBool() ? QStringLiteral("true") : QStringLiteral("false");

    }

    return fallback;

}



double ctxDouble(const RobotTpStrategyPlanningContext& context, const QStringList& keys, double fallback)

{

    return paramDouble(context.nodeParams, keys, fallback);

}



int ctxInt(const RobotTpStrategyPlanningContext& context, const QStringList& keys, int fallback)

{

    return paramInt(context.nodeParams, keys, fallback);

}



bool ctxBool(const RobotTpStrategyPlanningContext& context, const QStringList& keys, bool fallback)

{

    return paramBool(context.nodeParams, keys, fallback);

}



QString ctxString(const RobotTpStrategyPlanningContext& context, const QStringList& keys, const QString& fallback)

{

    return paramString(context.nodeParams, keys, fallback);

}



Point3d normalizePoint3d(const Point3d& vector)

{

    const double length = std::sqrt(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);

    if (length <= 1.0e-9)

    {

        return {1.0, 0.0, 0.0};

    }

    return {vector.x / length, vector.y / length, vector.z / length};

}



Point3d crossPoint3d(const Point3d& a, const Point3d& b)

{

    return {

        a.y * b.z - a.z * b.y,

        a.z * b.x - a.x * b.z,

        a.x * b.y - a.y * b.x};

}



Pose6d poseFromWorldAxes(const Point3d& worldPoint, const Point3d& worldTangent, const Point3d& worldNormal)

{

    const Point3d xAxis = normalizePoint3d(worldTangent);

    Point3d zAxis = normalizePoint3d(worldNormal);

    Point3d yAxis = normalizePoint3d(crossPoint3d(zAxis, xAxis));

    zAxis = normalizePoint3d(crossPoint3d(xAxis, yAxis));

    return RobotTransform3d::fromRt(

               {

                   xAxis.x,

                   yAxis.x,

                   zAxis.x,

                   xAxis.y,

                   yAxis.y,

                   zAxis.y,

                   xAxis.z,

                   yAxis.z,

                   zAxis.z,

               },

               {worldPoint.x, worldPoint.y, worldPoint.z})

        .toPose();

}



void fillPathPointPose(RobotTpStrategyPlanningContext& context, RobotTpStrategyPathPoint& point)

{

    Pose6d modelPoseMm = context.modelPoseMm;

    RobotBoundingBox3d modelShapeBoundsMm = context.modelShapeBoundsMm;

    const RobotTransform3d* shapeToWorldSceneMm = nullptr;

    if (!point.sourceDataObjectId.isEmpty())

    {

        const auto resolved = context.resolvedModels.constFind(point.sourceDataObjectId);

        if (resolved != context.resolvedModels.constEnd())

        {

            modelPoseMm = resolved->modelPoseMm;

            modelShapeBoundsMm = resolved->modelShapeBoundsMm;

            if (resolved->hasShapeToWorldSceneMm)

            {

                shapeToWorldSceneMm = &resolved->shapeToWorldSceneMm;

            }

        }

    }

    else if (context.hasShapeToWorldSceneMm)

    {

        shapeToWorldSceneMm = &context.shapeToWorldSceneMm;

    }



    const Point3d worldPoint = shapeToWorldSceneMm

        ? RobotTpStrategyCoordinates::shapePointMmToWorldMm(point.shapePointMm, *shapeToWorldSceneMm)

        : RobotTpStrategyCoordinates::shapePointMmToWorldMm(

              point.shapePointMm, modelPoseMm, modelShapeBoundsMm);

    const Point3d worldTangent = shapeToWorldSceneMm

        ? RobotTpStrategyCoordinates::shapeDirectionToWorld(point.shapeTangent, *shapeToWorldSceneMm)

        : RobotTpStrategyCoordinates::shapeDirectionToWorld(

              point.shapeTangent, modelPoseMm, modelShapeBoundsMm);

    const Point3d worldNormal = shapeToWorldSceneMm

        ? RobotTpStrategyCoordinates::shapeDirectionToWorld(point.shapeNormal, *shapeToWorldSceneMm)

        : RobotTpStrategyCoordinates::shapeDirectionToWorld(

              point.shapeNormal, modelPoseMm, modelShapeBoundsMm);



    point.worldPoseMm = poseFromWorldAxes(worldPoint, worldTangent, worldNormal);

    point.robotPoseMm = context.environment.hasActiveArm

        ? RobotTpStrategyCoordinates::worldPoseToRobotBase(

              worldPoint, worldTangent, worldNormal, context.environment.worldToRobotBase)

        : point.worldPoseMm;

    point.hasPose = true;

}



void ensurePathPoses(RobotTpStrategyPlanningContext& context)

{

    for (RobotTpStrategyPathPoint& point : context.pathPoints)

    {

        fillPathPointPose(context, point);

    }

}



gp_Vec safeNormalize(const gp_Vec& vector, const gp_Vec& fallback)

{

    if (vector.Magnitude() <= Precision::Confusion())

    {

        return fallback;

    }

    return vector.Normalized();

}



gp_Vec toolAxisX(const gp_Dir& tangent)

{

    return safeNormalize(gp_Vec(tangent), gp_Vec(1.0, 0.0, 0.0));

}



gp_Vec toolAxisZ(const gp_Dir& normal)

{

    return safeNormalize(gp_Vec(normal), gp_Vec(0.0, 0.0, 1.0));

}



gp_Vec toolAxisY(const gp_Dir& tangent, const gp_Dir& normal)

{

    const gp_Vec y = toolAxisZ(normal).Crossed(toolAxisX(tangent));

    return safeNormalize(y, gp_Vec(0.0, 1.0, 0.0));

}



gp_Vec offsetAlongTool(const gp_Dir& tangent, const gp_Dir& normal, double dxMm, double dyMm, double dzMm)

{

    return toolAxisX(tangent) * dxMm + toolAxisY(tangent, normal) * dyMm + toolAxisZ(normal) * dzMm;

}



gp_Vec worldAxisOffset(const QString& direction, double distanceMm)

{

    if (direction == QStringLiteral("X"))

    {

        return gp_Vec(distanceMm, 0.0, 0.0);

    }

    if (direction == QStringLiteral("Y"))

    {

        return gp_Vec(0.0, distanceMm, 0.0);

    }

    if (direction == QStringLiteral("Z"))

    {

        return gp_Vec(0.0, 0.0, distanceMm);

    }

    return gp_Vec(0.0, 0.0, 0.0);

}



gp_Vec toolAxisOffset(const RobotTpStrategyPathPoint& point, const QString& direction, double distanceMm)

{

    if (direction == QStringLiteral("X"))

    {

        return toolAxisX(point.shapeTangent) * distanceMm;

    }

    if (direction == QStringLiteral("Y"))

    {

        return toolAxisY(point.shapeTangent, point.shapeNormal) * distanceMm;

    }

    if (direction == QStringLiteral("Z"))

    {

        return toolAxisZ(point.shapeNormal) * distanceMm;

    }

    return gp_Vec(0.0, 0.0, 0.0);

}



bool requirePath(const RobotTpStrategyPlanningContext& context, QString& errorMessage, const QString& action)

{

    if (context.pathPoints.empty())

    {

        errorMessage = QStringLiteral("路径点为空，无法%1").arg(action);

        return false;

    }

    return true;

}



void resolveIndexRange(int count, int startNumber, int endNumber, int& beginInclusive, int& endInclusive)

{

    if (count <= 0)

    {

        beginInclusive = 0;

        endInclusive = -1;

        return;

    }

    if (startNumber <= 0 || endNumber <= 0 || startNumber > count || endNumber > count)

    {

        beginInclusive = 0;

        endInclusive = count - 1;

        return;

    }

    beginInclusive = std::max(0, startNumber - 1);

    endInclusive = std::min(count - 1, endNumber - 1);

    if (beginInclusive > endInclusive)

    {

        std::swap(beginInclusive, endInclusive);

    }

}



gp_Dir rotateDir(const gp_Dir& direction, const gp_Ax1& axis, double angleRad)

{

    gp_Vec vector(direction);

    vector.Rotate(axis, angleRad);

    if (vector.Magnitude() <= Precision::Confusion())

    {

        return direction;

    }

    return gp_Dir(vector);

}



void reversePath(std::vector<RobotTpStrategyPathPoint>& points)

{

    std::reverse(points.begin(), points.end());

}



bool applyCopy(

    RobotTpStrategyPlanningContext& context,

    QString& errorMessage,

    const QString& refFrame,

    const QString& direction,

    int copyCount,

    double offsetDistanceMm,

    bool reverseOddCopies)

{

    if (direction == QStringLiteral("无"))

    {

        return true;

    }

    if (!requirePath(context, errorMessage, QStringLiteral("复制")))

    {

        return false;

    }

    if (copyCount <= 0 || std::abs(offsetDistanceMm) <= Precision::Confusion())

    {

        return true;

    }



    const std::vector<RobotTpStrategyPathPoint> original = context.pathPoints;

    const int originalSize = static_cast<int>(original.size());

    std::vector<RobotTpStrategyPathPoint> result = original;



    for (int copyIndex = 1; copyIndex <= copyCount; ++copyIndex)

    {

        const double currentDistance = offsetDistanceMm * static_cast<double>(copyIndex);

        std::vector<RobotTpStrategyPathPoint> layer;

        layer.reserve(static_cast<size_t>(originalSize));

        for (const RobotTpStrategyPathPoint& source : original)

        {

            gp_Vec offset;

            if (refFrame == QStringLiteral("世界系"))

            {

                offset = worldAxisOffset(direction, currentDistance);

            }

            else

            {

                offset = toolAxisOffset(source, direction, currentDistance);

            }



            RobotTpStrategyPathPoint copied = source;

            copied.shapePointMm.Translate(offset);

            copied.hasPose = false;

            layer.push_back(copied);

        }

        if (reverseOddCopies && (copyIndex % 2) != 0)

        {

            reversePath(layer);

        }

        result.insert(result.end(), layer.begin(), layer.end());

    }



    context.pathPoints = std::move(result);

    return true;

}



bool projectPathOntoEntityFace(RobotTpStrategyPlanningContext& context, bool preservePosture)

{

    if (!context.hasShape || context.pathPoints.empty())

    {

        return false;

    }



    const TopoDS_Face face = RobotOcctFacePicker::faceByIndex(context.shape, context.entity.primaryIndex);

    if (face.IsNull())

    {

        return false;

    }



    const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);

    if (surface.IsNull())

    {

        return false;

    }



    BRepAdaptor_Surface adaptor(face);

    bool any = false;

    for (RobotTpStrategyPathPoint& point : context.pathPoints)

    {

        GeomAPI_ProjectPointOnSurf projector(point.shapePointMm, surface);

        if (projector.NbPoints() <= 0)

        {

            continue;

        }



        Standard_Real u = 0.0;

        Standard_Real v = 0.0;

        projector.Parameters(1, u, v);

        gp_Vec du;

        gp_Vec dv;

        adaptor.D1(u, v, point.shapePointMm, du, dv);

        if (!preservePosture)

        {

            gp_Vec normal = du ^ dv;

            if (normal.Magnitude() > Precision::Confusion())

            {

                point.shapeNormal = gp_Dir(normal);

                gp_Vec tangent = toolAxisX(point.shapeTangent);

                tangent = tangent - gp_Vec(point.shapeNormal) * tangent.Dot(gp_Vec(point.shapeNormal));

                if (tangent.Magnitude() > Precision::Confusion())

                {

                    point.shapeTangent = gp_Dir(tangent);

                }

            }

        }

        point.hasPose = false;

        any = true;

    }

    return any;

}



Pose6d poseFromShape(

    RobotTpStrategyPlanningContext& context,

    const gp_Pnt& shapePointMm,

    const gp_Dir& tangent,

    const gp_Dir& normal)

{

    RobotTpStrategyPathPoint point;

    point.shapePointMm = shapePointMm;

    point.shapeTangent = tangent;

    point.shapeNormal = normal;

    fillPathPointPose(context, point);

    return point.worldPoseMm;

}



Pose6d offsetPoseAlongToolZ(const Pose6d& pose, double offsetMm)

{

    const RobotTransform3d transform = RobotTransform3d::fromPose(pose);

    const auto rotation = transform.rotation();

    const Point3d zAxis = {rotation[2], rotation[5], rotation[8]};

    Pose6d result = pose;

    result.x += zAxis.x * offsetMm;

    result.y += zAxis.y * offsetMm;

    result.z += zAxis.z * offsetMm;

    return result;

}



std::vector<gp_Pnt> sampleArcInToolZPlane(

    const gp_Pnt& from,

    const gp_Pnt& to,

    const gp_Dir& toolZ,

    int segmentCount)

{

    std::vector<gp_Pnt> samples;

    const int segments = std::max(2, segmentCount);

    gp_Vec chord(from, to);

    if (chord.Magnitude() <= Precision::Confusion())

    {

        return samples;

    }



    gp_Vec axis = toolAxisZ(toolZ);

    gp_Vec radial = axis.Crossed(chord);

    if (radial.Magnitude() <= Precision::Confusion())

    {

        for (int index = 1; index < segments; ++index)

        {

            const double t = static_cast<double>(index) / static_cast<double>(segments);

            samples.push_back(from.Translated(chord * t));

        }

        return samples;

    }



    radial.Normalize();

    const gp_Pnt mid = from.Translated(chord * 0.5);

    const gp_Pnt center = mid.Translated(radial * (chord.Magnitude() * 0.5));

    gp_Vec fromCenter(center, from);

    gp_Vec toCenter(center, to);

    double angle = 0.0;

    if (fromCenter.Magnitude() > Precision::Confusion() && toCenter.Magnitude() > Precision::Confusion())

    {

        angle = fromCenter.AngleWithRef(toCenter, axis);

    }

    if (std::abs(angle) <= 1.0e-9)

    {

        angle = M_PI * 0.5;

    }



    const gp_Ax1 rotationAxis(center, gp_Dir(axis));

    for (int index = 1; index < segments; ++index)

    {

        const double current = angle * static_cast<double>(index) / static_cast<double>(segments);

        gp_Trsf transform;

        transform.SetRotation(rotationAxis, current);

        gp_Pnt sample = from;

        sample.Transform(transform);

        samples.push_back(sample);

    }

    return samples;

}



void maybeReversePathSegment(

    RobotTpStrategyPlanningContext& context,

    std::vector<RobotTpStrategyPathPoint>& points)

{

    const QString feed = ctxString(context, {QStringLiteral("进给方向")}, QString());

    if (feed.contains(QStringLiteral("反")))

    {

        reversePath(points);

    }

}



void maybeReverseByFeed(RobotTpStrategyPlanningContext& context)

{

    maybeReversePathSegment(context, context.pathPoints);

}



bool resolvePlanningEntities(

    RobotTpStrategyPlanningContext& context,

    const std::vector<RobotTpStrategySelectedEntity>& entities,

    QString& errorMessage)

{

    context.entities = entities;

    context.resolvedModels.clear();

    context.hasShape = false;



    if (!context.environment.solidStore || !context.environment.dataManager)

    {

        errorMessage = QStringLiteral("规划环境未就绪");

        return false;

    }

    if (entities.empty())

    {

        errorMessage = QStringLiteral("请至少选择一个 CAD 特征");

        return false;

    }



    for (const RobotTpStrategySelectedEntity& entity : entities)

    {

        if (context.resolvedModels.contains(entity.dataObjectId))

        {

            continue;

        }



        const RobotOcctEditableSolid* solid =

            context.environment.solidStore->findSolid(entity.dataObjectId.toStdString());

        if (!solid || solid->shape().IsNull())

        {

            errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(entity.displayName);

            return false;

        }



        const std::shared_ptr<RobotSceneModel> model =

            context.environment.dataManager->sceneModel(entity.dataObjectId);

        if (!model)

        {

            errorMessage = QStringLiteral("场景模型不存在: %1").arg(entity.displayName);

            return false;

        }



        RobotTpStrategyResolvedModel resolved;

        resolved.shape = solid->shape();

        resolved.modelPoseMm = model->pose();

        resolved.modelShapeBoundsMm = model->bounds();

        const auto shapeToWorld = context.environment.shapeToWorldSceneMmByModelId.constFind(entity.dataObjectId);

        if (shapeToWorld != context.environment.shapeToWorldSceneMmByModelId.constEnd())

        {

            resolved.shapeToWorldSceneMm = shapeToWorld.value();

            resolved.hasShapeToWorldSceneMm = true;

        }

        context.resolvedModels.insert(entity.dataObjectId, resolved);

    }



    context.entity = entities.front();

    const RobotTpStrategyResolvedModel& primary = context.resolvedModels.value(entities.front().dataObjectId);

    context.shape = primary.shape;

    context.modelPoseMm = primary.modelPoseMm;

    context.modelShapeBoundsMm = primary.modelShapeBoundsMm;

    context.shapeToWorldSceneMm = primary.shapeToWorldSceneMm;

    context.hasShapeToWorldSceneMm = primary.hasShapeToWorldSceneMm;

    context.hasShape = true;

    return true;

}



const TopoDS_Shape* resolvedShapeForDataObject(

    const RobotTpStrategyPlanningContext& context,

    const QString& dataObjectId)

{

    const auto resolved = context.resolvedModels.constFind(dataObjectId);

    if (resolved == context.resolvedModels.constEnd())

    {

        return nullptr;

    }

    return &resolved->shape;

}



std::vector<std::vector<RobotTpStrategySelectedEntity>> groupEntitiesForPipelineExecution(

    const std::vector<RobotTpStrategySelectedEntity>& entities,

    const RobotTpStrategyEnvironment& environment,

    QString& errorMessage)

{

    errorMessage.clear();

    if (entities.empty())

    {

        return {};

    }



    const bool allEdges = std::all_of(

        entities.begin(),

        entities.end(),

        [](const RobotTpStrategySelectedEntity& entity) {

            return entity.featureKind == RobotTpFeatureKind::Edge;

        });

    const bool allFaces = std::all_of(

        entities.begin(),

        entities.end(),

        [](const RobotTpStrategySelectedEntity& entity) {

            return entity.featureKind == RobotTpFeatureKind::Face;

        });

    if (!allEdges && !allFaces)

    {

        return {entities};

    }



    if (!environment.solidStore)

    {

        errorMessage = QStringLiteral("规划环境未就绪");

        return {};

    }



    std::vector<std::vector<RobotTpStrategySelectedEntity>> groups;

    QString currentModelId;

    std::vector<RobotTpStrategySelectedEntity> currentModelFeatures;

    std::vector<int> currentFeatureIndices;



    auto findSourceEntity = [&](int featureIndex) -> RobotTpStrategySelectedEntity {

        for (const RobotTpStrategySelectedEntity& source : currentModelFeatures)

        {

            if (source.primaryIndex == featureIndex)

            {

                return source;

            }

        }

        return currentModelFeatures.empty() ? RobotTpStrategySelectedEntity{} : currentModelFeatures.front();

    };



    auto flushModelFeatures = [&]() {

        if (currentModelFeatures.empty())

        {

            return;

        }



        const RobotOcctEditableSolid* solid =

            environment.solidStore->findSolid(currentModelId.toStdString());

        if (!solid || solid->shape().IsNull())

        {

            errorMessage = QStringLiteral("未找到 CAD 实体: %1").arg(currentModelId);

            groups.clear();

            return;

        }



        std::string occError;

        const std::vector<std::vector<int>> partitions = allEdges

            ? RobotOcctEdgeChainBuilder::partitionIntoConnectedChains(

                  solid->shape(),

                  currentFeatureIndices,

                  1.0e-3,

                  occError)

            : RobotOcctFaceChainBuilder::partitionIntoConnectedGroups(

                  solid->shape(),

                  currentFeatureIndices,

                  occError);

        if (!occError.empty())

        {

            errorMessage = allEdges

                ? QStringLiteral("边线连通分析失败: %1").arg(QString::fromUtf8(occError.c_str()))

                : QStringLiteral("面连通分析失败: %1").arg(QString::fromUtf8(occError.c_str()));

            groups.clear();

            return;

        }



        for (const std::vector<int>& partition : partitions)

        {

            if (partition.empty())

            {

                continue;

            }



            if (allEdges)

            {

                RobotTpStrategySelectedEntity chainEntity;

                chainEntity.dataObjectId = currentModelId;

                chainEntity.featureKind = RobotTpFeatureKind::Edge;

                chainEntity.edgeChainIndices = partition;

                chainEntity.primaryIndex = partition.front();

                chainEntity.secondaryIndex = partition.front();

                chainEntity.displayName = findSourceEntity(partition.front()).displayName;

                groups.push_back({chainEntity});

                continue;

            }



            std::vector<RobotTpStrategySelectedEntity> faceGroup;

            faceGroup.reserve(partition.size());

            for (const int faceIndex : partition)

            {

                RobotTpStrategySelectedEntity faceEntity = findSourceEntity(faceIndex);

                faceEntity.dataObjectId = currentModelId;

                faceEntity.featureKind = RobotTpFeatureKind::Face;

                faceEntity.primaryIndex = faceIndex;

                faceEntity.secondaryIndex = faceIndex;

                faceGroup.push_back(faceEntity);

            }

            groups.push_back(faceGroup);

        }



        currentModelFeatures.clear();

        currentFeatureIndices.clear();

        currentModelId.clear();

    };



    for (const RobotTpStrategySelectedEntity& entity : entities)

    {

        if (!currentModelId.isEmpty() && entity.dataObjectId != currentModelId)

        {

            flushModelFeatures();

            if (!errorMessage.isEmpty())

            {

                return {};

            }

        }



        currentModelId = entity.dataObjectId;

        currentModelFeatures.push_back(entity);

        currentFeatureIndices.push_back(entity.primaryIndex);

    }



    flushModelFeatures();

    if (!errorMessage.isEmpty())

    {

        return {};

    }



    if (groups.empty())

    {

        errorMessage = allEdges ? QStringLiteral("请至少选择一条边线") : QStringLiteral("请至少选择一个面");

    }

    return groups;

}



}

