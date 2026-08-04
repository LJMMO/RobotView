#include "ui/osg/RobotOsgModelSurfacePicker.h"

#include "ui/osg/RobotOsgSceneModelData.h"

#include <cmath>

#include <osg/Camera>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osgUtil/LineSegmentIntersector>
#include <osgViewer/Viewer>

namespace
{
    constexpr const char* kPickProxyGeodeName = "RobotSceneModelPickProxy";

    float windowYFromQt(int widgetHeight, int qtY)
    {
        return static_cast<float>(std::max(widgetHeight - qtY - 1, 0));
    }

    bool isPickProxyIntersection(const osgUtil::LineSegmentIntersector::Intersection& intersection)
    {
        for (osg::Node* node : intersection.nodePath)
        {
            if (node && node->getName() == kPickProxyGeodeName)
            {
                return true;
            }
        }
        return false;
    }

    osg::Vec3d computeTriangleNormalWorld(
        const osg::Vec3d& p0,
        const osg::Vec3d& p1,
        const osg::Vec3d& p2)
    {
        const osg::Vec3d edge0 = p1 - p0;
        const osg::Vec3d edge1 = p2 - p0;
        osg::Vec3d normal = edge0 ^ edge1;
        const double length = normal.length();
        if (length > 1.0e-12)
        {
            normal /= length;
        }
        return normal;
    }

    osg::Vec3d transformPoint(const osg::Matrixd& matrix, const osg::Vec3d& point)
    {
        return point * matrix;
    }

    osg::Vec3d transformDirection(const osg::Matrixd& matrix, const osg::Vec3d& direction)
    {
        osg::Matrixd rotationMatrix = matrix;
        rotationMatrix.setTrans(0.0, 0.0, 0.0);
        return osg::Matrixd::transform3x3(rotationMatrix, direction);
    }

    bool computeTriangleNormalFromIntersection(
        const osgUtil::LineSegmentIntersector::Intersection& intersection,
        osg::Vec3d& outWorldNormal)
    {
        const osg::Geometry* geometry = intersection.drawable ? intersection.drawable->asGeometry() : nullptr;
        const osg::Vec3Array* vertices = geometry
            ? dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray())
            : nullptr;
        if (!vertices || vertices->empty() || intersection.indexList.size() < 3)
        {
            return false;
        }

        osg::Matrixd localToWorld = osg::computeLocalToWorld(intersection.nodePath);
        const unsigned int i0 = intersection.indexList[0];
        const unsigned int i1 = intersection.indexList[1];
        const unsigned int i2 = intersection.indexList[2];
        const osg::Vec3d p0 = transformPoint(localToWorld, (*vertices)[i0]);
        const osg::Vec3d p1 = transformPoint(localToWorld, (*vertices)[i1]);
        const osg::Vec3d p2 = transformPoint(localToWorld, (*vertices)[i2]);
        outWorldNormal = computeTriangleNormalWorld(p0, p1, p2);
        return true;
    }
}

void RobotOsgModelSurfacePicker::setViewer(osgViewer::Viewer* viewer)
{
    viewer_ = viewer;
}

void RobotOsgModelSurfacePicker::setContentRoot(osg::Group* contentRoot)
{
    contentRoot_ = contentRoot;
}

osg::MatrixTransform* RobotOsgModelSurfacePicker::findModelWrapper(
    osg::Group* contentRoot,
    const QString& modelId)
{
    if (!contentRoot || modelId.isEmpty())
    {
        return nullptr;
    }

    for (unsigned int index = 0; index < contentRoot->getNumChildren(); ++index)
    {
        auto* wrapper = dynamic_cast<osg::MatrixTransform*>(contentRoot->getChild(index));
        if (!wrapper)
        {
            continue;
        }

        if (RobotOsgSceneModelData* modelData = RobotOsgSceneModelData::fromNode(wrapper))
        {
            if (QString::fromUtf8(modelData->id().c_str()) == modelId)
            {
                return wrapper;
            }
        }
    }

    return nullptr;
}

RobotOsgModelSurfaceHit RobotOsgModelSurfacePicker::pickModelSurface(
    const QString& modelId,
    int x,
    int y,
    int widgetHeight) const
{
    RobotOsgModelSurfaceHit hit;
    if (!viewer_ || !contentRoot_ || modelId.isEmpty())
    {
        return hit;
    }

    osg::MatrixTransform* wrapper = findModelWrapper(contentRoot_, modelId);
    if (!wrapper || wrapper->getNumChildren() == 0)
    {
        return hit;
    }

    osg::Node* meshRoot = wrapper->getChild(0);
    if (!meshRoot)
    {
        return hit;
    }

    osg::Camera* camera = viewer_->getCamera();
    if (!camera)
    {
        return hit;
    }

    osg::NodePath pickPath;
    if (osg::Group* sceneRoot = dynamic_cast<osg::Group*>(viewer_->getSceneData()))
    {
        pickPath.push_back(sceneRoot);
    }
    pickPath.push_back(contentRoot_);
    pickPath.push_back(wrapper);
    pickPath.push_back(meshRoot);

    osgUtil::LineSegmentIntersector::Intersections intersections;
    if (!viewer_->computeIntersections(
            camera,
            osgUtil::Intersector::WINDOW,
            static_cast<float>(x),
            windowYFromQt(widgetHeight, y),
            pickPath,
            intersections))
    {
        return hit;
    }

    const osgUtil::LineSegmentIntersector::Intersection* closest = nullptr;
    for (const auto& intersection : intersections)
    {
        if (isPickProxyIntersection(intersection))
        {
            continue;
        }

        closest = &intersection;
        break;
    }

    if (!closest)
    {
        return hit;
    }

    hit.worldPoint = closest->getWorldIntersectPoint();

    osg::Vec3d worldNormal;
    if (!computeTriangleNormalFromIntersection(*closest, worldNormal))
    {
        return hit;
    }

    osg::Matrixd wrapperWorld;
    osg::NodePath wrapperPath;
    for (osg::Node* node : closest->nodePath)
    {
        wrapperPath.push_back(node);
        if (node == wrapper)
        {
            break;
        }
    }
    if (!wrapperPath.empty())
    {
        wrapperWorld = osg::computeLocalToWorld(wrapperPath);
    }

    const osg::Vec3d worldCenter = wrapperWorld.getTrans();
    const osg::Vec3d toHit = hit.worldPoint - worldCenter;
    if ((worldNormal * toHit) > 0.0)
    {
        worldNormal = -worldNormal;
    }

    hit.worldNormal = worldNormal;
    hit.wrapper = wrapper;
    hit.wrapperWorldMatrix = wrapperWorld;

    const osg::Matrixd shapeFromWorld = osg::Matrixd::inverse(wrapperWorld);
    hit.shapePoint = transformPoint(shapeFromWorld, hit.worldPoint);
    hit.shapeNormal = transformDirection(shapeFromWorld, hit.worldNormal);
    const double normalLength = hit.shapeNormal.length();
    if (normalLength > 1.0e-12)
    {
        hit.shapeNormal /= normalLength;
    }

    hit.valid = true;
    return hit;
}
