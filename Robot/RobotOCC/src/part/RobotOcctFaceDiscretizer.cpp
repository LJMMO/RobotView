#include "part/RobotOcctFaceDiscretizer.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Surface.hxx>
#include <TopAbs.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

bool RobotOcctFaceDiscretizer::discretize(
    const TopoDS_Face& face,
    double stepLengthMm,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (face.IsNull())
    {
        errorMessage = "Face is null";
        return false;
    }

    const double step = stepLengthMm > 1.0e-6 ? stepLengthMm : 10.0;
    BRepAdaptor_Surface surface(face);
    const double uMin = surface.FirstUParameter();
    const double uMax = surface.LastUParameter();
    const double vMin = surface.FirstVParameter();
    const double vMax = surface.LastVParameter();

    const int uCount = std::max(2, static_cast<int>(std::ceil((uMax - uMin) / step)) + 1);
    const int vCount = std::max(2, static_cast<int>(std::ceil((vMax - vMin) / step)) + 1);

    auto appendSample = [&](double u, double v) {
        RobotOcctEdgeSample sample;
        gp_Pnt point;
        gp_Vec du;
        gp_Vec dv;
        surface.D1(u, v, point, du, dv);
        sample.point = point;
        gp_Vec normal = du ^ dv;
        if (normal.Magnitude() <= 1.0e-9)
        {
            sample.tangent = gp_Dir(1.0, 0.0, 0.0);
        }
        else
        {
            normal.Normalize();
            sample.tangent = gp_Dir(normal);
        }
        outSamples.push_back(sample);
    };

    for (int vIndex = 0; vIndex < vCount; ++vIndex)
    {
        const double v = vMin + (vMax - vMin) * static_cast<double>(vIndex) / static_cast<double>(vCount - 1);
        if (vIndex % 2 == 0)
        {
            for (int uIndex = 0; uIndex < uCount; ++uIndex)
            {
                const double u = uMin + (uMax - uMin) * static_cast<double>(uIndex) / static_cast<double>(uCount - 1);
                appendSample(u, v);
            }
        }
        else
        {
            for (int uIndex = uCount - 1; uIndex >= 0; --uIndex)
            {
                const double u = uMin + (uMax - uMin) * static_cast<double>(uIndex) / static_cast<double>(uCount - 1);
                appendSample(u, v);
            }
        }
    }

    if (outSamples.empty())
    {
        errorMessage = "Face discretization produced no samples";
        return false;
    }
    return true;
}

namespace
{
struct SurfaceFrame
{
    gp_Pnt origin;
    gp_Dir axisU;
    gp_Dir axisV;
    gp_Dir axisN;
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;
};

void jacobiEigen(double matrix[3][3], double vectors[3][3], double values[3])
{
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            vectors[row][column] = row == column ? 1.0 : 0.0;
        }
    }

    for (int iteration = 0; iteration < 16; ++iteration)
    {
        int first = 0;
        int second = 1;
        double largest = std::abs(matrix[0][1]);
        if (std::abs(matrix[0][2]) > largest)
        {
            largest = std::abs(matrix[0][2]);
            first = 0;
            second = 2;
        }
        if (std::abs(matrix[1][2]) > largest)
        {
            largest = std::abs(matrix[1][2]);
            first = 1;
            second = 2;
        }
        if (largest < 1.0e-12)
        {
            break;
        }

        const double diagonalFirst = matrix[first][first];
        const double diagonalSecond = matrix[second][second];
        const double offDiagonal = matrix[first][second];
        const double tau = (diagonalSecond - diagonalFirst) / (2.0 * offDiagonal);
        const double tangent = (tau >= 0.0 ? 1.0 : -1.0) / (std::abs(tau) + std::sqrt(1.0 + tau * tau));
        const double cosine = 1.0 / std::sqrt(1.0 + tangent * tangent);
        const double sine = tangent * cosine;
        matrix[first][first] = diagonalFirst - tangent * offDiagonal;
        matrix[second][second] = diagonalSecond + tangent * offDiagonal;
        matrix[first][second] = 0.0;
        matrix[second][first] = 0.0;
        for (int row = 0; row < 3; ++row)
        {
            if (row == first || row == second)
            {
                continue;
            }
            const double valueFirst = matrix[row][first];
            const double valueSecond = matrix[row][second];
            matrix[row][first] = matrix[first][row] = cosine * valueFirst - sine * valueSecond;
            matrix[row][second] = matrix[second][row] = sine * valueFirst + cosine * valueSecond;
        }
        for (int row = 0; row < 3; ++row)
        {
            const double valueFirst = vectors[row][first];
            const double valueSecond = vectors[row][second];
            vectors[row][first] = cosine * valueFirst - sine * valueSecond;
            vectors[row][second] = sine * valueFirst + cosine * valueSecond;
        }
    }

    values[0] = matrix[0][0];
    values[1] = matrix[1][1];
    values[2] = matrix[2][2];
}

bool buildSurfaceFrame(const std::vector<TopoDS_Face>& faces, SurfaceFrame& frame, std::string& errorMessage)
{
    std::vector<gp_Pnt> points;
    for (const TopoDS_Face& face : faces)
    {
        if (face.IsNull())
        {
            continue;
        }
        BRepAdaptor_Surface surface(face);
        const double uMin = surface.FirstUParameter();
        const double uMax = surface.LastUParameter();
        const double vMin = surface.FirstVParameter();
        const double vMax = surface.LastVParameter();
        BRepClass_FaceClassifier classifier;
        constexpr int sampleCount = 12;
        for (int vIndex = 0; vIndex < sampleCount; ++vIndex)
        {
            const double v = vMin + (vMax - vMin) * static_cast<double>(vIndex) / static_cast<double>(sampleCount - 1);
            for (int uIndex = 0; uIndex < sampleCount; ++uIndex)
            {
                const double u = uMin + (uMax - uMin) * static_cast<double>(uIndex) / static_cast<double>(sampleCount - 1);
                classifier.Perform(face, gp_Pnt2d(u, v), 1.0e-6);
                const TopAbs_State state = classifier.State();
                if (state != TopAbs_IN && state != TopAbs_ON)
                {
                    continue;
                }
                points.push_back(surface.Value(u, v));
            }
        }
    }
    if (points.size() < 3)
    {
        errorMessage = "连续曲面没有足够的采样点";
        return false;
    }

    gp_XYZ centroid(0.0, 0.0, 0.0);
    for (const gp_Pnt& point : points)
    {
        centroid += point.XYZ();
    }
    centroid /= static_cast<double>(points.size());

    double covariance[3][3] = {};
    for (const gp_Pnt& point : points)
    {
        const gp_XYZ delta = point.XYZ() - centroid;
        const double coordinates[3] = {delta.X(), delta.Y(), delta.Z()};
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
            {
                covariance[row][column] += coordinates[row] * coordinates[column];
            }
        }
    }

    double eigenvectors[3][3] = {};
    double eigenvalues[3] = {};
    jacobiEigen(covariance, eigenvectors, eigenvalues);
    int order[3] = {0, 1, 2};
    std::sort(std::begin(order), std::end(order), [&](int left, int right) {
        return eigenvalues[left] > eigenvalues[right];
    });
    auto axisFromColumn = [&](int column) {
        return gp_Vec(
            eigenvectors[0][column],
            eigenvectors[1][column],
            eigenvectors[2][column]);
    };
    gp_Vec axisU = axisFromColumn(order[0]);
    gp_Vec axisV = axisFromColumn(order[1]);
    gp_Vec axisN = axisFromColumn(order[2]);
    if (axisU.Magnitude() < 1.0e-12 || axisV.Magnitude() < 1.0e-12 || axisN.Magnitude() < 1.0e-12)
    {
        errorMessage = "无法建立连续曲面的离散坐标系";
        return false;
    }
    axisU.Normalize();
    axisV.Normalize();
    axisN.Normalize();
    if (axisU.Crossed(axisV).Dot(axisN) < 0.0)
    {
        axisV.Reverse();
    }

    frame.origin = gp_Pnt(centroid);
    frame.axisU = gp_Dir(axisU);
    frame.axisV = gp_Dir(axisV);
    frame.axisN = gp_Dir(axisN);
    frame.uMin = 0.0;
    frame.uMax = 0.0;
    frame.vMin = 0.0;
    frame.vMax = 0.0;
    bool first = true;
    for (const gp_Pnt& point : points)
    {
        const gp_Vec delta(frame.origin, point);
        const double u = delta.Dot(gp_Vec(frame.axisU));
        const double v = delta.Dot(gp_Vec(frame.axisV));
        if (first)
        {
            frame.uMin = frame.uMax = u;
            frame.vMin = frame.vMax = v;
            first = false;
        }
        else
        {
            frame.uMin = std::min(frame.uMin, u);
            frame.uMax = std::max(frame.uMax, u);
            frame.vMin = std::min(frame.vMin, v);
            frame.vMax = std::max(frame.vMax, v);
        }
    }
    return true;
}

bool projectOntoFaces(
    const gp_Pnt& seed,
    const std::vector<TopoDS_Face>& faces,
    gp_Pnt& point,
    gp_Dir& normal)
{
    double bestDistance = 1.0e100;
    bool found = false;
    for (const TopoDS_Face& face : faces)
    {
        if (face.IsNull())
        {
            continue;
        }
        TopLoc_Location location;
        const Handle(Geom_Surface) surface = BRep_Tool::Surface(face, location);
        if (surface.IsNull())
        {
            continue;
        }
        const gp_Trsf inverse = location.Transformation().Inverted();
        GeomAPI_ProjectPointOnSurf projector(seed.Transformed(inverse), surface);
        if (projector.NbPoints() < 1)
        {
            continue;
        }
        double u = 0.0;
        double v = 0.0;
        projector.LowerDistanceParameters(u, v);
        BRepClass_FaceClassifier classifier;
        classifier.Perform(face, gp_Pnt2d(u, v), 1.0e-5);
        const TopAbs_State state = classifier.State();
        if (state != TopAbs_IN && state != TopAbs_ON)
        {
            continue;
        }
        gp_Pnt onSurface;
        gp_Vec du;
        gp_Vec dv;
        surface->D1(u, v, onSurface, du, dv);
        onSurface.Transform(location.Transformation());
        const double distance = seed.Distance(onSurface);
        if (distance >= bestDistance)
        {
            continue;
        }
        gp_Vec normalVector = du ^ dv;
        if (normalVector.Magnitude() <= 1.0e-9)
        {
            continue;
        }
        normalVector.Normalize();
        if (face.Orientation() == TopAbs_REVERSED)
        {
            normalVector.Reverse();
        }
        point = onSurface;
        normal = gp_Dir(normalVector).Transformed(location.Transformation());
        bestDistance = distance;
        found = true;
    }
    return found;
}
} // namespace

bool RobotOcctFaceDiscretizer::discretizeConnected(
    const std::vector<TopoDS_Face>& faces,
    double stepLengthMm,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    SurfaceFrame frame;
    if (!buildSurfaceFrame(faces, frame, errorMessage))
    {
        return false;
    }
    const double step = stepLengthMm > 1.0e-6 ? stepLengthMm : 10.0;
    const int uCount = std::max(2, static_cast<int>(std::ceil((frame.uMax - frame.uMin) / step)) + 1);
    const int vCount = std::max(2, static_cast<int>(std::ceil((frame.vMax - frame.vMin) / step)) + 1);
    return discretizeConnected(faces, uCount, vCount, true, outSamples, errorMessage);
}

bool RobotOcctFaceDiscretizer::discretizeConnected(
    const std::vector<TopoDS_Face>& faces,
    int uCount,
    int vCount,
    bool zigzag,
    std::vector<RobotOcctEdgeSample>& outSamples,
    std::string& errorMessage)
{
    outSamples.clear();
    if (faces.size() < 2)
    {
        errorMessage = "合并离散至少需要两个曲面";
        return false;
    }
    SurfaceFrame frame;
    if (!buildSurfaceFrame(faces, frame, errorMessage))
    {
        return false;
    }

    const int uSamples = std::max(2, uCount);
    const int vSamples = std::max(2, vCount);
    for (int vIndex = 0; vIndex < vSamples; ++vIndex)
    {
        const double v = frame.vMin + (frame.vMax - frame.vMin) * static_cast<double>(vIndex) /
            static_cast<double>(vSamples - 1);
        const bool reverse = zigzag && (vIndex % 2) == 1;
        for (int stepIndex = 0; stepIndex < uSamples; ++stepIndex)
        {
            const int uIndex = reverse ? (uSamples - 1 - stepIndex) : stepIndex;
            const double u = frame.uMin + (frame.uMax - frame.uMin) * static_cast<double>(uIndex) /
                static_cast<double>(uSamples - 1);
            const gp_Pnt seed = frame.origin.Translated(
                gp_Vec(frame.axisU) * u + gp_Vec(frame.axisV) * v);
            gp_Pnt point;
            gp_Dir normal(frame.axisN);
            if (!projectOntoFaces(seed, faces, point, normal))
            {
                continue;
            }
            RobotOcctEdgeSample sample;
            sample.point = point;
            sample.tangent = normal;
            outSamples.push_back(sample);
        }
    }

    if (outSamples.size() < 2)
    {
        errorMessage = "连续曲面离散未生成有效点";
        return false;
    }
    return true;
}
