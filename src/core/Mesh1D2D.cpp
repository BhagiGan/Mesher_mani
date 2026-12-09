#include "Mesh1D2D.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-15;

double angleDegBetween(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
    const double denom = a.norm() * b.norm();
    if (denom <= kEps)
        return 0.0;
    const double c = std::clamp(a.dot(b) / denom, -1.0, 1.0);
    return std::acos(c) * (180.0 / kPi);
}

} // namespace

Mesh1DQualityReport Mesh1D2DQuality::evaluate1D(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 2>>& bars)
{
    Mesh1DQualityReport report;
    report.barCount = static_cast<int>(bars.size());
    if (bars.empty())
        return report;

    report.minLength = std::numeric_limits<double>::max();
    double sumLen = 0.0;
    for (const auto& bar : bars) {
        const double len = (points[bar[1]] - points[bar[0]]).norm();
        if (len <= kEps)
            ++report.zeroLengthCount;
        report.minLength = std::min(report.minLength, len);
        report.maxLength = std::max(report.maxLength, len);
        sumLen += len;
    }

    report.avgLength = sumLen / report.barCount;
    report.lengthRatio = (report.minLength > kEps) ? (report.maxLength / report.minLength) : 1e9;
    return report;
}

Mesh2DQualityReport Mesh1D2DQuality::evaluate2D(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 3>>& tris,
    const std::vector<std::array<int, 4>>& quads)
{
    Mesh2DQualityReport report;
    report.triCount = static_cast<int>(tris.size());
    report.quadCount = static_cast<int>(quads.size());
    const int total = report.triCount + report.quadCount;
    if (total == 0)
        return report;

    report.minArea = std::numeric_limits<double>::max();
    double sumAr = 0.0;
    double sumSkew = 0.0;

    for (const auto& tri : tris) {
        const Eigen::Vector3d& p0 = points[tri[0]];
        const Eigen::Vector3d& p1 = points[tri[1]];
        const Eigen::Vector3d& p2 = points[tri[2]];

        const Eigen::Vector3d e01 = p1 - p0;
        const Eigen::Vector3d e12 = p2 - p1;
        const Eigen::Vector3d e20 = p0 - p2;

        const double area = 0.5 * e01.cross(p2 - p0).norm();
        if (area <= kEps)
            ++report.degenerateCount;
        report.minArea = std::min(report.minArea, area);

        const double l0 = e01.norm(), l1 = e12.norm(), l2 = e20.norm();
        const double lMax = std::max({l0, l1, l2});
        const double s = 0.5 * (l0 + l1 + l2);
        // Normalized triangle aspect ratio: 1.0 for equilateral triangle
        const double rIn = (s > kEps) ? (area / s) : 0.0;
        const double ar = (rIn > kEps) ? (lMax / (2.0 * std::sqrt(3.0) * rIn)) : 1e9;

        const double a0 = angleDegBetween(p1 - p0, p2 - p0);
        const double a1 = angleDegBetween(p2 - p1, p0 - p1);
        const double a2 = angleDegBetween(p0 - p2, p1 - p2);
        const double maxA = std::max({a0, a1, a2});
        const double minA = std::min({a0, a1, a2});
        const double skew = std::clamp(std::max((maxA - 60.0) / 120.0, (60.0 - minA) / 60.0), 0.0, 1.0);

        report.maxAspectRatio = std::max(report.maxAspectRatio, ar);
        report.maxSkewness = std::max(report.maxSkewness, skew);
        sumAr += ar;
        sumSkew += skew;
    }

    for (const auto& q : quads) {
        const Eigen::Vector3d& p0 = points[q[0]];
        const Eigen::Vector3d& p1 = points[q[1]];
        const Eigen::Vector3d& p2 = points[q[2]];
        const Eigen::Vector3d& p3 = points[q[3]];

        const Eigen::Vector3d n1 = (p1 - p0).cross(p2 - p0);
        const Eigen::Vector3d n2 = (p2 - p0).cross(p3 - p0);
        const double area = 0.5 * (n1.norm() + n2.norm());
        if (area <= kEps)
            ++report.degenerateCount;
        report.minArea = std::min(report.minArea, area);

        const double l0 = (p1 - p0).norm();
        const double l1 = (p2 - p1).norm();
        const double l2 = (p3 - p2).norm();
        const double l3 = (p0 - p3).norm();
        const double lMin = std::min({l0, l1, l2, l3});
        const double lMax = std::max({l0, l1, l2, l3});
        const double ar = (lMin > kEps) ? (lMax / lMin) : 1e9;

        const double a0 = angleDegBetween(p1 - p0, p3 - p0);
        const double a1 = angleDegBetween(p2 - p1, p0 - p1);
        const double a2 = angleDegBetween(p3 - p2, p1 - p2);
        const double a3 = angleDegBetween(p0 - p3, p2 - p3);
        const double maxDev = std::max({
            std::abs(a0 - 90.0), std::abs(a1 - 90.0),
            std::abs(a2 - 90.0), std::abs(a3 - 90.0)
        });
        const double skew = std::clamp(maxDev / 90.0, 0.0, 1.0);

        // Warpage: angle between triangle planes across both diagonals
        const double warpA = angleDegBetween(n1, n2);
        const Eigen::Vector3d m1 = (p2 - p1).cross(p3 - p1);
        const Eigen::Vector3d m2 = (p3 - p1).cross(p0 - p1);
        const double warpB = angleDegBetween(m1, m2);
        const double warp = std::max(warpA, warpB);

        report.maxAspectRatio = std::max(report.maxAspectRatio, ar);
        report.maxSkewness = std::max(report.maxSkewness, skew);
        report.maxWarpageDeg = std::max(report.maxWarpageDeg, warp);
        sumAr += ar;
        sumSkew += skew;
    }

    report.avgAspectRatio = sumAr / total;
    report.avgSkewness = sumSkew / total;
    return report;
}
