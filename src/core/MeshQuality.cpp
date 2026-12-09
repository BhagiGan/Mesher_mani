#include "MeshQuality.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace {

constexpr double kSqrt2 = 1.4142135623730950488;
constexpr double kSqrt3 = 1.7320508075688772935;
constexpr double kSqrt6 = 2.4494897427831780982;
constexpr double kEps = 1e-15;

double triangleArea(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c)
{
    return 0.5 * (b - a).cross(c - a).norm();
}

} // namespace

TetElementMetrics MeshQualityAnalyzer::evaluateTet(
    const Eigen::Vector3d& p0,
    const Eigen::Vector3d& p1,
    const Eigen::Vector3d& p2,
    const Eigen::Vector3d& p3)
{
    TetElementMetrics m;

    const Eigen::Vector3d e01 = p1 - p0;
    const Eigen::Vector3d e02 = p2 - p0;
    const Eigen::Vector3d e03 = p3 - p0;
    const Eigen::Vector3d e12 = p2 - p1;
    const Eigen::Vector3d e13 = p3 - p1;
    const Eigen::Vector3d e23 = p3 - p2;

    const double detJ = e01.dot(e02.cross(e03));
    m.signedVolume = detJ / 6.0;

    // 1. Scaled Jacobian: min across all 4 vertices of sqrt(2) * det(J) / (|u| |v| |w|)
    const std::array<std::array<double, 3>, 4> vertexEdgeLens = {{
        {e01.norm(), e02.norm(), e03.norm()},
        {e01.norm(), e12.norm(), e13.norm()},
        {e02.norm(), e12.norm(), e23.norm()},
        {e03.norm(), e13.norm(), e23.norm()}
    }};

    double minJs = std::numeric_limits<double>::max();
    for (const auto& lens : vertexEdgeLens) {
        const double denom = lens[0] * lens[1] * lens[2];
        const double js = (denom > kEps) ? (kSqrt2 * detJ / denom) : 0.0;
        minJs = std::min(minJs, js);
    }
    m.scaledJacobian = std::clamp(minJs, -1.0, 1.0);

    // 2. Aspect Ratio: L_max / (2 * sqrt(6) * r_in), where r_in = 3V / A_total
    const double lMax = std::max({
        e01.norm(), e02.norm(), e03.norm(),
        e12.norm(), e13.norm(), e23.norm()
    });
    const double areaSum =
        triangleArea(p0, p1, p2) +
        triangleArea(p0, p1, p3) +
        triangleArea(p0, p2, p3) +
        triangleArea(p1, p2, p3);
    const double absVol = std::abs(m.signedVolume);
    if (absVol > kEps && areaSum > kEps) {
        const double rIn = (3.0 * absVol) / areaSum;
        m.aspectRatio = lMax / (2.0 * kSqrt6 * rIn);
    } else {
        m.aspectRatio = 1e9;
    }

    // 3. Equivolume Skewness: 1 - |V| / V_equilateral(R_circ)
    if (std::abs(detJ) > kEps) {
        const Eigen::Vector3d rc =
            (e01.squaredNorm() * e02.cross(e03) +
             e02.squaredNorm() * e03.cross(e01) +
             e03.squaredNorm() * e01.cross(e02)) / (2.0 * detJ);
        const double R = rc.norm();
        const double vIdeal = (8.0 * R * R * R) / (9.0 * kSqrt3);
        m.skewness = (vIdeal > kEps) ? std::clamp(1.0 - (absVol / vIdeal), 0.0, 1.0) : 1.0;
    } else {
        m.skewness = 1.0;
    }

    return m;
}

TetQualityReport MeshQualityAnalyzer::evaluateMesh(
    const std::vector<Eigen::Vector3d>& points,
    const std::vector<std::array<int, 4>>& tets)
{
    TetQualityReport report;
    report.tetCount = static_cast<int>(tets.size());
    if (tets.empty())
        return report;

    double sumJs = 0.0;
    double sumAr = 0.0;
    double sumSkew = 0.0;

    std::vector<Eigen::Vector3d> centroids(tets.size());
    using FaceKey = std::array<int, 3>;
    std::map<FaceKey, std::vector<int>> faceToTets;

    for (size_t i = 0; i < tets.size(); ++i) {
        const auto& t = tets[i];
        const Eigen::Vector3d& p0 = points[t[0]];
        const Eigen::Vector3d& p1 = points[t[1]];
        const Eigen::Vector3d& p2 = points[t[2]];
        const Eigen::Vector3d& p3 = points[t[3]];

        const TetElementMetrics em = evaluateTet(p0, p1, p2, p3);
        if (em.signedVolume <= 0.0)
            ++report.invertedCount;

        report.minScaledJacobian = std::min(report.minScaledJacobian, em.scaledJacobian);
        report.maxAspectRatio = std::max(report.maxAspectRatio, em.aspectRatio);
        report.maxSkewness = std::max(report.maxSkewness, em.skewness);

        sumJs += em.scaledJacobian;
        sumAr += em.aspectRatio;
        sumSkew += em.skewness;

        centroids[i] = 0.25 * (p0 + p1 + p2 + p3);

        const int localFaces[4][3] = {
            {t[0], t[1], t[2]},
            {t[0], t[1], t[3]},
            {t[0], t[2], t[3]},
            {t[1], t[2], t[3]}
        };
        for (const auto& f : localFaces) {
            FaceKey key{f[0], f[1], f[2]};
            std::sort(key.begin(), key.end());
            faceToTets[key].push_back(static_cast<int>(i));
        }
    }

    report.avgScaledJacobian = sumJs / report.tetCount;
    report.avgAspectRatio = sumAr / report.tetCount;
    report.avgSkewness = sumSkew / report.tetCount;

    // 4. Orthogonality across every shared interior face
    double sumOrtho = 0.0;
    for (const auto& [key, adj] : faceToTets) {
        if (adj.size() != 2)
            continue;
        const Eigen::Vector3d d = centroids[adj[1]] - centroids[adj[0]];
        const Eigen::Vector3d n = (points[key[1]] - points[key[0]]).cross(points[key[2]] - points[key[0]]);
        const double denom = d.norm() * n.norm();
        const double ortho = (denom > kEps) ? std::clamp(std::abs(d.dot(n)) / denom, 0.0, 1.0) : 0.0;

        report.minOrthogonality = std::min(report.minOrthogonality, ortho);
        sumOrtho += ortho;
        ++report.interiorFaceCount;
    }

    if (report.interiorFaceCount > 0)
        report.avgOrthogonality = sumOrtho / report.interiorFaceCount;
    else
        report.avgOrthogonality = 1.0;

    return report;
}
