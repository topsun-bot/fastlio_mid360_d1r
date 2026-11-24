#pragma once
// Directional translation covariance for loop-closure factors (weak100).
#include "commons.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <pcl/kdtree/kdtree_flann.h>
#include <cmath>
#include <vector>

namespace directional_covariance
{
using Matrix6 = Eigen::Matrix<double, 6, 6>;

inline bool fromHtt(const M3D &h, double score, const M3D &raw_r, Matrix6 &out_cov)
{
    if (!h.allFinite() || !raw_r.allFinite() || !std::isfinite(score) || score <= 0.0)
        return false;

    Eigen::SelfAdjointEigenSolver<M3D> eig(h);
    if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() ||
        eig.eigenvalues()(0) < -1e-10 || eig.eigenvalues()(2) <= 1e-12)
        return false;

    V3D weights = V3D::Ones();
    for (int i = 0; i < 3; ++i)
        weights(i) = eig.eigenvalues()(i) < 0.1 * eig.eigenvalues()(2) ? 0.01 : 1.0;

    const M3D world = score * eig.eigenvectors() * weights.cwiseInverse().asDiagonal() * eig.eigenvectors().transpose();

    Eigen::JacobiSVD<M3D> svd(raw_r, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.info() != Eigen::Success || !svd.singularValues().allFinite() || svd.singularValues().minCoeff() < 0.5)
        return false;

    M3D sign = M3D::Identity();
    sign(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    const M3D r = svd.matrixU() * sign * svd.matrixV().transpose();

    Matrix6 cov = Matrix6::Identity() * score;
    const M3D body = r.transpose() * world * r;
    cov.bottomRightCorner<3, 3>() = (body + body.transpose()) * 0.5;

    if (!cov.allFinite() || (cov - cov.transpose()).norm() > 1e-10 ||
        Eigen::LLT<Matrix6>(cov).info() != Eigen::Success)
        return false;

    out_cov = cov;
    return true;
}

inline bool compute(double score, const CloudType::ConstPtr &aligned, const CloudType::ConstPtr &target,
                    const M3D &raw_refined_r, Matrix6 &out_cov)
{
    if (!aligned || !target || aligned->empty() || target->empty())
        return false;

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    std::vector<int> ids(10);
    std::vector<float> squared(10);

    M3D h = M3D::Zero();
    size_t supported = 0;

    for (const auto &p : *aligned)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return false;
        if (tree.nearestKSearch(p, 10, ids, squared) != 10 || squared.back() > 0.25f)
            continue;

        V3D mean = V3D::Zero();
        for (int id : ids)
        {
            const auto &q = (*target)[id];
            mean += V3D(q.x, q.y, q.z);
        }
        mean /= 10.0;

        M3D c = M3D::Zero();
        for (int id : ids)
        {
            const auto &q = (*target)[id];
            const V3D v = V3D(q.x, q.y, q.z) - mean;
            c += v * v.transpose();
        }
        c /= 10.0;

        Eigen::SelfAdjointEigenSolver<M3D> eig(c);
        if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() ||
            eig.eigenvalues().sum() < 1e-12 || eig.eigenvalues()(0) / eig.eigenvalues().sum() > 0.05)
            continue;

        const V3D n = eig.eigenvectors().col(0);
        bool valid = true;
        for (int id : ids)
        {
            const auto &q = (*target)[id];
            if (std::abs(n.dot(V3D(q.x, q.y, q.z) - mean)) > 0.1)
            {
                valid = false;
                break;
            }
        }
        if (!valid || std::abs(n.dot(V3D(p.x, p.y, p.z) - mean)) > 0.2)
            continue;

        h += n * n.transpose();
        ++supported;
    }

    if (supported < 30)
        return false;

    h /= static_cast<double>(supported);
    return fromHtt(h, score, raw_refined_r, out_cov);
}
} // namespace directional_covariance
