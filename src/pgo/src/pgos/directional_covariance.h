#pragma once
// Horizontal/vertical decoupled loop-closure covariance model.
#include "commons.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <pcl/kdtree/kdtree_flann.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace directional_covariance
{
using Matrix6 = Eigen::Matrix<double, 6, 6>;

struct DecoupledParams
{
    double min_strong_wall_pts = 110.0;
    double min_strong_wall_ratio = 0.24;
    double weak_wall_ratio_floor = 0.10;
    double weak_wall_pts_floor = 45.0;
    double weak_min_weight = 1e-4; // 10,000x variance along genuinely degenerate axis
    double min_strong_z_pts = 50.0;
    double min_trans_std = 0.03;
    double max_trans_std = 0.08;
    double min_rot_std = 0.01;
    double max_rot_std = 0.03;
    double rp_var_scale = 1.0;
};

struct Diagnostics
{
    size_t z_supported = 0;
    size_t wall_supported = 0;
    double wall_eff_min = 0.0;
    double wall_eff_max = 0.0;
    double wall_xy_ratio = 0.0;
    double weight_xy_min = 1.0;
    double weight_xy_max = 1.0;
    double weight_z = 1.0;
    int weak_axes = 0;
    V3D weakest_dir = V3D::Zero();
};

inline bool orthogonalizeRotation(const M3D &raw_r, M3D &out_r)
{
    if (!raw_r.allFinite())
        return false;
    Eigen::JacobiSVD<M3D> svd(raw_r, Eigen::ComputeFullU | Eigen::ComputeFullV);
    if (svd.info() != Eigen::Success || !svd.singularValues().allFinite() || svd.singularValues().minCoeff() < 0.5)
        return false;
    M3D sign = M3D::Identity();
    sign(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    out_r = svd.matrixU() * sign * svd.matrixV().transpose();
    return out_r.allFinite();
}

inline double smoothRamp(double val, double lo, double hi)
{
    if (hi <= lo)
        return val >= hi ? 1.0 : 0.0;
    return std::clamp((val - lo) / (hi - lo), 0.0, 1.0);
}

inline bool computeDecoupled(double inlier_rmse, const CloudType::ConstPtr &aligned,
                             const CloudType::ConstPtr &target, const M3D &raw_refined_r,
                             const DecoupledParams &params, Matrix6 &out_cov, Diagnostics &diag)
{
    diag = Diagnostics{};
    if (!aligned || !target || aligned->empty() || target->empty() ||
        !std::isfinite(inlier_rmse) || inlier_rmse < 0.0)
        return false;

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    std::vector<int> ids(10);
    std::vector<float> squared(10);

    Eigen::Matrix2d h_xy = Eigen::Matrix2d::Zero();
    size_t z_supported = 0;
    size_t wall_supported = 0;

    const size_t stride = aligned->size() > 6000 ? (aligned->size() / 6000) : 1;
    const double stride_scale = static_cast<double>(stride);

    for (size_t idx = 0; idx < aligned->size(); idx += stride)
    {
        const auto &p = (*aligned)[idx];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            return false;
        if (tree.nearestKSearch(p, 10, ids, squared) != 10 || squared.back() > 0.36f)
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
        if (!valid || std::abs(n.dot(V3D(p.x, p.y, p.z) - mean)) > 0.18)
            continue;

        const double abs_nz = std::abs(n.z());
        if (abs_nz >= 0.7)
        {
            ++z_supported;
        }
        else if (abs_nz < 0.5)
        {
            const Eigen::Vector2d n_xy(n.x(), n.y());
            h_xy += n_xy * n_xy.transpose();
            ++wall_supported;
        }
    }

    const size_t z_eff_cnt = static_cast<size_t>(std::llround(z_supported * stride_scale));
    const size_t wall_eff_cnt = static_cast<size_t>(std::llround(wall_supported * stride_scale));
    h_xy *= stride_scale;

    diag.z_supported = z_eff_cnt;
    diag.wall_supported = wall_eff_cnt;
    if (z_eff_cnt + wall_eff_cnt < 30)
        return false;

    const double sigma_t = std::clamp(0.5 * inlier_rmse + 0.015, params.min_trans_std, params.max_trans_std);
    const double var_t = sigma_t * sigma_t;
    const double sigma_r = std::clamp(0.01 + 0.10 * inlier_rmse, params.min_rot_std, params.max_rot_std);
    const double var_r = sigma_r * sigma_r;

    Eigen::Matrix2d u_xy = Eigen::Matrix2d::Identity();
    double w_xy[2] = {params.weak_min_weight, params.weak_min_weight};

    if (wall_eff_cnt >= 25)
    {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig_xy(h_xy);
        if (eig_xy.info() == Eigen::Success && eig_xy.eigenvalues().allFinite() &&
            eig_xy.eigenvalues()(1) > 1e-6)
        {
            u_xy = eig_xy.eigenvectors();
            const double eff0 = std::max(0.0, eig_xy.eigenvalues()(0));
            const double eff1 = eig_xy.eigenvalues()(1);
            diag.wall_eff_min = eff0;
            diag.wall_eff_max = eff1;
            diag.wall_xy_ratio = eff0 / eff1;
            diag.weakest_dir = V3D(u_xy(0, 0), u_xy(1, 0), 0.0).normalized();

            for (int k = 0; k < 2; ++k)
            {
                const double eff_k = std::max(0.0, eig_xy.eigenvalues()(k));
                const double rat_k = eff_k / eff1;
                const double s_pts = smoothRamp(eff_k, params.weak_wall_pts_floor, params.min_strong_wall_pts);
                const double s_rat = smoothRamp(rat_k, params.weak_wall_ratio_floor, params.min_strong_wall_ratio);
                const double s = std::min(s_pts, s_rat);
                w_xy[k] = params.weak_min_weight + (1.0 - params.weak_min_weight) * (s * s);
            }
        }
    }

    const double s_z = smoothRamp(static_cast<double>(z_eff_cnt), 15.0, params.min_strong_z_pts);
    const double w_z = params.weak_min_weight + (1.0 - params.weak_min_weight) * (s_z * s_z);

    diag.weight_xy_min = w_xy[0];
    diag.weight_xy_max = w_xy[1];
    diag.weight_z = w_z;
    diag.weak_axes = (w_xy[0] < 0.2 ? 1 : 0) + (w_xy[1] < 0.2 ? 1 : 0) + (w_z < 0.2 ? 1 : 0);

    M3D basis = M3D::Zero();
    basis.block<2, 2>(0, 0) = u_xy;
    basis(2, 2) = 1.0;

    V3D diag_var(var_t / w_xy[0], var_t / w_xy[1], var_t / w_z);
    const M3D world_t_cov = basis * diag_var.asDiagonal() * basis.transpose();

    M3D r;
    if (!orthogonalizeRotation(raw_refined_r, r))
        return false;

    const double var_rp = var_r * std::max(1.0, params.rp_var_scale);
    const double var_yaw = (w_xy[0] < 0.2) ? (var_r * 4.0) : var_r;
    V3D world_r_var(var_rp, var_rp, var_yaw);
    const M3D body_r_cov = r.transpose() * world_r_var.asDiagonal() * r;
    const M3D body_t_cov = r.transpose() * world_t_cov * r;

    Matrix6 cov = Matrix6::Zero();
    cov.topLeftCorner<3, 3>() = (body_r_cov + body_r_cov.transpose()) * 0.5;
    cov.bottomRightCorner<3, 3>() = (body_t_cov + body_t_cov.transpose()) * 0.5;

    if (!cov.allFinite() || (cov - cov.transpose()).norm() > 1e-10 ||
        Eigen::LLT<Matrix6>(cov).info() != Eigen::Success)
        return false;

    out_cov = cov;
    return true;
}
} // namespace directional_covariance
