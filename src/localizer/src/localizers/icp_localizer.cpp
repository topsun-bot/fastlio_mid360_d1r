#include "icp_localizer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

namespace
{
CloudType::Ptr downsampleCloud(const CloudType::ConstPtr &inp, double leaf)
{
    CloudType::Ptr out(new CloudType);
    if (!inp || inp->empty())
        return out;
    if (leaf > 0.0)
    {
        pcl::VoxelGrid<PointType> vg;
        vg.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
        vg.setInputCloud(inp);
        vg.filter(*out);
    }
    else
    {
        pcl::copyPointCloud(*inp, *out);
    }
    return out;
}

CloudType::Ptr sanitizeCloud(const CloudType::ConstPtr &inp)
{
    CloudType::Ptr out(new CloudType);
    if (!inp)
        return out;
    out->reserve(inp->size());
    for (const auto &p : *inp)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
            continue;
        if (std::fabs(p.x) > 1e4f || std::fabs(p.y) > 1e4f || std::fabs(p.z) > 1e4f)
            continue;
        out->push_back(p);
    }
    return out;
}

void configureGicp(pcl::GeneralizedIterativeClosestPoint<PointType, PointType> &gicp)
{
    gicp.setCorrespondenceRandomness(15);
    gicp.setMaximumOptimizerIterations(15);
    gicp.setTransformationEpsilon(1e-5);
    gicp.setEuclideanFitnessEpsilon(1e-5);
    gicp.setRANSACIterations(0);
}
} // namespace

ICPLocalizer::ICPLocalizer(const ICPConfig &config) : m_config(config)
{
    m_refine_inp.reset(new CloudType);
    m_rough_inp.reset(new CloudType);
    m_refine_tgt.reset(new CloudType);
    m_rough_tgt.reset(new CloudType);
    m_vis_map.reset(new CloudType);

    configureGicp(m_rough_gicp);
    configureGicp(m_refine_gicp);
}

bool ICPLocalizer::loadMap(const std::string &path)
{
    if (path.empty() || !std::filesystem::exists(path))
    {
        std::cerr << "[ICPLocalizer] Map file not found: " << path << std::endl;
        return false;
    }
    if (m_map_loaded && path == m_pcd_path)
    {
        return true;
    }

    CloudType::Ptr raw_cloud(new CloudType);
    if (pcl::io::loadPCDFile<PointType>(path, *raw_cloud) < 0 || raw_cloud->empty())
    {
        std::cerr << "[ICPLocalizer] Failed to read non-empty PCD: " << path << std::endl;
        return false;
    }

    CloudType::Ptr clean = sanitizeCloud(raw_cloud);
    if (clean->empty())
    {
        std::cerr << "[ICPLocalizer] Map has no finite points: " << path << std::endl;
        return false;
    }

    m_refine_tgt = downsampleCloud(clean, m_config.refine_map_resolution);
    m_rough_tgt = downsampleCloud(clean, m_config.rough_map_resolution);
    m_vis_map = downsampleCloud(clean, m_config.map_pub_resolution);
    if (m_refine_tgt->empty() || m_rough_tgt->empty())
    {
        std::cerr << "[ICPLocalizer] Downsampled target map is empty: " << path << std::endl;
        return false;
    }

    // Build target KD-trees once on map load (GICP caches target covariances across align() calls).
    m_rough_gicp.setInputTarget(m_rough_tgt);
    m_refine_gicp.setInputTarget(m_refine_tgt);
    m_eval_kdtree.setInputCloud(m_refine_tgt);

    m_pcd_path = path;
    m_map_loaded = true;
    return true;
}

void ICPLocalizer::setInput(const CloudType::ConstPtr &cloud)
{
    CloudType::Ptr clean = sanitizeCloud(cloud);
    m_refine_inp = downsampleCloud(clean, m_config.refine_scan_resolution);
    m_rough_inp = downsampleCloud(clean, m_config.rough_scan_resolution);
}

void ICPLocalizer::evaluateInliers(const CloudType::ConstPtr &aligned, double &out_ratio, double &out_rmse) const
{
    out_ratio = 0.0;
    out_rmse = 1e9;
    if (!aligned || aligned->empty() || !m_map_loaded)
        return;

    std::vector<int> id(1);
    std::vector<float> sq(1);
    const float max_sq = static_cast<float>(m_config.inlier_dist * m_config.inlier_dist);
    size_t inliers = 0;
    double sum_sq = 0.0;
    for (const auto &p : *aligned)
    {
        if (m_eval_kdtree.nearestKSearch(p, 1, id, sq) == 1 && sq[0] <= max_sq)
        {
            ++inliers;
            sum_sq += static_cast<double>(sq[0]);
        }
    }
    out_ratio = static_cast<double>(inliers) / static_cast<double>(aligned->size());
    out_rmse = inliers > 0 ? std::sqrt(sum_sq / static_cast<double>(inliers)) : 1e9;
}

bool ICPLocalizer::runTwoStage(const M4F &init_guess, bool is_reloc, M4F &out_tf,
                               double &out_inl, double &out_rmse, double &out_score)
{
    CloudType::Ptr s1_cloud(new CloudType);
    m_rough_gicp.setMaxCorrespondenceDistance(is_reloc ? m_config.rough_reloc_max_corresp : m_config.rough_max_corresp);
    m_rough_gicp.setMaximumIterations(m_config.rough_max_iteration);
    m_rough_gicp.setInputSource(m_rough_inp);
    m_rough_gicp.align(*s1_cloud, init_guess);
    if (!m_rough_gicp.hasConverged())
        return false;

    const M4F t_s1 = m_rough_gicp.getFinalTransformation();
    CloudType::Ptr s2_cloud(new CloudType);
    m_refine_gicp.setMaxCorrespondenceDistance(m_config.refine_max_corresp);
    m_refine_gicp.setMaximumIterations(m_config.refine_max_iteration);
    m_refine_gicp.setInputSource(m_refine_inp);
    m_refine_gicp.align(*s2_cloud, t_s1);
    if (!m_refine_gicp.hasConverged())
        return false;

    out_tf = m_refine_gicp.getFinalTransformation();
    if (!out_tf.allFinite())
        return false;
    out_score = m_refine_gicp.getFitnessScore(m_config.refine_max_corresp);
    evaluateInliers(s2_cloud, out_inl, out_rmse);
    return true;
}

bool ICPLocalizer::align(M4F &guess, bool is_reloc, AlignDiagnostics &diag, bool allow_drift_recovery)
{
    diag = AlignDiagnostics{};
    const auto t0 = std::chrono::steady_clock::now();

    if (!m_map_loaded || !m_refine_tgt || m_refine_tgt->empty() ||
        !m_rough_inp || m_rough_inp->size() < 30 || !m_refine_inp || m_refine_inp->size() < 30)
    {
        diag.reject_reason = "empty_map_or_scan";
        return false;
    }

    const M3D r_base = guess.block<3, 3>(0, 0).cast<double>();
    const V3D t_base = guess.block<3, 1>(0, 3).cast<double>();

    const double min_inl = is_reloc ? m_config.reloc_min_inlier_ratio : m_config.min_inlier_ratio;
    const double max_rmse = is_reloc ? m_config.reloc_max_inlier_rmse : m_config.max_inlier_rmse;
    const double max_trans = is_reloc ? m_config.max_reloc_trans_jump : m_config.max_tracking_trans_jump;
    const double max_rot = is_reloc ? m_config.max_reloc_rot_jump_deg : m_config.max_tracking_rot_jump_deg;

    std::vector<double> yaw_seeds_deg = {0.0};
    if (is_reloc && m_config.reloc_yaw_search_deg > 1e-3 && m_config.reloc_yaw_step_deg > 1e-3)
    {
        for (double dy = m_config.reloc_yaw_step_deg; dy <= m_config.reloc_yaw_search_deg + 1e-6; dy += m_config.reloc_yaw_step_deg)
        {
            yaw_seeds_deg.push_back(dy);
            yaw_seeds_deg.push_back(-dy);
        }
    }

    bool found = false;
    M4F best_tf = M4F::Identity();
    AlignDiagnostics best_diag;

    for (double dyaw_deg : yaw_seeds_deg)
    {
        M4F seed = guess;
        if (std::fabs(dyaw_deg) > 1e-6)
        {
            const M3D r_yaw = Eigen::AngleAxisd(dyaw_deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
            seed.block<3, 3>(0, 0) = (r_yaw * r_base).cast<float>();
        }

        M4F tf = M4F::Identity();
        double inl = 0.0, rmse = 1e9, score = 1e9;
        if (!runTwoStage(seed, is_reloc || allow_drift_recovery, tf, inl, rmse, score))
            continue;

        M3D r_est = tf.block<3, 3>(0, 0).cast<double>();
        V3D t_est = tf.block<3, 1>(0, 3).cast<double>();
        if (m_config.gravity_align_update)
        {
            const M3D r_corr = r_est * r_base.transpose();
            const double corr_yaw = std::atan2(r_corr(1, 0), r_corr(0, 0));
            r_est = Eigen::AngleAxisd(corr_yaw, V3D::UnitZ()).toRotationMatrix() * r_base;
            tf.block<3, 3>(0, 0) = r_est.cast<float>();
        }

        const double trans_jump = (t_est - t_base).norm();
        const double z_jump = std::fabs(t_est.z() - t_base.z());
        const double rot_jump_deg = Eigen::AngleAxisd(r_est * r_base.transpose()).angle() * 180.0 / M_PI;

        AlignDiagnostics cand;
        cand.converged = true;
        cand.inlier_ratio = inl;
        cand.inlier_rmse = rmse;
        cand.fitness_score = score;
        cand.trans_jump = trans_jump;
        cand.z_jump = z_jump;
        cand.rot_jump_deg = rot_jump_deg;
        cand.yaw_seed_deg = dyaw_deg;

        // After consecutive tracking rejects (e.g. open foliage / dynamic crowd), permit a larger
        // translational pull-back only when GICP achieves a high-confidence lock (>= 75% inliers).
        const bool high_conf_recovery =
            !is_reloc && allow_drift_recovery &&
            (inl >= std::max(0.75, min_inl + 0.25)) &&
            (rmse <= max_rmse);
        const double eff_max_trans = high_conf_recovery ? m_config.max_reloc_trans_jump : max_trans;

        const bool jump_ok = (trans_jump <= eff_max_trans) &&
                             (rot_jump_deg <= max_rot) &&
                             (is_reloc || z_jump <= m_config.max_tracking_z_jump);
        const bool qual_ok = (inl >= min_inl) && (rmse <= max_rmse);

        if (qual_ok && jump_ok)
        {
            const bool better = !found ||
                                (inl > best_diag.inlier_ratio + 0.02) ||
                                (std::fabs(inl - best_diag.inlier_ratio) <= 0.02 && rmse < best_diag.inlier_rmse);
            if (better)
            {
                found = true;
                best_tf = tf;
                best_diag = cand;
            }
            // During tracking, only 1 seed exists; during relocalization, only short-circuit on an
            // ultra-clean global lock so yaw perturbations do not settle in a ~85% local minimum.
            if (!is_reloc || (inl >= 0.94 && rmse <= 0.075))
                break;
        }
        else if (!found && inl > best_diag.inlier_ratio)
        {
            best_diag = cand;
            if (!jump_ok)
                best_diag.reject_reason = "jump_exceeded";
            else if (inl < min_inl)
                best_diag.reject_reason = "low_inlier_ratio";
            else
                best_diag.reject_reason = "high_inlier_rmse";
        }
    }

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count();

    if (found)
    {
        best_diag.elapsed_ms = elapsed_ms;
        diag = best_diag;
        guess = best_tf;
        return true;
    }

    if (best_diag.reject_reason.empty())
        best_diag.reject_reason = "gicp_not_converged";
    best_diag.elapsed_ms = elapsed_ms;
    diag = best_diag;
    return false;
}
