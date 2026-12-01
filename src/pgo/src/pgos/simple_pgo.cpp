#include "simple_pgo.h"
#include "directional_covariance.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <gtsam/linear/NoiseModel.h>

SimplePGO::SimplePGO(const Config &config) : m_config(config)
{
    if (m_config.loop_view_gate_enabled)
    {
        const auto &c = m_config;
        if (!(std::isfinite(c.loop_view_min_fraction) && c.loop_view_min_fraction >= 0. && c.loop_view_min_fraction <= 1.) ||
            !(std::isfinite(c.loop_view_max_axis_angle_deg) && c.loop_view_max_axis_angle_deg >= 0. && c.loop_view_max_axis_angle_deg <= 180.) ||
            !(std::isfinite(c.view_horizontal_fov_deg) && c.view_horizontal_fov_deg > 0. && c.view_horizontal_fov_deg <= 360.) ||
            !(std::isfinite(c.view_vertical_fov_deg) && c.view_vertical_fov_deg > 0. && c.view_vertical_fov_deg <= 180.) ||
            !(std::isfinite(c.view_min_range_m) && std::isfinite(c.view_max_range_m) && c.view_min_range_m >= 0. && c.view_max_range_m > c.view_min_range_m) ||
            !c.view_r_il.allFinite() || !c.view_t_il.allFinite() ||
            (c.view_r_il.transpose() * c.view_r_il - M3D::Identity()).norm() > 1e-6 || std::abs(c.view_r_il.determinant() - 1.) > 1e-6)
            throw std::invalid_argument("Invalid LiDAR view-gate configuration");
    }

    gtsam::ISAM2Params isam2_params;
    isam2_params.relinearizeThreshold = 0.01;
    isam2_params.relinearizeSkip = 1;
    m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
    m_initial_values.clear();
    m_graph.resize(0);
    m_r_offset.setIdentity();
    m_t_offset.setZero();

    m_gicp.setCorrespondenceRandomness(15);
    m_gicp.setMaximumOptimizerIterations(15);
    m_gicp.setTransformationEpsilon(1e-5);
    m_gicp.setEuclideanFitnessEpsilon(1e-5);
    m_gicp.setRANSACIterations(0);
}

bool SimplePGO::isKeyPose(const PoseWithTime &pose)
{
    if (m_key_poses.empty())
        return true;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    double delta_trans = (pose.t - last_item.t_local).norm();
    double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(Eigen::Quaterniond(last_item.r_local)) * 57.324;
    return delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg;
}

bool SimplePGO::addKeyPose(const CloudWithPose &cloud_with_pose)
{
    if (!isKeyPose(cloud_with_pose.pose))
        return false;
    size_t idx = m_key_poses.size();
    M3D init_r = m_r_offset * cloud_with_pose.pose.r;
    V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
    m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
    double cum_dist = 0.0;
    if (idx == 0)
    {
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * 1e-12);
        m_graph.add(gtsam::PriorFactor<gtsam::Pose3>(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
    }
    else
    {
        const KeyPoseWithCloud &last_item = m_key_poses.back();
        M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
        V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
        const double step_d = t_between.norm();
        cum_dist = last_item.cum_dist + step_d;

        const double rot_ang = Eigen::AngleAxisd(r_between).angle();
        const double trans_scale = std::max(1.0, step_d / 0.5);
        const double rot_scale = std::max(1.0, rot_ang / (10.0 * M_PI / 180.0));
        const double var_r = (m_config.odom_rot_std * m_config.odom_rot_std) * rot_scale;
        const double var_xy = (m_config.odom_xy_std * m_config.odom_xy_std) * trans_scale;
        const double var_z = (m_config.odom_z_std * m_config.odom_z_std) * trans_scale;

        gtsam::SharedNoiseModel noise;
        if (m_config.odom_rp_std > 0.0)
        {
            const double var_rp = (m_config.odom_rp_std * m_config.odom_rp_std) * rot_scale;
            const M3D &r_cur = cloud_with_pose.pose.r;
            const M3D br = r_cur.transpose() * V3D(var_rp, var_rp, var_r).asDiagonal() * r_cur;
            const M3D bt = r_cur.transpose() * V3D(var_xy, var_xy, var_z).asDiagonal() * r_cur;
            Eigen::Matrix<double, 6, 6> cov6 = Eigen::Matrix<double, 6, 6>::Zero();
            cov6.topLeftCorner<3, 3>() = 0.5 * (br + br.transpose());
            cov6.bottomRightCorner<3, 3>() = 0.5 * (bt + bt.transpose());
            noise = gtsam::noiseModel::Gaussian::Covariance(cov6);
        }
        else
        {
            gtsam::Vector6 variances;
            variances << var_r, var_r, var_r, var_xy, var_xy, var_z;
            noise = gtsam::noiseModel::Diagonal::Variances(variances);
        }
        m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(idx - 1, idx, gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)), noise));
    }
    KeyPoseWithCloud item;
    item.time = cloud_with_pose.pose.second;
    item.cum_dist = cum_dist;
    item.r_local = cloud_with_pose.pose.r;
    item.t_local = cloud_with_pose.pose.t;
    item.body_cloud = cloud_with_pose.cloud;
    item.r_global = init_r;
    item.t_global = init_t;
    m_key_poses.push_back(item);
    return true;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    int min_idx = std::max(0, idx - half_range);
    int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

    CloudType::Ptr ret(new CloudType);
    for (int i = min_idx; i <= max_idx; i++)
    {
        CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
        CloudType::Ptr global_cloud(new CloudType);
        pcl::transformPointCloud(*body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(m_key_poses[i].r_global));
        *ret += *global_cloud;
    }
    if (resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_grid;
        voxel_grid.setLeafSize(resolution, resolution, resolution);
        voxel_grid.setInputCloud(ret);
        voxel_grid.filter(*ret);
    }
    return ret;
}

ViewGateResult SimplePGO::evaluateViewCandidate(int target_idx) const
{
    ViewGateResult result;
    if (m_key_poses.empty() || target_idx < 0 || target_idx >= int(m_key_poses.size()) - 1)
        return result;
    const int current_idx = int(m_key_poses.size()) - 1;
    result.first = std::max(0, target_idx - m_config.loop_submap_half_range);
    result.last = std::min(current_idx, target_idx + m_config.loop_submap_half_range);
    if (result.last >= current_idx)
    {
        result.reason = "source_in_target_submap";
        return result;
    }
    const auto &source = m_key_poses.back();
    const auto &central = m_key_poses[target_idx];
    if (!source.body_cloud || source.body_cloud->empty() || !source.r_global.allFinite() || !source.t_global.allFinite())
    {
        result.reason = "invalid_source";
        return result;
    }
    for (int j = result.first; j <= result.last; ++j)
    {
        if (!m_key_poses[j].r_global.allFinite() || !m_key_poses[j].t_global.allFinite() ||
            !m_key_poses[j].body_cloud || m_key_poses[j].body_cloud->empty())
        {
            result.reason = "invalid_target_pose";
            return result;
        }
        for (const auto &point : *m_key_poses[j].body_cloud)
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            {
                result.reason = "nonfinite_target_point";
                return result;
            }
    }
    const V3D forward_source = (source.r_global * m_config.view_r_il.col(0)).normalized();
    const V3D forward_target = (central.r_global * m_config.view_r_il.col(0)).normalized();
    result.axis_angle_deg = std::acos(std::clamp(forward_source.dot(forward_target), -1., 1.)) * 180. / M_PI;
    const double max_az = m_config.view_horizontal_fov_deg * M_PI / 360.;
    const double max_el = m_config.view_vertical_fov_deg * M_PI / 360.;
    auto computeOverlapFraction = [&](const V3D &source_origin) -> double {
        size_t finite_pts = 0;
        size_t inside_pts = 0;
        for (const auto &point : *source.body_cloud)
        {
            const V3D body(point.x, point.y, point.z);
            if (!body.allFinite())
                return -1.0;
            ++finite_pts;
            const V3D world = source.r_global * body + source_origin;
            for (int j = result.first; j <= result.last; ++j)
            {
                const auto &historical = m_key_poses[j];
                const V3D lidar = m_config.view_r_il.transpose() * (historical.r_global.transpose() * (world - historical.t_global) - m_config.view_t_il);
                const double range = lidar.norm();
                if (range < m_config.view_min_range_m || range > m_config.view_max_range_m)
                    continue;
                if (std::abs(std::atan2(lidar.y(), lidar.x())) <= max_az &&
                    std::abs(std::atan2(lidar.z(), std::hypot(lidar.x(), lidar.y()))) <= max_el)
                {
                    ++inside_pts;
                    break;
                }
            }
        }
        result.finite_source_points = finite_pts;
        result.inside_points = inside_pts;
        return finite_pts ? (double(inside_pts) / finite_pts) : -2.0;
    };

    const double frac_raw = computeOverlapFraction(source.t_global);
    if (frac_raw == -1.0)
    {
        result.reason = "nonfinite_source_point";
        return result;
    }
    if (frac_raw < 0.0)
    {
        result.reason = "no_finite_source_points";
        return result;
    }
    result.fraction = frac_raw;
    const bool direction_ok = result.axis_angle_deg <= m_config.loop_view_max_axis_angle_deg;
    // When coarse XY fallback is enabled, also test frustum overlap with pure translational drift
    // removed (aligned at central.t_global) for same-heading revisits (<= 45 deg) so revisits
    // drifted behind the target origin inside small rooms are not falsely culled before coarse-seed
    // GICP, while preventing perpendicular/grazing doorway views from bypassing the view gate.
    const bool centered_dir_ok = result.axis_angle_deg <= std::min(m_config.loop_view_max_axis_angle_deg, 45.0);
    if (m_config.loop_coarse_seed_enabled && centered_dir_ok && result.fraction < m_config.loop_view_min_fraction)
    {
        const double frac_centered = computeOverlapFraction(central.t_global);
        if (frac_centered > result.fraction)
            result.fraction = frac_centered;
    }
    const bool fraction_ok = result.fraction >= m_config.loop_view_min_fraction;
    result.pass = direction_ok && fraction_ok;
    result.reason = result.pass ? "pass" : (!direction_ok && !fraction_ok ? "direction_and_fraction" : (!direction_ok ? "direction" : "fraction"));
    return result;
}

V3D SimplePGO::findCoarseSeed(const CloudType::ConstPtr &source_cloud, const CloudType::ConstPtr &target_cloud, bool search_xy) const
{
    if (!source_cloud || !target_cloud ||
        source_cloud->size() < 50 || target_cloud->size() < 50)
        return V3D::Zero();

    CloudType::Ptr src_c(new CloudType);
    CloudType::Ptr tgt_c(new CloudType);
    pcl::VoxelGrid<PointType> vg;
    vg.setLeafSize(0.35f, 0.35f, 0.35f);
    vg.setInputCloud(source_cloud);
    vg.filter(*src_c);
    vg.setInputCloud(target_cloud);
    vg.filter(*tgt_c);
    if (src_c->size() < 30 || tgt_c->size() < 30)
        return V3D::Zero();

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(tgt_c);
    std::vector<int> id(1);
    std::vector<float> sq(1);

    constexpr float trunc_sq = 0.40f * 0.40f;
    auto evalShift = [&](const V3D &shift) -> double {
        double sum = 0.0;
        for (const auto &p : *src_c)
        {
            PointType q = p;
            q.x += static_cast<float>(shift.x());
            q.y += static_cast<float>(shift.y());
            q.z += static_cast<float>(shift.z());
            if (tree.nearestKSearch(q, 1, id, sq) == 1 && sq[0] < trunc_sq)
                sum += 1.0 - static_cast<double>(sq[0] / trunc_sq);
        }
        return sum / static_cast<double>(src_c->size());
    };

    // Step 1: Z-axis probe.
    double best_dz = 0.0;
    double best_z_score = evalShift(V3D::Zero());
    for (double dz = -0.45; dz <= 0.451; dz += 0.15)
    {
        if (std::abs(dz) < 1e-6)
            continue;
        const double sc = evalShift(V3D(0.0, 0.0, dz));
        if (sc > best_z_score + 0.015)
        {
            best_z_score = sc;
            best_dz = dz;
        }
    }

    if (!search_xy || !m_config.loop_coarse_seed_enabled)
        return V3D(0.0, 0.0, best_dz);

    // Step 2: Isotropic 2D XY coarse search (fallback only when 0m GICP fails).
    const double max_s = std::max(0.6, m_config.loop_coarse_max_shift);
    const double step_xy = 0.60;
    std::vector<double> grid_scores;
    const double zero_score = best_z_score;
    double best_dx = 0.0, best_dy = 0.0;
    double best_score = zero_score;
    for (double dx = -max_s; dx <= max_s + 1e-6; dx += step_xy)
    {
        for (double dy = -max_s; dy <= max_s + 1e-6; dy += step_xy)
        {
            if (dx * dx + dy * dy > (max_s + 0.3) * (max_s + 0.3))
                continue;
            const double sc = evalShift(V3D(dx, dy, best_dz));
            grid_scores.push_back(sc);
            if (sc > best_score)
            {
                best_score = sc;
                best_dx = dx;
                best_dy = dy;
            }
        }
    }

    double ref_dx = best_dx, ref_dy = best_dy, ref_score = best_score;
    for (double rx : {-0.25, 0.0, 0.25})
    {
        for (double ry : {-0.25, 0.0, 0.25})
        {
            if (rx == 0.0 && ry == 0.0)
                continue;
            const double sc = evalShift(V3D(best_dx + rx, best_dy + ry, best_dz));
            if (sc > ref_score)
            {
                ref_score = sc;
                ref_dx = best_dx + rx;
                ref_dy = best_dy + ry;
            }
        }
    }

    std::vector<double> sorted = grid_scores;
    std::sort(sorted.begin(), sorted.end());
    const double med_score = sorted.empty() ? zero_score : sorted[sorted.size() / 2];

    V3D best_shift(0.0, 0.0, best_dz);
    if (ref_score >= zero_score + 0.08 && ref_score >= med_score + 0.10)
    {
        best_shift = V3D(ref_dx, ref_dy, best_dz);
    }
    return best_shift;
}

void SimplePGO::evaluateInliers(const CloudType::ConstPtr &aligned, const CloudType::ConstPtr &target,
                                double max_dist, double &out_ratio, double &out_rmse) const
{
    out_ratio = 0.0;
    out_rmse = 1e9;
    if (!aligned || !target || aligned->empty() || target->empty())
        return;

    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(target);
    std::vector<int> id(1);
    std::vector<float> sq(1);
    const float max_sq = static_cast<float>(max_dist * max_dist);
    size_t inliers = 0;
    double sum_sq = 0.0;
    for (const auto &p : *aligned)
    {
        if (tree.nearestKSearch(p, 1, id, sq) == 1 && sq[0] <= max_sq)
        {
            ++inliers;
            sum_sq += static_cast<double>(sq[0]);
        }
    }
    out_ratio = static_cast<double>(inliers) / static_cast<double>(aligned->size());
    out_rmse = inliers > 0 ? std::sqrt(sum_sq / static_cast<double>(inliers)) : 1e9;
}

void SimplePGO::searchForLoopPairs()
{
    if (m_key_poses.size() < 10)
        return;
    if (m_config.min_loop_detect_duration > 0.0 && !m_history_pairs.empty())
    {
        double current_time = m_key_poses.back().time;
        double last_time = m_key_poses[m_history_pairs.back().second].time;
        if (current_time - last_time < m_config.min_loop_detect_duration)
            return;
    }

    size_t cur_idx = m_key_poses.size() - 1;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    pcl::PointXYZ last_pose_pt;
    last_pose_pt.x = last_item.t_global(0);
    last_pose_pt.y = last_item.t_global(1);
    last_pose_pt.z = last_item.t_global(2);

    pcl::PointCloud<pcl::PointXYZ>::Ptr key_poses_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (size_t i = 0; i < m_key_poses.size() - 1; i++)
    {
        pcl::PointXYZ pt;
        pt.x = m_key_poses[i].t_global(0);
        pt.y = m_key_poses[i].t_global(1);
        pt.z = m_key_poses[i].t_global(2);
        key_poses_cloud->push_back(pt);
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(key_poses_cloud);
    std::vector<int> ids;
    std::vector<float> sqdists;
    int neighbors = kdtree.radiusSearch(last_pose_pt, m_config.loop_search_radius, ids, sqdists);
    if (neighbors == 0)
        return;

    const int src_half = std::max(0, m_config.loop_source_half_range);
    CloudType::Ptr source_cloud = getSubMap(static_cast<int>(cur_idx), src_half, m_config.submap_resolution);
    if (!source_cloud || source_cloud->size() < 50)
        return;

    int loop_idx = -1;
    M4F loop_transform = M4F::Identity();
    double loop_score = 0.0;
    double loop_inlier_ratio = 0.0;
    double loop_inlier_rmse = 0.0;
    double loop_icp_ms = 0.0;
    V3D loop_coarse_shift = V3D::Zero();
    directional_covariance::Matrix6 loop_covariance = directional_covariance::Matrix6::Zero();
    directional_covariance::Diagnostics loop_diag;

    std::vector<int> tried_targets;
    int reg_attempts = 0;

    for (size_t i = 0; i < ids.size(); i++)
    {
        int idx = ids[i];
        if (std::abs(last_item.time - m_key_poses[idx].time) <= m_config.loop_time_tresh)
            continue;
        if (m_config.loop_max_z_dist > 0.0 &&
            std::abs(last_item.t_global.z() - m_key_poses[idx].t_global.z()) > m_config.loop_max_z_dist)
            continue;
        if (m_config.loop_min_travel_dist > 0.0 &&
            (last_item.cum_dist - m_key_poses[idx].cum_dist) < m_config.loop_min_travel_dist)
            continue;

        bool near_tried = false;
        for (int prev : tried_targets)
        {
            if (std::abs(idx - prev) <= 3)
            {
                near_tried = true;
                break;
            }
        }
        if (near_tried)
            continue;

        if (m_config.loop_view_gate_enabled)
        {
            const auto view = evaluateViewCandidate(idx);
            if (!view.pass)
                continue;
        }

        tried_targets.push_back(idx);
        if (m_config.loop_max_candidates > 0 && reg_attempts >= m_config.loop_max_candidates)
            break;
        ++reg_attempts;

        const auto t_start = std::chrono::steady_clock::now();
        CloudType::Ptr target_cloud = getSubMap(idx, m_config.loop_submap_half_range, m_config.submap_resolution);
        if (!target_cloud || target_cloud->size() < 50)
            continue;

        CloudType::Ptr align_cloud(new CloudType);
        bool converged = false;
        double icp_score = 1e9;
        double inlier_ratio = 0.0;
        double inlier_rmse = 1e9;
        M4F transform = M4F::Identity();
        V3D coarse_shift = V3D::Zero();

        bool used_xy_coarse_fallback = false;
        double zero_seed_inlier_ratio = 0.0;

        m_gicp.setInputSource(source_cloud);
        m_gicp.setInputTarget(target_cloud);

        auto runTwoStage = [&](const V3D &seed, CloudType::Ptr &out_cloud, M4F &out_tf,
                               double &out_score, double &out_inl, double &out_rmse) -> bool {
            M4F init_guess = M4F::Identity();
            init_guess.block<3, 1>(0, 3) = seed.cast<float>();
            m_gicp.setMaxCorrespondenceDistance(1.5);
            m_gicp.setMaximumIterations(25);
            CloudType::Ptr s1_cloud(new CloudType);
            m_gicp.align(*s1_cloud, init_guess);
            if (!m_gicp.hasConverged())
                return false;
            const M4F t_s1 = m_gicp.getFinalTransformation();
            m_gicp.setMaxCorrespondenceDistance(0.5);
            m_gicp.setMaximumIterations(25);
            m_gicp.align(*out_cloud, t_s1);
            if (!m_gicp.hasConverged())
                return false;
            out_tf = m_gicp.getFinalTransformation();
            out_score = m_gicp.getFitnessScore(0.5);
            evaluateInliers(out_cloud, target_cloud, m_config.loop_inlier_dist, out_inl, out_rmse);
            return true;
        };

        auto checkGicpAccepted = [&](const M4F &tf, double inl, double rmse, double max_shift_cap) -> bool {
            const M3D r_c = tf.block<3, 3>(0, 0).cast<double>();
            const V3D t_c = tf.block<3, 1>(0, 3).cast<double>();
            const V3D t_ref = r_c * last_item.t_global + t_c;
            const double sn = (t_ref - last_item.t_global).norm();
            const double dz_abs = std::abs(t_ref.z() - last_item.t_global.z());
            const double rd = Eigen::AngleAxisd(r_c).angle() * 180.0 / M_PI;
            const bool z_ok = (m_config.loop_max_z_dist <= 0.0) || (dz_abs <= 0.80);
            const bool sane = std::isfinite(sn) && std::isfinite(rd) && z_ok &&
                              sn <= max_shift_cap && rd <= 25.0;
            return sane && inl >= m_config.loop_inlier_ratio_tresh && rmse <= m_config.loop_inlier_rmse_tresh;
        };

        const double zero_shift_cap = (m_config.loop_max_z_dist > 0.0) ? 2.10 : (m_config.loop_search_radius + 1.5);
        const double full_shift_cap = m_config.loop_search_radius + 1.5;
        coarse_shift = findCoarseSeed(source_cloud, target_cloud, /*search_xy=*/false);
        converged = runTwoStage(coarse_shift, align_cloud, transform, icp_score, inlier_ratio, inlier_rmse);
        zero_seed_inlier_ratio = converged ? inlier_ratio : 0.0;
        bool ok_zero = converged && checkGicpAccepted(transform, inlier_ratio, inlier_rmse, zero_shift_cap);
        if (!ok_zero)
            converged = false;

        if (!ok_zero && m_config.loop_coarse_seed_enabled)
        {
            const V3D xy_seed = findCoarseSeed(source_cloud, target_cloud, /*search_xy=*/true);
            if (xy_seed.head<2>().norm() > 0.25)
            {
                CloudType::Ptr fb_cloud(new CloudType);
                M4F fb_tf = M4F::Identity();
                double fb_score = 1e9, fb_inl = 0.0, fb_rmse = 1e9;
                const double min_fb_inl = (m_config.loop_coarse_min_inlier_ratio > 0.0)
                                              ? m_config.loop_coarse_min_inlier_ratio
                                              : m_config.loop_inlier_ratio_tresh;
                if (runTwoStage(xy_seed, fb_cloud, fb_tf, fb_score, fb_inl, fb_rmse) &&
                    checkGicpAccepted(fb_tf, fb_inl, fb_rmse, full_shift_cap) &&
                    fb_inl >= min_fb_inl &&
                    fb_inl >= zero_seed_inlier_ratio + 0.10)
                {
                    align_cloud = fb_cloud;
                    transform = fb_tf;
                    icp_score = fb_score;
                    inlier_ratio = fb_inl;
                    inlier_rmse = fb_rmse;
                    coarse_shift = xy_seed;
                    converged = true;
                    used_xy_coarse_fallback = true;
                }
            }
        }

        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t_start).count();

        const M3D r_corr = transform.block<3, 3>(0, 0).cast<double>();
        const V3D t_corr = transform.block<3, 1>(0, 3).cast<double>();
        const V3D t_refined_check = r_corr * last_item.t_global + t_corr;
        const double shift_norm = (t_refined_check - last_item.t_global).norm();
        const double rot_deg = Eigen::AngleAxisd(r_corr).angle() * 180.0 / M_PI;
        const bool sane = std::isfinite(shift_norm) && std::isfinite(rot_deg) &&
                          shift_norm <= (m_config.loop_search_radius + 1.5) && rot_deg <= 25.0;
        bool accepted = converged && sane &&
                        inlier_ratio >= m_config.loop_inlier_ratio_tresh &&
                        inlier_rmse <= m_config.loop_inlier_rmse_tresh;

        if (accepted && !m_history_pairs.empty())
        {
            const auto &prev = m_history_pairs.back();
            const size_t d_src = (cur_idx >= prev.second) ? (cur_idx - prev.second) : 9999;
            const int d_tgt = std::abs(idx - static_cast<int>(prev.first));
            const double local_shift_cap =
                (m_config.loop_max_z_dist > 0.0 && m_last_loop_weak_axes >= 1) ? 1.45 : 0.80;
            if (d_src <= 60 && d_tgt <= 60 && (shift_norm > local_shift_cap || rot_deg > 8.0))
                accepted = false;
            if (m_config.loop_max_z_dist > 0.0 && m_last_loop_weak_axes == 0 && d_src <= 45 && shift_norm > 0.90)
                accepted = false;
        }

        if (!accepted)
        {
            if (m_config.loop_retry_candidates)
                continue;
            return;
        }

        directional_covariance::Diagnostics cand_diag;
        const M3D r_c_eff = m_config.loop_gravity_align
                                ? Eigen::AngleAxisd(std::atan2(r_corr(1, 0), r_corr(0, 0)), V3D::UnitZ()).toRotationMatrix()
                                : r_corr;
        M3D refined_r = r_c_eff * last_item.r_global;
        directional_covariance::DecoupledParams dp;
        if (m_config.loop_gravity_align)
            dp.rp_var_scale = 100.0;
        bool cov_ok = directional_covariance::computeDecoupled(
            inlier_rmse, align_cloud, target_cloud, refined_r, dp, loop_covariance, cand_diag);

        const double min_fb_wall_r = (m_config.loop_coarse_min_inlier_ratio >= 0.70) ? 0.35 : 0.25;
        const double min_fb_wall_eff = (m_config.loop_coarse_min_inlier_ratio >= 0.70) ? 320.0 : 120.0;
        if (used_xy_coarse_fallback &&
            (!cov_ok || cand_diag.weak_axes >= 1 || cand_diag.wall_xy_ratio < min_fb_wall_r || cand_diag.wall_eff_min < min_fb_wall_eff))
        {
            cov_ok = false;
        }

        if (cov_ok && cand_diag.weak_axes >= 1 && std::sqrt(sqdists[i]) > 2.5 && inlier_ratio < 0.65)
            cov_ok = false;

        if (!cov_ok)
        {
            if (m_config.loop_retry_candidates)
                continue;
            return;
        }

        loop_idx = idx;
        loop_score = icp_score;
        loop_inlier_ratio = inlier_ratio;
        loop_inlier_rmse = inlier_rmse;
        loop_icp_ms = elapsed_ms;
        loop_coarse_shift = coarse_shift;
        loop_transform = transform;
        loop_diag = cand_diag;
        break;
    }

    if (loop_idx == -1)
        return;

    LoopPair one_pair;
    one_pair.source_id = cur_idx;
    one_pair.target_id = loop_idx;
    one_pair.score = loop_score;
    one_pair.inlier_ratio = loop_inlier_ratio;
    one_pair.inlier_rmse = loop_inlier_rmse;
    one_pair.icp_ms = loop_icp_ms;
    one_pair.coarse_shift = loop_coarse_shift;
    one_pair.cov_diag = loop_diag;
    one_pair.covariance = loop_covariance;
    M3D r_corr = loop_transform.block<3, 3>(0, 0).cast<double>();
    const double corr_yaw_rad = std::atan2(r_corr(1, 0), r_corr(0, 0));
    M3D r_apply = m_config.loop_gravity_align
                      ? Eigen::AngleAxisd(corr_yaw_rad, V3D::UnitZ()).toRotationMatrix()
                      : r_corr;
    M3D r_refined = r_apply * m_key_poses[cur_idx].r_global;
    V3D t_refined = r_corr * m_key_poses[cur_idx].t_global + loop_transform.block<3, 1>(0, 3).cast<double>();
    one_pair.corr_shift = t_refined - m_key_poses[cur_idx].t_global;
    one_pair.corr_rot_deg = Eigen::AngleAxisd(r_corr).angle() * 180.0 / M_PI;
    one_pair.corr_yaw_deg = corr_yaw_rad * 180.0 / M_PI;
    one_pair.r_offset = m_key_poses[loop_idx].r_global.transpose() * r_refined;
    one_pair.t_offset = m_key_poses[loop_idx].r_global.transpose() * (t_refined - m_key_poses[loop_idx].t_global);
    m_cache_pairs.push_back(one_pair);
    m_history_pairs.emplace_back(one_pair.target_id, one_pair.source_id);
    m_last_loop_weak_axes = one_pair.cov_diag.weak_axes;
}

void SimplePGO::smoothAndUpdate()
{
    bool has_loop = !m_cache_pairs.empty();
    if (has_loop)
    {
        for (const LoopPair &pair : m_cache_pairs)
        {
            gtsam::SharedNoiseModel base_noise = gtsam::noiseModel::Gaussian::Covariance(pair.covariance);
            gtsam::SharedNoiseModel noise = base_noise;
            if (m_config.loop_robust_kernel)
            {
                noise = gtsam::noiseModel::Robust::Create(
                    gtsam::noiseModel::mEstimator::Huber::Create(m_config.loop_robust_delta),
                    base_noise);
            }
            m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(pair.target_id, pair.source_id,
                                                           gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                                                                        gtsam::Point3(pair.t_offset)),
                                                           noise));
        }
        std::vector<LoopPair>().swap(m_cache_pairs);
    }
    m_isam2->update(m_graph, m_initial_values);
    m_isam2->update();
    if (has_loop)
    {
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
    }
    m_graph.resize(0);
    m_initial_values.clear();

    gtsam::Values estimate_values = m_isam2->calculateBestEstimate();
    for (size_t i = 0; i < m_key_poses.size(); i++)
    {
        gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
        m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
        m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
    }
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    m_r_offset = last_item.r_global * last_item.r_local.transpose();
    m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}
