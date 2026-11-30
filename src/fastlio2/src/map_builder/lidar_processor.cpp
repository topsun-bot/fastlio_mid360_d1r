#include "lidar_processor.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

LidarProcessor::LidarProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_sample_mode = lidar_observation_sampling::parseMode(m_config.sample_mode);
    if (m_config.sample_budget <= 0)
        throw std::invalid_argument("sample_budget must be positive");
    m_sample_budget = static_cast<std::size_t>(m_config.sample_budget);

    m_ikdtree = std::make_shared<KD_TREE<PointType>>();
    m_ikdtree->set_downsample_param(m_config.map_resolution);
    m_cloud_down_lidar.reset(new CloudType);
    m_cloud_down_world.reset(new CloudType(10000, 1));
    m_norm_vec.reset(new CloudType(10000, 1));
    m_effect_cloud_lidar.reset(new CloudType(10000, 1));
    m_effect_norm_vec.reset(new CloudType(10000, 1));
    m_nearest_points.resize(10000);
    m_point_selected_flag.resize(10000, 0);

    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setLeafSize(m_config.scan_resolution, m_config.scan_resolution, m_config.scan_resolution);
    }

    m_kf->setLossFunction([&](State &s, SharedState &d)
                          { updateLossFunc(s, d); });
    m_kf->setStopFunction([&](const V21D &delta) -> bool
                          { V3D rot_delta = delta.block<3, 1>(0, 0);
                            V3D t_delta = delta.block<3, 1>(3, 0);
                            return (rot_delta.norm() * 57.3 < 0.01) && (t_delta.norm() * 100 < 0.015); });
}

void LidarProcessor::trimCloudMap()
{
    m_local_map.cub_to_rm.clear();
    const State &state = m_kf->x();
    Eigen::Vector3d pos_lidar = state.t_wi + state.r_wi * state.t_il;

    if (!m_local_map.initialed)
    {
        for (int i = 0; i < 3; i++)
        {
            m_local_map.local_map_corner.vertex_min[i] = pos_lidar[i] - m_config.cube_len / 2.0;
            m_local_map.local_map_corner.vertex_max[i] = pos_lidar[i] + m_config.cube_len / 2.0;
        }
        m_local_map.initialed = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    double det_thresh = m_config.move_thresh * m_config.det_range;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_lidar(i) - m_local_map.local_map_corner.vertex_max[i]);

        if (dist_to_map_edge[i][0] <= det_thresh || dist_to_map_edge[i][1] <= det_thresh)
            need_move = true;
    }
    if (!need_move)
        return;
    BoxPointType new_corner, temp_corner;
    new_corner = m_local_map.local_map_corner;
    float mov_dist = std::max((m_config.cube_len - 2.0 * m_config.move_thresh * m_config.det_range) * 0.5 * 0.9, double(m_config.det_range * (m_config.move_thresh - 1)));

    for (int i = 0; i < 3; i++)
    {
        temp_corner = m_local_map.local_map_corner;
        if (dist_to_map_edge[i][0] <= det_thresh)
        {
            new_corner.vertex_max[i] -= mov_dist;
            new_corner.vertex_min[i] -= mov_dist;
            temp_corner.vertex_min[i] = m_local_map.local_map_corner.vertex_max[i] - mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
        else if (dist_to_map_edge[i][1] <= det_thresh)
        {
            new_corner.vertex_max[i] += mov_dist;
            new_corner.vertex_min[i] += mov_dist;
            temp_corner.vertex_max[i] = m_local_map.local_map_corner.vertex_min[i] + mov_dist;
            m_local_map.cub_to_rm.push_back(temp_corner);
        }
    }
    m_local_map.local_map_corner = new_corner;

    PointVec points_history;
    m_ikdtree->acquire_removed_points(points_history);

    if (m_local_map.cub_to_rm.size() > 0)
        m_ikdtree->Delete_Point_Boxes(m_local_map.cub_to_rm);
    return;
}

void LidarProcessor::incrCloudMap()
{
    if (m_cloud_down_lidar->empty())
        return;
    const State &state = m_kf->x();
    int size = m_cloud_down_lidar->size();
    PointVec point_to_add;
    PointVec point_no_need_downsample;
    for (int i = 0; i < size; i++)
    {
        const PointType &p = m_cloud_down_lidar->points[i];
        Eigen::Vector3d point(p.x, p.y, p.z);
        point = state.r_wi * (state.r_il * point + state.t_il) + state.t_wi;
        m_cloud_down_world->points[i].x = point(0);
        m_cloud_down_world->points[i].y = point(1);
        m_cloud_down_world->points[i].z = point(2);
        m_cloud_down_world->points[i].intensity = m_cloud_down_lidar->points[i].intensity;
        if (m_nearest_points[i].empty())
        {
            point_to_add.push_back(m_cloud_down_world->points[i]);
            continue;
        }

        const PointVec &points_near = m_nearest_points[i];
        bool need_add = true;
        PointType mid_point;
        mid_point.x = std::floor(m_cloud_down_world->points[i].x / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.y = std::floor(m_cloud_down_world->points[i].y / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;
        mid_point.z = std::floor(m_cloud_down_world->points[i].z / m_config.map_resolution) * m_config.map_resolution + 0.5 * m_config.map_resolution;

        if (fabs(points_near[0].x - mid_point.x) > 0.5 * m_config.map_resolution && fabs(points_near[0].y - mid_point.y) > 0.5 * m_config.map_resolution && fabs(points_near[0].z - mid_point.z) > 0.5 * m_config.map_resolution)
        {
            point_no_need_downsample.push_back(m_cloud_down_world->points[i]);
            continue;
        }
        float dist = sq_dist(m_cloud_down_world->points[i], mid_point);

        for (int readd_i = 0; readd_i < m_config.near_search_num; readd_i++)
        {
            if (points_near.size() < static_cast<size_t>(m_config.near_search_num))
                break;
            if (sq_dist(points_near[readd_i], mid_point) < dist)
            {
                need_add = false;
                break;
            }
        }
        if (need_add)
        {
            point_to_add.push_back(m_cloud_down_world->points[i]);
        }
    }
    m_ikdtree->Add_Points(point_to_add, true);
    m_ikdtree->Add_Points(point_no_need_downsample, false);
}

void LidarProcessor::initCloudMap(PointVec &point_vec)
{
    m_ikdtree->Build(point_vec);
}

void LidarProcessor::process(SyncPackage &package)
{
    if (m_config.scan_resolution > 0.0)
    {
        m_scan_filter.setInputCloud(package.cloud);
        m_scan_filter.filter(*m_cloud_down_lidar);
    }
    else
    {
        pcl::copyPointCloud(*package.cloud, *m_cloud_down_lidar);
    }
    const auto count = m_cloud_down_lidar->size();
    m_cloud_down_world->resize(count);
    m_norm_vec->resize(count);
    m_effect_cloud_lidar->resize(count);
    m_effect_norm_vec->resize(count);
    m_nearest_points.resize(count);
    m_point_selected_flag.resize(count, 0);
    trimCloudMap();
    m_kf->update();
    incrCloudMap();
}

void LidarProcessor::updateLossFunc(State &state, SharedState &share_data)
{
    int size = m_cloud_down_lidar->size();
#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < size; i++)
    {
        PointType &point_body = m_cloud_down_lidar->points[i];
        PointType &point_world = m_cloud_down_world->points[i];
        Eigen::Vector3d point_body_vec(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d point_world_vec = state.r_wi * (state.r_il * point_body_vec + state.t_il) + state.t_wi;
        point_world.x = point_world_vec(0);
        point_world.y = point_world_vec(1);
        point_world.z = point_world_vec(2);
        point_world.intensity = point_body.intensity;
        std::vector<float> point_sq_dist(m_config.near_search_num);
        auto &points_near = m_nearest_points[i];
        m_ikdtree->Nearest_Search(point_world, m_config.near_search_num, points_near, point_sq_dist);
        if (points_near.size() >= static_cast<size_t>(m_config.near_search_num) && point_sq_dist[m_config.near_search_num - 1] <= 5)
            m_point_selected_flag[i] = 1;
        else
            m_point_selected_flag[i] = 0;
        if (!m_point_selected_flag[i])
            continue;

        Eigen::Vector4d pabcd;
        m_point_selected_flag[i] = 0;
        if (esti_plane(points_near, 0.1, pabcd))
        {
            double pd2 = pabcd(0) * point_world_vec(0) + pabcd(1) * point_world_vec(1) + pabcd(2) * point_world_vec(2) + pabcd(3);
            double s = 1 - 0.9 * std::fabs(pd2) / std::sqrt(point_body_vec.norm());
            if (s > 0.9)
            {
                m_point_selected_flag[i] = 1;
                m_norm_vec->points[i].x = pabcd(0);
                m_norm_vec->points[i].y = pabcd(1);
                m_norm_vec->points[i].z = pabcd(2);
                m_norm_vec->points[i].intensity = pd2;
            }
        }
    }

    // Measure true physical scene geometry (Z vs horizontal walls) BEFORE normal-bin
    // observation sampling equalizes the 42 normal histogram buckets.
    M2D H_xy_raw = M2D::Zero();
    double z_eff_raw = 0.0;
    for (int i = 0; i < size; ++i)
    {
        if (!m_point_selected_flag[i])
            continue;
        const auto &n = m_norm_vec->points[i];
        const double abs_nz = std::fabs(static_cast<double>(n.z));
        if (abs_nz >= 0.7)
        {
            z_eff_raw += static_cast<double>(n.z) * static_cast<double>(n.z);
        }
        else if (abs_nz < m_config.degen_wall_nz_max)
        {
            const double nx = static_cast<double>(n.x);
            const double ny = static_cast<double>(n.y);
            H_xy_raw(0, 0) += nx * nx;
            H_xy_raw(0, 1) += nx * ny;
            H_xy_raw(1, 1) += ny * ny;
        }
    }
    H_xy_raw(1, 0) = H_xy_raw(0, 1);

    const bool use_sampling_mask = (m_sample_mode != lidar_observation_sampling::Mode::All);
    if (use_sampling_mask)
    {
        using namespace lidar_observation_sampling;
        std::vector<Candidate> candidates;
        candidates.reserve(size);
        for (int i = 0; i < size; ++i)
        {
            if (!m_point_selected_flag[i])
                continue;
            const auto &p = m_cloud_down_lidar->points[i];
            const auto &n = m_norm_vec->points[i];
            const V3D point_l(p.x, p.y, p.z), normal_w(n.x, n.y, n.z);
            Candidate c;
            c.query_index = static_cast<uint32_t>(i);
            c.body_point = state.r_il * point_l + state.t_il;
            c.body_normal = state.r_wi.transpose() * normal_w;
            if (!c.body_point.allFinite() || !c.body_normal.allFinite())
                continue;
            candidates.push_back(c);
        }
        const auto selected = select(candidates, m_sample_mode, m_sample_budget);
        m_loss_sampling_mask.assign(size, 0);
        for (auto idx : selected)
            m_loss_sampling_mask[candidates[idx].query_index] = 1;
    }

    int effect_feat_num = 0;
    for (int i = 0; i < size; i++)
    {
        if (!m_point_selected_flag[i])
            continue;
        if (use_sampling_mask && !m_loss_sampling_mask[i])
            continue;
        m_effect_cloud_lidar->points[effect_feat_num] = m_cloud_down_lidar->points[i];
        m_effect_norm_vec->points[effect_feat_num] = m_norm_vec->points[i];
        effect_feat_num++;
    }
    if (effect_feat_num < 1)
    {
        share_data.valid = false;
        std::cerr << "NO Effective Points!" << std::endl;
        return;
    }
    share_data.valid = true;
    M12D H_vert = M12D::Zero();
    V12D b_vert = V12D::Zero();
    M12D H_horiz = M12D::Zero();
    V12D b_horiz = V12D::Zero();
    Eigen::Matrix<double, 1, 12> J;
    for (int i = 0; i < effect_feat_num; i++)
    {
        J.setZero();
        const PointType &laser_p = m_effect_cloud_lidar->points[i];
        const PointType &norm_p = m_effect_norm_vec->points[i];
        Eigen::Vector3d laser_p_vec(laser_p.x, laser_p.y, laser_p.z);
        Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);

        Eigen::Matrix<double, 1, 3> B = -norm_vec.transpose() * state.r_wi * Sophus::SO3d::hat(state.r_il * laser_p_vec + state.t_il);
        J.block<1, 3>(0, 0) = B;
        J.block<1, 3>(0, 3) = norm_vec.transpose();
        if (m_config.esti_il)
        {
            Eigen::Matrix<double, 1, 3> C = -norm_vec.transpose() * state.r_wi * state.r_il * Sophus::SO3d::hat(laser_p_vec);
            Eigen::Matrix<double, 1, 3> D = norm_vec.transpose() * state.r_wi;
            J.block<1, 3>(0, 6) = C;
            J.block<1, 3>(0, 9) = D;
        }
        const double weight = m_config.lidar_cov_inv;
        // Decouple vertical surfaces (floor/ceiling/ramps, |n_z| >= 0.7) from horizontal walls
        // so horizontal Schur damping never weakens Z/pitch constraints on outdoor ramps.
        if (std::fabs(norm_vec.z()) >= 0.7)
        {
            H_vert.noalias() += J.transpose() * weight * J;
            b_vert.noalias() += J.transpose() * (weight * norm_p.intensity);
        }
        else
        {
            H_horiz.noalias() += J.transpose() * weight * J;
            b_horiz.noalias() += J.transpose() * (weight * norm_p.intensity);
        }
    }

    Eigen::SelfAdjointEigenSolver<M2D> eig(H_xy_raw);
    DegeneracyStats stats;
    stats.z_eff = z_eff_raw;
    stats.effect_num = effect_feat_num;
    if (eig.info() == Eigen::Success)
    {
        stats.lam0 = std::max(0.0, eig.eigenvalues()(0));
        stats.lam1 = std::max(0.0, eig.eigenvalues()(1));
        stats.ratio = (stats.lam1 > 1e-6) ? (stats.lam0 / stats.lam1) : 0.0;
    }

    if (m_config.degen_enable && eig.info() == Eigen::Success)
    {
        const double min_eig = std::max(1.0, m_config.degen_min_eig);
        const double ratio_th = std::max(1e-3, m_config.degen_ratio_thresh);
        const double s_min = std::clamp(m_config.degen_min_scale, 1e-4, 1.0);

        const double f_abs0 = std::clamp(stats.lam0 / min_eig, 0.0, 1.0);
        const double f_ratio = std::clamp(stats.ratio / ratio_th, 0.0, 1.0);
        // Never dampen a horizontal axis that already has plenty of real perpendicular walls (>= 2*min_eig).
        const double f_strong = std::clamp((stats.lam0 - min_eig) / min_eig, 0.0, 1.0);
        const double f_ratio_eff = f_ratio + f_strong * (1.0 - f_ratio);
        const double c0 = std::min(f_abs0, f_ratio_eff);
        stats.scale0 = s_min + (1.0 - s_min) * (c0 * c0);

        const double f_abs1 = std::clamp(stats.lam1 / min_eig, 0.0, 1.0);
        stats.scale1 = s_min + (1.0 - s_min) * (f_abs1 * f_abs1);
        stats.degenerate = (stats.scale0 < 0.99 || stats.scale1 < 0.99);

        // Exact rank-1 Schur-complement attenuation applied strictly to horizontal wall block
        // (H_horiz, b_horiz), preserving full floor/ceiling/ramp Z + roll/pitch authority in H_vert.
        auto applySchurDamping = [&](const V2D &v_xy, double scale) {
            if (scale >= 0.9999)
                return;
            V12D e = V12D::Zero();
            e(3) = v_xy.x();
            e(4) = v_xy.y();
            const V12D q = H_horiz * e;
            const double h_axis = e.dot(q);
            if (h_axis <= 1e-9)
                return;
            const double g_axis = e.dot(b_horiz);
            const double alpha = (1.0 - scale) / h_axis;
            H_horiz.noalias() -= alpha * (q * q.transpose());
            b_horiz.noalias() -= (alpha * g_axis) * q;
        };

        applySchurDamping(eig.eigenvectors().col(0), stats.scale0);
        applySchurDamping(eig.eigenvectors().col(1), stats.scale1);
    }

    share_data.H = H_vert + H_horiz;
    share_data.b = b_vert + b_horiz;
    if (stats.degenerate)
        share_data.H = 0.5 * (share_data.H + share_data.H.transpose());
    m_last_degen = stats;
}

CloudType::Ptr LidarProcessor::transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = r.cast<float>();
    transform.block<3, 1>(0, 3) = t.cast<float>();
    CloudType::Ptr ret(new CloudType);
    pcl::transformPointCloud(*inp, *ret, transform);
    return ret;
}
