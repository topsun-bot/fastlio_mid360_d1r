#include "imu_processor.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>

IMUProcessor::IMUProcessor(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_Q.setIdentity();
    m_Q.block<3, 3>(0, 0) = M3D::Identity() * m_config.ng;
    m_Q.block<3, 3>(3, 3) = M3D::Identity() * m_config.na;
    m_Q.block<3, 3>(6, 6) = M3D::Identity() * m_config.nbg;
    m_Q.block<3, 3>(9, 9) = M3D::Identity() * m_config.nba;
    m_last_acc.setZero();
    m_last_gyro.setZero();
    m_imu_cache.clear();
    m_poses_cache.clear();
}

bool IMUProcessor::initialize(SyncPackage &package)
{
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());
    const size_t min_num = static_cast<size_t>(std::max(1, m_config.imu_init_num));
    if (m_imu_cache.size() < min_num)
        return false;

    // Keep a sliding window of the latest min_num samples when checking stationarity.
    if (m_imu_cache.size() > min_num)
    {
        m_imu_cache.erase(m_imu_cache.begin(), m_imu_cache.end() - static_cast<std::ptrdiff_t>(min_num));
    }

    V3D acc_mean = V3D::Zero();
    V3D gyro_mean = V3D::Zero();
    for (const auto &imu : m_imu_cache)
    {
        acc_mean += imu.acc;
        gyro_mean += imu.gyro;
    }
    const double inv_n = 1.0 / static_cast<double>(m_imu_cache.size());
    acc_mean *= inv_n;
    gyro_mean *= inv_n;

    // Stationarity check: reject windows with active motion so gravity direction
    // and gyro bias are never locked from dynamic acceleration/rotation.
    double acc_var_sum = 0.0;
    double gyro_var_sum = 0.0;
    for (const auto &imu : m_imu_cache)
    {
        acc_var_sum += (imu.acc - acc_mean).squaredNorm();
        gyro_var_sum += (imu.gyro - gyro_mean).squaredNorm();
    }
    const double acc_std = std::sqrt(acc_var_sum * inv_n);
    const double gyro_std = std::sqrt(gyro_var_sum * inv_n);
    if ((m_config.imu_init_acc_std_max > 0.0 && acc_std > m_config.imu_init_acc_std_max) ||
        (m_config.imu_init_gyro_std_max > 0.0 && gyro_std > m_config.imu_init_gyro_std_max))
    {
        return false;
    }

    const double acc_norm = acc_mean.norm();
    if (acc_norm < 1e-3)
        return false;

    // Calibrate gravity magnitude from static rest if physically plausible (m/s^2).
    if (acc_norm >= 9.5 && acc_norm <= 10.1)
    {
        State::gravity = acc_norm;
    }

    m_kf->x().r_il = m_config.r_il;
    m_kf->x().t_il = m_config.t_il;
    m_kf->x().bg = gyro_mean;

    if (m_config.gravity_align)
    {
        // Construct a singularity-free, zero-yaw world frame from the upright
        // LiDAR frame (avoiding the 180-deg FromTwoVectors singularity for
        // inverted IMUs such as D1-R where acc_z ~ -9.8 m/s^2):
        //   +Z_world = vertical UP (aligned with static specific force u_l = R_il^T * acc / |acc|)
        //   +X_world = horizontal projection of initial LiDAR forward axis (+X_lidar)
        //   +Y_world = +Z_world x +X_world (horizontal left)
        const V3D u_l = (m_config.r_il.transpose() * acc_mean).normalized();
        V3D x_l = V3D(1.0, 0.0, 0.0) - u_l.x() * u_l;
        if (x_l.norm() < 1e-6)
        {
            x_l = V3D(0.0, 0.0, 1.0).cross(u_l);
            if (x_l.norm() < 1e-6)
                x_l = V3D(0.0, 1.0, 0.0) - u_l.y() * u_l;
        }
        x_l.normalize();
        const V3D y_l = u_l.cross(x_l).normalized();

        M3D r_wl0;
        r_wl0.row(0) = x_l.transpose();
        r_wl0.row(1) = y_l.transpose();
        r_wl0.row(2) = u_l.transpose();

        m_kf->x().r_wi = r_wl0 * m_config.r_il.transpose();
        m_kf->x().initGravityDir(V3D(0.0, 0.0, -1.0));

        const double tilt_deg = std::acos(std::clamp(u_l.z(), -1.0, 1.0)) * 180.0 / M_PI;
        const double pitch_deg = std::asin(std::clamp(u_l.x(), -1.0, 1.0)) * 180.0 / M_PI;
        const double roll_deg = std::atan2(u_l.y(), u_l.z()) * 180.0 / M_PI;
        const V3D fwd_w = r_wl0 * V3D(1.0, 0.0, 0.0);
        std::cout << std::fixed << std::setprecision(4)
                  << "[IMU_INIT] samples=" << m_imu_cache.size()
                  << " |acc|=" << acc_norm << " (g=" << State::gravity << ")"
                  << " acc_std=" << acc_std << " gyro_std=" << gyro_std
                  << " lidar_tilt=" << std::setprecision(2) << tilt_deg
                  << "deg (roll=" << roll_deg << "deg, pitch=" << pitch_deg << "deg)"
                  << " world_fwd=(" << std::setprecision(4) << fwd_w.x() << "," << fwd_w.y() << "," << fwd_w.z() << ")"
                  << std::endl;
    }
    else
    {
        m_kf->x().initGravityDir(-acc_mean);
    }

    m_kf->P().setIdentity();
    m_kf->P().block<3, 3>(6, 6) = M3D::Identity() * 0.00001;
    m_kf->P().block<3, 3>(9, 9) = M3D::Identity() * 0.00001;
    m_kf->P().block<3, 3>(15, 15) = M3D::Identity() * 0.0001;
    m_kf->P().block<3, 3>(18, 18) = M3D::Identity() * 0.0001;

    m_last_imu = m_imu_cache.back();
    m_last_propagate_end_time = package.cloud_end_time;
    return true;
}

void IMUProcessor::undistort(SyncPackage &package)
{
    m_imu_cache.clear();
    m_imu_cache.push_back(m_last_imu);
    m_imu_cache.insert(m_imu_cache.end(), package.imus.begin(), package.imus.end());

    const double imu_time_end = m_imu_cache.back().time;

    const double cloud_time_begin = package.cloud_start_time;
    const double propagate_time_end = package.cloud_end_time;

    m_poses_cache.clear();
    m_poses_cache.emplace_back(0.0, m_last_acc, m_last_gyro, m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);

    V3D acc_val, gyro_val;
    double dt = 0.0;
    Input inp;
    inp.acc = m_imu_cache.back().acc;
    inp.gyro = m_imu_cache.back().gyro;
    for (auto it_imu = m_imu_cache.begin(); it_imu < (m_imu_cache.end() - 1); it_imu++)
    {
        IMUData &head = *it_imu;
        IMUData &tail = *(it_imu + 1);
        if (tail.time < m_last_propagate_end_time)
            continue;
        gyro_val = 0.5 * (head.gyro + tail.gyro);
        acc_val = 0.5 * (head.acc + tail.acc);

        if (head.time < m_last_propagate_end_time)
            dt = tail.time - m_last_propagate_end_time;
        else
            dt = tail.time - head.time;

        inp.acc = acc_val;
        inp.gyro = gyro_val;
        m_kf->predict(inp, dt, m_Q);

        m_last_gyro = gyro_val - m_kf->x().bg;
        m_last_acc = m_kf->x().r_wi * (acc_val - m_kf->x().ba) + m_kf->x().g;
        double offset = tail.time - cloud_time_begin;
        m_poses_cache.emplace_back(offset, m_last_acc, m_last_gyro, m_kf->x().v, m_kf->x().t_wi, m_kf->x().r_wi);
    }

    dt = propagate_time_end - imu_time_end;
    m_kf->predict(inp, dt, m_Q);
    m_last_imu = m_imu_cache.back();
    m_last_propagate_end_time = propagate_time_end;

    if (!package.cloud || package.cloud->points.empty() || m_poses_cache.size() < 2)
        return;

    M3D cur_r_wi = m_kf->x().r_wi;
    V3D cur_t_wi = m_kf->x().t_wi;
    M3D cur_r_il = m_kf->x().r_il;
    V3D cur_t_il = m_kf->x().t_il;
    auto it_pcl = package.cloud->points.end() - 1;

    for (auto it_kp = m_poses_cache.end() - 1; it_kp != m_poses_cache.begin(); it_kp--)
    {
        auto head = it_kp - 1;
        auto tail = it_kp;

        M3D imu_r_wi = head->rot;
        V3D imu_t_wi = head->trans;
        V3D imu_vel = head->vel;
        V3D imu_acc = tail->acc;
        V3D imu_gyro = tail->gyro;
        const bool is_first_seg = (head == m_poses_cache.begin());

        for (; is_first_seg || (it_pcl->curvature / double(1000) > head->offset); it_pcl--)
        {
            dt = std::max(0.0, it_pcl->curvature / double(1000) - head->offset);
            V3D point(it_pcl->x, it_pcl->y, it_pcl->z);
            M3D point_rot = imu_r_wi * Sophus::SO3d::exp(imu_gyro * dt).matrix();
            V3D point_pos = imu_t_wi + imu_vel * dt + 0.5 * imu_acc * dt * dt;
            V3D p_compensate = cur_r_il.transpose() * (cur_r_wi.transpose() * (point_rot * (cur_r_il * point + cur_t_il) + point_pos - cur_t_wi) - cur_t_il);
            it_pcl->x = p_compensate(0);
            it_pcl->y = p_compensate(1);
            it_pcl->z = p_compensate(2);
            if (it_pcl == package.cloud->points.begin())
                return;
        }
    }
}
