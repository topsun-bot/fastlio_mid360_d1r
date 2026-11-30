#pragma once
#include "commons.h"
#include "directional_covariance.h"
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <string>

struct KeyPoseWithCloud
{
    M3D r_local;
    V3D t_local;
    M3D r_global;
    V3D t_global;
    double time = 0.0;
    double cum_dist = 0.0;
    CloudType::Ptr body_cloud;
};

struct LoopPair
{
    size_t source_id;
    size_t target_id;
    M3D r_offset;
    V3D t_offset;
    double score = 0.0;
    double inlier_ratio = 0.0;
    double inlier_rmse = 0.0;
    double icp_ms = 0.0;
    V3D coarse_shift = V3D::Zero();
    V3D corr_shift = V3D::Zero();
    double corr_rot_deg = 0.0;
    double corr_yaw_deg = 0.0;
    directional_covariance::Diagnostics cov_diag;
    Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
};

struct Config
{
    double key_pose_delta_deg = 10.0;
    double key_pose_delta_trans = 0.5;
    double loop_search_radius = 3.0;
    double loop_max_z_dist = -1.0;
    double loop_time_tresh = 60.0;
    double loop_min_travel_dist = 20.0;
    int loop_submap_half_range = 5;
    int loop_source_half_range = 3;
    double submap_resolution = 0.15;
    double min_loop_detect_duration = 5.0;
    bool loop_retry_candidates = true;
    int loop_max_candidates = 4;

    bool loop_coarse_seed_enabled = true;
    double loop_coarse_max_shift = 2.4;
    double loop_coarse_min_inlier_ratio = -1.0;
    double loop_inlier_dist = 0.15;
    double loop_inlier_ratio_tresh = 0.50;
    double loop_inlier_rmse_tresh = 0.08;

    double odom_rot_std = 0.005;
    double odom_rp_std = -1.0;
    double odom_xy_std = 0.025;
    double odom_z_std = 0.015;
    bool loop_gravity_align = false;
    bool loop_robust_kernel = true;
    double loop_robust_delta = 3.0;

    bool loop_view_gate_enabled = true;
    double loop_view_min_fraction = 0.5;
    double loop_view_max_axis_angle_deg = 95.0;
    double view_horizontal_fov_deg = 140.0;
    double view_vertical_fov_deg = 100.0;
    double view_min_range_m = 0.1;
    double view_max_range_m = 50.0;
    M3D view_r_il = M3D::Identity();
    V3D view_t_il = V3D::Zero();
};

struct ViewGateResult
{
    bool pass = false;
    std::string reason = "invalid";
    int first = -1, last = -1;
    size_t finite_source_points = 0, inside_points = 0;
    double fraction = 0.0, axis_angle_deg = 0.0;
};

class SimplePGO
{
public:
    SimplePGO(const Config &config);

    bool isKeyPose(const PoseWithTime &pose);
    bool addKeyPose(const CloudWithPose &cloud_with_pose);
    bool hasLoop() const { return !m_cache_pairs.empty(); }
    void searchForLoopPairs();
    ViewGateResult evaluateViewCandidate(int target_idx) const;
    void smoothAndUpdate();

    CloudType::Ptr getSubMap(int idx, int half_range, double resolution);
    std::vector<std::pair<size_t, size_t>> &historyPairs() { return m_history_pairs; }
    std::vector<KeyPoseWithCloud> &keyPoses() { return m_key_poses; }
    const std::vector<LoopPair> &pendingPairs() const { return m_cache_pairs; }
    const Config &config() const { return m_config; }

    M3D offsetR() const { return m_r_offset; }
    V3D offsetT() const { return m_t_offset; }

private:
    V3D findCoarseSeed(const CloudType::ConstPtr &source_cloud, const CloudType::ConstPtr &target_cloud, bool search_xy = true) const;
    void evaluateInliers(const CloudType::ConstPtr &aligned, const CloudType::ConstPtr &target,
                         double max_dist, double &out_ratio, double &out_rmse) const;

    Config m_config;
    std::vector<KeyPoseWithCloud> m_key_poses;
    std::vector<std::pair<size_t, size_t>> m_history_pairs;
    int m_last_loop_weak_axes = 99;
    std::vector<LoopPair> m_cache_pairs;
    M3D m_r_offset;
    V3D m_t_offset;
    std::shared_ptr<gtsam::ISAM2> m_isam2;
    gtsam::Values m_initial_values;
    gtsam::NonlinearFactorGraph m_graph;
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> m_gicp;
};
