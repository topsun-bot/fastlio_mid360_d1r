#pragma once
#include "commons.h"
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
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
    double time;
    CloudType::Ptr body_cloud;
};

struct LoopPair
{
    size_t source_id;
    size_t target_id;
    M3D r_offset;
    V3D t_offset;
    double score;
    bool has_covariance = false;
    Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
};

struct Config
{
    double key_pose_delta_deg = 10.0;
    double key_pose_delta_trans = 0.5;
    double loop_search_radius = 3.0;
    double loop_time_tresh = 60.0;
    double loop_score_tresh = 0.15;
    int loop_submap_half_range = 5;
    double submap_resolution = 0.1;
    double min_loop_detect_duration = 5.0;
    bool loop_retry_candidates = true;
    std::string loop_direction_mode = "weak100";
    bool loop_view_gate_enabled = true;
    double loop_view_min_fraction = 0.5;
    double loop_view_max_axis_angle_deg = 90.0;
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
    Config m_config;
    bool m_use_directional_cov = true;
    std::vector<KeyPoseWithCloud> m_key_poses;
    std::vector<std::pair<size_t, size_t>> m_history_pairs;
    std::vector<LoopPair> m_cache_pairs;
    M3D m_r_offset;
    V3D m_t_offset;
    std::shared_ptr<gtsam::ISAM2> m_isam2;
    gtsam::Values m_initial_values;
    gtsam::NonlinearFactorGraph m_graph;
    pcl::IterativeClosestPoint<PointType, PointType> m_icp;
};
