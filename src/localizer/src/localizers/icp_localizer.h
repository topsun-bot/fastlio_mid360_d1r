#pragma once
#include "commons.h"
#include <atomic>
#include <filesystem>
#include <string>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/gicp.h>

struct ICPConfig
{
    double refine_scan_resolution = 0.15;
    double refine_map_resolution = 0.15;
    double refine_max_corresp = 0.5;
    int refine_max_iteration = 20;

    double rough_scan_resolution = 0.30;
    double rough_map_resolution = 0.30;
    double rough_max_corresp = 1.5;
    double rough_reloc_max_corresp = 2.5;
    int rough_max_iteration = 15;

    double map_pub_resolution = 0.25;

    double inlier_dist = 0.20;
    double min_inlier_ratio = 0.45;
    double max_inlier_rmse = 0.12;
    double reloc_min_inlier_ratio = 0.45;
    double reloc_max_inlier_rmse = 0.12;

    double reloc_yaw_search_deg = 45.0;
    double reloc_yaw_step_deg = 15.0;

    double max_tracking_trans_jump = 1.5;
    double max_tracking_z_jump = 0.6;
    double max_tracking_rot_jump_deg = 15.0;
    double max_reloc_trans_jump = 4.0;
    double max_reloc_rot_jump_deg = 60.0;

    bool gravity_align_update = true;
};

struct AlignDiagnostics
{
    bool converged = false;
    double inlier_ratio = 0.0;
    double inlier_rmse = 1e9;
    double fitness_score = 1e9;
    double trans_jump = 0.0;
    double z_jump = 0.0;
    double rot_jump_deg = 0.0;
    double yaw_seed_deg = 0.0;
    double elapsed_ms = 0.0;
    std::string reject_reason;
};

class ICPLocalizer
{
public:
    explicit ICPLocalizer(const ICPConfig &config);

    bool loadMap(const std::string &path);

    bool hasMap() const { return m_map_loaded; }

    const std::string &mapPath() const { return m_pcd_path; }

    void setInput(const CloudType::ConstPtr &cloud);

    bool align(M4F &guess, bool is_reloc, AlignDiagnostics &diag, bool allow_drift_recovery = false);

    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_tgt; }
    CloudType::Ptr refineMap() { return m_refine_tgt; }
    CloudType::Ptr visMap() { return m_vis_map; }

private:
    void evaluateInliers(const CloudType::ConstPtr &aligned, double &out_ratio, double &out_rmse) const;
    bool runTwoStage(const M4F &init_guess, bool is_reloc, M4F &out_tf,
                     double &out_inl, double &out_rmse, double &out_score);

    ICPConfig m_config;
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> m_rough_gicp;
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> m_refine_gicp;
    pcl::KdTreeFLANN<PointType> m_eval_kdtree;

    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_tgt;
    CloudType::Ptr m_rough_tgt;
    CloudType::Ptr m_vis_map;

    std::string m_pcd_path;
    std::atomic<bool> m_map_loaded{false};
};
