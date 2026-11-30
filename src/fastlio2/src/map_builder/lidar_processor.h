#pragma once
#include "commons.h"
#include "ieskf.h"
#include "ikd_Tree.h"
#include "observation_sampling.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>

struct LocalMap
{
    bool initialed = false;
    BoxPointType local_map_corner;
    Vec<BoxPointType> cub_to_rm;
};

struct DegeneracyStats
{
    double lam0 = 0.0;
    double lam1 = 0.0;
    double ratio = 1.0;
    double z_eff = 0.0;
    double scale0 = 1.0;
    double scale1 = 1.0;
    int effect_num = 0;
    bool degenerate = false;
};

class LidarProcessor
{
public:
    LidarProcessor(Config &config, std::shared_ptr<IESKF> kf);

    void trimCloudMap();

    void incrCloudMap();

    void initCloudMap(PointVec &point_vec);

    void process(SyncPackage &package);

    void updateLossFunc(State &state, SharedState &share_data);

    const DegeneracyStats &lastDegeneracy() const { return m_last_degen; }

    static CloudType::Ptr transformCloud(CloudType::Ptr inp, const M3D &r, const V3D &t);
    M3D r_wl() { return m_kf->x().r_wi * m_kf->x().r_il; }
    V3D t_wl() { return m_kf->x().t_wi + m_kf->x().r_wi * m_kf->x().t_il; }

private:
    Config m_config;
    DegeneracyStats m_last_degen;
    lidar_observation_sampling::Mode m_sample_mode = lidar_observation_sampling::Mode::Normal;
    std::size_t m_sample_budget = 1500;
    LocalMap m_local_map;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<KD_TREE<PointType>> m_ikdtree;
    CloudType::Ptr m_cloud_down_lidar;
    CloudType::Ptr m_cloud_down_world;
    std::vector<unsigned char> m_point_selected_flag; // independent bytes for OpenMP writers
    std::vector<unsigned char> m_loss_sampling_mask;  // observation-only mask; never used by incrCloudMap
    CloudType::Ptr m_norm_vec;
    CloudType::Ptr m_effect_cloud_lidar;
    CloudType::Ptr m_effect_norm_vec;
    std::vector<PointVec> m_nearest_points;
    pcl::VoxelGrid<PointType> m_scan_filter;
};
