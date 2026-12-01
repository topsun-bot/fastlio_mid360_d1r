#include <algorithm>
#include <cmath>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

#include "interface/srv/is_valid.hpp"
#include "interface/srv/relocalize.hpp"
#include "localizers/commons.h"
#include "localizers/icp_localizer.h"

using namespace std::chrono_literals;

namespace
{
double stampToSec(const builtin_interfaces::msg::Time &t)
{
    return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9;
}

double yawFromQuat(const geometry_msgs::msg::Quaternion &q_msg)
{
    const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
    const M3D r = q.normalized().toRotationMatrix();
    return std::atan2(r(1, 0), r(0, 0));
}
} // namespace

struct NodeConfig
{
    std::string cloud_topic = "/fastlio2/body_cloud";
    std::string odom_topic = "/fastlio2/lio_odom";
    std::string initialpose_topic = "/initialpose";
    std::string map_frame = "map";
    std::string local_frame = "odom";
    std::string body_frame = "body";
    double update_hz = 1.0;
    int scan_accumulate_frames = 3;
    double offset_smooth_alpha = 0.6;
    double path_min_dist = 0.2;
    bool upright_initial_pose = true;
    M3D sensor_r_il = M3D::Identity();
    double initial_z = 0.0;
};

struct RelocRequestPose
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
};

struct BufferedBodyScan
{
    M3D r_local = M3D::Identity();
    V3D t_local = V3D::Zero();
    CloudType::Ptr cloud;
};

struct NodeState
{
    std::mutex message_mutex;
    std::mutex offset_mutex;
    std::mutex reloc_mutex;
    std::mutex path_mutex;

    bool message_received = false;
    builtin_interfaces::msg::Time last_message_time;
    double last_message_sec = -1.0;
    M3D last_r = M3D::Identity();
    V3D last_t = V3D::Zero();
    V3D last_linear_vel = V3D::Zero();
    std::deque<BufferedBodyScan> scan_window;

    M3D offset_r = M3D::Identity();
    V3D offset_t = V3D::Zero();

    bool reloc_pending = false;
    bool localize_success = false;
    RelocRequestPose reloc_pose;

    double last_align_sec = -1e9;
    V3D last_path_pt = V3D(1e9, 1e9, 1e9);
    nav_msgs::msg::Path path;
};

class LocalizerNode : public rclcpp::Node
{
public:
    LocalizerNode() : Node("localizer_node")
    {
        RCLCPP_INFO(this->get_logger(), "Localizer Node Started");
        loadParameters();

        m_localizer = std::make_shared<ICPLocalizer>(m_localizer_config);

        m_io_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_align_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        rclcpp::SubscriptionOptions io_sub_opts;
        io_sub_opts.callback_group = m_io_group;

        rclcpp::QoS sync_qos(100);
        sync_qos.reliable();
        m_cloud_sub.subscribe(this, m_config.cloud_topic, sync_qos.get_rmw_qos_profile(), io_sub_opts);
        m_odom_sub.subscribe(this, m_config.odom_topic, sync_qos.get_rmw_qos_profile(), io_sub_opts);

        using ExactPolicy = message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;
        m_sync = std::make_shared<message_filters::Synchronizer<ExactPolicy>>(ExactPolicy(200), m_cloud_sub, m_odom_sub);
        m_sync->registerCallback(std::bind(&LocalizerNode::syncCB, this, std::placeholders::_1, std::placeholders::_2));

        m_initpose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            m_config.initialpose_topic, rclcpp::QoS(10),
            std::bind(&LocalizerNode::initialPoseCB, this, std::placeholders::_1), io_sub_opts);

        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        rclcpp::QoS map_qos(1);
        map_qos.reliable().transient_local();
        m_map_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", map_qos);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("odom", 100);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("path", 10);

        m_state.path.header.frame_id = m_config.map_frame;

        m_reloc_srv = this->create_service<interface::srv::Relocalize>(
            "relocalize",
            std::bind(&LocalizerNode::relocCB, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, m_align_group);

        m_reloc_check_srv = this->create_service<interface::srv::IsValid>(
            "relocalize_check",
            std::bind(&LocalizerNode::relocCheckCB, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, m_io_group);

        // Optional startup map load and auto-relocalization.
        if (!m_startup_map_path.empty())
        {
            std::lock_guard<std::mutex> lk(m_align_mutex);
            if (m_localizer->loadMap(m_startup_map_path))
            {
                RCLCPP_INFO(this->get_logger(),
                            "Loaded startup map: %s (rough=%zu refine=%zu vis=%zu pts)",
                            m_startup_map_path.c_str(),
                            m_localizer->roughMap()->size(),
                            m_localizer->refineMap()->size(),
                            m_localizer->visMap()->size());
                publishMapCloudOnce();
                if (m_auto_relocalize)
                {
                    std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
                    m_state.reloc_pose = m_startup_init_pose;
                    m_state.reloc_pending = true;
                    m_state.localize_success = false;
                    RCLCPP_INFO(this->get_logger(),
                                "Auto-relocalize armed at (x=%.2f, y=%.2f, z=%.2f, yaw=%.1fdeg)",
                                m_startup_init_pose.x, m_startup_init_pose.y,
                                m_startup_init_pose.z, m_startup_init_pose.yaw * 180.0 / M_PI);
                }
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Failed to load startup map: %s", m_startup_map_path.c_str());
            }
        }

        m_align_timer = this->create_wall_timer(
            100ms, std::bind(&LocalizerNode::alignTimerCB, this), m_align_group);
    }

    ~LocalizerNode()
    {
        if (m_align_attempts > 0)
        {
            const double ok_pct = 100.0 * static_cast<double>(m_align_accepted) / static_cast<double>(m_align_attempts);
            const double mean_inl = m_align_accepted > 0 ? (100.0 * m_sum_inlier_ratio / m_align_accepted) : 0.0;
            const double mean_rmse = m_align_accepted > 0 ? (m_sum_inlier_rmse / m_align_accepted) : 0.0;
            const double mean_ms = m_sum_elapsed_ms / static_cast<double>(m_align_attempts);
            RCLCPP_INFO(this->get_logger(),
                        "[LOCALIZER_SUMMARY] attempts=%zu accepted=%zu(%.1f%%) mean_inl=%.1f%% mean_rmse=%.3fm mean_time=%.1fms localized=%s",
                        m_align_attempts, m_align_accepted, ok_pct, mean_inl, mean_rmse, mean_ms,
                        m_state.localize_success ? "true" : "false");
        }
    }

private:
    void loadParameters()
    {
        this->declare_parameter<std::string>("config_path", "");
        this->declare_parameter<std::string>("map_path", "");
        this->declare_parameter<bool>("auto_relocalize", false);
        this->declare_parameter<double>("init_x", 0.0);
        this->declare_parameter<double>("init_y", 0.0);
        this->declare_parameter<double>("init_z", 0.0);
        this->declare_parameter<double>("init_yaw", 0.0);
        this->declare_parameter<double>("init_pitch", 0.0);
        this->declare_parameter<double>("init_roll", 0.0);
        this->declare_parameter<double>("initial_z", 0.0);

        const std::string config_path = this->get_parameter("config_path").as_string();
        m_startup_map_path = this->get_parameter("map_path").as_string();
        m_auto_relocalize = this->get_parameter("auto_relocalize").as_bool();
        m_startup_init_pose.x = this->get_parameter("init_x").as_double();
        m_startup_init_pose.y = this->get_parameter("init_y").as_double();
        m_startup_init_pose.z = this->get_parameter("init_z").as_double();
        m_startup_init_pose.yaw = this->get_parameter("init_yaw").as_double();
        m_startup_init_pose.pitch = this->get_parameter("init_pitch").as_double();
        m_startup_init_pose.roll = this->get_parameter("init_roll").as_double();
        m_config.initial_z = this->get_parameter("initial_z").as_double();

        if (config_path.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Empty config_path; using default localizer parameters");
            return;
        }
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE: %s", config_path.c_str());
            return;
        }
        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_config.cloud_topic = config["cloud_topic"].as<std::string>(m_config.cloud_topic);
        m_config.odom_topic = config["odom_topic"].as<std::string>(m_config.odom_topic);
        m_config.initialpose_topic = config["initialpose_topic"].as<std::string>(m_config.initialpose_topic);
        m_config.map_frame = config["map_frame"].as<std::string>(m_config.map_frame);
        m_config.local_frame = config["local_frame"].as<std::string>(m_config.local_frame);
        m_config.body_frame = config["body_frame"].as<std::string>(m_config.body_frame);
        m_config.update_hz = std::max(0.1, config["update_hz"].as<double>(m_config.update_hz));
        m_config.scan_accumulate_frames = std::max(1, config["scan_accumulate_frames"].as<int>(m_config.scan_accumulate_frames));
        m_config.offset_smooth_alpha = std::clamp(config["offset_smooth_alpha"].as<double>(m_config.offset_smooth_alpha), 0.05, 1.0);
        m_config.path_min_dist = std::max(0.0, config["path_min_dist"].as<double>(m_config.path_min_dist));
        m_config.upright_initial_pose = config["upright_initial_pose"].as<bool>(m_config.upright_initial_pose);
        if (config["initial_z"] && std::fabs(m_config.initial_z) < 1e-9)
            m_config.initial_z = config["initial_z"].as<double>(0.0);

        if (config["sensor_r_il"])
        {
            const auto r = config["sensor_r_il"].as<std::vector<double>>();
            if (r.size() == 9)
            {
                m_config.sensor_r_il << r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8];
                if (m_config.sensor_r_il.determinant() > 0.0 &&
                    (m_config.sensor_r_il.transpose() * m_config.sensor_r_il - M3D::Identity()).norm() < 1e-3)
                {
                    Eigen::JacobiSVD<M3D> svd(m_config.sensor_r_il, Eigen::ComputeFullU | Eigen::ComputeFullV);
                    m_config.sensor_r_il = svd.matrixU() * svd.matrixV().transpose();
                }
            }
        }

        auto &ic = m_localizer_config;
        ic.rough_scan_resolution = config["rough_scan_resolution"].as<double>(ic.rough_scan_resolution);
        ic.rough_map_resolution = config["rough_map_resolution"].as<double>(ic.rough_map_resolution);
        ic.rough_max_corresp = config["rough_max_corresp"].as<double>(ic.rough_max_corresp);
        ic.rough_reloc_max_corresp = config["rough_reloc_max_corresp"].as<double>(ic.rough_reloc_max_corresp);
        ic.rough_max_iteration = config["rough_max_iteration"].as<int>(ic.rough_max_iteration);

        ic.refine_scan_resolution = config["refine_scan_resolution"].as<double>(ic.refine_scan_resolution);
        ic.refine_map_resolution = config["refine_map_resolution"].as<double>(ic.refine_map_resolution);
        ic.refine_max_corresp = config["refine_max_corresp"].as<double>(ic.refine_max_corresp);
        ic.refine_max_iteration = config["refine_max_iteration"].as<int>(ic.refine_max_iteration);

        ic.map_pub_resolution = config["map_pub_resolution"].as<double>(ic.map_pub_resolution);

        ic.inlier_dist = config["inlier_dist"].as<double>(ic.inlier_dist);
        ic.min_inlier_ratio = config["min_inlier_ratio"].as<double>(ic.min_inlier_ratio);
        ic.max_inlier_rmse = config["max_inlier_rmse"].as<double>(ic.max_inlier_rmse);
        ic.reloc_min_inlier_ratio = config["reloc_min_inlier_ratio"].as<double>(ic.reloc_min_inlier_ratio);
        ic.reloc_max_inlier_rmse = config["reloc_max_inlier_rmse"].as<double>(ic.reloc_max_inlier_rmse);

        ic.reloc_yaw_search_deg = config["reloc_yaw_search_deg"].as<double>(ic.reloc_yaw_search_deg);
        ic.reloc_yaw_step_deg = config["reloc_yaw_step_deg"].as<double>(ic.reloc_yaw_step_deg);

        ic.max_tracking_trans_jump = config["max_tracking_trans_jump"].as<double>(ic.max_tracking_trans_jump);
        ic.max_tracking_z_jump = config["max_tracking_z_jump"].as<double>(ic.max_tracking_z_jump);
        ic.max_tracking_rot_jump_deg = config["max_tracking_rot_jump_deg"].as<double>(ic.max_tracking_rot_jump_deg);
        ic.max_reloc_trans_jump = config["max_reloc_trans_jump"].as<double>(ic.max_reloc_trans_jump);
        ic.max_reloc_rot_jump_deg = config["max_reloc_rot_jump_deg"].as<double>(ic.max_reloc_rot_jump_deg);

        ic.gravity_align_update = config["gravity_align_update"].as<bool>(ic.gravity_align_update);

        RCLCPP_INFO(this->get_logger(),
                    "Localizer config: update_hz=%.1f accum=%d map_res=(%.2f,%.2f) inl>=%.2f rmse<=%.2fm grav4dof=%s upright_init=%s",
                    m_config.update_hz, m_config.scan_accumulate_frames,
                    ic.rough_map_resolution, ic.refine_map_resolution,
                    ic.min_inlier_ratio, ic.max_inlier_rmse,
                    ic.gravity_align_update ? "true" : "false",
                    m_config.upright_initial_pose ? "true" : "false");
    }

    M4F buildRelocGuess(const RelocRequestPose &req, const M3D &cur_local_r) const
    {
        const M3D r_user =
            (Eigen::AngleAxisd(req.yaw, V3D::UnitZ()) *
             Eigen::AngleAxisd(req.pitch, V3D::UnitY()) *
             Eigen::AngleAxisd(req.roll, V3D::UnitX()))
                .toRotationMatrix();

        M3D r_guess = r_user;
        if (m_config.upright_initial_pose)
        {
            // Remove current odom yaw from LIO body attitude while keeping real gravity tilt & IMU
            // mounting orientation (handles both upright MID-360 and inverted D1-R transparently).
            const V3D fwd_odom = cur_local_r * m_config.sensor_r_il.col(0);
            const double yaw_odom = std::atan2(fwd_odom.y(), fwd_odom.x());
            const M3D r_upright_body = Eigen::AngleAxisd(-yaw_odom, V3D::UnitZ()).toRotationMatrix() * cur_local_r;
            r_guess = r_user * r_upright_body;
        }

        M4F guess = M4F::Identity();
        guess.block<3, 3>(0, 0) = r_guess.cast<float>();
        guess.block<3, 1>(0, 3) = V3F(static_cast<float>(req.x),
                                      static_cast<float>(req.y),
                                      static_cast<float>(req.z));
        return guess;
    }

    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg,
                const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        CloudType::Ptr scan(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *scan);

        const M3D r_local = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w,
                                               odom_msg->pose.pose.orientation.x,
                                               odom_msg->pose.pose.orientation.y,
                                               odom_msg->pose.pose.orientation.z)
                                .normalized()
                                .toRotationMatrix();
        const V3D t_local(odom_msg->pose.pose.position.x,
                          odom_msg->pose.pose.position.y,
                          odom_msg->pose.pose.position.z);
        const V3D v_local(odom_msg->twist.twist.linear.x,
                          odom_msg->twist.twist.linear.y,
                          odom_msg->twist.twist.linear.z);
        const double msg_sec = stampToSec(cloud_msg->header.stamp);

        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (!m_state.message_received)
            {
                m_state.message_received = true;
                if (!odom_msg->header.frame_id.empty())
                    m_config.local_frame = odom_msg->header.frame_id;
                if (!odom_msg->child_frame_id.empty())
                    m_config.body_frame = odom_msg->child_frame_id;
            }
            m_state.last_r = r_local;
            m_state.last_t = t_local;
            m_state.last_linear_vel = v_local;
            m_state.last_message_time = cloud_msg->header.stamp;
            m_state.last_message_sec = msg_sec;

            m_state.scan_window.push_back(BufferedBodyScan{r_local, t_local, scan});
            while (static_cast<int>(m_state.scan_window.size()) > m_config.scan_accumulate_frames)
                m_state.scan_window.pop_front();
        }

        M3D off_r;
        V3D off_t;
        {
            std::lock_guard<std::mutex> lk(m_state.offset_mutex);
            off_r = m_state.offset_r;
            off_t = m_state.offset_t;
        }
        bool is_localized = false;
        {
            std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
            is_localized = m_state.localize_success;
        }

        const builtin_interfaces::msg::Time stamp = cloud_msg->header.stamp;
        sendBroadCastTF(stamp, off_r, off_t);
        publishGlobalOdomAndPath(stamp, off_r * r_local, off_r * t_local + off_t, v_local, is_localized);
    }

    void initialPoseCB(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
    {
        if (!m_localizer->hasMap())
        {
            RCLCPP_WARN(this->get_logger(), "Received /initialpose but no map is loaded yet");
            return;
        }

        double z_use = m_config.initial_z;
        {
            std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
            if (m_state.localize_success)
            {
                std::lock_guard<std::mutex> mlk(m_state.message_mutex);
                std::lock_guard<std::mutex> olk(m_state.offset_mutex);
                if (m_state.message_received)
                    z_use = (m_state.offset_r * m_state.last_t + m_state.offset_t).z();
            }
            if (std::fabs(msg->pose.pose.position.z) > 1e-4)
                z_use = msg->pose.pose.position.z;

            m_state.reloc_pose.x = msg->pose.pose.position.x;
            m_state.reloc_pose.y = msg->pose.pose.position.y;
            m_state.reloc_pose.z = z_use;
            m_state.reloc_pose.yaw = yawFromQuat(msg->pose.pose.orientation);
            m_state.reloc_pose.pitch = 0.0;
            m_state.reloc_pose.roll = 0.0;
            m_state.reloc_pending = true;
            m_state.localize_success = false;
        }

        RCLCPP_INFO(this->get_logger(),
                    "Received /initialpose -> arming relocalization at (x=%.2f, y=%.2f, z=%.2f, yaw=%.1fdeg)",
                    msg->pose.pose.position.x, msg->pose.pose.position.y, z_use,
                    yawFromQuat(msg->pose.pose.orientation) * 180.0 / M_PI);
    }

    void alignTimerCB()
    {
        if (!m_localizer->hasMap())
            return;

        bool reloc_pending = false;
        bool localized = false;
        RelocRequestPose req_pose;
        {
            std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
            reloc_pending = m_state.reloc_pending;
            localized = m_state.localize_success;
            req_pose = m_state.reloc_pose;
        }
        if (!reloc_pending && !localized)
            return;

        M3D cur_local_r;
        V3D cur_local_t;
        double cur_sec = -1.0;
        builtin_interfaces::msg::Time cur_stamp;
        std::vector<BufferedBodyScan> window_copy;
        {
            std::lock_guard<std::mutex> mlk(m_state.message_mutex);
            if (!m_state.message_received || m_state.scan_window.empty())
                return;
            cur_sec = m_state.last_message_sec;
            if (!reloc_pending && std::fabs(cur_sec - m_state.last_align_sec) < (1.0 / m_config.update_hz))
                return;
            if (std::fabs(cur_sec - m_state.last_align_sec) < 1e-6)
                return;
            cur_local_r = m_state.last_r;
            cur_local_t = m_state.last_t;
            cur_stamp = m_state.last_message_time;
            window_copy.assign(m_state.scan_window.begin(), m_state.scan_window.end());
        }

        // Fuse recent body scans into the latest scan's body frame.
        CloudType::Ptr fused_body(new CloudType);
        if (window_copy.size() == 1)
        {
            fused_body = window_copy.back().cloud;
        }
        else
        {
            const M3D r_inv = cur_local_r.transpose();
            for (const auto &item : window_copy)
            {
                if (!item.cloud || item.cloud->empty())
                    continue;
                const M3D r_rel = r_inv * item.r_local;
                const V3D t_rel = r_inv * (item.t_local - cur_local_t);
                CloudType::Ptr transformed(new CloudType);
                pcl::transformPointCloud(*item.cloud, *transformed, t_rel, Eigen::Quaterniond(r_rel));
                *fused_body += *transformed;
            }
        }
        if (!fused_body || fused_body->size() < 30)
            return;

        M4F initial_guess = M4F::Identity();
        if (reloc_pending)
        {
            initial_guess = buildRelocGuess(req_pose, cur_local_r);
        }
        else
        {
            std::lock_guard<std::mutex> olk(m_state.offset_mutex);
            initial_guess.block<3, 3>(0, 0) = (m_state.offset_r * cur_local_r).cast<float>();
            initial_guess.block<3, 1>(0, 3) = (m_state.offset_r * cur_local_t + m_state.offset_t).cast<float>();
        }

        AlignDiagnostics diag;
        bool ok = false;
        const bool allow_drift_recovery = (!reloc_pending && m_consecutive_rejects >= 3);
        {
            std::lock_guard<std::mutex> alk(m_align_mutex);
            m_localizer->setInput(fused_body);
            ok = m_localizer->align(initial_guess, reloc_pending, diag, allow_drift_recovery);
        }

        m_state.last_align_sec = cur_sec;
        ++m_align_attempts;
        m_sum_elapsed_ms += diag.elapsed_ms;

        if (ok)
        {
            m_consecutive_rejects = 0;
            ++m_align_accepted;
            m_sum_inlier_ratio += diag.inlier_ratio;
            m_sum_inlier_rmse += diag.inlier_rmse;

            const M3D map_body_r = initial_guess.block<3, 3>(0, 0).cast<double>();
            const V3D map_body_t = initial_guess.block<3, 1>(0, 3).cast<double>();
            const M3D new_off_r = map_body_r * cur_local_r.transpose();
            const V3D new_off_t = map_body_t - new_off_r * cur_local_t;

            M3D pub_off_r = new_off_r;
            V3D pub_off_t = new_off_t;
            {
                std::lock_guard<std::mutex> olk(m_state.offset_mutex);
                if (reloc_pending || m_config.offset_smooth_alpha >= 0.999)
                {
                    m_state.offset_r = new_off_r;
                    m_state.offset_t = new_off_t;
                }
                else
                {
                    const double a = m_config.offset_smooth_alpha;
                    const Eigen::Quaterniond q_old(m_state.offset_r);
                    const Eigen::Quaterniond q_new(new_off_r);
                    m_state.offset_r = q_old.slerp(a, q_new).toRotationMatrix();
                    m_state.offset_t = (1.0 - a) * m_state.offset_t + a * new_off_t;
                }
                pub_off_r = m_state.offset_r;
                pub_off_t = m_state.offset_t;
            }

            if (reloc_pending)
            {
                {
                    std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
                    m_state.localize_success = true;
                    m_state.reloc_pending = false;
                }
                {
                    std::lock_guard<std::mutex> plk(m_state.path_mutex);
                    m_state.path.poses.clear();
                    m_state.last_path_pt = V3D(1e9, 1e9, 1e9);
                }
                RCLCPP_INFO(this->get_logger(),
                            "[RELOC_OK] pos=(%+.2f,%+.2f,%+.2f) inl=%.1f%% rmse=%.3fm seed_yaw=%+.0fdeg jump=(%.2fm,%.1fdeg) time=%.1fms",
                            map_body_t.x(), map_body_t.y(), map_body_t.z(),
                            diag.inlier_ratio * 100.0, diag.inlier_rmse, diag.yaw_seed_deg,
                            diag.trans_jump, diag.rot_jump_deg, diag.elapsed_ms);
            }
            else if (m_align_accepted % 10 == 0)
            {
                RCLCPP_INFO(this->get_logger(),
                            "[LOC_TRACK] #%zu pos=(%+.2f,%+.2f,%+.2f) inl=%.1f%% rmse=%.3fm d=(%.2fm,%.2fdeg) time=%.1fms",
                            m_align_accepted, map_body_t.x(), map_body_t.y(), map_body_t.z(),
                            diag.inlier_ratio * 100.0, diag.inlier_rmse,
                            diag.trans_jump, diag.rot_jump_deg, diag.elapsed_ms);
            }
            sendBroadCastTF(cur_stamp, pub_off_r, pub_off_t);
        }
        else
        {
            ++m_consecutive_rejects;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "[%s_REJECT] reason=%s inl=%.1f%% rmse=%.3fm jump=(%.2fm,%.1fdeg) time=%.1fms",
                                 reloc_pending ? "RELOC" : "LOC",
                                 diag.reject_reason.c_str(),
                                 diag.inlier_ratio * 100.0, diag.inlier_rmse,
                                 diag.trans_jump, diag.rot_jump_deg, diag.elapsed_ms);
        }
    }

    void sendBroadCastTF(const builtin_interfaces::msg::Time &time, const M3D &off_r, const V3D &off_t)
    {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.frame_id = m_config.map_frame;
        tf_msg.child_frame_id = m_config.local_frame;
        tf_msg.header.stamp = time;
        const Eigen::Quaterniond q(off_r);
        tf_msg.transform.translation.x = off_t.x();
        tf_msg.transform.translation.y = off_t.y();
        tf_msg.transform.translation.z = off_t.z();
        tf_msg.transform.rotation.x = q.x();
        tf_msg.transform.rotation.y = q.y();
        tf_msg.transform.rotation.z = q.z();
        tf_msg.transform.rotation.w = q.w();
        m_tf_broadcaster->sendTransform(tf_msg);
    }

    void publishGlobalOdomAndPath(const builtin_interfaces::msg::Time &time,
                                  const M3D &map_body_r, const V3D &map_body_t,
                                  const V3D &body_vel, bool is_localized)
    {
        const Eigen::Quaterniond q(map_body_r);

        if (m_odom_pub->get_subscription_count() > 0)
        {
            nav_msgs::msg::Odometry odom;
            odom.header.frame_id = m_config.map_frame;
            odom.header.stamp = time;
            odom.child_frame_id = m_config.body_frame;
            odom.pose.pose.position.x = map_body_t.x();
            odom.pose.pose.position.y = map_body_t.y();
            odom.pose.pose.position.z = map_body_t.z();
            odom.pose.pose.orientation.x = q.x();
            odom.pose.pose.orientation.y = q.y();
            odom.pose.pose.orientation.z = q.z();
            odom.pose.pose.orientation.w = q.w();
            odom.twist.twist.linear.x = body_vel.x();
            odom.twist.twist.linear.y = body_vel.y();
            odom.twist.twist.linear.z = body_vel.z();
            m_odom_pub->publish(odom);
        }

        if (is_localized)
        {
            std::lock_guard<std::mutex> plk(m_state.path_mutex);
            if ((map_body_t - m_state.last_path_pt).norm() >= m_config.path_min_dist)
            {
                geometry_msgs::msg::PoseStamped ps;
                ps.header.frame_id = m_config.map_frame;
                ps.header.stamp = time;
                ps.pose.position.x = map_body_t.x();
                ps.pose.position.y = map_body_t.y();
                ps.pose.position.z = map_body_t.z();
                ps.pose.orientation.x = q.x();
                ps.pose.orientation.y = q.y();
                ps.pose.orientation.z = q.z();
                ps.pose.orientation.w = q.w();
                m_state.path.header.stamp = time;
                m_state.path.poses.push_back(ps);
                m_state.last_path_pt = map_body_t;
                if (m_path_pub->get_subscription_count() > 0)
                    m_path_pub->publish(m_state.path);
            }
        }
    }

    void publishMapCloudOnce()
    {
        CloudType::Ptr vis_map = m_localizer->visMap();
        if (!vis_map || vis_map->empty())
            return;
        sensor_msgs::msg::PointCloud2 map_msg;
        pcl::toROSMsg(*vis_map, map_msg);
        map_msg.header.frame_id = m_config.map_frame;
        map_msg.header.stamp = this->get_clock()->now();
        m_map_cloud_pub->publish(map_msg);
    }

    void relocCB(const std::shared_ptr<interface::srv::Relocalize::Request> request,
                 std::shared_ptr<interface::srv::Relocalize::Response> response)
    {
        std::string pcd_path = request->pcd_path;
        if (pcd_path.empty())
            pcd_path = m_localizer->mapPath();

        if (pcd_path.empty() || !std::filesystem::exists(pcd_path))
        {
            response->success = false;
            response->message = "pcd file not found: " + pcd_path;
            return;
        }

        {
            std::lock_guard<std::mutex> alk(m_align_mutex);
            const bool is_new_map = (!m_localizer->hasMap() || pcd_path != m_localizer->mapPath());
            if (!m_localizer->loadMap(pcd_path))
            {
                response->success = false;
                response->message = "load map failed: " + pcd_path;
                return;
            }
            if (is_new_map)
            {
                RCLCPP_INFO(this->get_logger(),
                            "Loaded map via /relocalize: %s (rough=%zu refine=%zu pts)",
                            pcd_path.c_str(), m_localizer->roughMap()->size(), m_localizer->refineMap()->size());
                publishMapCloudOnce();
            }
        }

        {
            std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
            m_state.reloc_pose.x = request->x;
            m_state.reloc_pose.y = request->y;
            m_state.reloc_pose.z = request->z;
            m_state.reloc_pose.yaw = request->yaw;
            m_state.reloc_pose.pitch = request->pitch;
            m_state.reloc_pose.roll = request->roll;
            m_state.reloc_pending = true;
            m_state.localize_success = false;
        }

        RCLCPP_INFO(this->get_logger(),
                    "Relocalize service accepted: map=%s guess=(x=%.2f, y=%.2f, z=%.2f, yaw=%.1fdeg)",
                    pcd_path.c_str(), request->x, request->y, request->z, request->yaw * 180.0 / M_PI);
        response->success = true;
        response->message = "relocalize armed";
    }

    void relocCheckCB(const std::shared_ptr<interface::srv::IsValid::Request> request,
                      std::shared_ptr<interface::srv::IsValid::Response> response)
    {
        if (request->code == 1)
        {
            response->valid = true;
            return;
        }
        std::lock_guard<std::mutex> rlk(m_state.reloc_mutex);
        response->valid = m_state.localize_success;
    }

    NodeConfig m_config;
    ICPConfig m_localizer_config;
    NodeState m_state;

    std::string m_startup_map_path;
    bool m_auto_relocalize = false;
    RelocRequestPose m_startup_init_pose;

    std::mutex m_align_mutex;
    std::shared_ptr<ICPLocalizer> m_localizer;

    rclcpp::CallbackGroup::SharedPtr m_io_group;
    rclcpp::CallbackGroup::SharedPtr m_align_group;

    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    std::shared_ptr<message_filters::Synchronizer<
        message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>
        m_sync;

    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_initpose_sub;
    rclcpp::TimerBase::SharedPtr m_align_timer;

    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;

    rclcpp::Service<interface::srv::Relocalize>::SharedPtr m_reloc_srv;
    rclcpp::Service<interface::srv::IsValid>::SharedPtr m_reloc_check_srv;

    size_t m_align_attempts = 0;
    size_t m_align_accepted = 0;
    size_t m_consecutive_rejects = 0;
    double m_sum_inlier_ratio = 0.0;
    double m_sum_inlier_rmse = 0.0;
    double m_sum_elapsed_ms = 0.0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LocalizerNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
