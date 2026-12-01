#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/exact_time.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <queue>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include "pgos/commons.h"
#include "pgos/simple_pgo.h"
#include "interface/srv/save_maps.hpp"
#include <pcl/io/io.h>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

struct NodeConfig
{
    std::string cloud_topic = "/lio/body_cloud";
    std::string odom_topic = "/lio/odom";
    std::string map_frame = "map";
    std::string local_frame = "lidar";
};

struct NodeState
{
    std::mutex message_mutex;
    std::queue<CloudWithPose> cloud_buffer;
    double last_message_time = -1.0;
};

class PGONode : public rclcpp::Node
{
public:
    PGONode() : Node("pgo_node")
    {
        RCLCPP_INFO(this->get_logger(), "PGO node started");
        loadParameters();
        m_pgo = std::make_shared<SimplePGO>(m_pgo_config);

        // Isolate sensor ingestion (syncCB) from heavy PGO/GICP/saveMaps work so callbacks never stall each other.
        m_io_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_pgo_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions io_sub_opts;
        io_sub_opts.callback_group = m_io_group;

        rclcpp::QoS qos = rclcpp::QoS(1000);
        m_cloud_sub.subscribe(this, m_node_config.cloud_topic, qos.get_rmw_qos_profile(), io_sub_opts);
        m_odom_sub.subscribe(this, m_node_config.odom_topic, qos.get_rmw_qos_profile(), io_sub_opts);
        m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/pgo/loop_markers", 10000);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(
            message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(1000),
            m_cloud_sub, m_odom_sub);
        m_sync->registerCallback(std::bind(&PGONode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        m_timer = this->create_wall_timer(50ms, std::bind(&PGONode::timerCB, this), m_pgo_group);
        m_save_map_srv = this->create_service<interface::srv::SaveMaps>(
            "/pgo/save_maps",
            std::bind(&PGONode::saveMapsCB, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, m_pgo_group);
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());
        m_node_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_node_config.odom_topic = config["odom_topic"].as<std::string>();
        m_node_config.map_frame = config["map_frame"].as<std::string>();
        m_node_config.local_frame = config["local_frame"].as<std::string>();

        m_pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
        m_pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
        m_pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
        m_pgo_config.loop_max_z_dist = config["loop_max_z_dist"].as<double>(-1.0);
        m_pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
        m_pgo_config.loop_min_travel_dist = config["loop_min_travel_dist"].as<double>(20.0);
        m_pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
        m_pgo_config.loop_source_half_range = config["loop_source_half_range"].as<int>(3);
        m_pgo_config.submap_resolution = config["submap_resolution"].as<double>();
        m_pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
        m_pgo_config.loop_retry_candidates = config["loop_retry_candidates"].as<bool>(true);
        m_pgo_config.loop_max_candidates = config["loop_max_candidates"].as<int>(4);
        m_pgo_config.loop_coarse_seed_enabled = config["loop_coarse_seed_enabled"].as<bool>(true);
        m_pgo_config.loop_coarse_max_shift = config["loop_coarse_max_shift"].as<double>(2.4);
        m_pgo_config.loop_coarse_min_inlier_ratio = config["loop_coarse_min_inlier_ratio"].as<double>(-1.0);
        m_pgo_config.loop_inlier_dist = config["loop_inlier_dist"].as<double>(0.15);
        m_pgo_config.loop_inlier_ratio_tresh = config["loop_inlier_ratio_tresh"].as<double>(0.50);
        m_pgo_config.loop_inlier_rmse_tresh = config["loop_inlier_rmse_tresh"].as<double>(0.08);
        m_pgo_config.odom_rot_std = config["odom_rot_std"].as<double>(0.005);
        m_pgo_config.odom_rp_std = config["odom_rp_std"].as<double>(-1.0);
        m_pgo_config.odom_xy_std = config["odom_xy_std"].as<double>(0.025);
        m_pgo_config.odom_z_std = config["odom_z_std"].as<double>(0.015);
        m_pgo_config.loop_gravity_align = config["loop_gravity_align"].as<bool>(false);
        m_pgo_config.loop_robust_kernel = config["loop_robust_kernel"].as<bool>(true);
        m_pgo_config.loop_robust_delta = config["loop_robust_delta"].as<double>(3.0);
        m_pgo_config.loop_view_gate_enabled = config["loop_view_gate_enabled"].as<bool>(false);
        if (m_pgo_config.loop_view_gate_enabled)
        {
            m_pgo_config.loop_view_min_fraction = config["loop_view_min_fraction"].as<double>();
            m_pgo_config.loop_view_max_axis_angle_deg = config["loop_view_max_axis_angle_deg"].as<double>();
            m_pgo_config.view_horizontal_fov_deg = config["view_horizontal_fov_deg"].as<double>();
            m_pgo_config.view_vertical_fov_deg = config["view_vertical_fov_deg"].as<double>();
            m_pgo_config.view_min_range_m = config["view_min_range_m"].as<double>();
            m_pgo_config.view_max_range_m = config["view_max_range_m"].as<double>();
            const auto r = config["view_r_il"].as<std::vector<double>>();
            const auto t = config["view_t_il"].as<std::vector<double>>();
            if (r.size() != 9 || t.size() != 3)
                throw std::invalid_argument("view_r_il must have 9 values; view_t_il must have 3");
            for (int i = 0; i < 3; ++i)
            {
                m_pgo_config.view_t_il(i) = t[i];
                for (int j = 0; j < 3; ++j)
                    m_pgo_config.view_r_il(i, j) = r[3 * i + j];
            }
        }
        RCLCPP_INFO(this->get_logger(),
                    "Loop config: radius=%.2fm src_half=%d coarse=%s robust=%s(%.1f) view_gate=%s(%.0fdeg)",
                    m_pgo_config.loop_search_radius,
                    m_pgo_config.loop_source_half_range,
                    m_pgo_config.loop_coarse_seed_enabled ? "true" : "false",
                    m_pgo_config.loop_robust_kernel ? "huber" : "off",
                    m_pgo_config.loop_robust_delta,
                    m_pgo_config.loop_view_gate_enabled ? "true" : "false",
                    m_pgo_config.loop_view_max_axis_angle_deg);
    }

    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        CloudWithPose cp;
        cp.pose.setTime(cloud_msg->header.stamp.sec, cloud_msg->header.stamp.nanosec);
        if (cp.pose.second < m_state.last_message_time)
        {
            RCLCPP_WARN(this->get_logger(), "Received out of order message");
            return;
        }
        m_state.last_message_time = cp.pose.second;

        // Deserialize PCL cloud outside message_mutex so timerCB/saveMapsCB never contend on conversion.
        cp.pose.r = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w,
                                       odom_msg->pose.pose.orientation.x,
                                       odom_msg->pose.pose.orientation.y,
                                       odom_msg->pose.pose.orientation.z)
                        .toRotationMatrix();
        cp.pose.t = V3D(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
        cp.cloud = CloudType::Ptr(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *cp.cloud);

        std::lock_guard<std::mutex> lock(m_state.message_mutex);
        m_state.cloud_buffer.push(std::move(cp));
    }

    void sendBroadCastTF(builtin_interfaces::msg::Time &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = m_node_config.map_frame;
        transformStamped.child_frame_id = m_node_config.local_frame;
        transformStamped.header.stamp = time;
        Eigen::Quaterniond q(m_pgo->offsetR());
        V3D t = m_pgo->offsetT();
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    void publishLoopMarkers(builtin_interfaces::msg::Time &time)
    {
        if (m_loop_marker_pub->get_subscription_count() == 0)
            return;
        if (m_pgo->historyPairs().empty())
            return;

        visualization_msgs::msg::MarkerArray marker_array;
        visualization_msgs::msg::Marker nodes_marker;
        visualization_msgs::msg::Marker edges_marker;
        nodes_marker.header.frame_id = m_node_config.map_frame;
        nodes_marker.header.stamp = time;
        nodes_marker.ns = "pgo_nodes";
        nodes_marker.id = 0;
        nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes_marker.action = visualization_msgs::msg::Marker::ADD;
        nodes_marker.pose.orientation.w = 1.0;
        nodes_marker.scale.x = 0.3;
        nodes_marker.scale.y = 0.3;
        nodes_marker.scale.z = 0.3;
        nodes_marker.color.r = 1.0;
        nodes_marker.color.g = 0.8;
        nodes_marker.color.b = 0.0;
        nodes_marker.color.a = 1.0;

        edges_marker.header.frame_id = m_node_config.map_frame;
        edges_marker.header.stamp = time;
        edges_marker.ns = "pgo_edges";
        edges_marker.id = 1;
        edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges_marker.action = visualization_msgs::msg::Marker::ADD;
        edges_marker.pose.orientation.w = 1.0;
        edges_marker.scale.x = 0.1;
        edges_marker.color.r = 0.0;
        edges_marker.color.g = 0.8;
        edges_marker.color.b = 0.0;
        edges_marker.color.a = 1.0;

        std::vector<KeyPoseWithCloud> &poses = m_pgo->keyPoses();
        std::vector<std::pair<size_t, size_t>> &pairs = m_pgo->historyPairs();
        for (size_t i = 0; i < pairs.size(); i++)
        {
            size_t i1 = pairs[i].first;
            size_t i2 = pairs[i].second;
            geometry_msgs::msg::Point p1, p2;
            p1.x = poses[i1].t_global.x();
            p1.y = poses[i1].t_global.y();
            p1.z = poses[i1].t_global.z();

            p2.x = poses[i2].t_global.x();
            p2.y = poses[i2].t_global.y();
            p2.z = poses[i2].t_global.z();

            nodes_marker.points.push_back(p1);
            nodes_marker.points.push_back(p2);
            edges_marker.points.push_back(p1);
            edges_marker.points.push_back(p2);
        }

        marker_array.markers.push_back(nodes_marker);
        marker_array.markers.push_back(edges_marker);
        m_loop_marker_pub->publish(marker_array);
    }

    bool processFrame(const CloudWithPose &cp)
    {
        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec;
        cur_time.nanosec = cp.pose.nsec;
        if (!m_pgo->addKeyPose(cp))
        {
            sendBroadCastTF(cur_time);
            return false;
        }

        m_pgo->searchForLoopPairs();
        if (m_pgo->hasLoop())
        {
            for (const auto &pair : m_pgo->pendingPairs())
            {
                RCLCPP_INFO(this->get_logger(),
                            "Loop accepted #%zu: source=%zu target=%zu inl=%.1f%% rmse=%.3fm seed=(%+.2f,%+.2f,%+.2f) "
                            "corr=(%+.2f,%+.2f,%+.2f) rot=%.2fdeg(yaw=%+.2fdeg) "
                            "wall_r=%.3f(eff=%.0f) z_pts=%zu weak=%d cov=decoupled time=%.1fms",
                            m_pgo->historyPairs().size(), pair.source_id, pair.target_id,
                            pair.inlier_ratio * 100.0, pair.inlier_rmse,
                            pair.coarse_shift.x(), pair.coarse_shift.y(), pair.coarse_shift.z(),
                            pair.corr_shift.x(), pair.corr_shift.y(), pair.corr_shift.z(),
                            pair.corr_rot_deg, pair.corr_yaw_deg,
                            pair.cov_diag.wall_xy_ratio, pair.cov_diag.wall_eff_min,
                            pair.cov_diag.z_supported, pair.cov_diag.weak_axes,
                            pair.icp_ms);
            }
        }

        m_pgo->smoothAndUpdate();

        sendBroadCastTF(cur_time);

        publishLoopMarkers(cur_time);
        return true;
    }

    void timerCB()
    {
        while (true)
        {
            CloudWithPose cp;
            {
                std::lock_guard<std::mutex> lock(m_state.message_mutex);
                if (m_state.cloud_buffer.empty())
                    return;
                cp = m_state.cloud_buffer.front();
                m_state.cloud_buffer.pop();
            }
            if (processFrame(cp))
                return;
        }
    }

    void saveMapsCB(const std::shared_ptr<interface::srv::SaveMaps::Request> request, std::shared_ptr<interface::srv::SaveMaps::Response> response)
    {
        std::error_code ec;
        if (!std::filesystem::exists(request->file_path, ec))
        {
            std::filesystem::create_directories(request->file_path, ec);
            if (ec)
            {
                response->success = false;
                response->message = "FAILED TO CREATE DIR: " + request->file_path + " (" + ec.message() + ")";
                return;
            }
        }

        size_t drained = 0;
        while (true)
        {
            CloudWithPose cp;
            {
                std::lock_guard<std::mutex> lock(m_state.message_mutex);
                if (m_state.cloud_buffer.empty())
                    break;
                cp = m_state.cloud_buffer.front();
                m_state.cloud_buffer.pop();
            }
            processFrame(cp);
            ++drained;
        }
        if (drained > 0)
        {
            RCLCPP_INFO(this->get_logger(), "Drained %zu buffered frames before saving map", drained);
        }

        if (m_pgo->keyPoses().empty())
        {
            response->success = false;
            response->message = "NO POSES!";
            return;
        }

        std::filesystem::path p_dir(request->file_path);
        std::filesystem::path patches_dir = p_dir / "patches";
        std::filesystem::path poses_txt_path = p_dir / "poses.txt";
        std::filesystem::path poses_raw_path = p_dir / "poses_raw.txt";
        std::filesystem::path map_path = p_dir / "map.pcd";

        std::ofstream txt_file;
        std::ofstream raw_txt_file;
        if (request->save_patches)
        {
            if (std::filesystem::exists(patches_dir))
                std::filesystem::remove_all(patches_dir);
            std::filesystem::create_directories(patches_dir);
            if (std::filesystem::exists(poses_txt_path))
                std::filesystem::remove(poses_txt_path);
            txt_file.open(poses_txt_path);
            txt_file << std::setprecision(12);
            if (std::filesystem::exists(poses_raw_path))
                std::filesystem::remove(poses_raw_path);
            raw_txt_file.open(poses_raw_path);
            raw_txt_file << std::setprecision(12);
            RCLCPP_INFO(this->get_logger(), "Patches Path: %s", patches_dir.string().c_str());
        }
        RCLCPP_INFO(this->get_logger(), "SAVE MAP TO %s (keyframes=%zu, loops=%zu)",
                    map_path.string().c_str(), m_pgo->keyPoses().size(), m_pgo->historyPairs().size());

        CloudType::Ptr ret(new CloudType);
        for (size_t i = 0; i < m_pgo->keyPoses().size(); i++)
        {
            CloudType::Ptr body_cloud = m_pgo->keyPoses()[i].body_cloud;
            if (request->save_patches)
            {
                std::string patch_name = std::to_string(i) + ".pcd";
                std::filesystem::path patch_path = patches_dir / patch_name;
                pcl::io::savePCDFileBinary(patch_path.string(), *body_cloud);
                Eigen::Quaterniond q(m_pgo->keyPoses()[i].r_global);
                V3D t = m_pgo->keyPoses()[i].t_global;
                txt_file << patch_name << " " << t.x() << " " << t.y() << " " << t.z() << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z() << '\n';
                Eigen::Quaterniond ql(m_pgo->keyPoses()[i].r_local);
                V3D tl = m_pgo->keyPoses()[i].t_local;
                raw_txt_file << patch_name << " " << tl.x() << " " << tl.y() << " " << tl.z() << " " << ql.w() << " " << ql.x() << " " << ql.y() << " " << ql.z() << '\n';
            }
            CloudType::Ptr world_cloud(new CloudType);
            pcl::transformPointCloud(*body_cloud, *world_cloud, m_pgo->keyPoses()[i].t_global, Eigen::Quaterniond(m_pgo->keyPoses()[i].r_global));
            *ret += *world_cloud;
        }
        if (txt_file.is_open())
            txt_file.close();
        if (raw_txt_file.is_open())
            raw_txt_file.close();
        pcl::io::savePCDFileBinary(map_path.string(), *ret);
        RCLCPP_INFO(this->get_logger(), "SAVED MAP: points=%zu", ret->size());
        response->success = true;
        response->message = "SAVE SUCCESS!";
    }

private:
    NodeConfig m_node_config;
    Config m_pgo_config;
    NodeState m_state;
    std::shared_ptr<SimplePGO> m_pgo;
    rclcpp::CallbackGroup::SharedPtr m_io_group;
    rclcpp::CallbackGroup::SharedPtr m_pgo_group;
    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
    rclcpp::Service<interface::srv::SaveMaps>::SharedPtr m_save_map_srv;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ExactTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PGONode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
