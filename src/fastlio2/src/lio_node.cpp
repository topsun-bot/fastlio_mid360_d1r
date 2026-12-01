#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <iostream>
#include <chrono>
#include <stdexcept>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#ifdef HAVE_LIVOX_DRIVER
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#include "utils.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"

#include <pcl_conversions/pcl_conversions.h>
#include "tf2_ros/transform_broadcaster.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

struct NodeConfig
{
    std::string lidar_type = "seyond";
    std::string imu_topic = "/iv_imu";
    double imu_acc_scale = 1.0;
    // Seconds: positive means raw gyro lags accel/lidar, so gyro at t is sampled at t + offset.
    double imu_gyro_time_offset = 0.0;
    bool imu_reliable = true;
    int imu_queue_size = 5000;
    std::string lidar_topic = "/iv_points";
    bool lidar_reliable = true;
    int lidar_queue_size = 100;
    std::string body_frame = "body";
    std::string world_frame = "lidar";
    bool print_time_cost = false;
};

struct BufferedScan
{
    double start_time = 0.0;
    double end_time = 0.0;
    pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud;
};

struct StateData
{
    bool lidar_pushed = false;
    std::mutex input_mutex;
    double last_lidar_time = -1.0;
    double last_imu_time = -1.0;
    std::deque<IMUData> imu_buffer;
    std::deque<std::pair<double, V3D>> raw_gyro_buffer;
    std::deque<BufferedScan> lidar_buffer;
    nav_msgs::msg::Path path;
};

class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started");
        loadParameters();

        m_sensor_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions sensor_options;
        sensor_options.callback_group = m_sensor_group;

        auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(m_node_config.imu_queue_size));
        if (m_node_config.imu_reliable)
            imu_qos.reliable();
        else
            imu_qos.best_effort();
        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
            m_node_config.imu_topic, imu_qos,
            std::bind(&LIONode::imuCB, this, std::placeholders::_1), sensor_options);

        auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(m_node_config.lidar_queue_size));
        if (m_node_config.lidar_reliable)
            lidar_qos.reliable();
        else
            lidar_qos.best_effort();

        if (m_node_config.lidar_type == "seyond" || m_node_config.lidar_type == "livox_pcl2")
        {
            m_lidar_pcl2_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                m_node_config.lidar_topic, lidar_qos,
                std::bind(&LIONode::lidarPCL2CB, this, std::placeholders::_1), sensor_options);
        }
        else if (m_node_config.lidar_type == "livox")
        {
#ifdef HAVE_LIVOX_DRIVER
            m_lidar_livox_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                m_node_config.lidar_topic, lidar_qos,
                std::bind(&LIONode::lidarLivoxCB, this, std::placeholders::_1), sensor_options);
#else
            throw std::runtime_error("lidar_type=livox requested, but fastlio2 was built without livox_ros_driver2");
#endif
        }
        else
        {
            throw std::invalid_argument("Unsupported lidar_type: " + m_node_config.lidar_type +
                                        " (expected seyond, livox, or livox_pcl2)");
        }

        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", 10000);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        m_state_data.path.poses.clear();
        m_state_data.path.header.frame_id = m_node_config.world_frame;

        m_kf = std::make_shared<IESKF>();
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);
        m_timer = this->create_wall_timer(20ms, std::bind(&LIONode::timerCB, this));
    }

    ~LIONode()
    {
        if (m_scan_count > 0)
        {
            const V3D t = m_kf->x().t_wi;
            const double pct = 100.0 * static_cast<double>(m_degen_count) / static_cast<double>(m_scan_count);
            RCLCPP_INFO(this->get_logger(),
                        "[LIO_SUMMARY] scans=%zu degen=%zu(%.1f%%) min_lam0=%.1f min_ratio=%.3f min_s0=%.3f raw_end=(%+.3f,%+.3f,%+.3f) |raw_end|=%.3fm",
                        m_scan_count, m_degen_count, pct, m_min_lam0, m_min_ratio, m_min_scale0,
                        t.x(), t.y(), t.z(), t.norm());
        }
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

        m_node_config.lidar_type = config["lidar_type"].as<std::string>("seyond");
        m_node_config.imu_topic = config["imu_topic"].as<std::string>();
        m_node_config.imu_acc_scale = config["imu_acc_scale"].as<double>(1.0);
        m_node_config.imu_gyro_time_offset = config["imu_gyro_time_offset"].as<double>(0.0);
        m_node_config.imu_reliable = config["imu_reliable"].as<bool>(true);
        m_node_config.imu_queue_size = config["imu_queue_size"].as<int>(5000);
        m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
        m_node_config.lidar_reliable = config["lidar_reliable"].as<bool>(true);
        m_node_config.lidar_queue_size = config["lidar_queue_size"].as<int>(100);
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.world_frame = config["world_frame"].as<std::string>();
        m_node_config.print_time_cost = config["print_time_cost"].as<bool>();

        m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
        m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
        m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
        m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
        m_builder_config.map_resolution = config["map_resolution"].as<double>();
        m_builder_config.cube_len = config["cube_len"].as<double>();
        m_builder_config.det_range = config["det_range"].as<double>();
        m_builder_config.move_thresh = config["move_thresh"].as<double>();
        m_builder_config.na = config["na"].as<double>();
        m_builder_config.ng = config["ng"].as<double>();
        m_builder_config.nba = config["nba"].as<double>();
        m_builder_config.nbg = config["nbg"].as<double>();

        m_builder_config.imu_init_num = config["imu_init_num"].as<int>(100);
        m_builder_config.imu_init_acc_std_max = config["imu_init_acc_std_max"].as<double>(0.5);
        m_builder_config.imu_init_gyro_std_max = config["imu_init_gyro_std_max"].as<double>(0.05);
        m_builder_config.near_search_num = config["near_search_num"].as<int>();
        m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
        m_builder_config.gravity_align = config["gravity_align"].as<bool>();
        m_builder_config.esti_il = config["esti_il"].as<bool>();
        std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
        std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
        m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
        m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
        // Re-orthogonalize YAML r_il to machine precision so decimal rounding cannot trip Sophus::SO3d checks.
        if (m_builder_config.r_il.determinant() > 0.0 &&
            (m_builder_config.r_il.transpose() * m_builder_config.r_il - M3D::Identity()).norm() < 1e-3)
        {
            Eigen::JacobiSVD<M3D> svd(m_builder_config.r_il, Eigen::ComputeFullU | Eigen::ComputeFullV);
            m_builder_config.r_il = svd.matrixU() * svd.matrixV().transpose();
        }
        m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();
        m_builder_config.degen_enable = config["degen_enable"].as<bool>(true);
        m_builder_config.degen_wall_nz_max = config["degen_wall_nz_max"].as<double>(0.50);
        m_builder_config.degen_min_eig = config["degen_min_eig"].as<double>(45.0);
        m_builder_config.degen_ratio_thresh = config["degen_ratio_thresh"].as<double>(0.12);
        m_builder_config.degen_min_scale = config["degen_min_scale"].as<double>(0.10);
        m_builder_config.sample_mode = config["sample_mode"].as<std::string>("normal");
        m_builder_config.sample_budget = config["sample_budget"].as<int>(1500);
        RCLCPP_INFO(this->get_logger(), "Sensor config: lidar_type=%s lidar_topic=%s imu_topic=%s acc_scale=%.4f gyro_dt=%.4fs",
                    m_node_config.lidar_type.c_str(), m_node_config.lidar_topic.c_str(),
                    m_node_config.imu_topic.c_str(), m_node_config.imu_acc_scale,
                    m_node_config.imu_gyro_time_offset);
        RCLCPP_INFO(this->get_logger(), "Observation sampling: mode=%s budget=%d | degen=%s(eig=%.0f ratio=%.2f s_min=%.3f)",
                    m_builder_config.sample_mode.c_str(), m_builder_config.sample_budget,
                    m_builder_config.degen_enable ? "on" : "off",
                    m_builder_config.degen_min_eig, m_builder_config.degen_ratio_thresh,
                    m_builder_config.degen_min_scale);
    }

    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(m_state_data.input_mutex);
        double timestamp = Utils::getSec(msg->header);
        if (timestamp < m_state_data.last_imu_time)
        {
            RCLCPP_WARN(this->get_logger(), "IMU Message is out of order");
            std::deque<IMUData>().swap(m_state_data.imu_buffer);
            std::deque<std::pair<double, V3D>>().swap(m_state_data.raw_gyro_buffer);
        }
        const V3D gyro(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
        m_state_data.imu_buffer.emplace_back(
            V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) * m_node_config.imu_acc_scale,
            gyro,
            timestamp);
        if (std::fabs(m_node_config.imu_gyro_time_offset) > 1e-9)
        {
            m_state_data.raw_gyro_buffer.emplace_back(timestamp, gyro);
            while (m_state_data.raw_gyro_buffer.size() > 10000)
                m_state_data.raw_gyro_buffer.pop_front();
        }
        m_state_data.last_imu_time = timestamp;
    }

    void enqueueScan(double timestamp, CloudType::Ptr cloud, double end_time)
    {
        std::lock_guard<std::mutex> lock(m_state_data.input_mutex);
        if (timestamp < m_state_data.last_lidar_time)
        {
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            std::deque<BufferedScan>().swap(m_state_data.lidar_buffer);
        }
        m_state_data.lidar_buffer.push_back(BufferedScan{timestamp, end_time, cloud});
        m_state_data.last_lidar_time = timestamp;
    }

    void lidarPCL2CB(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        CloudType::Ptr cloud;
        double full_end_ms = 0.0;
        const bool is_livox_pcl2 = (m_node_config.lidar_type == "livox_pcl2");
        try
        {
            if (is_livox_pcl2)
                cloud = Utils::livoxPCL2(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range, &full_end_ms);
            else
                cloud = Utils::seyond2PCL(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid PointCloud2: %s", e.what());
            return;
        }
        if (cloud->size() < 5)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Skipping scan with fewer than 5 usable points");
            return;
        }
        const double timestamp = Utils::getSec(msg->header);
        if (is_livox_pcl2)
        {
            std::stable_sort(cloud->points.begin(), cloud->points.end(),
                             [](const PointType &p1, const PointType &p2) { return p1.curvature < p2.curvature; });
            const double end_ms = std::max<double>(full_end_ms, cloud->points.back().curvature);
            enqueueScan(timestamp, cloud, timestamp + end_ms / 1000.0);
        }
        else
        {
            std::sort(cloud->points.begin(), cloud->points.end(),
                      [](PointType &p1, PointType &p2) { return p1.curvature < p2.curvature; });
            enqueueScan(timestamp, cloud, timestamp + cloud->points.back().curvature / 1000.0);
        }
    }

#ifdef HAVE_LIVOX_DRIVER
    void lidarLivoxCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        CloudType::Ptr cloud;
        double full_end_ms = 0.0;
        try
        {
            cloud = Utils::livox2PCL(msg, m_builder_config.lidar_filter_num,
                                     m_builder_config.lidar_min_range, m_builder_config.lidar_max_range, &full_end_ms);
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid Livox CustomMsg: %s", e.what());
            return;
        }
        if (cloud->size() < 5)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Skipping scan with fewer than 5 usable points");
            return;
        }
        std::stable_sort(cloud->points.begin(), cloud->points.end(),
                         [](const PointType &p1, const PointType &p2) { return p1.curvature < p2.curvature; });
        const double timestamp = Utils::getSec(msg->header);
        const double end_ms = std::max<double>(full_end_ms, cloud->points.back().curvature);
        enqueueScan(timestamp, cloud, timestamp + end_ms / 1000.0);
    }
#endif

    V3D sampleRawGyroLocked(double t_query) const
    {
        const auto &buf = m_state_data.raw_gyro_buffer;
        if (buf.empty())
            return V3D::Zero();
        auto it = std::lower_bound(buf.begin(), buf.end(), t_query,
                                   [](const std::pair<double, V3D> &s, double t) { return s.first < t; });
        if (it == buf.begin())
            return it->second;
        if (it == buf.end())
            return buf.back().second;
        const auto &s0 = *(it - 1);
        const auto &s1 = *it;
        const double denom = std::max(1e-9, s1.first - s0.first);
        const double alpha = std::clamp((t_query - s0.first) / denom, 0.0, 1.0);
        return (1.0 - alpha) * s0.second + alpha * s1.second;
    }

    bool syncPackage()
    {
        std::lock_guard<std::mutex> lock(m_state_data.input_mutex);
        if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty())
            return false;
        if (!m_state_data.lidar_pushed)
        {
            const auto &front = m_state_data.lidar_buffer.front();
            m_package.cloud = front.cloud;
            m_package.cloud_start_time = front.start_time;
            m_package.cloud_end_time = front.end_time;
            m_state_data.lidar_pushed = true;
        }
        const double gyro_offset = m_node_config.imu_gyro_time_offset;
        const bool shift_gyro = (std::fabs(gyro_offset) > 1e-9);
        const double required_imu_time = m_package.cloud_end_time + std::max(0.0, gyro_offset);
        if (m_state_data.last_imu_time < required_imu_time)
            return false;

        Vec<IMUData>().swap(m_package.imus);
        while (!m_state_data.imu_buffer.empty() && m_state_data.imu_buffer.front().time < m_package.cloud_end_time)
        {
            IMUData sample = m_state_data.imu_buffer.front();
            if (shift_gyro)
                sample.gyro = sampleRawGyroLocked(sample.time + gyro_offset);
            m_package.imus.emplace_back(sample);
            m_state_data.imu_buffer.pop_front();
        }
        if (shift_gyro)
        {
            const double keep_after = m_package.cloud_start_time - std::fabs(gyro_offset) - 0.5;
            while (m_state_data.raw_gyro_buffer.size() > 2 && m_state_data.raw_gyro_buffer.front().first < keep_after)
                m_state_data.raw_gyro_buffer.pop_front();
        }
        m_state_data.lidar_buffer.pop_front();
        m_state_data.lidar_pushed = false;
        return true;
    }

    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud, std::string frame_id, const double &time)
    {
        if (pub->get_subscription_count() <= 0)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = Utils::getTime(time);
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const double &time)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = Utils::getTime(time);
        odom.child_frame_id = child_frame;
        odom.pose.pose.position.x = m_kf->x().t_wi.x();
        odom.pose.pose.position.y = m_kf->x().t_wi.y();
        odom.pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        V3D vel = m_kf->x().r_wi.transpose() * m_kf->x().v;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = vel.z();
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const double &time)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = Utils::getTime(time);
        pose.pose.position.x = m_kf->x().t_wi.x();
        pose.pose.position.y = m_kf->x().t_wi.y();
        pose.pose.position.z = m_kf->x().t_wi.z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        m_state_data.path.poses.push_back(pose);
        path_pub->publish(m_state_data.path);
    }

    void broadCastTF(std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id, std::string child_frame, const double &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = Utils::getTime(time);
        Eigen::Quaterniond q(m_kf->x().r_wi);
        V3D t = m_kf->x().t_wi;
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        broad_caster->sendTransform(transformStamped);
    }

    void timerCB()
    {
        if (!syncPackage())
            return;
        auto t1 = std::chrono::high_resolution_clock::now();
        m_builder->process(m_package);
        auto t2 = std::chrono::high_resolution_clock::now();

        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_WARN(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        if (m_builder->status() != BuilderStatus::MAPPING)
            return;

        {
            const auto &ds = m_builder->lidar_processor()->lastDegeneracy();
            if (ds.effect_num > 0)
            {
                ++m_scan_count;
                if (ds.degenerate)
                    ++m_degen_count;
                m_min_lam0 = std::min(m_min_lam0, ds.lam0);
                m_min_ratio = std::min(m_min_ratio, ds.ratio);
                m_min_scale0 = std::min(m_min_scale0, ds.scale0);
                if (m_scan_count % 500 == 0)
                {
                    const V3D t = m_kf->x().t_wi;
                    RCLCPP_INFO(this->get_logger(),
                                "[LIO_DEGEN] scan=%zu degen=%zu(%.1f%%) cur(lam0=%.1f lam1=%.1f r=%.3f s0=%.3f z=%.0f) t=(%+.2f,%+.2f,%+.2f)",
                                m_scan_count, m_degen_count,
                                100.0 * static_cast<double>(m_degen_count) / static_cast<double>(m_scan_count),
                                ds.lam0, ds.lam1, ds.ratio, ds.scale0, ds.z_eff,
                                t.x(), t.y(), t.z());
                }
            }
        }

        broadCastTF(m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);
        publishOdometry(m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr body_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_kf->x().r_il, m_kf->x().t_il);
        publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr world_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_builder->lidar_processor()->r_wl(), m_builder->lidar_processor()->t_wl());
        publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, m_package.cloud_end_time);

        publishPath(m_path_pub, m_node_config.world_frame, m_package.cloud_end_time);
    }

private:
    rclcpp::CallbackGroup::SharedPtr m_sensor_group;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_lidar_pcl2_sub;
#ifdef HAVE_LIVOX_DRIVER
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_lidar_livox_sub;
#endif
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    rclcpp::TimerBase::SharedPtr m_timer;
    StateData m_state_data;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    size_t m_scan_count = 0;
    size_t m_degen_count = 0;
    double m_min_lam0 = 1e9;
    double m_min_ratio = 1.0;
    double m_min_scale0 = 1.0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LIONode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
