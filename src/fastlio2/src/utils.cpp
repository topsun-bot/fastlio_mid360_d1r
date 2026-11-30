#include "utils.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace {
size_t fieldOffset(const sensor_msgs::msg::PointCloud2 &msg, const std::string &name,
                   uint8_t type, size_t size) {
    for (const auto &field : msg.fields) {
        if (field.name == name && field.datatype == type && field.count == 1 &&
            field.offset + size <= msg.point_step) return field.offset;
    }
    throw std::runtime_error("Missing or invalid field: " + name);
}
template<typename T> T readField(const uint8_t *point, size_t offset) {
    T value;
    std::memcpy(&value, point + offset, sizeof(T));
    return value;
}
}

pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::seyond2PCL(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg, int filter_num,
    double min_range, double max_range) {
    using Field = sensor_msgs::msg::PointField;
    auto cloud = pcl::PointCloud<pcl::PointXYZINormal>::Ptr(new pcl::PointCloud<pcl::PointXYZINormal>);
    if (msg->is_bigendian || filter_num < 1 || msg->point_step == 0 ||
        uint64_t(msg->row_step) < uint64_t(msg->width) * msg->point_step ||
        uint64_t(msg->data.size()) < uint64_t(msg->row_step) * msg->height)
        throw std::runtime_error("Invalid PointCloud2 layout or filter step");
    const auto x_off = fieldOffset(*msg, "x", Field::FLOAT32, sizeof(float));
    const auto y_off = fieldOffset(*msg, "y", Field::FLOAT32, sizeof(float));
    const auto z_off = fieldOffset(*msg, "z", Field::FLOAT32, sizeof(float));
    const auto i_off = fieldOffset(*msg, "intensity", Field::FLOAT32, sizeof(float));
    const auto t_off = fieldOffset(*msg, "timestamp", Field::FLOAT64, sizeof(double));
    const double start = getSec(msg->header);
    const double min_sq = min_range * min_range, max_sq = max_range * max_range;
    cloud->reserve(size_t(msg->width) * msg->height / filter_num + 1);
    for (size_t i = 0, count = size_t(msg->width) * msg->height; i < count; i += filter_num) {
        const auto *raw = msg->data.data() + (i / msg->width) * msg->row_step +
                          (i % msg->width) * msg->point_step;
        const float x = readField<float>(raw, x_off), y = readField<float>(raw, y_off),
                    z = readField<float>(raw, z_off), intensity = readField<float>(raw, i_off);
        const double relative_time = readField<double>(raw, t_off) - start;
        const double range_sq = double(x) * x + double(y) * y + double(z) * z;
        // Supplied SDK: point timestamps in seconds, header at scan start.
        // Reject invalid timestamps instead of inventing timing for deskewing.
        if (!std::isfinite(range_sq) || !std::isfinite(relative_time) ||
            relative_time < -1e-6 || relative_time > 0.2 ||
            range_sq < min_sq || range_sq > max_sq) continue;
        pcl::PointXYZINormal point{};
        point.x = x; point.y = y; point.z = z;
        point.intensity = std::isfinite(intensity) ? intensity : 0.0f;
        point.curvature = float(std::max(0.0, relative_time) * 1000.0);
        cloud->push_back(point);
    }
    return cloud;
}

pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livoxPCL2(
    const sensor_msgs::msg::PointCloud2::SharedPtr msg, int filter_num,
    double min_range, double max_range, double *full_end_ms) {
    using Field = sensor_msgs::msg::PointField;
    auto cloud = pcl::PointCloud<pcl::PointXYZINormal>::Ptr(new pcl::PointCloud<pcl::PointXYZINormal>);
    if (msg->is_bigendian || filter_num < 1 || msg->point_step == 0 ||
        uint64_t(msg->row_step) < uint64_t(msg->width) * msg->point_step ||
        uint64_t(msg->data.size()) < uint64_t(msg->row_step) * msg->height)
        throw std::runtime_error("Invalid Livox PointCloud2 layout or filter step");
    const auto x_off = fieldOffset(*msg, "x", Field::FLOAT32, sizeof(float));
    const auto y_off = fieldOffset(*msg, "y", Field::FLOAT32, sizeof(float));
    const auto z_off = fieldOffset(*msg, "z", Field::FLOAT32, sizeof(float));
    const auto i_off = fieldOffset(*msg, "intensity", Field::FLOAT32, sizeof(float));
    const auto t_off = fieldOffset(*msg, "timestamp", Field::FLOAT64, sizeof(double));
    const auto tag_off = fieldOffset(*msg, "tag", Field::UINT8, sizeof(uint8_t));
    const auto line_off = fieldOffset(*msg, "line", Field::UINT8, sizeof(uint8_t));
    const double start_ns = static_cast<double>(msg->header.stamp.sec) * 1e9 +
                            static_cast<double>(msg->header.stamp.nanosec);
    const double min_sq = min_range * min_range, max_sq = max_range * max_range;
    const size_t total = size_t(msg->width) * msg->height;
    cloud->reserve(total / filter_num + 1);
    double max_ms = 0.0;
    for (size_t i = 0; i < total; ++i) {
        const auto *raw = msg->data.data() + (i / msg->width) * msg->row_step +
                          (i % msg->width) * msg->point_step;
        const uint8_t tag = readField<uint8_t>(raw, tag_off);
        const uint8_t line = readField<uint8_t>(raw, line_off);
        if (line >= 4 || !((tag & 0x30) == 0x10 || (tag & 0x30) == 0x00)) continue;
        const float x = readField<float>(raw, x_off), y = readField<float>(raw, y_off),
                    z = readField<float>(raw, z_off);
        const double range_sq = double(x) * x + double(y) * y + double(z) * z;
        const double rel_ms = (readField<double>(raw, t_off) - start_ns) * 1e-6;
        if (!std::isfinite(range_sq) || !std::isfinite(rel_ms) ||
            rel_ms < -1e-3 || rel_ms > 200.0 ||
            range_sq < min_sq || range_sq > max_sq) continue;
        const double clamped_ms = std::max(0.0, rel_ms);
        max_ms = std::max(max_ms, clamped_ms);
        if (i % static_cast<size_t>(filter_num) != 0) continue;
        const float intensity = readField<float>(raw, i_off);
        pcl::PointXYZINormal point{};
        point.x = x; point.y = y; point.z = z;
        point.intensity = std::isfinite(intensity) ? intensity : 0.0f;
        point.curvature = static_cast<float>(clamped_ms);
        cloud->push_back(point);
    }
    if (full_end_ms) *full_end_ms = max_ms;
    return cloud;
}

#ifdef HAVE_LIVOX_DRIVER
pcl::PointCloud<pcl::PointXYZINormal>::Ptr Utils::livox2PCL(
    const livox_ros_driver2::msg::CustomMsg::SharedPtr msg, int filter_num,
    double min_range, double max_range, double *full_end_ms) {
    auto cloud = pcl::PointCloud<pcl::PointXYZINormal>::Ptr(new pcl::PointCloud<pcl::PointXYZINormal>);
    if (filter_num < 1)
        throw std::runtime_error("Invalid filter_num for livox2PCL");
    const size_t point_num = std::min<size_t>(msg->point_num, msg->points.size());
    const double min_sq = min_range * min_range, max_sq = max_range * max_range;
    cloud->reserve(point_num / static_cast<size_t>(filter_num) + 1);
    double max_ms = 0.0;
    for (size_t i = 0; i < point_num; ++i) {
        const auto &src = msg->points[i];
        if (src.line >= 4 || !((src.tag & 0x30) == 0x10 || (src.tag & 0x30) == 0x00))
            continue;
        const float x = src.x, y = src.y, z = src.z;
        const double range_sq = double(x) * x + double(y) * y + double(z) * z;
        if (!std::isfinite(range_sq) || range_sq < min_sq || range_sq > max_sq)
            continue;
        const float cur_ms = static_cast<float>(src.offset_time) / 1000000.0f;
        max_ms = std::max(max_ms, static_cast<double>(cur_ms));
        if (i % static_cast<size_t>(filter_num) != 0)
            continue;
        pcl::PointXYZINormal p{};
        p.x = x;
        p.y = y;
        p.z = z;
        p.intensity = src.reflectivity;
        p.curvature = cur_ms;
        cloud->push_back(p);
    }
    if (full_end_ms) *full_end_ms = max_ms;
    return cloud;
}
#endif

double Utils::getSec(std_msgs::msg::Header &header) {
    return static_cast<double>(header.stamp.sec) + static_cast<double>(header.stamp.nanosec) * 1e-9;
}
builtin_interfaces::msg::Time Utils::getTime(const double &sec) {
    builtin_interfaces::msg::Time msg;
    const auto ns = static_cast<int64_t>(std::llround(sec * 1e9));
    msg.sec = static_cast<int32_t>(ns / 1000000000);
    msg.nanosec = static_cast<uint32_t>(ns % 1000000000);
    return msg;
}
