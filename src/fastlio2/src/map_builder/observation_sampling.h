#pragma once
// Deterministic observation selection for IESKF point-to-plane updates ("all" or 42-bin "normal").
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace lidar_observation_sampling
{
constexpr int NORMAL_BINS = 42;
constexpr double SPATIAL_CELL_M = 0.5;

enum class Mode { All, Normal };

inline Mode parseMode(const std::string &s)
{
    if (s == "all") return Mode::All;
    if (s == "normal") return Mode::Normal;
    throw std::runtime_error("sample_mode must be 'all' or 'normal'");
}

struct Candidate
{
    uint32_t query_index;
    Eigen::Vector3d body_point;
    Eigen::Vector3d body_normal;
};

inline uint64_t hash64(uint64_t x)
{
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

inline const std::array<Eigen::Vector3d, NORMAL_BINS> &normalAxes()
{
    // Equal-area Fibonacci samples on one hemisphere represent unoriented axes.
    static const auto axes = [] {
        std::array<Eigen::Vector3d, NORMAL_BINS> a;
        constexpr double golden_angle = 2.39996322972865332223;
        for (int i = 0; i < NORMAL_BINS; ++i)
        {
            const double z = (i + 0.5) / NORMAL_BINS;
            const double r = std::sqrt(1.0 - z * z), phi = golden_angle * i;
            a[i] = Eigen::Vector3d(r * std::cos(phi), r * std::sin(phi), z);
        }
        return a;
    }();
    return axes;
}

inline int normalBin(const Eigen::Vector3d &n)
{
    int best = 0;
    double score = -1.0;
    for (int b = 0; b < NORMAL_BINS; ++b)
    {
        const double s = std::abs(n.dot(normalAxes()[b]));
        if (s > score) { score = s; best = b; }
    }
    return best;
}

struct Cell
{
    std::array<int64_t, 3> xyz;
    bool operator==(const Cell &b) const { return xyz == b.xyz; }
    bool operator<(const Cell &b) const { return xyz < b.xyz; }
};

struct CellHash
{
    std::size_t operator()(const Cell &c) const
    {
        uint64_t h = 0;
        for (auto x : c.xyz) h = hash64(h ^ hash64(static_cast<uint64_t>(x)));
        return static_cast<std::size_t>(h);
    }
};

inline Cell cellOf(const Eigen::Vector3d &p)
{
    return {{{static_cast<int64_t>(std::floor(p.x() / SPATIAL_CELL_M)),
              static_cast<int64_t>(std::floor(p.y() / SPATIAL_CELL_M)),
              static_cast<int64_t>(std::floor(p.z() / SPATIAL_CELL_M))}}};
}

inline std::vector<std::size_t> spatialOrder(const std::vector<Candidate> &c,
                                             const std::vector<std::size_t> &ids)
{
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> cells;
    for (auto i : ids) cells[cellOf(c[i].body_point)].push_back(i);
    std::vector<Cell> keys;
    keys.reserve(cells.size());
    for (const auto &kv : cells) keys.push_back(kv.first);
    std::sort(keys.begin(), keys.end(), [](const Cell &a, const Cell &b) {
        const auto ha = CellHash{}(a), hb = CellHash{}(b);
        return ha != hb ? ha < hb : a < b;
    });
    for (const auto &key : keys)
    {
        auto &v = cells[key];
        std::sort(v.begin(), v.end(), [&](std::size_t a, std::size_t b) {
            const auto ha = hash64(c[a].query_index), hb = hash64(c[b].query_index);
            return ha != hb ? ha < hb : c[a].query_index < c[b].query_index;
        });
    }
    std::vector<std::size_t> order;
    order.reserve(ids.size());
    for (std::size_t level = 0; order.size() < ids.size(); ++level)
        for (const auto &key : keys)
        {
            const auto &v = cells[key];
            if (level < v.size()) order.push_back(v[level]);
        }
    return order;
}

inline std::vector<std::size_t> select(const std::vector<Candidate> &c,
                                       Mode mode, std::size_t budget)
{
    if (!budget) throw std::runtime_error("sample_budget must be positive");
    std::vector<std::size_t> all(c.size());
    std::iota(all.begin(), all.end(), 0);
    if (mode == Mode::All || c.size() <= budget) return all;

    std::vector<std::size_t> chosen;
    chosen.reserve(budget);
    std::array<std::vector<std::size_t>, NORMAL_BINS> buckets;
    for (auto i : all) buckets[normalBin(c[i].body_normal)].push_back(i);
    for (auto &v : buckets) v = spatialOrder(c, v);
    for (std::size_t level = 0; chosen.size() < budget; ++level)
        for (const auto &v : buckets)
        {
            if (level < v.size()) chosen.push_back(v[level]);
            if (chosen.size() == budget) break;
        }

    std::sort(chosen.begin(), chosen.end(), [&](std::size_t a, std::size_t b) {
        return c[a].query_index < c[b].query_index;
    });
    return chosen;
}
} // namespace lidar_observation_sampling
