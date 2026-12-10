#pragma once

#include <deque>
#include <optional>
#include "zlio/window.hpp"
#include "zlio/config.hpp"
#include "zlio/map.hpp"

namespace zlio {
struct LagPacket {
    Time begin = 0;
    Estimate endpoint;
    std::vector<MapPoint> seed;
    WindowFrame measurements; // time-stamped raw rays in acquisition IMU axes
    std::array<std::size_t, 2> counts{};
};

struct LagOutput {
    Pose smooth_from_raw;
    Time time = 0, frozen_begin = 0;
    Estimate frozen;
    Vec3 angular_velocity = Vec3::Zero();
    std::vector<Vec3> cloud;
    std::array<std::size_t, 2> counts{};
    std::size_t knots = 0, planes = 0;
    double solve_ms = 0;
};

// Disjoint rays supply active cross-frame factors, frozen-map observations or
// future map supports. Only retiring factors contribute to the marginal prior.
class FixedLag {
public:
    explicit FixedLag(Config config);
    std::optional<LagOutput> push(LagPacket packet);
    std::vector<LagOutput> finish();
private:
    struct Knot {
        WindowFrame frame;
        WindowState state;
        Estimate initial;
        Time begin;
    };
    Config config_;
    VoxelMap history_;
    WindowFrame collecting_;
    Estimate collecting_endpoint_;
    std::size_t last_planes_ = 0;
    Time collecting_begin_ = 0;
    bool collecting_active_ = false;
    std::deque<Knot> knots_;
    WindowState prior_state_;
    Mat15 prior_info_ = Mat15::Zero();
    Vec15 prior_gradient_ = Vec15::Zero();
    Pose correction_;
    std::vector<Vec3> frozen_points_;
    Time frozen_begin_ = 0;
    int frozen_count_ = 0;
    void appendKnot();
    void retire(LagOutput& output, bool force);
    LagOutput solve();
};
}  // namespace zlio
