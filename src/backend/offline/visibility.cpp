// World-space per-return 3-D DDA. Hits and free votes are binary per time
// bucket (not per ray), even if two scanners view the same cell simultaneously.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace {
using Cell = std::array<int, 3>;
struct Hash {
    std::size_t operator()(const Cell& c) const {
        return c[0] * 73856093u ^ c[1] * 19349663u ^ c[2] * 83492791u;
    }
};
struct Counter {
    int hit = 0, free = 0, last_hit = -1, last_free = -1;
};
using Grid = std::unordered_map<Cell, Counter, Hash>;
Cell locate(const float* p, double step) {
    return {int(std::floor(p[0] / step)), int(std::floor(p[1] / step)),
            int(std::floor(p[2] / step))};
}
void traverse(Grid& g, const float* p, double h, int stamp) {
    Cell c = locate(p + 3, h), inc{};
    double norm = 0., next[3], delta[3];
    for (int d = 0; d < 3; ++d) {
        const double v = p[d] - p[d + 3];
        norm += v * v;
        inc[d] = v > 0. ? 1 : -1;
        if (std::abs(v) < 1.e-9) {
            next[d] = delta[d] = 1.e30;
            continue;
        }
        next[d] = ((c[d] + (v > 0. ? 1 : 0)) * h - p[d + 3]) / v;
        delta[d] = h / std::abs(v);
    }
    norm = std::sqrt(norm);
    if (norm < 2. * h)
        return;
    double enter = 0.;
    // Don't vote on grazing intersections, endpoints or space behind a hit.
    const double stop = std::min(1. - 1.5 * h / norm, 30. / norm);
    while (enter < stop) {
        int d = next[0] < next[1] ? 0 : 1;
        if (next[2] < next[d])
            d = 2;
        const double leave = next[d];
        if (enter * norm > .25 && leave <= stop && (leave - enter) * norm > .38 * h) {
            auto it = g.find(c);
            if (it != g.end() && it->second.last_free != stamp) {
                auto& e = it->second;
                e.last_free = stamp;
                ++e.free;
            }
        }
        enter = leave;
        next[d] += delta[d];
        c[d] += inc[d];
    }
}
}  // namespace
// rows [world_hit.xyz, world_origin.xyz], sorted by non-negative time bucket.
extern "C" int evidence(const float* rays, const int* stamp, std::size_t n, double h,
                        int* counts) noexcept {
    if (!rays || !counts || !stamp || !std::isfinite(h) || h < .03 || h > 1.)
        return -1;
    try {
        Grid g;
        for (std::size_t i = 0; i < n; ++i) {
            const float* p = rays + 6 * i;
            for (int j = 0; j < 6; ++j)
                if (!std::isfinite(p[j]) || std::abs(p[j]) > 1.e5f)
                    return -2;
            if (stamp[i] < 0 || (i && stamp[i] < stamp[i - 1]))
                return -3;
            auto& e = g[locate(p, h)];
            if (e.last_hit != stamp[i]) {
                ++e.hit;
                e.last_hit = stamp[i];
            }
        }
        for (std::size_t i = 0; i < n; ++i)
            traverse(g, rays + 6 * i, h, stamp[i]);
        for (std::size_t i = 0; i < n; ++i) {
            const auto& e = g.at(locate(rays + 6 * i, h));
            counts[2 * i] = e.hit;
            counts[2 * i + 1] = e.free;
        }
        return 0;
    } catch (...) {
        return -4;
    }
}
