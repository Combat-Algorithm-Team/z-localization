#pragma once
#include <algorithm>
#include <array>
#include <deque>
#include <iterator>
#include <optional>
#include "zlio/input.hpp"
namespace zlio {
// Single worker owns this merge. Source packets must be ordered; arrival order across sources is irrelevant.
class DualInput {
public:
    explicit DualInput(std::size_t capacity=1000000):capacity_(capacity) {}
    Scan push(Scan scan) {
        if(scan.empty()) throw InputDiscontinuity("duet empty cloud: no sampling-time watermark");
        const auto source=scan.front().sensor;
        if(source>1) throw std::invalid_argument("invalid duet source");
        std::stable_sort(scan.begin(),scan.end(),[](const Point& a,const Point& b){return a.time<b.time;});
        for(const auto& p:scan) if(p.sensor!=source) throw std::invalid_argument("mixed-source packet");
        if(last_[source] && scan.front().time<=*last_[source])
            throw InputDiscontinuity("duet late/overlapping source packet");
        if(size()+scan.size()>capacity_) throw InputDiscontinuity("duet input capacity exhausted");
        if(!first_[source]) first_[source]=scan.front().time;
        last_[source]=scan.back().time;
        for(auto& p:scan) queues_[source].push_back(std::move(p));
        if(!last_[1-source]) {
            if(*last_[source]-*first_[source]>nanoseconds(1.))
                throw InputDiscontinuity("duet waits too long for second source");
            return {};
        }
        if(std::abs(*last_[0]-*last_[1])>nanoseconds(.5))
            throw InputDiscontinuity("duet source gap exceeds 0.5 s");
        const Time end=std::min(*last_[0],*last_[1]);
        Scan ready;
        while(true) {
            int selected=-1;
            for(int i=0;i<2;++i) if(!queues_[i].empty() && queues_[i].front().time<=end &&
                (selected<0 || queues_[i].front().time<queues_[selected].front().time)) selected=i;
            if(selected<0) break;
            ready.push_back(std::move(queues_[selected].front())); queues_[selected].pop_front();
        }
        return ready;
    }
    // Initialize exclusively from intact primary packets; secondary timing cannot
    // hold back or split startup. Freeze the accepted startup watermark once,
    // then discard old returns before entering the normal dual-source merge.
    Scan pushForOdometry(Scan scan, bool initialized, std::optional<Time> watermark) {
        if(scan.empty()) throw InputDiscontinuity("duet empty cloud: no sampling-time watermark");
        const auto source=scan.front().sensor;
        if(source>1 || std::any_of(scan.begin(),scan.end(),[&](const Point& p){return p.sensor!=source;}))
            throw std::invalid_argument("invalid or mixed duet source");
        if(!initialized) return source==0 ? std::move(scan) : Scan{};
        if(!tracking_begin_) {
            if(!watermark) throw std::logic_error("dual tracking requires an initialization watermark");
            tracking_begin_=watermark;
        }
        scan.erase(std::remove_if(scan.begin(),scan.end(),[&](const Point& p){return p.time<=*tracking_begin_;}),scan.end());
        if(scan.empty()) return {};
        return push(std::move(scan));
    }
    Scan releasePrimary() {
        Scan ready(std::make_move_iterator(queues_[0].begin()),
                   std::make_move_iterator(queues_[0].end()));
        queues_[0].clear();
        queues_[1].clear();
        first_ = {};
        last_ = {};
        return ready;
    }
    std::size_t size() const {return queues_[0].size()+queues_[1].size();}
private:
    std::size_t capacity_;
    std::optional<Time> tracking_begin_;
    std::array<std::deque<Point>,2> queues_;
    std::array<std::optional<Time>,2> first_,last_;
};

// Adaptive uses acquisition time for all deadlines, including accelerated replay.
// Only the estimator thread touches this state. A new session gets a fresh guard.
class AdaptiveInput {
public:
    AdaptiveInput(std::size_t capacity, double timeout_seconds, std::size_t recovery_packets)
        : merge_(capacity), capacity_(capacity), required_(recovery_packets) {
        if (!std::isfinite(timeout_seconds) || timeout_seconds <= 0. ||
            timeout_seconds > .5 || !required_)
            throw std::invalid_argument("invalid secondary timeout (0, 0.5] or recovery count");
        timeout_ = nanoseconds(timeout_seconds);
        if (!timeout_) throw std::invalid_argument("secondary timeout is below one nanosecond");
    }

    // Missing primary IMU is a session fault, never a reason to admit another sensor.
    Scan onImu(Time stamp) {
        imu_ = stamp;
        if (!degraded_ && primary_ && *primary_ > secondary_ && stamp - secondary_ > timeout_)
            return degrade();
        return {};
    }

    Scan push(Scan scan, bool initialized, std::optional<Time> watermark) {
        if (scan.empty()) throw InputDiscontinuity("empty primary cloud");
        const auto source = scan.front().sensor;
        if (source > 1 || std::any_of(scan.begin(), scan.end(),
                [source](const Point& p) { return p.sensor != source; }))
            throw std::invalid_argument("invalid or mixed duet source");
        if (!initialized) {
            if (source) return {};
            if (!scan.empty()) {
                const Time latest = std::max_element(scan.begin(), scan.end(),
                    [](const Point& a, const Point& b) { return a.time < b.time; })->time;
                if (!startup_) startup_ = latest;
                if (latest - imu_.value_or(*startup_) > nanoseconds(.5))
                    throw InputDiscontinuity("initialization missing primary IMU coverage");
            }
            return scan;
        }
        if (!watermark) throw std::logic_error("adaptive tracking needs a watermark");
        if (!boundary_) boundary_ = secondary_ = *watermark;
        std::stable_sort(scan.begin(), scan.end(),
                         [](const Point& a, const Point& b) { return a.time < b.time; });
        const auto end = scan.back().time;
        if (!source) {
            if (!imu_ || end - *imu_ > nanoseconds(.5))
                throw InputDiscontinuity("primary LiDAR missing primary IMU coverage");
            if (primary_ && scan.front().time <= *primary_)
                throw InputDiscontinuity("late/overlapping primary packet");
            primary_ = end;
        }
        // Clip the transition packet only. A probe is scored on historical poses
        // and never enters the estimator, even when the score is accepted.
        scan.erase(scan.begin(), std::upper_bound(scan.begin(), scan.end(), *boundary_,
                   [](Time stamp, const Point& p) { return stamp < p.time; }));
        if (scan.empty()) return {};
        if (source) {
            const Time reference = primary_.value_or(*boundary_);
            if (end - reference > timeout_ || reference - end > timeout_ ||
                end - scan.front().time > timeout_) {
                if (degraded_) resetChecks();
                return {};
            }
            if (degraded_) {
                if (last_probe_ && (scan.front().time <= *last_probe_ || end - *last_probe_ > timeout_)) {
                    const bool late = scan.front().time <= *last_probe_;
                    resetChecks();
                    if (late) return {};
                }
                if (probes_.size() >= 8) resetChecks();
                last_probe_ = end;
                // At most 8 x 256 candidate points, including each packet's actual end.
                Scan probe;
                const auto count = std::min<std::size_t>(256, scan.size());
                probe.reserve(count);
                for (std::size_t i = 1; i <= count; ++i)
                    probe.push_back(scan[i * scan.size() / count - 1]);
                probes_.push_back(std::move(probe));
                return {};
            }
            if (scan.front().time <= secondary_) return {};
            if (merge_.size() + scan.size() > capacity_ || end - secondary_ > timeout_)
                return degrade();
            secondary_ = end;
        } else if (degraded_) {
            if (last_probe_ && end - *last_probe_ > timeout_) resetChecks();
            return scan;
        } else if (end - secondary_ > timeout_ || merge_.size() + scan.size() > capacity_) {
            Scan primary = degrade();
            primary.insert(primary.end(), std::make_move_iterator(scan.begin()),
                           std::make_move_iterator(scan.end()));
            return primary;
        }
        return merge_.push(std::move(scan));
    }

    template <typename Check>
    void checkRecovery(Time through, Check check) {
        while (!probes_.empty() && probes_.front().back().time <= through) {
            const auto& probe = probes_.front();
            const bool accepted = through - probe.back().time <= timeout_ && check(probe);
            probes_.pop_front();
            consecutive_ = accepted ? consecutive_ + 1 : 0;
            if (consecutive_ >= required_ && primary_) {
                // All primary points through this boundary have already been handed off.
                boundary_ = secondary_ = *primary_;
                degraded_ = false;
                resetChecks();
                break;
            }
        }
    }

    const char* status() const {
        if (!degraded_) return "dual";
        return consecutive_ || !probes_.empty() ? "checking" : "primary_only";
    }
    std::size_t consecutive() const { return consecutive_; }
    Scan drain() { return merge_.releasePrimary(); }

private:
    void resetChecks() {
        probes_.clear();
        last_probe_.reset();
        consecutive_ = 0;
    }
    Scan degrade() {
        if (primary_) boundary_ = primary_;
        degraded_ = true;
        resetChecks();
        return drain();
    }

    DualInput merge_;
    std::size_t capacity_, required_, consecutive_ = 0;
    Time timeout_, secondary_ = 0;
    std::optional<Time> boundary_, primary_, imu_, last_probe_, startup_;
    bool degraded_ = false;
    std::deque<Scan> probes_;
};
}
