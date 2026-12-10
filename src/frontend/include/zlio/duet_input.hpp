#pragma once
#include <algorithm>
#include <array>
#include <deque>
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
    std::size_t size() const {return queues_[0].size()+queues_[1].size();}
private:
    std::size_t capacity_;
    std::array<std::deque<Point>,2> queues_;
    std::array<std::optional<Time>,2> first_,last_;
};
}
