#pragma once
#include <cmath>
#include <deque>
#include <cstddef>

namespace uav_follow_reference_velocity {
// Delivery may precede this consumer's ROS /clock callback. Preserve source and
// arrival times; never make a future sample current by changing either clock.
template<class T> class StampedInbox {
public:
  struct Sample {T value;double stamp,received;};
  void push(const T & value,double stamp,double received) {
    if (!std::isfinite(stamp) || stamp<=0 || !std::isfinite(received) || received<=0) return;
    samples_.push_back({value,stamp,received});
    if (samples_.size()>64) samples_.pop_front();
  }
  const Sample * select(double now,double wall,double age) {
    for (auto it=samples_.begin();it!=samples_.end();) {
      if (wall-it->received>age) it=samples_.erase(it);else ++it;
    }
    const Sample * best=nullptr;
    for (const auto & sample:samples_) {
      if (sample.stamp<=now && now-sample.stamp<=age && sample.received<=wall &&
          (!best || sample.stamp>best->stamp)) best=&sample;
    }
    return best;
  }
  void clear() {samples_.clear();}
private:
  std::deque<Sample> samples_;
};
}
