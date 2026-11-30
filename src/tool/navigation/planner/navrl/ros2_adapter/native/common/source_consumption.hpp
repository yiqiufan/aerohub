#pragma once
#include <cmath>
#include <chrono>
#include <cstdint>
#include <string>
#include <cstdio>
#include <std_msgs/msg/header.hpp>

namespace navrl_native {
// Called only from a serialized executor group. Completion is not reception.
struct SourceConsumption {
  std_msgs::msg::Header pending_sensor, pending_state, consumed_sensor, consumed_state;
  std_msgs::msg::Header processing_sensor, processing_state;
  std::uint64_t revision = 0;
  bool pending = false, processing = false, ready = false;
  std::chrono::steady_clock::time_point completed_wall, pending_wall;
  bool timing_enabled=false; std::string trace_name;
  void trace(const char * phase,const std_msgs::msg::Header & source,int64_t ros_ns) const {
    if (!timing_enabled) return;
    std::fprintf(stderr,"NAVRL_SOURCE node=%s phase=%s source_ns=%lld ros_ns=%lld wall_ns=%lld revision=%llu\n",
      trace_name.c_str(),phase,(long long)(int64_t(source.stamp.sec)*1000000000+source.stamp.nanosec),
      (long long)ros_ns,(long long)std::chrono::duration_cast<std::chrono::nanoseconds>(
       std::chrono::steady_clock::now().time_since_epoch()).count(),(unsigned long long)revision);
  }
  double max_age = 0.5, max_skew = 0.05;
  std::string world_frame = "map";
  static double seconds(const std_msgs::msg::Header & h) {
    return double(h.stamp.sec) + 1e-9*double(h.stamp.nanosec);
  }
  bool accept(const std_msgs::msg::Header & sensor, const std_msgs::msg::Header & state, double now) {
    const double a=seconds(sensor), b=seconds(state);
    const char * reason=sensor.frame_id.empty() || state.frame_id!=world_frame ? "frame" :
      a<=0 || b<=0 ? "invalid_stamp" :
      a-now>max_skew ? "future_sensor" : b-now>max_skew ? "future_state" :
      now-a>max_age || now-b>max_age ? "age" : std::abs(a-b)>max_skew ? "skew" :
      a<=seconds(pending_sensor) ? "order" : nullptr;
    if(reason) {
      if(timing_enabled) std::fprintf(stderr,
        "NAVRL_SOURCE_REJECT node=%s reason=%s sensor_ns=%lld state_ns=%lld ros_ns=%lld wall_ns=%lld\n",
        trace_name.c_str(),reason,(long long)(int64_t(sensor.stamp.sec)*1000000000+sensor.stamp.nanosec),
        (long long)(int64_t(state.stamp.sec)*1000000000+state.stamp.nanosec),
        (long long)int64_t(now*1e9),(long long)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
      return false;
    }
    // A bounded lead over the last /clock packet is staged, never integrated early.
    // Keep measurement stamps intact; begin() retains the original age/future gates.
    pending_sensor=sensor; pending_state=state; pending=true;
    pending_wall=std::chrono::steady_clock::now();
    trace("accepted",sensor,int64_t(now*1e9));
    return true;
  }
  bool begin(double now) {
    if (!pending) return false;
    const double a=seconds(pending_sensor), b=seconds(pending_state);
    if (now-a>max_age || now-b>max_age ||
        std::chrono::duration<double>(std::chrono::steady_clock::now()-pending_wall).count()>max_age) {
      trace("expired_pending",pending_sensor,int64_t(now*1e9));
      pending=false;
      return false;
    }
    if (a>now || b>now) return false;
    processing_sensor=pending_sensor; processing_state=pending_state;
    pending=false; processing=true; ready=false;
    return true;
  }
  void complete() {
    consumed_sensor=processing_sensor; consumed_state=processing_state;
    processing=false; ready=true; ++revision;
    completed_wall=std::chrono::steady_clock::now();
  }
  bool fresh(double now) const {
    const double a=seconds(consumed_sensor),b=seconds(consumed_state);
    return ready && std::chrono::duration<double>(std::chrono::steady_clock::now()-completed_wall).count()<=max_age && !processing && a>0 && b>0 && a<=now && b<=now &&
      now-a<=max_age && now-b<=max_age;
  }
};
}
