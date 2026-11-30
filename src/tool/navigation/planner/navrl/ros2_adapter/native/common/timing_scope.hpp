#pragma once
#include <chrono>
#include <rclcpp/rclcpp.hpp>
namespace navrl_native {
// Opt-in diagnostic only; measure steady duration, explicitly retain ROS clock.
class TimingScope {
 rclcpp::Node * node_; const char * stage_; bool enabled_;
 std::chrono::steady_clock::time_point start_; int64_t ros_;
public:
 TimingScope(rclcpp::Node * node,const char * stage):node_(node),stage_(stage),
 enabled_(node->get_parameter("timing_diagnostics").as_bool()),start_(std::chrono::steady_clock::now()),ros_(node->now().nanoseconds()) {}
 ~TimingScope(){
  if (!enabled_) return;
  const auto end=std::chrono::steady_clock::now();
  const double ms=std::chrono::duration<double,std::milli>(end-start_).count();
  if (ms<2.) return;
  RCLCPP_INFO(node_->get_logger(),"NAVRL_TIMING stage=%s elapsed_ms=%.3f begin_ros_ns=%lld end_ros_ns=%lld begin_wall_ns=%lld end_wall_ns=%lld",
   stage_,ms,(long long)ros_,(long long)node_->now().nanoseconds(),
   (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(start_.time_since_epoch()).count(),
   (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(end.time_since_epoch()).count());
 }
};
}
