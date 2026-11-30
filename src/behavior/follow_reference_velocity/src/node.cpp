#include <follow_reference_behavior/follow_reference_behavior.hpp>
#include <rclcpp/rclcpp.hpp>
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<FollowReferenceBehavior>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
  executor.add_node(node);executor.spin();rclcpp::shutdown();
}
