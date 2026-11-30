/*
	FILE: detector_node.cpp
	--------------------------
	Run detector node
*/
#include <rclcpp/rclcpp.hpp>
#include <onboard_detector/dynamicDetector.h>

int main(int argc, char* argv[]){
    rclcpp::init(argc, argv);
    std::shared_ptr<onboardDetector::dynamicDetector> detector = std::make_shared<onboardDetector::dynamicDetector>();
    // Detection/subscriptions retain their mutually exclusive default group;
    // completed-frame queries have a separate group and cannot queue behind it.
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(detector);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}