// Derived from NavRL 3725bcc2e7c1be4ecf1455d922299ae85042603a.
// Copyright (c) 2025 Zhefan Xu. MIT license: LICENSE.upstream.
// Project-maintained native implementation; see provenance.json and README.md.
/*
	FILE: safeAction.cpp
	--------------------------------------
	safe action header file
*/
#ifndef SAFE_ACTION_H
#define SAFE_ACTION_H
#include <rclcpp/rclcpp.hpp>
#include <eigen3/Eigen/Eigen>
#include <navigation_runner/solver.h>
#include <navigation_runner/utils.h>
#include <navigation_runner/srv/get_safe_action.hpp>
#include <navigation_runner/srv/get_safe_action_checked.hpp>
#include <onboard_detector/detectors/dbscan.h>
#include <visualization_msgs/msg/marker_array.hpp>

using std::cout; using std::endl;
namespace navigationRunner{
    class safeAction : public rclcpp::Node{
    private:
		std::string ns_;
		std::string hint_;

        bool solve(const std::shared_ptr<navigation_runner::srv::GetSafeAction::Request> req,
                   const std::shared_ptr<navigation_runner::srv::GetSafeAction::Response> res,
                   const navigation_runner::srv::GetSafeActionChecked::Request * geometry);
        std::string last_error_,world_frame_;
        std::vector<Vector3> staticBoxSizes_,dynBoxSizes_;

        // ROS
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr staticObsVisPub_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr dynObsVisPub_;
        rclcpp::TimerBase::SharedPtr staticObsVisTimer_;
        rclcpp::TimerBase::SharedPtr dynObsVisTimer_;
        rclcpp::Service<navigation_runner::srv::GetSafeAction>::SharedPtr getSafeActionServer_;

        rclcpp::Service<navigation_runner::srv::GetSafeActionChecked>::SharedPtr checkedServer_;

        // clustering
        std::shared_ptr<onboardDetector::DBSCAN> dbCluster_;

        // parameters
		double timeHorizon_;
        double responseTime_ = 0.;
        bool responseTrajectory_ = false;
        bool measuredVelocity_ = false;
		double timeStep_;
		double minHeight_;
		double maxHeight_;
		double safetyDist_;
		bool useSafetyInStatic_ = true;

        // data
		std::vector<Vector3> staticObsPosVec_;
		std::vector<double> staticObsSizeVec_;
		std::vector<Vector3> dynObsPosVec_;
		std::vector<double> dynObsSizeVec_;

    public:
        safeAction();
        void initParam();
		Plane getORCAPlane(const Vector3& agentPos, const Vector3& agentVel, double agentRadius,
						   const Vector3& obsPos, const Vector3& obsVel, double obsRadius, bool useCircle, bool& inVO);
		bool getSafeAction(const std::shared_ptr<navigation_runner::srv::GetSafeAction::Request> req,
						   const std::shared_ptr<navigation_runner::srv::GetSafeAction::Response> res);
        void getClusters(const std::vector<Eigen::Vector3d>& points, std::vector<std::vector<Eigen::Vector3d>>& clusters);
        void staticObsVisCallback();
        void dynObsVisCallback();
    };
}

#endif