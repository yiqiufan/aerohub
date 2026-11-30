#pragma once
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
namespace avoid_mpc {
// Fixed yaw about the earth origin. No route, goal-dependent rotation or reset.
class TaskFrame {
 public:
  explicit TaskFrame(double yaw) {
    if(!std::isfinite(yaw))throw std::invalid_argument("invalid task frame yaw");
    earth_from_task_=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  }
  Eigen::Matrix3d to_task_rotation() const {return earth_from_task_.transpose();}
  const Eigen::Matrix3d &to_earth_rotation() const {return earth_from_task_;}
  Eigen::Vector3d to_task(const Eigen::Vector3d &v) const {return to_task_rotation()*v;}
  Eigen::Matrix4d pose_to_task(const Eigen::Matrix4d &pose) const {
    Eigen::Matrix4d result=pose;
    result.topLeftCorner<3,3>()=to_task_rotation()*pose.topLeftCorner<3,3>();
    result.topRightCorner<3,1>()=to_task(pose.topRightCorner<3,1>());
    return result;
  }
 private:
  Eigen::Matrix3d earth_from_task_;
};
}
