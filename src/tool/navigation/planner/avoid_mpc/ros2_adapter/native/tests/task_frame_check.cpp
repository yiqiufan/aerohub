#include "avoid_mpc/task_frame.hpp"
#include <cassert>
int main(){
  using namespace Eigen;
  avoid_mpc::TaskFrame frame(std::acos(-1.)/2.);
  assert((frame.to_task(Vector3d(0,60.5,1.5))-Vector3d(60.5,0,1.5)).norm()<1e-12);
  Matrix4d pose=Matrix4d::Identity();
  pose.topLeftCorner<3,3>()=(AngleAxisd(.37,Vector3d::UnitX())*AngleAxisd(.6,Vector3d::UnitZ())).toRotationMatrix();
  pose.topRightCorner<3,1>()=Vector3d(2,3,4);
  const auto local=frame.pose_to_task(pose);
  const Vector3d body_point(.4,-.3,7);
  assert((local.topLeftCorner<3,3>()*body_point+local.topRightCorner<3,1>()-frame.to_task(pose.topLeftCorner<3,3>()*body_point+pose.topRightCorner<3,1>())).norm()<1e-12);
  Vector3d desired(2,-1,9.81),body_z=local.topLeftCorner<3,3>().col(2);
  assert(std::abs(desired.dot(body_z)-(frame.to_earth_rotation()*desired).dot(pose.topLeftCorner<3,3>().col(2)))<1e-12);
  assert((frame.to_earth_rotation()*local.topLeftCorner<3,3>()-pose.topLeftCorner<3,3>()).norm()<1e-12);
  assert((frame.to_task(Vector3d(0,0,9.81))-Vector3d(0,0,9.81)).norm()<1e-12);
}
