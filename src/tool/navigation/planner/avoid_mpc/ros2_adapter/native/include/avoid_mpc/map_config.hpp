#pragma once
#include <Eigen/Dense>
namespace avoid_mpc {
struct MapConfig {
  double fx=320, fy=320, cx=320, cy=240, pixel2Meter=1;
  double depthMax=100, depthMin=.1, resizeScale=10;
  double keyframeDistanceTh=.1, safetyDistance=.2;
  int keyframeCountTh=10, maxFrameCount=100;
  Eigen::Matrix4d Tbc=Eigen::Matrix4d::Identity();
};
}
