#include <iostream>
#include <stdexcept>
#include <random>
#include <cmath>
#include <map_manager/raycast/raycast.h>

int main() {
  RayCaster caster;
  const Eigen::Vector3d endpoint(24,0,10), body(0,0,10);
  if (!caster.setInput(endpoint,body)) {throw std::runtime_error("invalid fixture");}
  Eigen::Vector3d voxel;
  bool visited_body=false, visited_neighbor=false;
  int count=0;
  while (caster.step(voxel)) {
    visited_body |= voxel==body;
    visited_neighbor |= voxel==Eigen::Vector3d(1,0,10);
    if (++count>100) {throw std::runtime_error("ray iterator did not terminate");}
  }
  if (visited_body || !visited_neighbor) {throw std::runtime_error("endpoint-exclusion assumption changed");}
  // Rotated sensor returns reproduce the old fractional-grid divergence.
  int cases=0;
  auto check=[&](const Eigen::Vector3d & start,const Eigen::Vector3d & end) {
    RayCaster ray;ray.setInput(start,end);Eigen::Vector3d point;
    const Eigen::Vector3d lo=start.array().floor().matrix().cwiseMin(end.array().floor().matrix());
    const Eigen::Vector3d hi=start.array().floor().matrix().cwiseMax(end.array().floor().matrix());
    const int bound=int((hi-lo).sum())+1;int n=0;
    while(ray.step(point)) {
      if (++n>bound || (point.array()<lo.array()).any() || (point.array()>hi.array()).any())
        throw std::runtime_error("DDA left segment voxel bounds or failed to terminate");
      if ((point==end.array().floor().matrix())) throw std::runtime_error("included excluded endpoint");
    }
    ++cases;
  };
  const double q=std::sqrt(.5);const Eigen::Quaterniond rotation(q,0,0,q);
  for(int x=-20;x<=20;++x)for(int z=-10;z<=10;++z)
    check((rotation*Eigen::Vector3d(x/10.,-2.,z/10.)+Eigen::Vector3d(1,2,2.4))/.1,
          Eigen::Vector3d(1,2,2.4)/.1);
  std::mt19937 rng(197);std::uniform_real_distribution<double> value(-50,50);
  for(int i=0;i<5000;++i)check(Eigen::Vector3d(value(rng),value(rng),value(rng)),Eigen::Vector3d(value(rng),value(rng),value(rng)));
  for(int axis=0;axis<3;++axis)for(int sign:{-1,1}) {
    Eigen::Vector3d a=Eigen::Vector3d::Zero(),b=Eigen::Vector3d::Zero();b[axis]=sign*10;
    check(a,b);check(b,a);
  }
  check(Eigen::Vector3d(.1,.2,.3),Eigen::Vector3d(.8,.7,.6));
  std::cout << "{\"scope\":\"actual DDA iterator, axis-aligned fixture\","
            << "\"visited_body_voxel\":false,\"visited_adjacent_voxel\":true,"
            << "\"visited_voxel_count\":" << count << ",\"additional_segment_cases\":" << cases << "}\n";
}
