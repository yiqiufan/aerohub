#include "avoid_mpc/FrameKDMap.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
static void require(bool value, const char *message) {
  if (!value) throw std::runtime_error(message);
}
int main() {
  try {
    auto points=std::make_shared<avoid_mpc::PointCloud<avoid_mpc::PointXYZ>>();
    points->emplace_back(1,0,0); points->emplace_back(2,0,0); points->emplace_back(3,0,0);
    points->emplace_back(0,std::numeric_limits<double>::infinity(),0);
    KDTreeTwo<double> kd; kd.InitializeNew(points); kd.SearchForNearest(0,0,0,3);
    require(kd.closest_pts.size()==3,"nearest count equal to cloud size regression");
    require(kd.squared_distances[0]==1 && kd.squared_distances[2]==9,"squared distance ordering");
    kd.SearchForNearest(0,0,0,0); require(kd.closest_pts.empty(),"zero nearest count");
    kd.Clear(); kd.SearchForNearest(0,0,0,3); require(kd.closest_pts.empty(),"cleared tree query");
    avoid_mpc::MapConfig config; config.fx=8;config.fy=8;config.cx=4;config.cy=4;
    config.resizeScale=1;config.maxFrameCount=3;config.keyframeCountTh=0;
    config.Tbc(0,3)=.25;
    FrameKDMap map(config);std::vector<Eigen::Vector3d> nearest;std::vector<double> distances;
    map.QueryNearest(Eigen::Vector3d::Zero(),3,nearest,distances);
    require(nearest.empty(),"empty map query");
    Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();pose(0,3)=5;pose(1,3)=2;
    cv::Mat depth(8,8,CV_32FC1,cv::Scalar(4));
    map.AddVertex(pose,depth);map.UpdateKeyframes();
    map.QueryNearest(Eigen::Vector3d(5.25,2,4),1,nearest,distances);
    require(nearest.size()==1 && (nearest[0]-Eigen::Vector3d(5.25,2,4)).norm()<1e-6,"measurement pose and extrinsic applied once");
    for (int i=0;i<20;++i) {pose(0,3)+=.2;map.AddVertex(pose,depth);map.UpdateKeyframes();}
    require(!map.GetPtCloud().empty(),"keyframe removal retains current cloud");
    cv::Mat bad(8,8,CV_32FC1,cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
    FrameKDMap invalid(config);invalid.AddVertex(pose,bad);
    invalid.QueryNearest(Eigen::Vector3d::Zero(),3,nearest,distances);
    require(nearest.empty(),"invalid depths must not create obstacles");
    bool rejected=false;try{map.AddVertex(pose,cv::Mat(8,8,CV_8UC1));}catch(const std::invalid_argument&){rejected=true;}
    require(rejected,"unsupported depth encoding");
    // Upstream occupancy uses current-view preference, whereas its distance
    // check scans retained frames. This intentional asymmetry must stay visible.
    avoid_mpc::MapConfig domain;domain.fx=domain.fy=8;domain.cx=domain.cy=4;
    domain.resizeScale=1;domain.keyframeCountTh=0;domain.maxFrameCount=100;
    domain.Tbc.topLeftCorner<3,3>() << 0,0,1,-1,0,0,0,-1,0; // optical z is body +x
    FrameKDMap original_domain(domain);auto identity=Eigen::Matrix4d::Identity().eval();
    cv::Mat near_image(8,8,CV_32FC1,cv::Scalar(4)),far_image(8,8,CV_32FC1,cv::Scalar(6));
    original_domain.AddVertex(identity,near_image);original_domain.UpdateKeyframes();
    original_domain.AddVertex(identity,far_image);original_domain.UpdateKeyframes();
    original_domain.QueryNearest(Eigen::Vector3d(4,0,0),1,nearest,distances);
    require(nearest.size()==1 && std::abs(nearest[0].x()-6.)<1.e-6,"occupancy must retain original current-frame preference");
    require(original_domain.GetNearestDistance(Eigen::Vector3d(4,0,0))<1.e-6,"distance must retain original historical-frame domain");
    Eigen::Matrix4d reversed=identity;reversed(0,0)=-1;reversed(1,1)=-1;
    original_domain.AddVertex(reversed,near_image);original_domain.UpdateKeyframes();
    require(original_domain.GetNearestDistance(Eigen::Vector3d(4,0,0))>3.,"turning away must use original frame eviction, not persistent occupied history");
    // Preserve effective upstream linear inverse-depth resizing at a boundary.
    avoid_mpc::MapConfig sampling;FrameKDMap sampled(sampling);
    cv::Mat discontinuity(480,640,CV_32FC1,cv::Scalar(30));
    discontinuity(cv::Rect(0,0,325,480)).setTo(2);
    sampled.AddVertex(identity,discontinuity);sampled.UpdateKeyframes();
    int interpolated=0;for(const auto &pt:sampled.GetPtCloud().points)
      if(std::abs(pt.z-2.)>1.e-4 && std::abs(pt.z-30.)>1.e-4)++interpolated;
    require(interpolated>0,"upstream effective linear resize must not silently become nearest sampling");
    // Edges use the same current image pose and exactly one optical extrinsic.
    FrameKDMap base_edges(sampling);base_edges.AddVertex(identity,discontinuity);base_edges.UpdateKeyframes();
    sampling.Tbc.topLeftCorner<3,3>() << 0,0,1,-1,0,0,0,-1,0;sampling.Tbc(0,3)=.25;
    Eigen::Matrix4d shifted=identity;shifted(0,3)=5.;shifted(1,3)=-2.;
    FrameKDMap moved_edges(sampling);moved_edges.AddVertex(shifted,discontinuity);moved_edges.UpdateKeyframes();
    std::vector<Eigen::Vector3d> base_points,moved_points;std::vector<double> edge_distances;
    Eigen::Vector4d optical_query(0,0,2,1);auto camera=shifted*sampling.Tbc;
    base_edges.QueryNearest(optical_query.head<3>(),10000,base_points,edge_distances,true);
    moved_edges.QueryNearest((camera*optical_query).head<3>(),10000,moved_points,edge_distances,true);
    require(!base_points.empty() && base_points.size()==moved_points.size(),"nonempty edge transform fixture");
    for(const auto &point:base_points){
      Eigen::Vector4d homogeneous;homogeneous<<point,1.;Eigen::Vector3d expected=(camera*homogeneous).head<3>();
      double best=1.e9;for(const auto &actual:moved_points)best=std::min(best,(actual-expected).norm());
      require(best<1.e-5,"edge backprojection must use current pose and apply optical extrinsic once");
    }
    config.resizeScale=0;rejected=false;try{FrameKDMap invalid_config(config);}catch(const std::invalid_argument&){rejected=true;}
    require(rejected,"zero resize scale");
    std::cout<<"PASS map: KD cardinality, finite filtering, pose/extrinsic, lifecycle, invalid inputs\n";
    return 0;
  } catch (const std::exception &e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
