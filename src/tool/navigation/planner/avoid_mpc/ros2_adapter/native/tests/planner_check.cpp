// Reference methods below are extracted verbatim from locked upstream, offline only.
#include "avoid_mpc/planner.hpp"
#include <list>
#include <iostream>
#include <stdexcept>
#include <cstring>
namespace ros {struct Time {static Time now(){return {};}double toSec()const{return 0.;}};}
namespace Param {struct Task {double farestPoint=500.;};inline Task GetTaskParam(){return {};}}
#define ROS_WARN(...) ((void)0)
using ObstacleList=std::vector<std::list<Eigen::Vector3d>>;
class AvoidanceStateMachine {
 public:
  FrameKDMap &mKeyFrameMap;int mMpcN=30,mParamNearestPointSum=3;
  double mHeight=2.,mSpeed=1.,mMpcT=1.,mMpcDt=.033,mParamDecay=.015,mParamSafteyDistance=.2;
  std::string mStrTask="global_goal";
  Eigen::Vector3d mPos=Eigen::Vector3d::Zero();Eigen::Quaterniond mQuat=Eigen::Quaterniond::Identity();
  std::vector<std::vector<double>> mRefPath;std::vector<double> mStateGlobalGoal,mVecStateQuad;
  explicit AvoidanceStateMachine(FrameKDMap &map):mKeyFrameMap(map){}
  void GetCurStateQuad(double){} // Caller supplies the identical frozen test state.
  void InitCircleState();void GetInitPath();bool ProcessWaypoints(ObstacleList&);
  std::vector<double> GetRefStates(const ObstacleList&);bool PlanWapionts();
};
#include "upstream_planner_methods.inc"
static std::vector<std::array<double,590>> parameters;
extern "C" int avoid_mpc_solve(void*,const double *p,int n,double *u,double *states,double *residual,char *status,int size){
 if(n!=590)throw std::runtime_error("wrong parameter size");
 parameters.emplace_back();std::copy(p,p+n,parameters.back().begin());
 // Deterministic prediction perturbations exercise rolling position/velocity/altitude.
 for(int k=0;k<30;++k)for(int j=0;j<10;++j)states[10*k+j]=p[10+10*k+j]+.0001*(k+1)*(j+1);
 u[0]=u[1]=u[3]=0;u[2]=9.81;*residual=0;std::strncpy(status,"test",size);return 1;
}
void require(bool ok,const char *why){if(!ok)throw std::runtime_error(why);}
void parity(FrameKDMap &map,const Eigen::Vector3d &goal,double clearance,bool forward=false){
 AvoidanceStateMachine reference(map);reference.mParamSafteyDistance=clearance;reference.mStrTask=forward?"forward":"global_goal";reference.InitCircleState();
 reference.mStateGlobalGoal={goal.x(),goal.y(),goal.z(),0,0,0,0,0,0,0};
 avoid_mpc::Planner native(nullptr,clearance,forward);
 for(int round=0;round<5;++round){
  avoid_mpc::State state{};state[0]=.07*round;state[1]=-.04*round;state[2]=2.;state[4]=.3;state[5]=-.2;
  reference.mVecStateQuad.assign(state.begin(),state.end());
  const Eigen::Vector3d measured(state[0]-.02,state[1]+.03,state[2]);reference.mPos=measured;
  reference.GetInitPath();std::vector<std::array<double,590>> expected;bool safe=true;
  for(int iteration=0;iteration<3;++iteration){
   safe=reference.PlanWapionts();ObstacleList obstacles;bool replan=reference.ProcessWaypoints(obstacles);
   if(iteration>0 && !replan && safe)break;
   auto p=reference.GetRefStates(obstacles);require(p.size()==590,"upstream parameter layout");
   expected.emplace_back();std::copy(p.begin(),p.end(),expected.back().begin());
   for(int k=0;k<30;++k)for(int j=0;j<10;++j)reference.mRefPath[k][j]=p[10+10*k+j]+.0001*(k+1)*(j+1);
  }
  parameters.clear();std::array<double,4> command{};double residual;std::string status;
  require(native.step(map,state,goal,0.,1.,command,residual,status,&measured),"native solve failed");
  require(parameters.size()==expected.size(),"solver call/state transition differs");
  for(size_t k=0;k<parameters.size();++k)for(int j=0;j<590;++j)
   require(std::abs(parameters[k][j]-expected[k][j])<1.e-11,"reference/obstacle/terminal parameter differs");
  require((status=="braking_no_safe_edge")==!safe,"upstream final braking decision differs");
 }
}
int main(){
 avoid_mpc::MapConfig c;FrameKDMap empty(c);parity(empty,{0,4,2},.2);parity(empty,{5,-3,2},.2);
 FrameKDMap surface(c);cv::Mat depth(480,640,CV_32FC1,cv::Scalar(.6));
 surface.AddVertex(Eigen::Matrix4d::Identity(),depth);surface.UpdateKeyframes();parity(surface,{1,0,2},2.);
 FrameKDMap edge(c);depth.setTo(10);depth(cv::Rect(0,0,320,480)).setTo(2);
 edge.AddVertex(Eigen::Matrix4d::Identity(),depth);edge.UpdateKeyframes();parity(edge,{-2,5,2},1.);
 parity(empty,{60.5,0,2},.2,true);parity(surface,{60.5,0,2},2.,true);parity(edge,{60.5,0,2},1.,true);
 std::cout<<"PASS 7 scenarios x 5 rolling steps: all 590 solver parameters, solve counts and braking match extracted upstream methods at identical frozen state\n";
}
