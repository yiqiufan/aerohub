// Native port of locked AvoidanceStateMachine forward/global_goal planning semantics.
// No project guide/search/recovery; see docs/Avoid-MPC源码边界审计.md.
#pragma once
#include "avoid_mpc/FrameKDMap.h"
#include "avoid_mpc/solver.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <string>
#include <limits>
#include <chrono>
#include <functional>
namespace avoid_mpc {
using State=std::array<double,10>;
struct PlannerDiagnostics {
  double solver_wall_s=0.,step_wall_s=0.;
  double first_reference_distance=std::numeric_limits<double>::infinity();
  int edge_queries=0,edge_candidates=0,solves=0;
  Eigen::Vector3d last_edge=Eigen::Vector3d::Zero();
};
class Planner {
 public:
  explicit Planner(void *solver,double clearance=.2,bool forward=false):solver_(solver),clearance_(clearance),forward_(forward) {
    if(!std::isfinite(clearance)||clearance<=0)throw std::invalid_argument("invalid waypoint clearance");
  }
  // Observer is diagnostic only; receives the original first-reference query
  // and edge selection before each genuine solver call.
  std::function<void(int,const Eigen::Vector3d &,double,bool,bool,const Eigen::Vector3d &)> observer;
  void reset(){initialized_=false;}
  const PlannerDiagnostics &diagnostics()const{return diagnostics_;}
  bool step(FrameKDMap &map,const State &state,const Eigen::Vector3d &target,
            double yaw,double speed,std::array<double,4> &command,double &residual,std::string &status,
            const Eigen::Vector3d *measured_position=nullptr){
    (void)yaw; // Upstream references and published heading are fixed zero.
    const auto begin=std::chrono::steady_clock::now();diagnostics_=PlannerDiagnostics{};
    auto finish=[&]{diagnostics_.step_wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();};
    if(!initialized_){
      // InitCircleState: initial 3m x-axis seed, constant task height.
      for(int k=0;k<30;++k){refs_[k]=State{};refs_[k][0]=3.*k/30.;refs_[k][2]=target.z();}
      initialized_=true;
    }
    // GetInitPath(global_goal), including the upstream fixed x-speed tail.
    Eigen::Vector3d last(refs_[29][0],refs_[29][1],refs_[29][2]);
    Eigen::Vector3d delta=target-last;
    // Explicit zero-distance guard avoids normalized(0) at the terminal goal.
    if(delta.norm()>0.)last+=delta.normalized()*std::min(delta.norm(),speed*.033);
    // Original GetInitPath(forward): fixed task height and task x-axis.
    if(forward_)last=Eigen::Vector3d(std::min(500.,speed+(measured_position?measured_position->x():state[0])),0.,target.z());
    for(int k=0;k<29;++k){refs_[k]=refs_[k+1];refs_[k][2]=last.z();}
    refs_[29]=State{};std::copy(last.data(),last.data()+3,refs_[29].begin());refs_[29][4]=speed;
    bool safe=true;
    for(int iteration=0;iteration<3;++iteration){
      safe=true;
      Eigen::Vector3d first(refs_[0][0],refs_[0][1],refs_[0][2]);
      const double distance=map.GetNearestDistance(first);
      if(iteration==0)diagnostics_.first_reference_distance=distance;
      bool edge_found=false;Eigen::Vector3d selected_edge=Eigen::Vector3d::Zero();
      if(distance<=clearance_){
        ++diagnostics_.edge_queries;
        std::vector<Eigen::Vector3d> edges;std::vector<double> distances;
        map.QueryNearest(first,1,edges,distances,true);
        diagnostics_.edge_candidates+=int(edges.size());
        if(edges.empty())safe=false;
        else{edge_found=true;selected_edge=edges[0];diagnostics_.last_edge=edges[0];std::copy(edges[0].data(),edges[0].data()+3,refs_[0].begin());}
      }
      std::array<double,590> p{};std::copy(state.begin(),state.end(),p.begin());
      bool replan=false;
      for(int k=0;k<30;++k){
        std::copy(refs_[k].begin(),refs_[k].end(),p.begin()+10+10*k);
        std::vector<Eigen::Vector3d> obstacles;std::vector<double> distances;
        map.QueryNearest(Eigen::Vector3d(refs_[k][0],refs_[k][1],refs_[k][2]),3,obstacles,distances);
        replan|=distances.empty() || std::sqrt(distances[0])<=clearance_;
        for(int j=0;j<3;++j)for(int axis=0;axis<3;++axis)p[310+9*k+3*j+axis]=j<int(obstacles.size())?obstacles[j][axis]:10000.;
      }
      if(iteration>0 && !replan && safe)break;
      // GetRefStates retains upstream terminal x push and y=0, even in global_goal.
      State terminal=refs_[29];
      // Upstream terminal uses raw mPos, not latency-projected state position.
      const double origin_x=measured_position ? measured_position->x() : state[0];
      terminal[0]+=std::max(0.,speed-std::max(0.,terminal[0]-origin_x));terminal[1]=0.;
      std::copy(terminal.begin(),terminal.end(),p.begin()+580);
      std::array<double,300> states{};char message[512]{};const auto solve_begin=std::chrono::steady_clock::now();
      if(observer)observer(iteration,first,distance,distance<=clearance_,edge_found,selected_edge);
      ++diagnostics_.solves;
      const bool solved=avoid_mpc_solve(solver_,p.data(),p.size(),command.data(),states.data(),&residual,message,sizeof(message));
      diagnostics_.solver_wall_s+=std::chrono::duration<double>(std::chrono::steady_clock::now()-solve_begin).count();status=message;
      // Platform safety difference: never dispatch an infeasible or rejected iterate.
      if(!solved){finish();return false;}
      for(int k=0;k<30;++k)std::copy(states.begin()+10*k,states.begin()+10*k+10,refs_[k].begin());
    }
    if(!safe){
      command={std::clamp(-.3*state[4]-.3*state[7],-10.,10.),std::clamp(-.3*state[5]-.3*state[8],-10.,10.),
               std::clamp(9.8-.3*state[6]-.3*state[9],-15.,15.),0.};
      status="braking_no_safe_edge";
    }
    finish();return true;
  }
 private:
  PlannerDiagnostics diagnostics_;void *solver_;double clearance_;bool initialized_=false,forward_=false;std::array<State,30> refs_{};
};
}
