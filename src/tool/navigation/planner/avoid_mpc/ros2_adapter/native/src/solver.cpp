// Native CasADi boundary, derived from Avoid-MPC HighLvlMpc.cpp (MIT, LICENSE).
#include "avoid_mpc/solver.h"
#include <casadi/casadi.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <vector>
#include <fstream>
#include <cstdint>
namespace {
constexpr int horizon=30, state_size=10, control_size=4, parameter_size=590;
struct Solver {
  casadi::Function function;
  std::ofstream trace;
  uint64_t trace_index=0;
  std::vector<double> initial, lower, upper, lower_g, upper_g, tail;
};
void text(char *out,int size,const char *message) {
  if (out && size>0) std::snprintf(out,size,"%s",message);
}
}
extern "C" void *avoid_mpc_create(const char *model, const double *weights,
  const double *gain, const double *tau, double radius, const double *limits,
  char *error,int error_size) {
  try {
    auto solver=std::make_unique<Solver>();
    casadi::Dict options;
    options["verbose"]=false; options["ipopt.tol"]=1.e-4;
    options["ipopt.max_iter"]=10; options["ipopt.warm_start_init_point"]="yes";
    options["ipopt.print_level"]=0; options["print_time"]=false;
    solver->function=casadi::nlpsol("solve","ipopt",model,options);
    solver->tail.insert(solver->tail.end(),gain,gain+4);
    solver->tail.insert(solver->tail.end(),tau,tau+4);
    solver->tail.insert(solver->tail.end(),weights,weights+25);
    solver->tail.push_back(radius);
    for (int i=0;i<=horizon;++i) {
      if (i) {
        // limits: min_z, max_z, max_xy, max_yaw_rate; same upstream layout.
        const double low[]={-limits[2],-limits[2],limits[0],-limits[3]};
        const double high[]={limits[2],limits[2],limits[1],limits[3]};
        solver->initial.insert(solver->initial.end(),4,0.);
        solver->lower.insert(solver->lower.end(),low,low+4);
        solver->upper.insert(solver->upper.end(),high,high+4);
      }
      solver->initial.insert(solver->initial.end(),10,0.);
      solver->lower.insert(solver->lower.end(),10,-casadi::inf);
      solver->upper.insert(solver->upper.end(),10,casadi::inf);

    }
    if(solver->function.numel_in("lbg")!=310)throw std::runtime_error("baseline MPC requires 310 constraints");
    solver->lower_g.assign(310,0.);solver->upper_g.assign(310,0.);
    text(error,error_size,"");return solver.release();
  } catch (const std::exception &e) {text(error,error_size,e.what());return nullptr;}
}
extern "C" int avoid_mpc_solve(void *opaque,const double *parameters,int count,
  double *controls,double *states,double *residual,char *status,int status_size) {
  try {
    if (!opaque || count!=parameter_size) throw std::invalid_argument("MPC parameter size must be 590");
    auto &solver=*static_cast<Solver*>(opaque);
    std::vector<double> p(parameters,parameters+count);
    p.insert(p.end(),solver.tail.begin(),solver.tail.end());
    if (!std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);}))
      throw std::invalid_argument("non-finite MPC parameter");
    casadi::DMDict args;
    args["x0"]=solver.initial;args["lbx"]=solver.lower;args["ubx"]=solver.upper;
    args["lbg"]=solver.lower_g;args["ubg"]=solver.upper_g;args["p"]=p;
    auto result=solver.function(args);
    auto x=result.at("x").get_elements();
    auto g=result.at("g").get_elements();
    double violation=0;
    for (size_t i=0;i<g.size();++i)
      violation=std::max(violation,std::max(solver.lower_g[i]-g[i],g[i]-solver.upper_g[i]));
    for (size_t i=0;i<x.size();++i) {
      if (!std::isfinite(x[i])) throw std::runtime_error("non-finite solver output");
      violation=std::max(violation,std::max(solver.lower[i]-x[i],x[i]-solver.upper[i]));
    }
    for (double value:g) if (!std::isfinite(value)) throw std::runtime_error("non-finite solver residual");
    if (residual) *residual=violation;
    auto stats=solver.function.stats();
    std::string state=stats.at("return_status").to_string();text(status,status_size,state.c_str());
    bool acceptable=state=="Solve_Succeeded" || state=="Solved_To_Acceptable_Level" || state=="Maximum_Iterations_Exceeded";
    // The upstream ten-iteration budget produces feasible partial iterates.
    // Never accept a failed/infeasible solve merely because a vector exists.
    if (!acceptable || violation>1.e-3) return 0;
    std::copy(x.begin()+10,x.begin()+14,controls);
    for (int k=0;k<horizon;++k) std::copy(x.begin()+14*k,x.begin()+14*k+10,states+10*k);
    if(solver.trace.is_open()) {
      // Header doubles: solve index, iteration count, max violation, objective.
      // Then status[128], p[624], warm start[430], result[430], constraints[310].
      double header[]={double(++solver.trace_index),double(int(stats.at("iter_count"))),violation,double(result.at("f").scalar())};
      char label[128]{};text(label,sizeof(label),state.c_str());
      solver.trace.write(reinterpret_cast<const char*>(header),sizeof(header));
      solver.trace.write(label,sizeof(label));
      for(const auto *values:{&p,&solver.initial,&x,&g})
        solver.trace.write(reinterpret_cast<const char*>(values->data()),values->size()*sizeof(double));
      solver.trace.flush();
    }
    solver.initial=x;return 1;
  } catch (const std::exception &e) {text(status,status_size,e.what());return 0;}
}
extern "C" int avoid_mpc_trace(void *opaque,const char *path) {
  if(!opaque)return 0;
  auto &solver=*static_cast<Solver*>(opaque);
  solver.trace.open(path,std::ios::binary);
  if(!solver.trace)return 0;
  solver.trace.write("AVMPC01\n",8);return 1;
}
extern "C" void avoid_mpc_destroy(void *solver) {delete static_cast<Solver*>(solver);}
