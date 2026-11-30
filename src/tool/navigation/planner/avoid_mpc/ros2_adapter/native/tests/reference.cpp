// Offline baseline only: compile the locked, unchanged HighLvlMpc.cpp.
#include "HighLvlMpc.h"
extern "C" void *reference_create(const char *model,const double *weights,const double *gain,const double *tau) {
  auto *s=new ObstacleAvoidanceMPC(1.,.033,model);
  s->SetupWeights(std::vector<double>(weights,weights+25));s->SetupGains(std::vector<double>(gain,gain+4));
  s->SetupTau(std::vector<double>(tau,tau+4));s->SetDroneRadius(.5);s->SetDroneAccelLimits(5,15,10,10);return s;
}
extern "C" void reference_solve(void *ctx,const double *p,double *u,double *states) {
  std::vector<double> controls;std::vector<std::vector<double>> path;
  static_cast<ObstacleAvoidanceMPC*>(ctx)->Solve(std::vector<double>(p,p+590),controls,path);
  std::copy(controls.begin(),controls.end(),u);
  for(int k=0;k<30;++k)std::copy(path[k].begin(),path[k].begin()+10,states+10*k);
}
extern "C" void reference_destroy(void *ctx) {delete static_cast<ObstacleAvoidanceMPC*>(ctx);}
