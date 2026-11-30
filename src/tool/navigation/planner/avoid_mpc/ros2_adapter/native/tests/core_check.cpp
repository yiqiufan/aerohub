#include "avoid_mpc/solver.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
extern "C" void *reference_create(const char*,const double*,const double*,const double*);
extern "C" void reference_solve(void*,const double*,double*,double*);
extern "C" void reference_destroy(void*);
int main(int argc,char **argv){
  if(argc!=2){std::cerr<<"usage: core_check model.so\n";return 2;}
  const double weights[]={50,50,100,100,1,1,1,0,0,0,0,10,50,100,0,1,1,0,1,1,.3,.3,.5,1,1.2};
  const double gain[]={.9,1.1,.95,1},tau[]={6.09837416,6.21675029,15.79816293,0},limits[]={5,15,10,10};
  char status[2048]{};void *native=avoid_mpc_create(argv[1],weights,gain,tau,.5,limits,status,sizeof(status));
  if(!native){std::cerr<<status<<'\n';return 1;}
  void *original=reference_create(argv[1],weights,gain,tau);int failed=0;
  for(int round=0;round<6;++round){
    std::array<double,590> p{};
    p[0]=.03*round;p[2]=1.5;
    for(int k=0;k<30;++k){p[10+10*k]=p[0]+.033*(k+1);p[12+10*k]=1.5;p[14+10*k]=1.;}
    for(int k=310;k<580;++k)p[k]=10000.;
    if(round>=3) for(int k=0;k<30;++k){p[310+9*k]=2.;p[311+9*k]=.8;p[312+9*k]=1.5;}
    p[580]=p[0]+1.;p[582]=1.5;p[584]=1.;
    double u[4]{},ref_u[4]{},states[300]{},ref_states[300]{},residual=0;
    reference_solve(original,p.data(),ref_u,ref_states);
    int ok=avoid_mpc_solve(native,p.data(),p.size(),u,states,&residual,status,sizeof(status));
    double error=0;
    for(int i=0;i<4;++i)error=std::max(error,std::abs(u[i]-ref_u[i]));
    for(int i=0;i<300;++i)error=std::max(error,std::abs(states[i]-ref_states[i]));
    std::cout<<"round="<<round<<" accepted="<<ok<<" status="<<status<<" residual="<<residual<<" max_error="<<error<<'\n';
    if(!ok||error>1e-7)failed++;
  }
  double p[590]{},u[4]{},states[300]{},residual=0;p[0]=std::numeric_limits<double>::quiet_NaN();
  if(avoid_mpc_solve(native,p,590,u,states,&residual,status,sizeof(status)))failed++;
  std::cout<<"nan_rejection="<<status<<'\n';
  if(avoid_mpc_solve(native,p,589,u,states,&residual,status,sizeof(status)))failed++;
  reference_destroy(original);avoid_mpc_destroy(native);
  std::cout<<(failed?"FAIL":"PASS")<<" native/reference MPC numerical parity and invalid-input rejection\n";
  return failed?1:0;
}
