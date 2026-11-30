#include "avoid_mpc/synchronized_state.hpp"
#include <deque>
#include <memory>
#include <iostream>
struct Sample {double time;};
using Ptr=std::shared_ptr<Sample>;
using Queue=std::deque<Ptr>;
static Queue samples(std::initializer_list<double> times){Queue q;for(double t:times)q.push_back(std::make_shared<Sample>(Sample{t}));return q;}
int main(){
 auto stamp=[](const Ptr &p){return p->time;};int failures=0;
 auto check=[&](bool pass,const char *name){std::cout<<(pass?"PASS ":"FAIL ")<<name<<'\n';if(!pass)++failures;};
 auto poses=samples({1.,1.04}),twists=samples({.99,1.04}),imus=samples({.986});Ptr p,t,i;
 check(avoid_mpc::synchronized_state(poses,twists,imus,1.05,.2,.05,stamp,p,t,i) && p->time==1. && i->time==.986,"use latest complete bundle when newest state lacks synchronous IMU");
 imus=samples({.986,1.035});
 check(avoid_mpc::synchronized_state(poses,twists,imus,1.05,.2,.05,stamp,p,t,i) && p->time==1.04,"prefer newest bundle after IMU arrives");
 poses.push_back(std::make_shared<Sample>(Sample{1.08}));
 check(avoid_mpc::synchronized_state(poses,twists,imus,1.05,.2,.05,stamp,p,t,i) && p->time==1.04,"exclude future pose");
 check(!avoid_mpc::synchronized_state(poses,twists,imus,1.4,.2,.05,stamp,p,t,i),"reject stale history");
 poses=samples({1.});twists=samples({1.});imus=samples({.94});
 check(!avoid_mpc::synchronized_state(poses,twists,imus,1.01,.2,.05,stamp,p,t,i),"preserve original 50ms skew gate");
 imus=samples({1.001});
 check(!avoid_mpc::synchronized_state(poses,twists,imus,1.01,.2,.05,stamp,p,t,i),"reject future-only IMU relative to pose");
 imus=samples({.96});
 check(!avoid_mpc::synchronized_state(poses,twists,imus,1.18,.2,.05,stamp,p,t,i),"reject independently stale IMU despite fresh-enough pose");
 return failures?1:0;
}
