// Replay actual computed/source times against the production execution gate.
// Input: sequence computed_s observed_s vx vy vz, timestamps translated to small positive seconds.
#include <iostream>
#include <iomanip>
#include <vector>
#include "uav_follow_reference_velocity/stream_session.hpp"
using Gate=uav_follow_reference_velocity::StreamSession;
int main(){
 std::vector<Gate::Command> commands;Gate::Command c;c.session="replay";c.frame="earth";c.revision=1;c.safety_valid=true;
 while(std::cin>>c.sequence>>c.computed>>c.observed>>c.velocity[0]>>c.velocity[1]>>c.velocity[2])commands.push_back(c);
 if(commands.empty())return 2;
 const double begin=commands.front().computed-.02;
 for(int phase=0;phase<20;++phase){
  Gate::Config cfg;cfg.frame="earth";cfg.max_axes={{.5,.5,.5}};Gate g(cfg);g.start("replay",1,begin,1.,true);
  auto evidence=[](double t){Gate::Evidence e;e.pose_stamp=e.twist_stamp=e.platform_stamp=e.mode_stamp=t;e.flying=e.speed_mode=e.owns_motion=true;return e;};
  g.tick(begin,1.,evidence(begin));size_t index=0;Gate::Command last;bool expired=false;
  for(double tick=begin+phase*.001;tick<=commands.back().computed+.001;tick+=.02){
   while(index<commands.size() && commands[index].computed<=tick){const auto & x=commands[index++];if(g.accept(x,x.computed,1.+x.computed-begin))last=x;}
   g.tick(tick,1.+tick-begin,evidence(tick));
   if(g.phase()==Gate::Phase::STOPPING){
    std::cout<<std::setprecision(12)<<"phase_ms="<<phase<<" sequence="<<last.sequence<<" computed_age_ms="<<(tick-last.computed)*1000<<" observation_age_ms="<<(tick-last.observed)*1000<<" next_sequence="<<(index<commands.size()?commands[index].sequence:0)<<" next_in_ms="<<(index<commands.size()?(commands[index].computed-tick)*1000:0)<<" reason="<<g.reason()<<"\n";expired=true;break;
   }
  }
  if(!expired)std::cout<<"phase_ms="<<phase<<" no expiry\n";
 }
}
