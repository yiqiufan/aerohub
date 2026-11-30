// Select the newest complete causal state bundle inside the existing budgets.
#pragma once
#include <cmath>
namespace avoid_mpc {
template<class Queue,class Stamp>
auto causal_sample(const Queue &queue,double time,double skew,Stamp stamp)
    -> typename Queue::value_type {
  for(auto it=queue.rbegin();it!=queue.rend();++it){
    const double age=time-stamp(*it);
    if(age<0)continue;
    return age<=skew ? *it : typename Queue::value_type{};
  }
  return {};
}
template<class Poses,class Twists,class Imus,class Stamp>
bool synchronized_state(const Poses &poses,const Twists &twists,const Imus &imus,
                        double now,double max_age,double skew,Stamp stamp,
                        typename Poses::value_type &pose,
                        typename Twists::value_type &twist,
                        typename Imus::value_type &imu){
  for(auto it=poses.rbegin();it!=poses.rend();++it){
    const double time=stamp(*it),age=now-time;
    if(age<0)continue;
    if(age>max_age)break;
    auto candidate_twist=causal_sample(twists,time,skew,stamp);
    auto candidate_imu=causal_sample(imus,time,skew,stamp);
    if(!candidate_twist || !candidate_imu)continue;
    // Individual sensor ages keep the same limit as the state age.
    if(now-stamp(candidate_twist)>max_age || now-stamp(candidate_imu)>max_age)continue;
    pose=*it;twist=candidate_twist;imu=candidate_imu;return true;
  }
  return false;
}
}
