#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "uav_follow_reference_velocity/stream_session.hpp"
using Gate=uav_follow_reference_velocity::StreamSession;
using Output=Gate::Output;
using Phase=Gate::Phase;
Gate::Evidence evidence(double now) {
  Gate::Evidence e;
  e.pose_stamp=e.twist_stamp=e.platform_stamp=e.mode_stamp=now;
  e.flying=e.speed_mode=e.owns_motion=true;return e;
}
Gate::Command frame(double now) {
  Gate::Command c;c.session="A";c.revision=1;c.sequence=1;c.frame="odom";
  c.computed=c.observed=now;c.velocity={{.2,.1,0}};c.safety_valid=true;return c;
}
int main() {
  Gate::Config config;
  {
    // Real stage3 sequence 1276: exact squared norm is <= 1.5^2, while
    // summing rounded double products spuriously exceeds the configured bound.
    Gate::Config boundary;boundary.max_norm=1.5;boundary.max_axes={{1.5,1.5,1.5}};
    Gate g(boundary);assert(g.start("A",1,10.,10.,true));
    g.tick(10.,10.,evidence(10.));auto c=frame(10.);
    c.velocity={{-0.12332068473116768, 1.4939089393637561, -0.05502808016361424}};assert(g.accept(c,10.,10.));
    // The next representable outward component must still be rejected.
    c.sequence=2;c.velocity={{std::nextafter(1.5,2.),0.,0.}};
    assert(!g.accept(c,10.,10.));
    c.velocity={{1.5,1e-7,0.}};assert(!g.accept(c,10.,10.));
  }
  {
    // Actual failed trace, translated in time: freshly computed commands can
    // share an old source. Zero transport delay still expires before next epoch.
    Gate g(config);assert(g.start("A",1,9.99,9.99,true));
    g.tick(9.99,9.99,evidence(9.99));auto old=frame(10.);old.observed=9.810996;
    assert(g.accept(old,10.,10.));assert(g.tick(10.,10.,evidence(10.))==Output::SPEED);
    assert(g.tick(10.12,10.12,evidence(10.12))==Output::HOLD);
    assert(g.reason()=="source observation expired");
    auto late=frame(10.141003);late.sequence=2;late.observed=10.018006;
    assert(!g.accept(late,10.141003,10.141003));
  }
  {
    Gate g(config);assert(!g.start("A",1,10,10,false));
    assert(g.tick(10,10,evidence(10))==Output::QUIET);
    assert(g.start("A",1,10,10,true));
    assert(g.tick(10,10,evidence(10))==Output::HOLD);
    assert(g.accept(frame(10),10,10));
    assert(g.tick(10,10,evidence(10))==Output::SPEED);
    assert(!g.accept(frame(10),10,10));  // sequence replay
    auto c=frame(10.01);c.sequence=2;c.revision=2;assert(!g.accept(c,10.01,10.01));
    c.revision=1;c.frame="map";assert(!g.accept(c,10.01,10.01));
    c.frame="odom";c.velocity[0]=2;assert(!g.accept(c,10.01,10.01));
    c.velocity[0]=std::numeric_limits<double>::quiet_NaN();assert(!g.accept(c,10.01,10.01));
    c=frame(10.01);c.sequence=2;c.velocity={{.8,.8,0}};assert(!g.accept(c,10.01,10.01));
    c=frame(10.01);c.sequence=2;c.observed=9.99;assert(!g.accept(c,10.01,10.01)); // source rollback within age budget
    c=frame(10.02);c.sequence=2;assert(!g.accept(c,10.01,10.01)); // future calculation
    c=frame(10.01);c.sequence=2;c.safety_valid=false;assert(!g.accept(c,10.01,10.01));
    c.safety_valid=true;c.observed=9.;assert(!g.accept(c,10.01,10.01));
    // Invalid arrivals never refresh the lease.
    assert(g.tick(10.16,10.16,evidence(10.16))==Output::HOLD);
    assert(g.phase()==Phase::STOPPING);
    assert(!g.accept(frame(10.17),10.17,10.17));
  }
  {
    Gate g(config);assert(g.start("A",1,20,20,true));assert(g.tick(20,20,evidence(20))==Output::HOLD);assert(g.accept(frame(20),20,20));
    assert(g.tick(20,20,evidence(20))==Output::SPEED);g.cancel();assert(g.command()==nullptr);
    auto e=evidence(20.01);assert(g.tick(20.01,20.01,e)==Output::HOLD);
    e.hold_mode=true;e.speed_mode=false;e.actual_speed=.5;
    assert(g.tick(20.02,20.02,e)==Output::HOLD);
    // Must maintain measured low speed and confirmed hold for the dwell interval.
    for (int i=0;i<5;++i) {
      double t=20.1+.1*i;e=evidence(t);e.speed_mode=false;e.hold_mode=true;e.actual_speed=0;
      auto out=g.tick(t,t,e);
      if(i<3) {assert(out==Output::HOLD);} else {assert(out==Output::STOPPED);}
    }
    assert(!g.start("A",1,21,21,true));assert(g.start("A",2,21,21,true));
    assert(!g.accept(frame(21),21,21)); // old revision cannot resume
  }
  {
    Gate g(config);assert(g.start("A",1,30,30,true));assert(g.tick(30,30,evidence(30))==Output::HOLD);assert(g.accept(frame(30),30,30));
    assert(g.tick(30,30,evidence(30))==Output::SPEED);
    assert(g.tick(30,30.21,evidence(30))==Output::HOLD); // frozen ROS clock, fresh-looking stamps
    assert(g.phase()==Phase::STOPPING);
    auto stopped=evidence(30);stopped.hold_mode=true;stopped.speed_mode=false;
    assert(g.tick(30,31,stopped)==Output::HOLD); // stale samples cannot confirm stop on frozen clock
  }
  {
    Gate g(config);assert(g.start("A",1,40,40,true));assert(g.tick(40,40,evidence(40))==Output::HOLD);assert(g.accept(frame(40),40,40));
    auto e=evidence(40);e.owns_motion=false;
    assert(g.tick(40,40,e)==Output::QUIET);assert(g.phase()==Phase::STOPPING);
  }
  {
    Gate g(config);assert(g.start("A",1,50,50,true));assert(g.tick(50,50,evidence(50))==Output::HOLD);assert(g.accept(frame(50),50,50));
    assert(g.tick(50,50,evidence(50))==Output::SPEED);
    auto e=evidence(50.01);e.speed_mode=false;
    assert(g.tick(50.01,50.01,e)==Output::HOLD);
  }
  {
    Gate g(config);assert(g.start("A",1,60,60,true));
    assert(!g.accept(frame(60),60,60)); // no pre-mode computation accepted
    auto e=evidence(60);e.speed_mode=false;
    assert(g.tick(60,60,e)==Output::HOLD);
    assert(g.tick(62.1,62.1,evidence(62.1))==Output::HOLD);
    assert(g.phase()==Phase::STOPPING);
  }
  {
    Gate g(config);assert(g.start("A",1,70,70,true));
    assert(g.tick(70,70,evidence(70))==Output::HOLD);
    assert(g.accept(frame(70),70,70));assert(g.tick(70,70,evidence(70))==Output::SPEED);
    assert(g.tick(69,70.01,evidence(69))==Output::HOLD);
    assert(g.phase()==Phase::STOPPING);
  }
  {
    Gate g(config);assert(g.start("A",1,80,80,true));
    assert(g.tick(80,80,evidence(80))==Output::HOLD);
    assert(g.accept(frame(80),80,80));assert(g.tick(80,80,evidence(80))==Output::SPEED);
    for(int i=0;i<5;++i) {
      const double t=80.1+.11*i;auto e=evidence(t);e.owns_motion=false;e.speed_mode=false;e.hold_mode=true;
      const auto out=g.tick(t,t,e);
      if(i<3) {assert(out==Output::QUIET);} else {assert(out==Output::STOPPED);}
    }
  }
  std::cout<<"PASS: velocity stream lifecycle unit tests (not AS2, ROS or flight)\n";
}
