#pragma once
#include <algorithm>
#include <cmath>
#include <navigation_runner/solver.h>
namespace navigationRunner {
// Continuous-time certificate for the declared first-order model and finite
// planning horizon. This is not a claim about unmodelled plant dynamics.
inline bool responseTrajectoryClear(const Vector3 &position, const Vector3 &velocity,
                                    const Vector3 &command, const Vector3 &surface,
                                    double clearance, double tau, double horizon) {
    if (!(std::isfinite(clearance) && clearance>0 && std::isfinite(tau) && tau>0 &&
          std::isfinite(horizon) && horizon>0)) return false;
    for (int i=0;i<3;++i) if (!std::isfinite(position[i]) || !std::isfinite(velocity[i]) ||
                             !std::isfinite(command[i]) || !std::isfinite(surface[i])) return false;
    const double speed=std::max(abs(velocity),abs(command));
    const auto distance=[&](double t) {
        return abs(position+command*t+(velocity-command)*(tau*(-std::expm1(-t/tau)))-surface);
    };
    // Velocity is a convex combination of measured and commanded velocities;
    // its norm is bounded by speed. Every point is within speed*dt/2 of one
    // endpoint, so the lower bound certifies the entire interval, not samples.
    const auto clear=[&](const auto &self,double a,double b,double da,double db,int depth)->bool {
        if (!std::isfinite(da) || !std::isfinite(db) || da<=clearance || db<=clearance) return false;
        if (std::min(da,db)-speed*(b-a)*.5>clearance+1e-8) return true;
        if (depth>=16) return false; // Unresolved intervals fail closed.
        const double mid=(a+b)*.5,dm=distance(mid);
        return self(self,a,mid,da,dm,depth+1) && self(self,mid,b,dm,db,depth+1);
    };
    return clear(clear,0.,horizon,distance(0.),distance(horizon),0);
}
}
