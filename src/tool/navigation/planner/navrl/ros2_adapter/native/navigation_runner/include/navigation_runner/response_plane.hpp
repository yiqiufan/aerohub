#pragma once
#include <algorithm>
#include <cmath>
#include <navigation_runner/solver.h>

namespace navigationRunner {
// Additional static-surface constraint for a finite velocity response.
// Under v_dot=(u-v)/tau, h=distance-clearance+tau*n.v obeys
// h_dot >= n.u (radial curvature is nonnegative). Enforce
// n.u >= -h/tau, retaining the original ORCA constraints as well.
// This is a model-based guard, not a calibrated guarantee for arbitrary plants.
inline bool responsePlane(const Vector3 &position, const Vector3 &velocity,
                          const Vector3 &surface, double clearance,
                          double response_time, Plane &plane) {
    const Vector3 delta=position-surface;
    const double distance=abs(delta);
    if (!std::isfinite(distance) || distance<=clearance ||
        !std::isfinite(response_time) || response_time<=0) return false;
    plane.normal=delta/distance;
    // Outward motion never makes the constraint stricter.
    const double closing=std::max(0.0,-(velocity*plane.normal));
    plane.point=plane.normal*(closing-(distance-clearance)/response_time);
    return true;
}
}
