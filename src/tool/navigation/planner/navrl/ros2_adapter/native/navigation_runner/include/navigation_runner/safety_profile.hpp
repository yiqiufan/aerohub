#pragma once
#include <cmath>
#include <stdexcept>
#include <string>
namespace navigationRunner {
// native_geometry is the existing project geometry variant, NOT upstream parity.
// The default preserves the upstream ORCA velocity source. Measured-velocity and
// response modelling is an explicitly selected experiment, never inferred from tau.
inline void validateSafetyProfile(const std::string &profile,double tau,bool trajectory) {
    if (!std::isfinite(tau) || tau<0) throw std::invalid_argument("invalid static_response_time");
    if ((profile=="native_geometry" || profile=="experimental_measured_geometry") && tau==0 && !trajectory) return;
    if (profile=="experimental_response_radial" && tau>0 && !trajectory) return;
    if (profile=="experimental_response_trajectory" && tau>0 && trajectory) return;
    throw std::invalid_argument("inconsistent safety_profile/response parameters: select native_geometry (tau=0), experimental_measured_geometry (tau=0), experimental_response_radial or experimental_response_trajectory explicitly");
}
}
