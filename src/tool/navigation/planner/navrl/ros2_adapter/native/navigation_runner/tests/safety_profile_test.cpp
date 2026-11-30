#include <navigation_runner/safety_profile.hpp>
#include <cassert>
#include <limits>
int main() {
 using navigationRunner::validateSafetyProfile;
 validateSafetyProfile("native_geometry",0,false);
 validateSafetyProfile("experimental_measured_geometry",0,false);
 validateSafetyProfile("experimental_response_radial",.8,false);
 validateSafetyProfile("experimental_response_trajectory",.8,true);
 for (const auto &p:{"native_geometry","experimental_measured_geometry","experimental_response_radial","experimental_response_trajectory","upstream"}) {
  for (double tau:{0.,.8,std::numeric_limits<double>::quiet_NaN()}) for (bool t:{false,true}) {
   bool valid=((std::string(p)=="native_geometry" || std::string(p)=="experimental_measured_geometry") && tau==0 && !t) ||
    (std::string(p)=="experimental_response_radial" && tau==.8 && !t) ||
    (std::string(p)=="experimental_response_trajectory" && tau==.8 && t);
   bool accepted=true;try {validateSafetyProfile(p,tau,t);} catch(const std::invalid_argument&) {accepted=false;}
   assert(accepted==valid);
  }
 }
}
