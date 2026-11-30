#include <cassert>
#include <cmath>
#include <iostream>
#include <navigation_runner/response_plane.hpp>
using namespace navigationRunner;
int main() {
    Plane guard;
    const double radius=.75, margin=.30, tau=.8;
    assert(responsePlane(Vector3(),Vector3(0,2,0),Vector3(0,2.5,0),radius+margin,tau,guard));
    // A zero instantaneous velocity is collision-free, but a finite-response
    // aircraft still travels 1.6m, entering the required 1.05m clearance.
    assert((guard.point-Vector3())*guard.normal>0);
    Vector3 result;
    std::vector<Plane> planes{guard};
    const auto failed=linearProgram3(planes,2.,Vector3(),false,result);
    assert(failed==planes.size());
    assert((guard.point-result)*guard.normal<=1e-9);
    double old_position=0.,new_position=0.,old_velocity=2.,new_velocity=2.;
    double old_min=2.5,new_min=2.5;
    for (int i=0;i<6000;++i) {
        old_velocity+=(0.-old_velocity)/tau*.001;
        new_velocity+=(result[1]-new_velocity)/tau*.001;
        old_position+=old_velocity*.001;new_position+=new_velocity*.001;
        old_min=std::min(old_min,2.5-old_position);
        new_min=std::min(new_min,2.5-new_position);
    }
    assert(old_min<radius+margin);
    assert(new_min>=radius+margin);
    assert(!responsePlane(Vector3(),Vector3(),Vector3(0,1.,0),radius+margin,tau,guard));
    assert(!responsePlane(Vector3(),Vector3(),Vector3(0,2.5,0),radius+margin,0.,guard));
    std::cout<<"PASS finite-response stopping counterexample: "<<old_min<<" -> "<<new_min<<" m\n";
}
