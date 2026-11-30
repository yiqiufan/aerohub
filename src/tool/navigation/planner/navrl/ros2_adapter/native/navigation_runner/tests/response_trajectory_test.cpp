#include <cassert>
#include <iostream>
#include <limits>
#include <navigation_runner/response_plane.hpp>
#include <navigation_runner/response_trajectory.hpp>
using namespace navigationRunner;
int main() {
    Plane radial;
    const Vector3 p, v(0,2,0), obstacle(0,2.5,0), turn(2,0,0);
    assert(responsePlane(p,v,obstacle,1.05,.8,radial));
    assert((radial.point-turn)*radial.normal>0); // The old half-space rejects.
    assert(responseTrajectoryClear(p,v,turn,obstacle,1.05,.8,2.));
    assert(!responseTrajectoryClear(p,v,Vector3(),obstacle,1.05,.8,2.));
    // Both horizon endpoints are clear, but the trajectory crosses the sphere.
    assert(!responseTrajectoryClear(p,Vector3(),Vector3(0,2,0),Vector3(0,2,0),1.05,.8,4.));
    assert(!responseTrajectoryClear(p,v,turn,Vector3(0,1,0),1.05,.8,2.));
    assert(!responseTrajectoryClear(p,v,turn,obstacle,1.05,0.,2.));
    assert(!responseTrajectoryClear(p,v,turn,obstacle,1.05,.8,std::numeric_limits<double>::quiet_NaN()));
    std::cout<<"PASS continuous response trajectory: curved clearance, stopping intrusion, between-endpoint collision, overlap, invalid model\n";
}
