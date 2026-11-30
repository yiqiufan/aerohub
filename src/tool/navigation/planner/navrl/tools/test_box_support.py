#!/usr/bin/env python3
"""Real checked service; exact piecewise-quadratic swept distance to moving AABBs."""
import json
import math
import rclpy
from geometry_msgs.msg import Vector3
from navigation_runner.srv import GetSafeActionChecked


def segment_box_distance(position,velocity,center,size,obstacle_velocity,horizon=2.):
    lo=[c-s/2 for c,s in zip(center,size)];hi=[c+s/2 for c,s in zip(center,size)]
    relative=[v-u for v,u in zip(velocity,obstacle_velocity)];times={0.,horizon}
    for p,v,a,b in zip(position,relative,lo,hi):
        if abs(v)>1e-14:
            for bound in [a,b]:
                t=(bound-p)/v
                if 0<t<horizon:times.add(t)
    times=sorted(times);candidates=list(times)
    for a,b in zip(times,times[1:]):
        mid=(a+b)/2;active=[]
        for p,v,l,h in zip(position,relative,lo,hi):
            value=p+v*mid
            if value<l:active.append((p-l,v))
            elif value>h:active.append((p-h,v))
        denominator=sum(v*v for _,v in active)
        if denominator>0:candidates.append(max(a,min(b,-sum(p*v for p,v in active)/denominator)))
    def distance(t):return math.sqrt(sum(max(l-p-v*t,0.,p+v*t-h)**2 for p,v,l,h in zip(position,relative,lo,hi)))
    return min(distance(t) for t in candidates)


def main():
    rclpy.init();node=rclpy.create_node('navrl_box_geometry_test');rows=[]
    try:
        client=node.create_client(GetSafeActionChecked,'safe_action/get_checked_action')
        assert client.wait_for_service(timeout_sec=10)
        for name in ['wide_wall','tall_static_box','tall_approaching_box','tall_corner','surrounding_returns','static_true_overlap','true_overlap','infeasible_squeeze']:
            req=GetSafeActionChecked.Request();req.agent_position.z=2.;req.agent_size=.3;req.max_velocity=.5
            # Synthetic empty occupancy; this fixture isolates ray and dynamic-box constraints.
            req.static_lower.x=req.static_lower.y=req.static_lower.z=-10.
            req.static_upper.x=req.static_upper.y=req.static_upper.z=10.
            req.laser_range=4.;req.laser_res=10.;req.rl_velocity.x=.5
            boxes=[]
            if name in ['surrounding_returns','static_true_overlap']:
                radius=1.3 if name=='surrounding_returns' else .5
                for h in range(0,360,10):
                    for z in [1.8,2.,2.2]:
                        point=[radius*math.cos(math.radians(h)),radius*math.sin(math.radians(h)),z]
                        req.laser_points.extend(point)
                        boxes.append((point,[0.,0.,0.],[0.,0.,0.]))
            elif name=='wide_wall':
                # Actual 10-degree horizontal/vertical ray geometry against x=1.
                for h in range(-70,71,10):
                    for elevation in [-10,0,10,20]:
                        a,b=math.radians(h),math.radians(elevation)
                        req.laser_points.extend([1.,math.tan(a),2.+math.tan(b)/math.cos(a)])
                boxes=[([1.,0.,2.],[0.,4.,4.],[0.,0.,0.])]
            else:
                center=[1.,0.,2.];size=[.1,2.,3.];obs_velocity=[0.,0.,0.]
                if name=='tall_approaching_box':obs_velocity[0]=-.1
                if name=='tall_corner':center=[.7,.7,2.];size=[.2,.2,4.]
                if name=='true_overlap':center[0]=.4
                if name=='infeasible_squeeze':obs_velocity[0]=-.5
                boxes=[(center,size,obs_velocity)]
                if name=='infeasible_squeeze':boxes.append(([-1.,0.,2.],size,[.5,0.,0.]))
                req.obs_position=[Vector3(x=c[0],y=c[1],z=c[2]) for c,_,_ in boxes]
                req.obs_size=[Vector3(x=s[0],y=s[1],z=s[2]) for _,s,_ in boxes]
                req.obs_velocity=[Vector3(x=v[0],y=v[1],z=v[2]) for _,_,v in boxes]
            future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=3)
            response=future.result();assert response is not None
            velocity=[response.safe_action.x,response.safe_action.y,response.safe_action.z]
            minimum=min(segment_box_distance([0.,0.,2.],velocity,c,s,v) for c,s,v in boxes) if response.success else None
            expected=name not in ['static_true_overlap','true_overlap','infeasible_squeeze']
            passed=response.success==expected
            if response.success:
                passed=passed and minimum>=.6-1e-6 and math.hypot(*velocity)<=.5+1e-6 and .5<=2+2*velocity[2]<=5.
            rows.append(dict(case=name,success=response.success,expected=expected,message=response.message,
                             velocity=velocity,continuous_box_clearance=minimum,passed=passed))
        print(json.dumps({'scope':'actual ROS safety service, continuous moving-AABB oracle; no flight','cases':rows},indent=2))
        assert all(r['passed'] for r in rows),'known feasible boxes rejected or unsafe velocity accepted'
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
