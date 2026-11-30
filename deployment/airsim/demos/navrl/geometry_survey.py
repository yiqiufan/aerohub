#!/usr/bin/env python3
"""Offline visibility-collision survey. No motion API; never an algorithm input."""
import argparse
import json
import math
from pathlib import Path
import sys
import time
import numpy as np
ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT/'simulator/airsim/sensors'))
from uav_as2_sensor_adapter.rpc import Rpc


def geo_from_ned(origin,ned):
    # WGS84 NED->ECEF->geodetic, matching the queried API's GeodeticConverter.
    a=6378137.;e2=6.69437999014e-3
    lat,lon=map(math.radians,[origin['Latitude'],origin['Longitude']]);h=origin['Altitude']
    c,s=math.cos(lat),math.sin(lat);cl,sl=math.cos(lon),math.sin(lon)
    radius=a/math.sqrt(1-e2*s*s);north,east,down=ned
    x=(radius+h)*c*cl-s*cl*north-sl*east-c*cl*down
    y=(radius+h)*c*sl-s*sl*north+cl*east-c*sl*down
    z=(radius*(1-e2)+h)*s+c*north-s*down
    longitude=math.atan2(y,x);p=math.hypot(x,y);latitude=math.atan2(z,p*(1-e2))
    for _ in range(10):
        r=a/math.sqrt(1-e2*math.sin(latitude)**2);alt=p/math.cos(latitude)-r
        latitude=math.atan2(z,p*(1-e2*r/(r+alt)))
    r=a/math.sqrt(1-e2*math.sin(latitude)**2);alt=p/math.cos(latitude)-r
    return dict(latitude=math.degrees(latitude),longitude=math.degrees(longitude),altitude=alt)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--port',type=int,required=True)
    parser.add_argument('--target',type=float,nargs=3,required=True);args=parser.parse_args()
    rpc=Rpc('127.0.0.1',args.port,timeout=5);queries=[]
    try:
        settings=json.loads(rpc.call('getSettingsString'));vehicle=settings['Vehicles']['PX4']
        origin=settings.get('OriginGeopoint',dict(Latitude=47.641468,Longitude=-122.140165,Altitude=122.))
        spawn=[float(vehicle.get(k,0.)) for k in ['X','Y','Z']]
        pose=rpc.call('simGetVehiclePose','PX4');environment=rpc.call('simGetGroundTruthEnvironment','PX4')
        magnetic_samples=[]
        for _ in range(16):
            magnetic_samples.append(dict(wall=time.monotonic(),mag=rpc.call('getMagnetometerData','magnetometer','PX4'),pose=rpc.call('simGetVehiclePose','PX4')))
            time.sleep(.03)
        def geo(enu):return geo_from_ned(origin,[spawn[0]+enu[1],spawn[1]+enu[0],spawn[2]-enu[2]])
        def clear(label,first,last):
            begin=time.monotonic();value=rpc.call('simTestLineOfSightBetweenPoints',geo(first),geo(last))
            if not isinstance(value,bool):raise ValueError('unexpected visibility response')
            queries.append(dict(label=label,first_enu=first,last_enu=last,clear=value,wall_ms=(time.monotonic()-begin)*1000))
            return value
        target=args.target;start=[0.,0.,target[2]]
        controls=[clear('short_open_control',start,[.05,0.,target[2]]),clear('previous_3m_flight_control',start,[3.,0.,target[2]])]
        direct=clear('original_goal_direct_segment',start,target);first_hit=None
        if all(controls) and not direct:
            lo,hi=0.,1.
            for _ in range(11):
                middle=(lo+hi)/2;point=[x+(y-x)*middle for x,y in zip(start,target)]
                if clear('direct_segment_bisection',start,point):lo=middle
                else:hi=middle
            first_hit=dict(segment_fraction=[lo,hi],approx_enu=[x+(y-x)*hi for x,y in zip(start,target)],
                           spatial_interval_m=math.dist(start,target)*(hi-lo))
        for radius in [.1,.3,.6,1.]:
            for axis in range(3):
                first=list(target);last=list(target);first[axis]-=radius;last[axis]+=radius
                clear(f'target_cross_axis{axis}_radius{radius}',first,last)
        for dx,dy in [(-1.5,0.),(1.5,0.),(0.,-1.5),(0.,1.5)]:
            last=[target[0]+dx,target[1]+dy,target[2]];clear('neighbor_goal_direct_segment',start,last)
        # Independent pixel projection using the camera pose delivered with the image.
        # Camera optical +Z is camera FRD +X. Keep this out of navigation inputs.
        image=rpc.call('simGetImages',[dict(camera_name='FrontCamera',image_type=1,pixels_as_float=True,compress=False)],'PX4',False)[0]
        width,height=image['width'],image['height'];depth=np.asarray(image['image_data_float'],dtype=float).reshape(height,width)
        camera=image['camera_position'];quaternion=image['camera_orientation']
        q=np.array([quaternion[k] for k in ['x_val','y_val','z_val']]);qw=quaternion['w_val']
        vv,uu=np.indices(depth.shape);focal=width/(2*math.tan(math.radians(90)/2))
        points=np.stack([depth,(uu-width/2)*depth/focal,(vv-height/2)*depth/focal],axis=-1)
        points=points+2*np.cross(q,np.cross(q,points)+qw*points)
        points+=np.array([camera[k] for k in ['x_val','y_val','z_val']])
        enu=points[..., [1,0,2]].copy();enu[...,2]*=-1
        distances=np.linalg.norm(enu-np.array(target),axis=-1)
        valid=np.isfinite(depth)&(depth>0)&(depth<30)
        distances[~valid]=np.inf
        v,u=np.unravel_index(np.argmin(distances),distances.shape)
        point=enu[v,u].tolist();camera_enu=[camera['y_val'],camera['x_val'],-camera['z_val']]
        def on_ray(distance):
            delta=np.array(point)-camera_enu
            return (np.array(camera_enu)+delta/np.linalg.norm(delta)*distance).tolist()
        length=math.dist(camera_enu,point)
        depth_checks=[]
        for offset in [-.2,.2]:
            endpoint=on_ray(length+offset)
            depth_checks.append(dict(offset_m=offset,endpoint=endpoint,clear=clear('depth_pixel_same_ray',camera_enu,endpoint)))
        np.savez_compressed(args.output.with_suffix('.depth.npz'),depth=depth,camera_position=np.array(camera_enu),
                            quaternion_xyzw=np.r_[q,qw],image_timestamp=image['time_stamp'])
        depth_diagnostic=dict(scope='raw DepthPlanar projection, camera source pose, independent of occupancy map',
            timestamp=image['time_stamp'],camera_position_ned=camera,camera_orientation=quaternion,
            nearest_target_pixel=[int(u),int(v)],depth_m=float(depth[v,u]),point_enu=point,
            target_distance_m=float(distances[v,u]),same_ray_checks=depth_checks)
        result=dict(scope='stationary, disarmed scene visibility-collision diagnostics; no navigation/motion acceptance',
            assumptions='ENU survey offsets referenced to configured vehicle spawn; previous-run EKF/GPS origin differences are not removed. Visibility channel is not a complete drone collision-volume certificate.',
            magnetic_samples=magnetic_samples,depth_diagnostic=depth_diagnostic,origin=origin,configured_spawn_ned=spawn,actual_vehicle_pose_before=pose,environment=environment,
            controls_passed=all(controls),direct_clear=direct,first_visible_collision=first_hit,queries=queries,
            vehicle_pose_after=rpc.call('simGetVehiclePose','PX4'))
        args.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:result[k] for k in ['controls_passed','direct_clear','first_visible_collision']},indent=2))
        assert all(controls),'geometric reference controls failed; do not interpret goal results'
    finally:rpc.close()

if __name__=='__main__':main()
