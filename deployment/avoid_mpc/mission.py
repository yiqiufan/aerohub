"""Workstation-only acceptance client: original Behaviors + public navigation API."""
import collections
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import SetBool
from as2_msgs.action import Takeoff, Land
from as2_msgs.msg import PlatformInfo, ControllerInfo
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Image, CameraInfo
from px4_msgs.msg import VehicleAttitudeSetpoint
from std_msgs.msg import Bool, String
from uav_follow_reference_acro.msg import ControlFrame
from uav_planner_interfaces.action import NavigateToPose
from uav_planner_interfaces.srv import UpdateNavigationTarget
from uav_as2_sensor_adapter.rpc import Rpc


class Mission(Node):
    def __init__(self):
        super().__init__('avoid_mpc_acceptance',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.out=Path('/evidence');self.task=json.loads(Path('/config/task.json').read_text())
        self.altitude_guard_enabled=self.task.get('altitude_guard_enabled',False)
        if not isinstance(self.altitude_guard_enabled,bool):raise ValueError('altitude_guard_enabled must be boolean')
        self.tilt_guard_enabled=self.task.get('tilt_guard_enabled',False)
        if not isinstance(self.tilt_guard_enabled,bool):raise ValueError('tilt_guard_enabled must be boolean')
        self.tilt_limit=float(self.task.get('tilt_limit_rad',.6))
        if not math.isfinite(self.tilt_limit) or not 0 < self.tilt_limit <= math.pi/2:raise ValueError('invalid task tilt_limit_rad')
        self.pose=self.twist=self.platform=self.controller=None;self.ready=False;self.status=''
        self.flying=False;self.navigation=None;self.nav_result=None;self.phase='ground'
        self.latest_depth=None
        self.counts=collections.Counter();self.log=(self.out/'samples.jsonl').open('w',buffering=1)
        self.result={'success':False,'task':self.task,'scope':'Avoid-MPC native -> FollowReference ATTITUDE -> AS2 -> PX4'}
        self.rpc=Rpc('127.0.0.1',int(os.environ['AIRSIM_RPC_PORT']),timeout=3)
        self.create_subscription(PoseStamped,'/drone0/self_localization/pose',self.on_pose,qos_profile_sensor_data)
        self.create_subscription(TwistStamped,'/drone0/self_localization/twist',lambda m:setattr(self,'twist',m),qos_profile_sensor_data)
        self.create_subscription(PlatformInfo,'/drone0/platform/info',lambda m:setattr(self,'platform',m),qos_profile_sensor_data)
        self.create_subscription(ControllerInfo,'/drone0/controller/info',lambda m:setattr(self,'controller',m),qos_profile_sensor_data)
        self.create_subscription(Bool,'/drone0/avoid_mpc/ready',lambda m:setattr(self,'ready',m.data),1)
        self.create_subscription(String,'/drone0/avoid_mpc/status',self.on_status,10)
        self.create_subscription(CameraInfo,'/drone0/sensor_measurements/avoid_front/depth_planar/camera_info',self.camera_info,qos_profile_sensor_data)
        self.create_subscription(Image,'/drone0/sensor_measurements/avoid_front/depth_planar/image',self.depth,qos_profile_sensor_data)
        self.create_subscription(ControlFrame,'/drone0/external_acro/control',self.control,qos_profile_sensor_data)
        self.create_subscription(VehicleAttitudeSetpoint,'/drone0/fmu/in/vehicle_attitude_setpoint_v1',self.px4_attitude,qos_profile_sensor_data)
        self.create_timer(.1,self.record)

    def px4_attitude(self,msg):
        self.counts['px4_attitude']+=1

    def on_status(self,msg):
        self.status=msg.data
        self.log.write(json.dumps({'kind':'status','wall':time.monotonic(),'sim':self.now_s(),'status':msg.data})+'\n')

    def on_pose(self,msg):
        self.pose=msg

    def camera_info(self,msg):
        if not (self.out/'camera.json').exists():
            (self.out/'camera.json').write_text(json.dumps({'width':msg.width,'height':msg.height,'k':list(msg.k),'d':list(msg.d),'frame':msg.header.frame_id}))

    def depth(self,msg):
        self.latest_depth=msg
        self.counts['depth']+=1
        if not (self.out/'first-depth.bin').exists():
            (self.out/'first-depth.bin').write_bytes(bytes(msg.data))
            (self.out/'first-depth.json').write_text(json.dumps({'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,'frame':msg.header.frame_id,'width':msg.width,'height':msg.height,'step':msg.step,'encoding':msg.encoding,'is_bigendian':bool(msg.is_bigendian)}))

    def save_depth(self,label):
        msg=self.latest_depth
        if msg is None:return
        (self.out/(label+'-depth.bin')).write_bytes(bytes(msg.data))
        (self.out/(label+'-depth.json')).write_text(json.dumps({
            'stamp':msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,
            'frame':msg.header.frame_id,'width':msg.width,'height':msg.height,
            'step':msg.step,'encoding':msg.encoding,'is_bigendian':bool(msg.is_bigendian),
            'consumer_ros_time':self.now_s(),'latest_pose':self.pos() if self.pose else None,
            'pose_stamp':self.pose.header.stamp.sec+self.pose.header.stamp.nanosec*1e-9 if self.pose else None}))

    def control(self,msg):
        self.counts['control']+=1
        self.log.write(json.dumps({'kind':'control','wall':time.monotonic(),'sim':self.now_s(),'session':msg.session_id,'revision':msg.revision,'sequence':msg.sequence,'q':[msg.attitude.w,msg.attitude.x,msg.attitude.y,msg.attitude.z],'thrust':msg.thrust_newtons,'solver_ok':msg.solver_ok})+'\n')

    def now_s(self):return self.get_clock().now().nanoseconds/1e9
    def pos(self):
        p=self.pose.pose.position
        return [p.x,p.y,p.z]
    def speed(self):
        v=self.twist.twist.linear
        return math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)

    def record(self):
        if self.pose and self.twist:
            q=self.pose.pose.orientation
            tilt=math.acos(max(-1.,min(1.,1-2*(q.x*q.x+q.y*q.y))))
            self.log.write(json.dumps({'kind':'state','phase':self.phase,'wall':time.monotonic(),'sim':self.now_s(),'p':self.pos(),'speed':self.speed(),'tilt':tilt})+'\n')

    def wait(self,predicate,timeout=20):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end:raise TimeoutError(self.phase+'; '+self.status)
            rclpy.spin_once(self,timeout_sec=.05)

    def delay(self,duration):
        end=time.monotonic()+duration;self.wait(lambda:time.monotonic()>=end,duration+2)

    def service(self,name,value):
        client=self.create_client(SetBool,'/drone0/'+name);self.wait(client.service_is_ready)
        future=client.call_async(SetBool.Request(data=value));self.wait(future.done)
        if not future.result().success:raise RuntimeError(name+' rejected')

    def action(self,kind,name,goal,field):
        client=ActionClient(self,kind,'/drone0/'+name);self.wait(client.server_is_ready)
        sent=client.send_goal_async(goal);self.wait(sent.done)
        handle=sent.result()
        if not handle.accepted:raise RuntimeError(name+' rejected')
        result=handle.get_result_async();self.wait(result.done,100)
        if not getattr(result.result().result,field):raise RuntimeError(name+' failed')

    def calibrate(self):
        (self.out/'need-hover').write_text(str(time.monotonic()))
        self.wait(lambda:(self.out/'hover.json').exists(),20)
        value=json.loads((self.out/'hover.json').read_text())['normalized_thrust']
        client=self.create_client(SetParameters,'/drone0/avoid_mpc/set_parameters');self.wait(client.service_is_ready)
        request=SetParameters.Request(parameters=[Parameter('hover_throttle',value=float(value)).to_parameter_msg()])
        future=client.call_async(request);self.wait(future.done)
        if not all(result.successful for result in future.result().results):raise RuntimeError('hover calibration rejected')
        self.wait(lambda:self.ready,20)

    def check_invalid_api(self):
        client=ActionClient(self,NavigateToPose,'/drone0/navigate_to_pose');self.wait(client.server_is_ready)
        checks=[]
        for label,expected in [('frame','INVALID_GOAL'),('nan','INVALID_GOAL'),
                               ('orientation','UNSUPPORTED'),('speed','INVALID_GOAL'),
                               ('speed_limit','UNSUPPORTED'),('hold','INVALID_GOAL')]:
            goal=NavigateToPose.Goal();goal.target.header.frame_id='earth'
            if label=='frame':goal.target.header.frame_id='unknown'
            elif label=='nan':goal.target.pose.position.x=float('nan')
            elif label=='orientation':goal.orientation_mode=goal.TARGET_ORIENTATION
            elif label=='speed':goal.use_max_speed=True;goal.max_speed=-1.
            elif label=='speed_limit':goal.use_max_speed=True;goal.max_speed=11.
            elif label=='hold':goal.arrival_behavior=goal.HOLD
            sent=client.send_goal_async(goal);self.wait(sent.done);handle=sent.result()
            if not handle.accepted:raise RuntimeError('invalid API goal did not return defined result: '+label)
            future=handle.get_result_async();self.wait(future.done,5);result=future.result().result
            checks.append({'case':label,'code':result.code,'stop_confirmed':result.stop_confirmed})
            if result.success or result.code!=expected or not result.stop_confirmed:
                raise RuntimeError('invalid API result mismatch: '+label)
        self.result['invalid_api']=checks

    def check_active_api(self,client,goal):
        second=client.send_goal_async(goal);self.wait(second.done,3)
        if second.result().accepted:
            second.result().cancel_goal_async()
            raise RuntimeError('concurrent motion goal was accepted')
        update=self.create_client(UpdateNavigationTarget,'/drone0/navigate_to_pose/update_target');self.wait(update.service_is_ready)
        wrong=UpdateNavigationTarget.Request();wrong.target=goal.target;wrong.target_revision=2;wrong.orientation_mode=goal.KEEP_YAW
        future=update.call_async(wrong);self.wait(future.done,3)
        if future.result().accepted or future.result().code!='NOT_OWNER':raise RuntimeError('target ownership check failed')
        stale=UpdateNavigationTarget.Request();stale.goal_id=self.navigation.goal_id;stale.target=goal.target
        stale.target_revision=1;stale.orientation_mode=goal.KEEP_YAW
        future=update.call_async(stale);self.wait(future.done,3)
        if future.result().accepted or future.result().code!='STALE_REVISION':raise RuntimeError('stale revision accepted')
        self.result['active_api']={'concurrent_goal_rejected':True,'foreign_update_rejected':True,'stale_update_rejected':True}
        return update

    def guard_recovery(self):
        if self.pose is None:return
        q=self.pose.pose.orientation
        tilt=math.acos(max(-1.,min(1.,1-2*(q.x*q.x+q.y*q.y))))
        if self.tilt_guard_enabled and tilt>self.tilt_limit:raise RuntimeError(f'recovery tilt exceeds predeclared {self.tilt_limit:g}rad')
        altitude=self.pos()[2]-self.result['start'][2]
        if self.altitude_guard_enabled and (abs(altitude)>2 or altitude < -1):raise RuntimeError('recovery altitude safety envelope')
        collision=self.rpc.call('simGetCollisionInfo','PX4')
        if collision['has_collided'] and collision['time_stamp']!=self.result['collision_start']['time_stamp']:
            self.result['collision']=collision;raise RuntimeError('recovery collision')

    def recover_and_probe(self):
        process='sensors' if self.task['case']=='sensor_loss' else 'algorithm'
        self.ready=False;before=self.counts['depth']
        marker='inject-resume-sensors' if process=='sensors' else 'inject-restart-algorithm'
        (self.out/marker).write_text(str(time.monotonic()))
        acknowledgement='resumed-sensors' if process=='sensors' else 'restarted-algorithm'
        self.wait(lambda:(self.out/acknowledgement).exists(),10)
        self.wait(lambda:self.counts['depth']>before+5,15)
        if process=='algorithm':self.calibrate()
        else:self.wait(lambda:self.ready,15)
        goal=NavigateToPose.Goal();goal.target.header.frame_id='earth'
        target=self.pos();target[1]+=.5
        goal.target.pose.position.x,goal.target.pose.position.y,goal.target.pose.position.z=target
        goal.orientation_mode=goal.KEEP_YAW;goal.use_max_speed=True;goal.max_speed=1.
        goal.use_position_tolerance=True;goal.position_tolerance=.3;goal.use_timeout=True;goal.timeout=30.
        client=ActionClient(self,NavigateToPose,'/drone0/navigate_to_pose');self.wait(client.server_is_ready)
        sent=client.send_goal_async(goal);self.wait(sent.done);handle=sent.result()
        if not handle.accepted:raise RuntimeError('recovery goal rejected')
        self.navigation=handle;self.nav_result=handle.get_result_async();self.phase='recovery'
        deadline=time.monotonic()+60
        while not self.nav_result.done():
            if time.monotonic()>deadline:raise TimeoutError('recovery navigation wall budget')
            rclpy.spin_once(self,timeout_sec=.02);self.guard_recovery()
        result=self.nav_result.result().result
        self.result['recovery']={'success':result.success,'code':result.code,'stop_confirmed':result.stop_confirmed,
                                 'new_depth_samples':self.counts['depth']-before,
                                 'algorithm_process_restarted':process=='algorithm',
                                 'calibration_reapplied':process=='algorithm'}
        if not result.success or not result.stop_confirmed:raise RuntimeError('fresh recovery session failed')

    def run(self):
        try:
            self.wait(lambda:self.pose is not None and self.twist is not None and self.platform is not None,40)
            self.check_invalid_api()
            self.result['collision_start']=self.rpc.call('simGetCollisionInfo','PX4')
            self.service('set_arming_state',True);self.service('set_offboard_mode',True)
            self.flying=True;self.phase='takeoff'
            self.action(Takeoff,'TakeoffBehavior',Takeoff.Goal(takeoff_height=2.,takeoff_speed=.5),'takeoff_success')
            self.delay(3);self.calibrate()
            if self.task.get('wall_start'):
                self.phase='wall-observation'
                warm_start=self.now_s();warm_wall=time.monotonic();warm_position=self.pos();depth_before=self.counts['depth']
                while self.now_s()-warm_start<self.task['stationary_observation_sim_s']:
                    if time.monotonic()-warm_wall>80:raise TimeoutError('stationary observation clock budget')
                    rclpy.spin_once(self,timeout_sec=.05)
                    collision=self.rpc.call('simGetCollisionInfo','PX4')
                    if collision['has_collided'] and collision['time_stamp']!=self.result['collision_start']['time_stamp']:
                        raise RuntimeError('collision during stationary wall observation')
                    if math.dist(self.pos(),warm_position)>.3:raise RuntimeError('wall start drift exceeds 0.3m')
                    if not self.ready:raise RuntimeError('native inputs not ready during wall observation')
                speed=math.sqrt(sum(v*v for v in (self.twist.twist.linear.x,self.twist.twist.linear.y,self.twist.twist.linear.z)))
                self.result['wall_start_observation']={'duration_sim_s':self.now_s()-warm_start,'position':self.pos(),'depth_samples':self.counts['depth']-depth_before,'speed_m_s':speed,'drift_m':math.dist(self.pos(),warm_position)}
                if speed>.15:raise RuntimeError('wall start speed exceeds 0.15m/s')
            self.save_depth('navigation-start')
            start=self.pos();target=[a+b for a,b in zip(start,self.task['offset_enu_m'])]
            self.result.update(start=start,target=target)
            goal=NavigateToPose.Goal();goal.target.header.frame_id='earth';goal.target.pose.position.x,goal.target.pose.position.y,goal.target.pose.position.z=target
            goal.orientation_mode=goal.UNCONSTRAINED if self.task.get('free_yaw') else goal.KEEP_YAW;goal.use_max_speed=True;goal.max_speed=self.task['speed_m_s']
            goal.use_position_tolerance=True;goal.position_tolerance=.6;goal.use_timeout=True;goal.timeout=self.task['timeout_sim_s']
            client=ActionClient(self,NavigateToPose,'/drone0/navigate_to_pose');self.wait(client.server_is_ready)
            sent=client.send_goal_async(goal);self.wait(sent.done);self.navigation=sent.result()
            if not self.navigation.accepted:raise RuntimeError('navigation goal rejected')
            self.nav_result=self.navigation.get_result_async();update_client=self.check_active_api(client,goal);updated=False
            self.phase='navigation';started=time.monotonic();controls=self.counts['control'];px4_before=self.counts['px4_attitude'];fault=False
            while not self.nav_result.done():
                rclpy.spin_once(self,timeout_sec=.05)
                if time.monotonic()-started>self.task['timeout_sim_s']*5+30:raise TimeoutError('navigation wall budget')
                if self.pose:
                    q=self.pose.pose.orientation
                    tilt=math.acos(max(-1.,min(1.,1-2*(q.x*q.x+q.y*q.y))))
                    if self.tilt_guard_enabled and tilt>self.tilt_limit:
                        self.result['tilt_abort']={'sim':self.now_s(),'tilt_rad':tilt,'limit_rad':self.tilt_limit,'position':self.pos()}
                        raise RuntimeError(f'tilt exceeds predeclared {self.tilt_limit:g}rad')
                    if self.altitude_guard_enabled:
                        if abs(self.pos()[2]-start[2])>2.:raise RuntimeError('height envelope exceeded')
                        if self.pos()[2]<start[2]-1.:raise RuntimeError('preventive abort: unexpected altitude loss exceeds 1m')
                if self.task['case']=='lateral' and self.counts['control']-controls>=15 and self.counts['px4_attitude']-px4_before>=15 and not updated:
                    update=UpdateNavigationTarget.Request();update.goal_id=self.navigation.goal_id
                    target[0]+=1.;target[1]+=1.;goal.target.pose.position.x,goal.target.pose.position.y,goal.target.pose.position.z=target
                    update.target=goal.target;update.orientation_mode=goal.KEEP_YAW;update.target_revision=2
                    future=update_client.call_async(update);self.wait(future.done,3);response=future.result()
                    if not response.accepted or response.target_revision!=2:raise RuntimeError('owned revision2 update rejected')
                    self.result['target_update']={'accepted':True,'revision':2,'target':target};updated=True
                if self.task['case'] in ('cancel','sensor_loss','algorithm_loss') and self.counts['control']-controls>=15 and self.counts['px4_attitude']-px4_before>=15 and not fault:
                    fault=True;self.result['px4_commands_before_fault']=self.counts['px4_attitude']-px4_before;self.result['fault_wall']=time.monotonic()
                    if self.task['case']=='cancel':
                        canceled=self.navigation.cancel_goal_async();self.wait(canceled.done,5)
                    else:
                        process='sensors' if self.task['case']=='sensor_loss' else 'algorithm'
                        (self.out/('inject-stop-'+process)).write_text(str(time.monotonic()))
                        self.wait(lambda:(self.out/('injected-'+process)).exists(),3)
                        self.result['fault_effective_wall']=float((self.out/('injected-'+process)).read_text())
                collision=self.rpc.call('simGetCollisionInfo','PX4')
                if collision['has_collided'] and collision['time_stamp']!=self.result['collision_start']['time_stamp']:
                    self.result['collision']=collision;raise RuntimeError('new collision')
            result=self.nav_result.result().result
            self.result['stop_confirmed_wall']=time.monotonic()
            if 'fault_wall' in self.result:self.result['stop_latency_from_fault_s']=self.result['stop_confirmed_wall']-self.result['fault_wall']
            self.result['navigation']={'success':result.success,'code':result.code,'reason':result.reason,'stop_confirmed':result.stop_confirmed}
            self.result['control_count']=self.counts['control']-controls
            self.result['px4_command_count']=self.counts['px4_attitude']-px4_before
            self.result['distance']=math.dist(self.pos(),target)
            if not result.stop_confirmed:raise RuntimeError('physical stop unconfirmed')
            if self.result['px4_command_count']<10:raise RuntimeError('actual PX4 attitude stream not sufficiently exercised')
            if self.result['control_count']<10:raise RuntimeError('real control stream not exercised')
            if self.task['case']=='cancel':
                if result.success or result.code!='CANCELED':raise RuntimeError('cancel result mismatch')
            elif self.task['case'] in ('sensor_loss','algorithm_loss'):
                if result.success or result.code!='EXECUTION_FAILED':raise RuntimeError('fault result mismatch')
            elif not result.success or self.result['distance']>.6:raise RuntimeError('destination not reached')
            if self.task['case'] in ('sensor_loss','algorithm_loss'):self.recover_and_probe()
            self.result['control_passed']=True
        except BaseException as exc:
            self.save_depth('failure')
            self.result['error']=str(exc)
            (self.out/'failure.json').write_text(json.dumps(self.result,indent=2))
        finally:
            self.phase='stopping'
            if self.navigation and self.navigation.accepted and self.nav_result and not self.nav_result.done():
                try:
                    canceled=self.navigation.cancel_goal_async();self.wait(canceled.done,5);self.wait(self.nav_result.done,15)
                except BaseException as exc:self.result['cancel_error']=str(exc)
            self.phase='landing'
            if self.flying:
                try:
                    self.action(Land,'LandBehavior',Land.Goal(land_speed=.5),'land_success')
                    self.wait(lambda:self.platform is not None and not self.platform.armed,40)
                    self.result['landed_and_disarmed']=True
                except BaseException as exc:self.result['recovery_error']=str(exc)
            else:self.result['landed_and_disarmed']=bool(self.platform and not self.platform.armed)
            self.result['counts']=dict(self.counts)
            self.result['success']=bool(self.result.get('control_passed') and self.result.get('landed_and_disarmed') and not self.result.get('error'))
            (self.out/'result.json').write_text(json.dumps(self.result,indent=2)+'\n');self.log.close()
        return 0 if self.result['success'] else 1


def main():
    rclpy.init();node=Mission()
    try:code=node.run()
    finally:node.destroy_node();rclpy.try_shutdown()
    raise SystemExit(code)


if __name__=='__main__':main()
