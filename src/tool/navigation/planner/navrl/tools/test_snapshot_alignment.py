#!/usr/bin/env python3
"""Actual Navigation snapshot with frozen service/state fixtures; no motion or GPU."""
import asyncio
import copy
import importlib.machinery
import json
import time
import types
from pathlib import Path
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped,TwistStamped
from map_manager.srv import RayCastStamped
from onboard_detector.srv import GetDynamicObstaclesStamped
loader=importlib.machinery.SourceFileLoader('navrl_navigation',str(Path(get_package_prefix('uav_navrl_tool'))/'lib/uav_navrl_tool/navrl_navigation'))
module=types.ModuleType(loader.name);loader.exec_module(module)
from navrl_cycle import Rejected
rclpy.init();node=module.Navigation();rows=[]
try:
 async def run():
  for label,pose_offsets,twist_offsets,expected,detector_offset in [
      ('valid_older_pair_beats_nearest_invalid',[27,51],[27,51],27,0),
      ('different_pose_twist_samples',[26,51],[28,52],26,0),
      ('newest_admissible_pair',[15,35,55],[18,38,58],35,0),
      ('joint_pair_not_independent_latest',[15,49],[-10],-10,0),
      ('detector_state_in_joint_window',[25,45],[25,45],25,-20),
      ('no_admissible_pair',[51,71],[52,72],None,0)]:
   source=node.get_clock().now().nanoseconds-60_000_000
   poses=[];twists=[]
   for offsets,kind,output in [(pose_offsets,PoseStamped,poses),(twist_offsets,TwistStamped,twists)]:
    for offset in offsets:
     msg=kind();msg.header=module.header(source+offset*1000000,'earth')
     if kind is PoseStamped:msg.pose.position.z=2.;msg.pose.orientation.w=1.
     output.append((msg,time.monotonic()))
   node.pose_history.clear();node.pose_history.extend(poses);node.twist_history.clear();node.twist_history.extend(twists)
   node.pose,node.pose_wall=poses[-1];node.twist,node.twist_wall=twists[-1];calls=[]
   async def call(client,request):
    calls.append(client.srv_name)
    if client is node.map:
     response=RayCastStamped.Response();response.success=True;response.revision=1
     response.sensor_header=response.state_header=module.header(source,'earth')
     response.points=[4.,0.,2.]*144;return response
    response=GetDynamicObstaclesStamped.Response();response.success=True;response.revision=1
    response.sensor_header=module.header(source,'earth');response.state_header=module.header(source+detector_offset*1000000,'earth');return response
   node.calculation_services.call=call;node.pause=asyncio.sleep
   began=time.monotonic()
   try:
    snapshot=await node.snapshot(node.pose,node.twist,(1.,0.,0.))
    assert expected is not None,'invalid pair was accepted'
    assert snapshot.state_ns==source+expected*1000000,(snapshot.state_ns-source,expected)
    assert max(snapshot.state_ns,source)-min(snapshot.state_ns,source)<=50_000_000
    assert time.monotonic()-began<.04,'unnecessary wait for next perception epoch'
    rows.append(dict(case=label,success=True,map_calls=calls.count(node.map.srv_name),elapsed_ms=(time.monotonic()-began)*1000))
   except Rejected as error:
    if expected is not None:raise AssertionError(label+': valid pair rejected: '+str(error)) from error
    rows.append(dict(case=label,rejected=True,reason=str(error)))
  # A newer raw image can be dropped or still processing. It must not
  # starve an older completed, admissible camera version.
  node.independent_sources=True;node.detector_epochs.clear();node.camera_headers.clear()
  source=node.get_clock().now().nanoseconds-100_000_000
  pose=PoseStamped();pose.header=module.header(source+10_000_000,'earth');pose.pose.orientation.w=1.
  twist=TwistStamped();twist.header=copy.deepcopy(pose.header)
  node.pose_history.clear();node.twist_history.clear()
  node.pose_history.append((pose,time.monotonic()));node.twist_history.append((twist,time.monotonic()))
  node.camera_headers.extend([module.header(source,'camera_optical'),module.header(source+30_000_000,'camera_optical')])
  queries=[]
  async def missing_newer_call(client,request):
   if client is node.map:
    response=RayCastStamped.Response();response.success=True;response.revision=1
    response.sensor_header=response.state_header=module.header(source,'earth');response.points=[4.,0.,2.]*144
    return response
   stamp=module.ns(request.observation_stamp);queries.append(stamp)
   response=GetDynamicObstaclesStamped.Response();response.revision=1
   selected=source+80_000_000 if stamp==0 else stamp
   response.sensor_header=response.state_header=module.header(selected,'earth')
   response.success=stamp!=source+30_000_000
   if not response.success:response.error_code='SOURCE_NOT_AVAILABLE'
   return response
  node.calculation_services.call=missing_newer_call;node.pause=asyncio.sleep
  try:
   actual=await node.snapshot(pose,twist,(1.,0.,0.))
   assert actual.obstacles_ns==source,actual.obstacles_ns-source
   assert source in queries,queries
   rows.append(dict(case='unavailable_newer_header_does_not_starve_completed_older',success=True))
  finally:node.independent_sources=False;node.camera_headers.clear();node.detector_epochs.clear()
  # Independent LiDAR and camera epochs retain both true timestamps. They
  # need a shared 50ms window, not equality or a rewritten camera timestamp.
  node.independent_sources=True
  node.detector_epochs.clear()
  try:
   for offset,accepted in [(-15,True),(-70,False)]:
    node.detector_epochs.clear()
    source=node.get_clock().now().nanoseconds-60_000_000
    pose=PoseStamped();pose.header=module.header(source+10_000_000,'earth');pose.pose.orientation.w=1.
    twist=TwistStamped();twist.header=copy.deepcopy(pose.header)
    node.pose_history.clear();node.twist_history.clear()
    node.pose,node.pose_wall=pose,time.monotonic();node.twist,node.twist_wall=twist,time.monotonic()
    node.pose_history.append((pose,node.pose_wall));node.twist_history.append((twist,node.twist_wall))
    async def independent_call(client,request):
     if client is node.map:
      response=RayCastStamped.Response();response.success=True;response.revision=1
      response.sensor_header=response.state_header=module.header(source,'earth');response.points=[4.,0.,2.]*144
     else:
      assert module.ns(request.observation_stamp)==0,'requested nonexistent exact cloud/camera epoch'
      response=GetDynamicObstaclesStamped.Response();response.success=True;response.revision=1
      response.sensor_header=module.header(source+offset*1_000_000,'earth');response.state_header=module.header(source,'earth')
     return response
    node.calculation_services.call=independent_call
    try:
     snapshot=await node.snapshot(pose,twist,(1.,0.,0.))
     assert accepted,'accepted independent epochs outside original window'
     assert snapshot.lidar_ns==source and snapshot.obstacles_ns==source+offset*1_000_000
     rows.append(dict(case='independent_sensor_epochs',success=True,source_skew_ms=-offset))
    except Rejected:
     if accepted:raise
     rows.append(dict(case='independent_sensor_excessive_skew',rejected=True,source_skew_ms=-offset))
  finally:node.independent_sources=False
  # Reproduce the actual failed join: fixed cloud [0,+6]ms, camera
  # [-45,-51]ms, then a valid camera epoch completes without a new cloud.
  # The rejected old camera must not block querying the completed new one.
  node.independent_sources=True
  node.detector_epochs.clear()
  try:
   source=node.get_clock().now().nanoseconds-100_000_000
   pose=PoseStamped();pose.header=module.header(source+6_000_000,'earth');pose.pose.orientation.w=1.
   twist=TwistStamped();twist.header=copy.deepcopy(pose.header)
   node.pose_history.clear();node.twist_history.clear()
   node.pose,node.pose_wall=pose,time.monotonic();node.twist,node.twist_wall=twist,time.monotonic()
   node.pose_history.append((pose,node.pose_wall));node.twist_history.append((twist,node.twist_wall))
   detector_calls=[0]
   async def advancing_detector(client,request):
    if client is node.map:
     response=RayCastStamped.Response();response.success=True;response.revision=1
     response.sensor_header=module.header(source,'earth');response.state_header=module.header(source+6_000_000,'earth');response.points=[4.,0.,2.]*144
    else:
     detector_calls[0]+=1
     offset=-45 if detector_calls[0]==1 else 15
     response=GetDynamicObstaclesStamped.Response();response.success=True;response.revision=detector_calls[0]
     response.sensor_header=module.header(source+offset*1_000_000,'earth');response.state_header=module.header(source+(offset-6)*1_000_000,'earth')
    return response
   node.calculation_services.call=advancing_detector
   snapshot=await node.snapshot(pose,twist,(1.,0.,0.))
   assert detector_calls[0]==2 and snapshot.obstacles_ns==source+15_000_000
   assert snapshot.lidar_ns==source
   rows.append(dict(case='independent_detector_advances_while_map_unchanged',success=True,detector_calls=detector_calls[0]))
  finally:node.independent_sources=False
  # A newer camera completion must not hide a still-fresh matching epoch.
  node.independent_sources=True;node.detector_epochs.clear()
  try:
   source=node.get_clock().now().nanoseconds-100_000_000
   pose=PoseStamped();pose.header=module.header(source+6_000_000,'earth');pose.pose.orientation.w=1.
   twist=TwistStamped();twist.header=copy.deepcopy(pose.header)
   node.pose_history.clear();node.twist_history.clear()
   node.pose,node.pose_wall=pose,time.monotonic();node.twist,node.twist_wall=twist,time.monotonic()
   node.pose_history.append((pose,node.pose_wall));node.twist_history.append((twist,node.twist_wall))
   node.camera_headers.append(module.header(source-6_000_000,'camera'))
   requested=[]
   async def camera_ahead(client,request):
    if client is node.map:
     response=RayCastStamped.Response();response.success=True;response.revision=1
     response.sensor_header=response.state_header=module.header(source,'earth');response.points=[4.,0.,2.]*144
    else:
     stamp=module.ns(request.observation_stamp);requested.append(stamp)
     response=GetDynamicObstaclesStamped.Response();response.success=True;response.revision=2
     actual=source+70_000_000 if stamp==0 else stamp
     response.sensor_header=module.header(actual,'camera');response.state_header=module.header(actual+6_000_000,'earth')
    return response
   node.calculation_services.call=camera_ahead
   snapshot=await node.snapshot(pose,twist,(1.,0.,0.))
   assert requested==[0,source-6_000_000] and snapshot.obstacles_ns==source-6_000_000
   rows.append(dict(case='faster_camera_selects_unpolled_real_image_epoch',success=True))
  finally:node.independent_sources=False;node.detector_epochs.clear();node.camera_headers.clear()
  # A legal pair can age beyond its 200ms budget during a detector RPC,
  # even while the perception stamps remain inside their separate 300ms budget.
  original_clock=node.get_clock;clock_ns=[10_000_000_000];source=clock_ns[0]-190_000_000
  node.get_clock=lambda:types.SimpleNamespace(now=lambda:module.Time(nanoseconds=clock_ns[0]))
  def sample(kind,offset):
   msg=kind();msg.header=module.header(source+offset*1_000_000,'earth')
   if kind is PoseStamped:msg.pose.position.z=2.;msg.pose.orientation.w=1.
   return msg
  old_pose,old_twist=sample(PoseStamped,10),sample(TwistStamped,10)
  node.pose_history.clear();node.twist_history.clear()
  node.pose_history.append((old_pose,time.monotonic()));node.twist_history.append((old_twist,time.monotonic()))
  node.pose,node.pose_wall=old_pose,time.monotonic();node.twist,node.twist_wall=old_twist,time.monotonic();advanced=[False]
  async def aging_call(client,request):
   if client is node.map:
    response=RayCastStamped.Response();response.success=True;response.revision=1
    response.sensor_header=response.state_header=module.header(source,'earth');response.points=[4.,0.,2.]*144;return response
   if not advanced[0]:
    clock_ns[0]+=40_000_000;advanced[0]=True
    node.pose_history.append((sample(PoseStamped,45),time.monotonic()));node.twist_history.append((sample(TwistStamped,45),time.monotonic()))
   response=GetDynamicObstaclesStamped.Response();response.success=True;response.revision=1
   response.sensor_header=response.state_header=module.header(source,'earth');return response
  node.calculation_services.call=aging_call
  try:
   snapshot=await node.snapshot(old_pose,old_twist,(1.,0.,0.))
   assert clock_ns[0]-snapshot.state_ns<=200_000_000,'returned state aged out during detector RPC'
   assert snapshot.state_ns==source+45_000_000,'missed newer admissible measured pair'
   rows.append(dict(case='state_ages_during_detector_rpc',success=True,state_age_ms=(clock_ns[0]-snapshot.state_ns)/1e6))
  finally:node.get_clock=original_clock
  # Completed-map acquisition is covered by test_completed_inputs.py.
  # A transform arriving after the measured twist is retried at the exact
  # requested timestamp, while persistent loss remains a bounded failure.
  original_tf=node.tf;original_pause=node.pause
  pose=PoseStamped();pose.header=module.header(node.get_clock().now().nanoseconds,'earth');pose.pose.orientation.w=1.
  twist=TwistStamped();twist.header=copy.deepcopy(pose.header);twist.header.frame_id='body';twist.twist.linear.x=1.
  node.pose,node.pose_wall=pose,time.monotonic();node.twist,node.twist_wall=twist,time.monotonic()
  node.pose_history.clear();node.twist_history.clear()
  stamps=[]
  def lookup(target,source,stamp):
   stamps.append(stamp.nanoseconds)
   if len(stamps)==1:raise module.TransformException('future by 21ms')
   return types.SimpleNamespace(transform=types.SimpleNamespace(rotation=types.SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))
  node.tf=types.SimpleNamespace(lookup_transform=lookup);node.pause=asyncio.sleep
  try:
   _,rotated=await node.ready_state()
   assert stamps==[module.ns(twist.header.stamp)]*2,stamps
   assert rotated.twist.linear.x==1. and rotated.header.frame_id=='earth'
   assert twist.header.frame_id=='body','mutated measured sample'
   rows.append(dict(case='source_tf_arrives_after_twist',success=True,attempts=len(stamps)))
   def missing(*args):raise module.TransformException('still missing')
   node.tf.lookup_transform=missing;began=time.monotonic()
   try:await node.ready_state();raise AssertionError('accepted missing TF')
   except module.TransformPending:
    elapsed=time.monotonic()-began;assert .05<=elapsed<.15,elapsed
    rows.append(dict(case='source_tf_persistent_loss',rejected=True,elapsed_ms=elapsed*1000))
   # Locked AS2 body twist and earth pose share the original sample stamp.
   # Nontrivial rotation must work without any TF arrival or latest lookup.
   pose.pose.orientation.z=2**-.5;pose.pose.orientation.w=2**-.5
   twist.header.frame_id=(node.get_namespace().strip('/')+'/base_link').lstrip('/')
   _,rotated=node.state()
   assert abs(rotated.twist.linear.x)<1e-12 and abs(rotated.twist.linear.y-1.)<1e-12
   assert rotated.header.stamp==twist.header.stamp and twist.twist.linear.x==1.
   rows.append(dict(case='as2_same_stamp_body_rotation_without_tf',success=True))
   twist.header.stamp.nanosec+=1
   try:node.state();raise AssertionError('used pose orientation from a different time')
   except module.TransformPending:pass
   rows.append(dict(case='different_stamp_body_pose_needs_exact_tf',rejected=True))
   twist.header.stamp=copy.deepcopy(pose.header.stamp)
   pose.pose.orientation.w=2.
   try:node.state();raise AssertionError('accepted unnormalized same-source orientation')
   except module.Rejected:pass
   rows.append(dict(case='invalid_same_stamp_orientation_rejected',rejected=True))
  finally:node.tf=original_tf;node.pause=original_pause
 asyncio.run(run());print(json.dumps(dict(scope='actual Navigation method, frozen service/state fixtures only',cases=rows),indent=2))
finally:node.destroy_node();rclpy.try_shutdown()
