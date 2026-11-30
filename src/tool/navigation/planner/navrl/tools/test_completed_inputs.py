#!/usr/bin/env python3
"""Actual adapter methods with explicit source/completion fixtures; no flight claims."""
import asyncio
import copy
import dataclasses
import importlib.machinery
import json
from pathlib import Path
import time
import types

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped,TwistStamped
from map_manager.srv import RayCastHistory
from onboard_detector.msg import CompletedEpoch
from onboard_detector.srv import GetDynamicObstaclesStamped

loader=importlib.machinery.SourceFileLoader('navrl_navigation',str(Path(get_package_prefix('uav_navrl_tool'))/'lib/uav_navrl_tool/navrl_navigation'))
m=types.ModuleType(loader.name);loader.exec_module(m)
from navrl_cycle import Execution,Rejected,ObservationExpired
rclpy.init();node=m.Navigation();rows=[]
original_clock=node.get_clock;original_observe=node.cycle.observe_clock
clock=[10_000_000_000]
node.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=clock[0]))
node.cycle.observe_clock=lambda:(clock[0],time.monotonic())
node.map_history=True;node.independent_sources=True;node.map_request_type=RayCastHistory.Request
node.pause=asyncio.sleep
calls=[];mode=['normal'];delay=None

def epoch(sensor,state=None,revision=1):
    value=CompletedEpoch();value.sensor_header=m.header(sensor,'sensor');value.state_header=m.header(sensor if state is None else state,'earth');value.revision=revision
    return value

def add(history,event):node.on_completed(history,event)

def reset(now):
    clock[0]=now;calls.clear();mode[0]='normal'
    node.completed_maps.clear();node.completed_detections.clear();node.pose_history.clear();node.twist_history.clear()
    node.pose=node.twist=None

def state(stamp,x=.2):
    pose=PoseStamped();pose.header=m.header(stamp,'earth');pose.pose.position.x=x;pose.pose.position.z=2.;pose.pose.orientation.w=1.
    twist=TwistStamped();twist.header=copy.deepcopy(pose.header)
    node.on_pose(pose);node.on_twist(twist)
    return pose,twist

async def pair(map_client,ray,detector_client,obs,**kwargs):
    assert 0<kwargs['timeout']<=.12
    assert ray.position==obs.current_position
    key=(m.ns(ray.observation_stamp),m.ns(obs.observation_stamp));calls.append((key,ray.position.x))
    assert all(key),'speculative latest query'
    left=RayCastHistory.Response();right=GetDynamicObstaclesStamped.Response()
    for response,events,stamp in [(left,node.completed_maps,key[0]),(right,node.completed_detections,key[1])]:
        event=next(e for e in events if m.ns(e.sensor_header.stamp)==stamp)
        response.success=True;response.revision=event.revision
        response.sensor_header=copy.deepcopy(event.sensor_header);response.state_header=copy.deepcopy(event.state_header)
    left.points=[ray.position.x+4.,0.,2.]*144
    if mode[0] in ('wrong_sensor','wrong_state','wrong_revision'):
        if mode[0]=='wrong_sensor':right.sensor_header.stamp.nanosec+=1
        if mode[0]=='wrong_state':right.state_header.stamp.nanosec+=1
        if mode[0]=='wrong_revision':right.revision+=1
    if mode[0]=='evicted':
        left.success=False;left.error_code='SOURCE_NOT_AVAILABLE';mode[0]='normal'
        add(node.completed_maps,epoch(key[0]+30_000_000,revision=2))
        add(node.completed_detections,epoch(key[1]+30_000_000,revision=2))
        state(key[0]+55_000_000,.4)
    if mode[0]=='expires_in_query':clock[0]+=250_000_000
    return left,right
node.calculation_services.pair=pair

async def snapshot():return await node.snapshot(node.pose,node.twist,(1.,0.,0.))
async def rejected(label):
    began=time.monotonic()
    try:await snapshot()
    except Rejected as error:
        elapsed=time.monotonic()-began;assert elapsed<.25,(label,elapsed)
        rows.append(dict(case=label,rejected=str(error),queries=len(calls)))
    else:raise AssertionError('accepted '+label)

async def run():
    # Actual gaps failure sources: compatible map remained complete while the
    # camera completed near the end of alignment. No old-map RPC is needed.
    mapped=1795764157146176768;detected=1795764157185177600
    reset(1795764157242178816);state(mapped+45_000_000)
    add(node.completed_maps,epoch(mapped-102_002_176))
    add(node.completed_maps,epoch(mapped))
    steps=[0]
    async def completed_later(seconds):
        assert not calls,'queried before a complete pair existed'
        steps[0]+=1
        add(node.completed_detections,epoch(detected,1795764157182177536))
        await asyncio.sleep(0)
    node.pause=completed_later
    result=await snapshot();node.pause=asyncio.sleep
    assert result.lidar_ns==mapped and result.obstacles_ns==detected
    assert calls==[((mapped,detected),.2)] and steps[0]==1,calls
    rows.append(dict(case='saved_gaps_sources_delayed_completion',queries=len(calls),source_span_ms=(detected-mapped)/1e6))

    # Saved 1.75m/s failure: 13ms inference was launched with only 5ms
    # remaining on the actual measured state. It must not dispatch any query.
    reset(1795780375723823104);state(1795780375528818944)
    add(node.completed_maps,epoch(1795780375504818432,1795780375507818496))
    add(node.completed_detections,epoch(1795780375489818112))
    try:node.completed_pair(set())
    except Rejected:pass
    else:raise AssertionError('admitted saved 195ms state')
    assert not calls
    rows.append(dict(case='saved_175_five_ms_state_budget_not_dispatched',queries=0))

    # Actual forest failure: latest detector cannot pair with this map. Select
    # the already completed compatible pair without discovery/history RPCs.
    mapped=1795765217552906240;detected=1795765217525905664;measured=1795765217570906624
    reset(1795765217747910400);state(measured)
    add(node.completed_maps,epoch(mapped))
    add(node.completed_detections,epoch(detected,1795765217531905792))
    add(node.completed_detections,epoch(1795765217681908992,1795765217687909120))
    try:node.completed_pair(set())
    except Rejected:pass
    else:raise AssertionError('admitted 177ms state without calculation reserve')
    assert not calls
    async def fresh_completed(seconds):
        assert not calls,'near-expiry pair must not launch RPCs'
        state(clock[0]-20_000_000)
        add(node.completed_maps,epoch(clock[0]-40_000_000,revision=2))
        add(node.completed_detections,epoch(clock[0]-40_000_000,revision=2))
        await asyncio.sleep(0)
    node.pause=fresh_completed
    result=await snapshot();node.pause=asyncio.sleep
    assert len(calls)==1 and result.state_ns==clock[0]-20_000_000,calls
    assert result.lidar_ns==clock[0]-40_000_000
    rows.append(dict(case='saved_forest_near_expiry_waits_for_actual_new_completion',queries=len(calls)))
    result=dataclasses.replace(result,state_ns=measured)
    # A faster acquisition does not grant a longer lifetime after inference.
    node.cycle.activate(Execution('test','token',1,(5.,0.,2.),(1.,0.,0.),.5))
    clock[0]=1795765217786911232
    try:node.cycle.check(node.cycle.generation,result,time.monotonic())
    except ObservationExpired:rows.append(dict(case='saved_forest_216ms_postcompute_still_rejected',rejected=True))
    else:raise AssertionError('extended 200ms lifetime')

    for order in ('ordered','reversed'):
        reset(10_000_000_000);state(clock[0]-20_000_000)
        events=[epoch(clock[0]-150_000_000),epoch(clock[0]-50_000_000,revision=2)]
        for event in events[::1 if order=='ordered' else -1]:
            add(node.completed_maps,event);add(node.completed_detections,event)
        result=await snapshot();assert result.lidar_ns==clock[0]-50_000_000
        rows.append(dict(case='newest_complete_pair_'+order,queries=len(calls)))
    for case in ('wrong_sensor','wrong_state','wrong_revision'):
        reset(10_000_000_000);state(clock[0]-30_000_000)
        add(node.completed_maps,epoch(clock[0]-50_000_000));add(node.completed_detections,epoch(clock[0]-50_000_000))
        mode[0]=case;await rejected(case)
    for case in ('no_completion','future','stale','joint_skew','state_stale','wrong_frame','duplicate','clock_reset'):
        reset(10_000_000_000);state(clock[0]-20_000_000)
        stamp=clock[0]-50_000_000
        if case=='future':stamp=clock[0]+1
        if case=='stale':stamp=clock[0]-310_000_000
        if case=='state_stale':
            node.pose_history.clear();node.twist_history.clear();state(clock[0]-210_000_000)
            stamp=clock[0]-240_000_000
        if case!='no_completion':
            event=epoch(stamp)
            if case=='wrong_frame':event.state_header.frame_id='other'
            add(node.completed_maps,event)
            add(node.completed_detections,epoch(stamp+60_000_000 if case=='joint_skew' else stamp))
            if case=='duplicate':
                add(node.completed_maps,event);assert len(node.completed_maps)==1
                rows.append(dict(case='duplicate_notification_not_new_epoch',events=1));continue
        if case=='clock_reset':
            def reversed_clock():raise Rejected('ROS clock reversed')
            node.cycle.observe_clock=reversed_clock
        await rejected(case)
        assert not calls,(case,calls)
        node.cycle.observe_clock=lambda:(clock[0],time.monotonic())
    reset(10_000_000_000);state(clock[0]-35_000_000)
    add(node.completed_maps,epoch(clock[0]-60_000_000));add(node.completed_detections,epoch(clock[0]-60_000_000))
    mode[0]='evicted';result=await snapshot()
    assert len(calls)==2 and calls[-1][1]==.4 and result.position[0]==.4,calls
    rows.append(dict(case='evicted_epoch_replaced_with_new_complete_pair_at_new_measured_pose',queries=len(calls)))
    reset(10_000_000_000);state(clock[0]-35_000_000)
    add(node.completed_maps,epoch(clock[0]-60_000_000));add(node.completed_detections,epoch(clock[0]-60_000_000))
    mode[0]='expires_in_query';await rejected('query_result_does_not_refresh_source');assert len(calls)==1
    # Retention is bounded even if notification order differs from acquisition.
    reset(10_000_000_000)
    for i in range(20):add(node.completed_maps,epoch(clock[0]-i-1,revision=i+1))
    assert len(node.completed_maps)==8
    rows.append(dict(case='bounded_completion_metadata',retained=8))

try:
    asyncio.run(run())
    print(json.dumps(dict(scope='installed adapter, frozen source/completion fixtures; not native DDS or flight',cases=rows),indent=2))
finally:
    node.get_clock=original_clock;node.cycle.observe_clock=original_observe
    node.destroy_node();rclpy.try_shutdown()
