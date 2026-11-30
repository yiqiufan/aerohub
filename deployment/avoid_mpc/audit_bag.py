"""Audit recorded command values with real Humble message types and recorded TF."""
import argparse
import gzip
import tempfile
import shutil
from contextlib import contextmanager
import bisect
import json
import math
import re
from decimal import Decimal
from pathlib import Path
import sqlite3

import rclpy
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer


def stamp(header): return header.stamp.sec*1000000000+header.stamp.nanosec

def quaternion(q): return (q.w,q.x,q.y,q.z)

def multiply(a,b):
    w,x,y,z=a;W,X,Y,Z=b
    return (w*W-x*X-y*Y-z*Z,w*X+x*W+y*Z-z*Y,
            w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W)

def difference(a,b):
    return min(max(abs(x-y) for x,y in zip(a,b)),max(abs(x+y) for x,y in zip(a,b)))


@contextmanager
def recorded_database(database):
    # Humble Python builds need not expose SQLite deserialize().
    with tempfile.TemporaryDirectory(prefix='avoid-mpc-audit-') as scratch:
        actual=database
        if database.suffix=='.gz':
            actual=Path(scratch)/'bag.db3'
            with gzip.open(database,'rb') as source,actual.open('wb') as target:
                shutil.copyfileobj(source,target)
        connection=sqlite3.connect(actual)
        try:yield connection
        finally:connection.close()


def audit(path):
    topics={};data={};buffer=Buffer(cache_time=Duration(seconds=10000))
    for database in sorted((path/'rosbag').glob('*.db3*')):
        if database.suffix not in ('.db3','.gz'):continue
        with recorded_database(database) as connection:
            topics.update({i:(name,get_message(kind)) for i,name,kind in connection.execute('SELECT id,name,type FROM topics')})
            for topic_id,t,payload in connection.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp'):
                name,kind=topics[topic_id];msg=deserialize_message(payload,kind)
                if name in ('/tf','/tf_static'):
                    for transform in msg.transforms:
                        if name=='/tf_static':buffer.set_transform_static(transform,'recorded')
                        else:buffer.set_transform(transform,'recorded')
                elif name.endswith(('/external_acro/control','/motion_reference/thrust','/motion_reference/pose','/actuator_command/thrust','/actuator_command/pose','/vehicle_attitude_setpoint_v1')):
                    data.setdefault(name,[]).append((t,msg))
    def values(suffix):return next((v for k,v in data.items() if k.endswith(suffix)),[])
    source={};source_stamp_conflicts=set()
    for _,msg in values('/external_acro/control'):
        key=stamp(msg.header)
        previous=source.get(key)
        if previous is not None and (previous.thrust_newtons!=msg.thrust_newtons or
                quaternion(previous.attitude)!=quaternion(msg.attitude)):
            source_stamp_conflicts.add(key)
        source[key]=msg
    source_sequences={int(m.sequence):m for _,m in values('/external_acro/control')}
    motion={stamp(m.header):m for _,m in values('/motion_reference/thrust')}
    thrust={stamp(m.header):m for _,m in values('/actuator_command/thrust')}
    pose_rows=values('/actuator_command/pose');poses={stamp(m.header):m for _,m in values('/motion_reference/pose')}
    errors={'source_to_motion_thrust':[],'source_to_actuator_thrust':[],
            'source_to_motion_attitude':[],'actuator_to_px4_thrust':[],'actuator_to_px4_attitude':[]}
    transform_errors=[]
    for s,msg in motion.items():
        if s in source:errors['source_to_motion_thrust'].append(abs(msg.thrust-source[s].thrust_newtons))
    for s,msg in thrust.items():
        if s in source:errors['source_to_actuator_thrust'].append(abs(msg.thrust-source[s].thrust_newtons))
    for s,msg in poses.items():
        if s not in source:continue
        original=source[s]
        try:
            transform=buffer.lookup_transform(msg.header.frame_id,original.attitude_frame_id,Time.from_msg(msg.header.stamp))
            expected=multiply(quaternion(transform.transform.rotation),quaternion(original.attitude))
            errors['source_to_motion_attitude'].append(difference(expected,quaternion(msg.pose.orientation)))
        except Exception as exc:transform_errors.append(str(exc))
    pose_rows.sort(key=lambda item:item[0]);times=[t for t,_ in pose_rows]
    actuator_thrust_rows=values('/actuator_command/thrust')
    conversion=(0,math.sqrt(.5),math.sqrt(.5),0);aircraft=(0,1,0,0)
    # The fixed AS2 ATTITUDE bypass overwrites pose stamp but not thrust stamp.
    # Do not pretend equal pose stamps identify the source frame. Match recorded
    # values within a declared 100ms arrival window and retain this limitation.
    # Platform pose and thrust callbacks cache independently. A PX4 timer can
    # publish a new attitude with the previous thrust (or conversely). Audit
    # both values independently against recorded arrivals in the same bounded
    # window; do not invent an atomic pose/thrust pair from callback proximity.
    converted=[(t,multiply(multiply(conversion,quaternion(pose.pose.orientation)),aircraft))
               for t,pose in pose_rows]
    unmatched={'attitude':0,'thrust':0}
    mapping_mismatches=[]
    for t,msg in values('/vehicle_attitude_setpoint_v1'):
        attitude_error=thrust_error=None
        attitudes=[q for received,q in converted if abs(received-t)<=100000000]
        forces=[force.thrust for received,force in actuator_thrust_rows if abs(received-t)<=100000000]
        if attitudes:
            attitude_error=min(difference(q,msg.q_d) for q in attitudes)
            errors['actuator_to_px4_attitude'].append(attitude_error)
        else:unmatched['attitude']+=1
        if forces:
            thrust_error=min(abs(float(msg.thrust_body[2])+force/15.) for force in forces)
            errors['actuator_to_px4_thrust'].append(thrust_error)
        else:unmatched['thrust']+=1
        if any(error is not None and error>1e-5 for error in (attitude_error,thrust_error)):
            mapping_mismatches.append({'bag_timestamp_ns':t,'px4_timestamp_us':int(msg.timestamp),'attitude_error':attitude_error,'thrust_error':thrust_error,'attitude_candidates':len(attitudes),'thrust_candidates':len(forces)})
    summary={key:{'pairs':len(v),'max_error':float(max(v)) if v else None,
                  'over_tolerance':int(sum(not math.isfinite(x) or x>1e-5 for x in v))} for key,v in errors.items()}
    # Arrival association of PX4 messages is not source identity: independent
    # callbacks can straddle timer ticks. Report that mismatch, never hide it.
    summary['source_stamp_conflicts']=sorted(source_stamp_conflicts)
    summary['mapping_mismatches']=mapping_mismatches
    summary['platform_pose_frame_violations']=sum(msg.header.frame_id!='drone0/odom' for _,msg in pose_rows)
    summary['tf_lookup_failures']=len(transform_errors)
    summary['tf_lookup_first_error']=next(iter(transform_errors),None)
    summary['unmatched_px4_messages']=unmatched
    # Verify whether results temporarily rejected as future-stamped were later
    # consumed under their genuine stamp; packet continuity alone cannot show it.
    gate_rejections=[]
    execution_log=path/'execution.log'
    if execution_log.exists():
        for line in execution_log.read_text().splitlines():
            match=re.search(r'Control gate rejected seq=(\d+) now=([\d.]+) stamp=([\d.]+) solve=([\d.]+)',line)
            if not match:continue
            sequence,now_text,stamp_text,solve_text=match.groups()
            logged_key=int(Decimal(stamp_text)*1000000000)
            original=source_sequences.get(int(sequence))
            key=stamp(original.header) if original is not None else logged_key
            gate_rejections.append({'sequence':int(sequence),'stamp_ns':key,
                'log_float_stamp_error_ns':logged_key-key,
                'source_sequence_recorded':original is not None,
                'future_lead_s':float(Decimal(stamp_text)-Decimal(now_text)),
                'source_recorded':key in source,'same_stamp_motion_thrust':key in motion,
                'same_stamp_motion_attitude':key in poses})
    summary['transient_gate_rejections']=gate_rejections
    summary['rejected_result_same_stamp_later_consumed']=all(
        row['same_stamp_motion_thrust'] and row['same_stamp_motion_attitude']
        for row in gate_rejections) if gate_rejections else None
    summary['association_limitation']='Source-to-motion-reference uses exact source stamp and recorded TF. Actuator-to-PX4 audits independently cached attitude and thrust values within bounded 100ms arrivals; this establishes value mapping, not atomic pairs, unique control identity or latency. Fixed AS2 restamps ATTITUDE poses.'
    summary['mapping_passed']=all(summary[key]['pairs']>=10 and summary[key]['over_tolerance']==0 for key in errors) and not transform_errors and not source_stamp_conflicts and summary['platform_pose_frame_violations']==0
    (path/'command-audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    return 0 if summary['mapping_passed'] else 1


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('evidence',type=Path)
    args=parser.parse_args();rclpy.init()
    try:code=audit(args.evidence)
    finally:rclpy.try_shutdown()
    raise SystemExit(code)

if __name__=='__main__':main()
