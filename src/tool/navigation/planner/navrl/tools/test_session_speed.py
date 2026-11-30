#!/usr/bin/env python3
"""Real ROS Goal serialization and installed adapter speed negotiation."""
import importlib.machinery,json,math,types
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from as2_msgs.action import FollowReference
from rclpy.serialization import serialize_message,deserialize_message
from uav_follow_reference_velocity.msg import VelocitySession
loader=importlib.machinery.SourceFileLoader('navigation',str(Path(get_package_prefix('uav_navrl_tool'))/'lib/uav_navrl_tool/navrl_navigation'))
m=types.ModuleType(loader.name);loader.exec_module(m)
rows=[]
for requested in (.5,.65,.8,1.,1.25,1.5,1.75,2.):
    goal=FollowReference.Goal();goal.max_speed_x=goal.max_speed_y=goal.max_speed_z=requested
    wire=deserialize_message(serialize_message(goal),FollowReference.Goal)
    session=VelocitySession();session.max_speed.x=wire.max_speed_x;session.max_speed.y=wire.max_speed_y;session.max_speed.z=wire.max_speed_z
    actual=m.Navigation.execution_speed(requested,session)
    assert actual<=requested and actual<=min(m.xyz(session.max_speed))
    assert actual==min(requested,wire.max_speed_x)
    rows.append(dict(requested=requested,acknowledged=wire.max_speed_x,planning=actual))
# Respect the tightest axis, reject missing/nonfinite/nonpositive session bounds.
session.max_speed.x=.3;assert m.Navigation.execution_speed(.65,session)==.3
for value in (0.,-1.,math.nan,math.inf):
    session.max_speed.x=value
    try:m.Navigation.execution_speed(.65,session)
    except m.Rejected:pass
    else:raise AssertionError(value)
print(json.dumps(dict(cases=rows,invalid_bounds_rejected=4,asymmetric_axes=True)))

for work_ms,expected in [(0, .025),(20,.005),(25,.001),(40,.001)]:
    assert abs(m.Navigation.calculation_pause(1000000000,1000000000+work_ms*1000000)-expected)<1e-12
# Saved failure seq2404->2405: remove only the redundant post-work wait.
# This is a scheduling-budget regression, not proof that future samples arrive.
previous_work_ms=21.159927;gap_ms=66.500381
saved_wait=m.Navigation.calculation_pause(0,int(previous_work_ms*1e6))*1000
assert gap_ms-(25-saved_wait)<57
print(json.dumps(dict(period_ms=25,work_included=True,overrun_yield_ms=1)))
