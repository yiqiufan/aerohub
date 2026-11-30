"""Run the actual arrival coroutine against a counted Behavior stop endpoint."""
import ast,asyncio,copy,math,time,types
from pathlib import Path
S=types.SimpleNamespace
source=Path(__file__).resolve().parents[1]/'ros2_adapter/bridge/navigation.py'
module=ast.parse(source.read_text());cls=next(n for n in module.body if isinstance(n,ast.ClassDef) and n.name=='Navigation')
execute=next(n for n in cls.body if isinstance(n,ast.AsyncFunctionDef) and n.name=='execute')
class Rejected(Exception):pass
scope=dict(NavigateToPose=S(Result=lambda:S(),Goal=S(COMPLETE=0)),copy=copy,time=time,math=math,xyz=lambda p:(p.x,p.y,p.z),Rejected=Rejected)
exec(compile(ast.Module(body=[execute],type_ignores=[]),str(source),'exec'),scope)
async def case(confirm=True,outside=False):
 pose=S(pose=S(position=S(x=0.,y=0.,z=0.)))
 request=S(target=pose,orientation_mode=0,max_speed=1.5,use_max_speed=True,position_tolerance=.6,use_position_tolerance=True,timeout=10.,use_timeout=True,arrival_behavior=0,use_target_timeout=False)
 handle=S(request=request,is_cancel_requested=False,publish_feedback=lambda f:None,succeed=lambda:None,abort=lambda:None)
 calls=[];states=[]
 async def stop():calls.append(1);return confirm
 async def state():
  states.append(1)
  if outside and len(states)==2:raise Rejected('post-stop localization unavailable')
  return pose,None
 node=S(enabled=True,speed=.5,tolerance=.6,task_timeout=10.,behavior=S(),blocked=False,pose=pose,stop_behavior=stop,ready_state=state,
  validate_target=lambda *a:('',''),get_clock=lambda:S(now=lambda:S(nanoseconds=1000000000)),feedback=lambda *a:None)
 result=await scope['execute'](node,handle)
 if confirm and not outside:assert result.success and result.stop_confirmed and len(calls)==1,(result,calls)
 else:assert not result.success and len(calls)>=2,(result,calls)
asyncio.run(case());asyncio.run(case(False));asyncio.run(case(True,True));print('PASS: arrival one measured-stop transaction; failed stop/state never succeeds')
