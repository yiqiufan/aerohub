#!/usr/bin/env python3
"""Raw actor scales and model identity must agree before safety certification."""
import copy,sys,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[5]/'basic_function/inference/ros2_adapter'))
from uav_inference.navrl_contract import validate_result
identity='sha256:51fa3dbdc6ba89626b5dad3a4638deb53d40aa6f0caa9b289657da4a8e0b60c3:navrl-ppo-mean-v1:3725bcc2e7c1be4ecf1455d922299ae85042603a'
base=dict(request_id='r',normalized_action=[.5,.5,.5],velocity_world=[1.5,0.,1.5],model_version=identity+':action-limit-2.0',device='cuda')
validate_result(base,'r',2.)
for limit,version in [(1.,identity),(1.,identity+':action-limit-1.0'),(2.,identity+':action-limit-2.0')]:
 r=copy.deepcopy(base);r['velocity_world']=[limit,limit,limit];r['model_version']=version
 validate_result(r,'r',limit)
 for key,value in [('velocity_world',[limit*math.sqrt(2)+.01,0.,0.]),('velocity_world',[0.,0.,limit+.01]),('normalized_action',[1.1,0.,0.]),('model_version',identity+':action-limit-3.0'),('request_id','wrong'),('device','cpu')]:
  wrong=copy.deepcopy(r);wrong[key]=value
  try:validate_result(wrong,'r',limit)
  except ValueError:pass
  else:raise AssertionError((key,value))
try:validate_result(base,'r',1.)
except ValueError:pass
else:raise AssertionError('scale mismatch accepted')
print('PASS declared scales 1/2, legacy1, identity mismatch, Beta range, velocity bounds and CUDA identity')
