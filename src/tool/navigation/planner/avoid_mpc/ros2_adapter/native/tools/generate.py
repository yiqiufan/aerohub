"""Generate the locked native MPC model; plotting and ROS 1 are not dependencies."""
import argparse
import os
from pathlib import Path
import subprocess
from model import high_lvl_mpc

parser=argparse.ArgumentParser()
parser.add_argument('output',type=Path)
args=parser.parse_args()
args.output.mkdir(parents=True,exist_ok=True)
os.chdir(args.output)
model=high_lvl_mpc(1.0,.033,3)
source=model.solver.generate_dependencies('avoid_mpc_model.c')
subprocess.run(['gcc','-fPIC','-shared','-O3',source,'-o','avoid_mpc_model.so'],check=True)
print('Generated baseline MPC: horizon=30, dt=.033, nearest=3; no added constraints')
