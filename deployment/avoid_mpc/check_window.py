"""Verify a visible AirSim window releases pointer after a real click."""
import argparse
import ctypes as c
import ctypes.util
import json
import os
from pathlib import Path
import re
import subprocess
import time
from PIL import ImageGrab

parser=argparse.ArgumentParser();parser.add_argument('output',type=Path);args=parser.parse_args()
x=c.CDLL(ctypes.util.find_library('X11'));test=c.CDLL(ctypes.util.find_library('Xtst'))
x.XOpenDisplay.argtypes=[c.c_char_p];x.XOpenDisplay.restype=c.c_void_p
d=x.XOpenDisplay(None)
if not d:raise RuntimeError('X display unavailable')
x.XDefaultRootWindow.argtypes=[c.c_void_p];x.XDefaultRootWindow.restype=c.c_ulong
root=x.XDefaultRootWindow(d)
x.XWarpPointer.argtypes=[c.c_void_p,c.c_ulong,c.c_ulong,c.c_int,c.c_int,c.c_uint,c.c_uint,c.c_int,c.c_int]
x.XFlush.argtypes=[c.c_void_p]
x.XQueryPointer.argtypes=[c.c_void_p,c.c_ulong,c.POINTER(c.c_ulong),c.POINTER(c.c_ulong),c.POINTER(c.c_int),c.POINTER(c.c_int),c.POINTER(c.c_int),c.POINTER(c.c_int),c.POINTER(c.c_uint)]
test.XTestFakeButtonEvent.argtypes=[c.c_void_p,c.c_uint,c.c_int,c.c_ulong]
tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
line=next((line for line in tree.splitlines() if '"AirSimNH"' in line),None)
if line is None:raise RuntimeError('visible AirSimNH window not found')
window=re.search(r'0x[0-9a-fA-F]+',line).group()
info=subprocess.check_output(['xwininfo','-id',window],text=True)
def number(label):return int(re.search(re.escape(label)+r':\s*(-?\d+)',info).group(1))
left,top,width,height=map(number,('Absolute upper-left X','Absolute upper-left Y','Width','Height'))
center=(left+width//2,top+height//2)
# Move outside client area while remaining in the desktop.
outside=(max(0,left-30),max(0,top-30))
if left<=outside[0]<left+width and top<=outside[1]<top+height:outside=(left+width+20,top+height//2)
def warp(point):x.XWarpPointer(d,0,root,0,0,0,0,*point);x.XFlush(d);time.sleep(.15)
warp(center);test.XTestFakeButtonEvent(d,1,True,0);test.XTestFakeButtonEvent(d,1,False,0);x.XFlush(d);time.sleep(.3)
warp(outside)
r=c.c_ulong();child=c.c_ulong();rx=c.c_int();ry=c.c_int();wx=c.c_int();wy=c.c_int();mask=c.c_uint()
x.XQueryPointer(d,root,c.byref(r),c.byref(child),c.byref(rx),c.byref(ry),c.byref(wx),c.byref(wy),c.byref(mask))
actual=(rx.value,ry.value)
passed=not(left<=actual[0]<left+width and top<=actual[1]<top+height)
args.output.mkdir(parents=True,exist_ok=True)
ImageGrab.grab(xdisplay=os.environ.get('DISPLAY')).save(args.output/'visible-window.png')
result={'window':window,'bounds':[left,top,width,height],'clicked':center,'requested_outside':outside,'actual_pointer':actual,'pointer_exits_after_click':passed}
(args.output/'window-pointer.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result))
if not passed:raise SystemExit(1)
