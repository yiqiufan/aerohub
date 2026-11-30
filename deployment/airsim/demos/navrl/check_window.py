#!/usr/bin/env python3
"""Verify the owned AirSim window permits pointer exit after an actual click."""
import argparse
import ctypes as C
import json
import os
from pathlib import Path
import time
from PIL import ImageGrab

parser=argparse.ArgumentParser();parser.add_argument('--window-title',default='AirSimNH (64-bit');parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
x=C.CDLL('libX11.so.6');xt=C.CDLL('libXtst.so.6');D=C.c_void_p;W=C.c_ulong;I=C.c_int;U=C.c_uint
x.XOpenDisplay.argtypes=[C.c_char_p];x.XOpenDisplay.restype=D
x.XDefaultRootWindow.argtypes=[D];x.XDefaultRootWindow.restype=W
x.XQueryTree.argtypes=[D,W,C.POINTER(W),C.POINTER(W),C.POINTER(C.POINTER(W)),C.POINTER(U)]
x.XFetchName.argtypes=[D,W,C.POINTER(D)];x.XFree.argtypes=[D]
x.XGetGeometry.argtypes=[D,W,C.POINTER(W),C.POINTER(I),C.POINTER(I),C.POINTER(U),C.POINTER(U),C.POINTER(U),C.POINTER(U)]
x.XTranslateCoordinates.argtypes=[D,W,W,I,I,C.POINTER(I),C.POINTER(I),C.POINTER(W)]
x.XQueryPointer.argtypes=[D,W,C.POINTER(W),C.POINTER(W),C.POINTER(I),C.POINTER(I),C.POINTER(I),C.POINTER(I),C.POINTER(U)]
x.XWarpPointer.argtypes=[D,W,W,I,I,U,U,I,I];x.XFlush.argtypes=[D];x.XCloseDisplay.argtypes=[D]
xt.XTestFakeButtonEvent.argtypes=[D,U,I,W]
display=x.XOpenDisplay(None)
if not display:raise RuntimeError('display unavailable')
root=x.XDefaultRootWindow(display)
def title(window):
    value=D()
    if not x.XFetchName(display,window,C.byref(value)) or not value.value:return ''
    try:return C.string_at(value).decode(errors='replace')
    finally:x.XFree(value)
def children(window):
    r=W();p=W();items=C.POINTER(W)();n=U()
    if not x.XQueryTree(display,window,C.byref(r),C.byref(p),C.byref(items),C.byref(n)):return []
    try:return list(items[:n.value])
    finally:
        if items:x.XFree(C.cast(items,D))
def find(window,depth=0):
    if args.window_title in title(window):return window
    if depth>3:return None
    for child in children(window):
        result=find(child,depth+1)
        if result:return result
    return None
def pointer():
    r=W();c=W();rx=I();ry=I();wx=I();wy=I();mask=U()
    if not x.XQueryPointer(display,root,C.byref(r),C.byref(c),C.byref(rx),C.byref(ry),C.byref(wx),C.byref(wy),C.byref(mask)):raise RuntimeError('query pointer failed')
    return rx.value,ry.value
def warp(point):x.XWarpPointer(display,0,root,0,0,0,0,*point);x.XFlush(display)
try:
    window=find(root)
    if not window:raise RuntimeError('owned AirSim window unavailable')
    r=W();px=I();py=I();width=U();height=U();border=U();depth=U()
    assert x.XGetGeometry(display,window,C.byref(r),C.byref(px),C.byref(py),C.byref(width),C.byref(height),C.byref(border),C.byref(depth))
    left=I();top=I();child=W();x.XTranslateCoordinates(display,window,root,0,0,C.byref(left),C.byref(top),C.byref(child))
    old=pointer();center=(left.value+width.value//2,top.value+height.value//2)
    warp(center);xt.XTestFakeButtonEvent(display,1,1,0);xt.XTestFakeButtonEvent(display,1,0,0);x.XFlush(display);time.sleep(.3)
    outside=(max(0,left.value-30),max(0,top.value-30));warp(outside);time.sleep(.3);actual=pointer()
    success=(actual==outside and not (left.value<=actual[0]<left.value+width.value and top.value<=actual[1]<top.value+height.value))
    args.output.mkdir(parents=True,exist_ok=True)
    ImageGrab.grab(xdisplay=os.environ.get('DISPLAY')).crop((left.value,top.value,left.value+width.value,top.value+height.value)).save(args.output/'airsim-window.png')
    (args.output/'pointer-exit.json').write_text(json.dumps(dict(window=int(window),title=title(window),clicked=center,requested=outside,actual=actual,passed=success),indent=2)+'\n')
    warp(old)
    if not success:raise RuntimeError('pointer remained confined after click')
finally:x.XCloseDisplay(display)
