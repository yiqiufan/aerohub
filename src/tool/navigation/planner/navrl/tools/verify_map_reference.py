#!/usr/bin/env python3
"""Source-level equality of the selected projection/query semantics, not runtime proof."""
from pathlib import Path
import json

component=Path(__file__).resolve().parents[1]
upstream=component/'upstream/ros2/map_manager/include/map_manager'
native=component/'ros2_adapter/native/map_manager/include/map_manager'

def function(text, marker):
    start=text.index(marker)
    body=text.index('{',start)
    depth=1
    end=body+1
    while depth:
        if text[end]=='{':depth+=1
        if text[end]=='}':depth-=1
        end+=1
    return text[start:end]

checks=[]
for file, marker in [('occupancyMap.cpp','bool occMap::getRayCastSrv('),
                     ('occupancyMap.cpp','void occMap::projectDepthImage('),
                     ('occupancyMap.h','inline bool occMap::castRay(')]:
    reference=function((upstream/file).read_text(),marker)
    actual=function((native/file).read_text(),marker)
    assert actual==reference, marker+': modified source requires explicit semantic comparison'
    checks.append(dict(function=marker,equal=True))
for file in ['raycast/raycast.cpp','raycast/raycast.h']:
    assert (upstream/file).read_bytes()==(native/file).read_bytes(), file+': source changed'
    checks.append(dict(file=file,equal=True))
print(json.dumps(dict(scope='exact source equality only; does not compare complete map lifecycle',checks=checks),indent=2))
