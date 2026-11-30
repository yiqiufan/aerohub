#!/usr/bin/env python3
"""Isolated real ROS Image assignment benchmark; not a sensor/flight test."""
from array import array
import json
import time
from sensor_msgs.msg import Image

payload = bytes(640 * 480 * 4)
rows = []
for kind in ('bytes', 'typed_array'):
    elapsed = []
    for _ in range(10):
        message = Image()
        began = time.perf_counter()
        message.data = payload if kind == 'bytes' else array('B', payload)
        elapsed.append((time.perf_counter() - began) * 1000)
        assert bytes(message.data) == payload
    rows.append(dict(kind=kind, elapsed_ms=elapsed))
print(json.dumps(dict(scope=__doc__, payload_bytes=len(payload), cases=rows), indent=2))
