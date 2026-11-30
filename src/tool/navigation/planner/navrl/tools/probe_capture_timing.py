#!/usr/bin/env python3
"""Read-only AirSim capture transport probe; no flight or navigation commands."""
import argparse
import json
from pathlib import Path
import socket
import sys
import time

ROOT = Path(__file__).resolve().parents[6]
sys.path.insert(0, str(ROOT / 'simulator/airsim/sensors'))
from uav_as2_sensor_adapter.rpc import Rpc
from uav_as2_sensor_adapter.conversion import image_payload
import msgpack


def sample(rpc, nodelay):
    rpc.connect()
    rpc.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, int(nodelay))
    rpc.sequence += 1
    request = dict(camera_name='FrontCamera', image_type=1,
                   pixels_as_float=True, compress=False)
    start = time.monotonic_ns()
    rpc.socket.sendall(msgpack.packb(
        [0, rpc.sequence, 'simGetImages', [[request], 'PX4', False]], use_bin_type=True))
    first = None
    decode_ns = 0
    size = 0
    while True:
        chunk = rpc.socket.recv(65536)
        arrived = time.monotonic_ns()
        if not chunk:
            raise ConnectionError('AirSim closed connection')
        if first is None:
            first = arrived
        size += len(chunk)
        before = time.monotonic_ns()
        rpc.unpacker.feed(chunk)
        responses = list(rpc.unpacker)
        decode_ns += time.monotonic_ns() - before
        if not responses:
            continue
        if len(responses) != 1 or responses[0][1] != rpc.sequence or responses[0][2]:
            raise RuntimeError('unexpected RPC response')
        acquired = time.monotonic_ns()
        image = responses[0][3][0]
        payload = image_payload(image, 1, 'rgb')
        end = time.monotonic_ns()
        return dict(nodelay=nodelay, start_ns=start, end_ns=end,
                    sensor_ns=int(image['time_stamp']), bytes=size,
                    dimensions=[image['width'], image['height']],
                    first_byte_ms=(first-start)/1e6,
                    receive_after_first_ms=(acquired-first)/1e6,
                    decode_cpu_ms=decode_ns/1e6,
                    rpc_ms=(acquired-start)/1e6,
                    conversion_ms=(end-acquired)/1e6,
                    payload_bytes=len(payload[2]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=44476)
    parser.add_argument('--samples', type=int, default=60)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rpc = Rpc('127.0.0.1', args.port, 10)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        with args.output.open('w', buffering=1) as stream:
            for index in range(args.samples):
                row = sample(rpc, bool((index // 10) % 2))
                row['index'] = index
                stream.write(json.dumps(row) + '\n')
    finally:
        rpc.close()


if __name__ == '__main__':
    main()
