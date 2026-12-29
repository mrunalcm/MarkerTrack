"""Pretends to be the iPhone: sends a simulated recording to the bridge in a loop, to try the ROS side without a phone."""
import argparse
import json
import os
import socket
import time

from ament_index_python.packages import get_package_share_directory


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--host', default='127.0.0.1')
    a.add_argument('--port', type=int, default=5005)
    args, _ = a.parse_known_args()
    with open(os.path.join(get_package_share_directory('markertrack_ros'), 'sample.jsonl')) as f:
        frames = [json.loads(line) for line in f]
    print(f'Sending {len(frames)} simulated frames in a loop to {args.host}:{args.port}. Press Ctrl+C to stop.', flush=True)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    start, n = time.monotonic(), 0
    try:
        while True:
            due = start + n / 60
            time.sleep(max(0.0, due - time.monotonic()))
            frame = dict(frames[n % len(frames)], t=due)
            sock.sendto(json.dumps(frame).encode(), (args.host, args.port))
            n += 1
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
