#!/usr/bin/env python3
import argparse
from pathlib import Path
import math
from rosbags.highlevel import AnyReader


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    parser.add_argument('topic')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rows = {}
    frames = set()
    with AnyReader([args.bag]) as reader:
        connections = [c for c in reader.connections if c.topic == args.topic]
        if not connections:
            raise SystemExit('Requested topic does not exist in this bag.')
        for c, _, raw in reader.messages(connections=connections):
            msg = reader.deserialize(raw, c.msgtype)
            if not hasattr(msg, 'child_frame_id'):
                raise SystemExit('Expected nav_msgs/msg/Odometry.')
            stamp = msg.header.stamp
            ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            values = [p.x, p.y, p.z, q.x, p.y, q.z, q.w]
            if not all(math.isfinite(v) for v in values):
                raise SystemExit('Non-finite pose found; inspect the run.')
            norm = math.sqrt(sum(v * v for v in values[3:]))
            if norm < 1e-12:
                raise SystemExit('Invalid zero quaternion found.')
            values[3:] = [v / norm for v in values[3:]]
            rows[ns] = values
            frames.add((msg.header.frame_id, msg.child_frame_id))
    if len(rows) < 2:
        raise SystemExit('Too few unique poses for evaluation.')
    if len(frames) != 1:
        raise SystemExit(f'Pose frames changed during the run: {frames}')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w') as output:
        output.write('# timestamp tx ty tz qx qy qz qw\n')
        for ns in sorted(rows):
            seconds, nanos = divmod(ns, 1_000_000_000)
            timestamp = f'{seconds}.{nanos:09d}'
            output.write(timestamp + ' ' + ' '.join(f'{v:.9f}' for v in rows[ns]) + '\n')
    print(f'Exported {len(rows)} unique poses; frames: {frames}')


if __name__ == '__main__':
    main()
