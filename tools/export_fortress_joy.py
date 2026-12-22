#!/usr/bin/env python3
"""Seal one motion-only Joy window from a read-only rosbag2 SQLite file."""
import argparse
from contextlib import closing
import hashlib
import json
import math
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Joy


def export(bag, start_ns, end_ns, out, quiet):
    if not 0 < start_ns < end_ns:
        raise ValueError('expected positive, increasing Joy source times in ns')
    rows = []
    with closing(sqlite3.connect(bag.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        query = """SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                   WHERE t.name='/joy' AND t.type='sensor_msgs/msg/Joy'
                   ORDER BY m.timestamp, m.id"""
        for data, in db.execute(query):
            msg = deserialize_message(data, Joy)
            stamp = msg.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if not start_ns <= ns <= end_ns:
                continue
            if (len(msg.axes) != 6 or len(msg.buttons) < 8 or any(msg.buttons)
                    or not all(math.isfinite(x) and abs(x) <= 1 for x in msg.axes)):
                raise ValueError(f'unsupported Joy layout, invalid axes or pressed button at {ns}')
            if quiet and any(abs(msg.axes[i]) > .08 for i in (0, 1, 3)):
                raise ValueError(f'non-neutral stick at {ns}')
            if rows and ns <= rows[-1][0]:
                raise ValueError(f'non-increasing source timestamp at {ns}')
            rows.append([ns, list(msg.axes), list(msg.buttons)])
    if len(rows) < 2:
        raise ValueError('missing Joy samples in selected interval')
    raw = json.dumps(rows, separators=(',', ':')).encode()
    manifest = dict(frames=len(rows), first_source_ns=rows[0][0], last_source_ns=rows[-1][0],
                    standing_trot_enable=not quiet, sha256=hashlib.sha256(raw).hexdigest(),
                    source=bag.name, description='Original axes, simulated start, no recorded buttons')
    out.mkdir(parents=True, exist_ok=False)
    (out / 'joy.json').write_bytes(raw)
    (out / 'joy-source.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--start-ns', type=int, required=True)
    parser.add_argument('--end-ns', type=int, required=True)
    parser.add_argument('--quiet', action='store_true')
    args = parser.parse_args()
    print(json.dumps(export(args.bag, args.start_ns, args.end_ns, args.out, args.quiet)))
