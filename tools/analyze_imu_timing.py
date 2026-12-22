#!/usr/bin/env python3
"""Join /imu/timing to controller traces by the cached AHRS host stamp."""
import argparse
from contextlib import closing
import json
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from std_msgs.msg import Int64MultiArray

from analyze_cycle_trace import parse_file


def distribution(values):
    if not len(values):
        return None
    return dict(zip(('min','p50','p95','p99','max'), np.percentile(values, [0,50,95,99,100]).tolist()))


def summarize(timing, trace):
    a = np.asarray(timing, dtype=np.int64)
    if a.ndim != 2 or a.shape[1] != 5 or not len(a):
        raise ValueError('need five-field /imu/timing records from the instrumented driver')
    raw, ahrs, received, attitude, published = a.T
    if (np.any(np.diff(attitude) < 0) or np.any(np.diff(received) < 0)
            or np.any(received < attitude) or np.any(published < received)):
        raise ValueError('host time reversal or invalid ordering, split capture first')
    changed = np.r_[True, np.diff(attitude) > 0]
    stamps = attitude[changed]
    # Older controller records store epoch seconds in double precision.
    # Resolve only sub-microsecond round-off, never associate a nearby new AHRS.
    target = np.rint(trace['imu_stamp_s'] * 1e9).astype(np.int64)
    used = np.rint(trace['imu_use_ros_s'] * 1e9).astype(np.int64)
    latest = np.searchsorted(stamps, target + 512) - 1
    matched = (latest >= 0) & (np.abs(stamps[latest]-target) <= 512)
    if not matched.any():
        raise ValueError('no AHRS stamp matches, check the run and trace directory')
    dt_raw = np.diff(raw)
    dt_ahrs = np.diff(ahrs[changed])
    return dict(imu_rows=len(a), unique_ahrs=len(stamps), controller_rows=len(trace),
                matched_cycles=int(matched.sum()), unmatched_cycles=int((~matched).sum()),
                device_raw_interval_us=distribution(dt_raw), device_ahrs_interval_us=distribution(dt_ahrs),
                raw_device_nonpositive_steps=int((dt_raw <= 0).sum()),
                ahrs_device_nonpositive_steps=int((dt_ahrs <= 0).sum()),
                raw_receipt_to_publish_ms=distribution((published-received)*1e-6),
                ahrs_receipt_to_publish_ms=distribution((published-attitude)*1e-6),
                ahrs_receipt_to_use_ms=distribution((used[matched]-stamps[latest[matched]])*1e-6),
                scope='Host delays only. No device/host offset or internal filter latency is assumed.')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('bag', type=Path)
    cli.add_argument('trace_dir', type=Path)
    args = cli.parse_args()
    with closing(sqlite3.connect(args.bag.resolve().as_uri() + '?mode=ro', uri=True)) as db:
        sql = """SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id
                 WHERE t.name='/imu/timing' AND t.type='std_msgs/msg/Int64MultiArray'
                 ORDER BY m.timestamp, m.id"""
        rows = [list(deserialize_message(data, Int64MultiArray).data) for data, in db.execute(sql)]
    files = sorted(args.trace_dir.glob('controller.*.bin'))
    if not files or not rows:
        cli.error('missing controller trace or /imu/timing topic, older bags lack device telemetry')
    controller = np.concatenate([parse_file(path)[0] for path in files])
    print(json.dumps(summarize(rows, controller), indent=2, allow_nan=False))
