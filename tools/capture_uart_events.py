#!/usr/bin/env python3
"""Observe only the four dog UART IRQs and named IO/control threads. No tty opens.

Run as root with stdout redirected by the unprivileged caller. Start a separate
zero-output probe after READY. No global ftrace state or scheduler changes.
"""
import argparse
from pathlib import Path
import os
import shutil
import signal
import sys
import time


def capture(seconds, tty_workers=False):
    trace = Path('/sys/kernel/tracing/instances') / f'qr_uart_{os.getpid()}'
    irqs = [int(Path(f'/sys/class/tty/ttyS{i}/irq').read_text()) for i in (3, 4, 7, 8)]
    if len(set(irqs)) != 4 or min(irqs) <= 0:
        raise RuntimeError(f'Expected distinct IRQs, got {irqs}')

    def counters(label):
        for line in Path('/proc/tty/driver/serial').read_text().splitlines():
            if line.split(':')[0].strip() in ('3', '4', '7', '8'):
                print('#', label, time.monotonic_ns(), line)

    def stop(*_):
        raise InterruptedError

    signal.signal(signal.SIGTERM, stop)
    trace.mkdir()
    try:
        def put(item, value):
            (trace / item).write_text(str(value))

        put('tracing_on', 0)
        put('trace_clock', 'mono')
        put('buffer_size_kb', 8192)
        put('per_cpu/cpu0/buffer_size_kb', 65536)
        irq_filter = ' || '.join(f'irq == {i}' for i in irqs)
        names = ('qr-io-*', 'dog-timing-ctrl', 'controller_mana*', 'ros2_control_no*')
        if tty_workers:
            # The TTY flip-buffer work can run in an unbound pool on another
            # CPU. Capture scheduler events only, not unrelated work payloads.
            names += ('kworker/u*',)
        for event, fields in [('irq/irq_handler_entry', ()), ('irq/irq_handler_exit', ()),
                              ('sched/sched_wakeup', ('comm',)),
                              ('sched/sched_switch', ('next_comm', 'prev_comm'))]:
            expr = ' || '.join(f'{key} ~ "{name}"' for key in fields for name in names)
            put(f'events/{event}/filter', expr or irq_filter)
            put(f'events/{event}/enable', 1)
        # tty_flip_buffer_push queues this worker before userspace can read.
        # Use the running kernel's address solely for a local trace filter.
        with Path('/proc/kallsyms').open() as symbols:
            addr = next((int(parts[0], 16) for line in symbols
                         if len(parts := line.split()) >= 3 and parts[2] == 'flush_to_ldisc'), 0)
        if addr:
            for event in ('workqueue_queue_work', 'workqueue_execute_start'):
                put(f'events/workqueue/{event}/filter', f'function == {addr:#x}')
                put(f'events/workqueue/{event}/enable', 1)
        print('# ttyS3,4,7,8 IRQs', *irqs)
        counters('before')
        put('tracing_on', 1)
        print('# READY', time.monotonic_ns(), flush=True)
        time.sleep(seconds)
        put('tracing_on', 0)
        counters('after')
        for path in sorted(trace.glob('per_cpu/cpu*/stats')):
            for line in path.read_text().splitlines():
                if 'overrun' in line or 'dropped' in line:
                    print('#', path.parent.name, line)
        sys.stdout.flush()
        with (trace / 'trace').open('rb') as src:
            shutil.copyfileobj(src, sys.stdout.buffer)
    finally:
        try:
            (trace / 'tracing_on').write_text('0')
        finally:
            trace.rmdir()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, choices=range(1, 61), required=True)
    parser.add_argument('--tty-workers', action='store_true',
                        help='also trace wakeups and scheduling of unbound kernel workers')
    args = parser.parse_args()
    capture(args.seconds, args.tty_workers)
