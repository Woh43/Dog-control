#!/usr/bin/env python3
"""Join zero-output probe CSV with capture_uart_events.py using CLOCK_MONOTONIC."""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
import gzip
import json
from pathlib import Path
import re

from analyze_cycle_trace import crc16

PORTS = (3, 4, 7, 8)
LEGS = ('FR', 'FL', 'RR', 'RL')


def summary(values):
    v = sorted(values)
    if not v:
        return {'n': 0}
    return dict(n=len(v), p50=v[len(v)//2], p99=v[(99*len(v)-1)//100], maximum=v[-1])


def parse_trace(path):
    irq_map, active, pending, wake, counters = {}, {}, {}, {}, {}
    irq, latency, dispatch, work = (defaultdict(list) for _ in range(4))
    errors = []
    running = {}
    tty_dispatch = defaultdict(list)
    event = re.compile(r'\[(\d+)\]\s+\S+\s+(\d+)\.(\d+): (\w+): (.*)')
    with (gzip.open(path, 'rt') if path.suffix == '.gz' else path.open()) as stream:
        for line in stream:
            if line.startswith('#'):
                if line.startswith('# ttyS'):
                    irq_map = dict(zip(map(int, line.split()[-4:]), PORTS))
                if line.startswith(('# before', '# after')):
                    label, _, port = line.split()[1:4]
                    counters[label, int(port[:-1])] = [int(v) for v in re.findall(r'(?:tx|rx):(\d+)', line)]
                if re.search(r'(?:overrun|dropped events):\s+[1-9]', line):
                    errors.append(line.strip())
                continue
            m = event.search(line)
            if not m:
                continue
            cpu, sec, frac, kind, data = m.groups()
            us = int(sec)*1_000_000 + int(frac[:6].ljust(6, '0'))
            if kind.startswith('irq_handler_'):
                num = int(data.split()[0][4:])
                if num not in irq_map:
                    continue
                port = irq_map[num]
                if kind == 'irq_handler_entry':
                    active[cpu] = (port, us)
                    irq[port].append(us)
                elif cpu in active:
                    start_port, start = active.pop(cpu)
                    if start_port == port:
                        latency[port].append(us-start)
            elif kind == 'workqueue_queue_work' and cpu in active:
                # Attribute a tty work item only when queued inside this UART IRQ.
                pending[data.split()[1].split('=')[1]] = (active[cpu][0], us)
            elif kind == 'workqueue_execute_start':
                item = pending.pop(data.split()[2].rstrip(':'), None)
                if item:
                    port, queued = item
                    work[port].append((queued, us-queued))
                    # Attribute only the intersection with this work item's
                    # queue time. A pool thread may already have been running.
                    pid = line.split('[', 1)[0].rsplit('-', 1)[-1].strip()
                    if pid in running:
                        woke, ran = running[pid]
                        overlap = ran - max(woke, queued)
                        if overlap > 0 and ran <= us:
                            tty_dispatch[port].append((queued, overlap))
            elif kind == 'sched_wakeup':
                name, pid = data.split()[:2]
                wake[pid[4:]] = (name[5:], us)
            elif kind == 'sched_switch':
                running.pop(data.split('prev_pid=')[-1].split()[0], None)
                pid = data.split('next_pid=')[-1].split()[0]
                item = wake.pop(pid, None)
                if item:
                    name, at = item
                    dispatch[name].append((at, us-at))
                    if name.startswith('kworker/u'):
                        running[pid] = (at, us)
    return irq, latency, work, dispatch, counters, errors, tty_dispatch


def analyze(folder, trace):
    irq, latency, work, dispatch, counters, errors, tty_dispatch = parse_trace(trace)
    meta = json.loads((folder/'metadata.json').read_text())
    with (folder/'cycles.csv').open() as stream:
        cycles = list(csv.DictReader(stream))
    if not cycles or not meta['all_hardware_commands_mode0_zero']:
        raise ValueError('Expected a mode 0 timing probe with recorded cycles')
    start, end = int(cycles[0]['io_start_ns'])//1000, int(cycles[-1]['io_end_ns'])//1000
    io_us = [(int(row['io_end_ns'])-int(row['io_start_ns']))/1000 for row in cycles]
    if not all(bisect_right(irq[p], end) > bisect_left(irq[p], start) for p in PORTS):
        raise ValueError('No overlapping IRQ capture for all four ports')
    # A few overlapping IRQs are insufficient evidence for a full trial.
    for p in PORTS:
        if irq[p][0] > start + 4000 or irq[p][-1] < end - 4000:
            errors.append(f'ttyS{p}: incomplete IRQ coverage at probe boundaries')
    result = dict(phase=meta['phase'], trace_loss=errors, rounds=len(cycles),
                  failed_rounds=sum(int(r['failures']) != 0 for r in cycles),
                  skipped_slots=sum(int(r['skipped_slots']) for r in cycles),
                  io_us=summary(io_us), io_over_4ms=sum(t > 4000 for t in io_us),
                  wake_to_run_us={k: summary(d for t, d in v if start <= t <= end)
                                  for k, v in dispatch.items()}, ports={})
    for leg, p in zip(LEGS, PORTS):
        tx, rx = [b-a for a, b in zip(counters['before', p], counters['after', p])]
        work[p].sort()
        result['ports'][leg] = dict(tty=f'ttyS{p}', tx_bytes=tx, rx_bytes=rx,
                                    rx_minus_expected_bytes=rx-(tx//17)*16,
                                    irq_duration_us=summary(latency[p]),
                                    tty_worker_dispatch_overlap_us=summary(
                                        d for t, d in tty_dispatch[p] if start <= t <= end),
                                    tty_work_wait_us=summary(d for t,d in work[p] if start <= t <= end))
    counts, events, slow_rounds = Counter(), [], set()
    for filename in ('motors.csv', 'shutdown.csv'):
        with (folder/filename).open() as stream:
            for row in csv.DictReader(stream):
                j = int(row['motor_index'])
                tx = bytes.fromhex(row['tx_hex'])
                if (tx[:15] != b'\xfe\xee'+bytes([j%3])+bytes(12)
                        or len(tx) != 17 or int.from_bytes(tx[15:], 'little') != crc16(tx[:15])):
                    raise ValueError(f'unexpected packet in {filename} for joint {j}')
                counts[filename+'_verified_zero'] += 1
                if filename == 'shutdown.csv':
                    counts['shutdown_success'] += int(row['success'])
                    continue
                counts['retried'] += int(row['retried'])
                counts['drained'] += int(row['drained'])
                counts['valid'] += int(row['success'])
                if row['first_result'] == '1' and row['success'] == '1':
                    continue
                leg, p = LEGS[j//3], PORTS[j//3]
                a, b = int(row['first_start_ns'])//1000, int(row['first_wake_ns'])//1000
                slow_rounds.add(row['cycle'])
                irqs = irq[p][bisect_left(irq[p], a):bisect_right(irq[p], b)]
                tasks = work[p][bisect_left(work[p], (a,)):bisect_left(work[p], (b+1,))]
                d = dispatch['qr-io-'+leg]
                wakes = d[bisect_left(d, (a,)):bisect_left(d, (b+1,))]
                events.append(dict(cycle=int(row['cycle']), joint=j, leg=leg, elapsed_us=b-a,
                                   irq_offsets_us=[t-a for t in irqs],
                                   tty_worker_dispatch_overlap_us=[
                                       v for t, v in tty_dispatch[p] if a <= t <= b],
                                   tty_queue_offsets_and_wait_us=[[t-a,v] for t,v in tasks],
                                   wake_offsets_and_wait_us=[[t-a,v] for t,v in wakes],
                                   **{k:int(row[k]) for k in ('first_result','first_poll','first_queued',
                                       'first_bytes','first_errno','retried','drained','last_result',
                                       'last_queued','last_bytes','success','motor_error')}))
    # Count observations, not inferred causes. A queued reply is not CRC proof.
    result.update(packets=dict(counts), abnormal_rounds=len(slow_rounds),
                  late_full_queue=sum(e['first_result'] == 4 and e['first_queued'] == 16
                                      and e['first_bytes'] == 0 for e in events),
                  tty_wait_over_2ms=sum(any(wait > 2000 for _, wait in e['tty_queue_offsets_and_wait_us'])
                                        for e in events),
                  events=events)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('trace', type=Path)
    args = parser.parse_args()
    print(json.dumps(analyze(args.folder, args.trace), indent=2))
