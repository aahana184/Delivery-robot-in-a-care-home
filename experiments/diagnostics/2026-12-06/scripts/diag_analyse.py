#!/usr/bin/env python3
"""Summarise diag_probe.py output for one or more diagnostic runs.

Usage: diag_analyse.py RUN_DIR [RUN_DIR ...]
Lag = (latest /clock seen by the probe when a mission event arrives) - (event stamp + clock origin).
The origin comes from mission/state (or the final state in watch.log); otherwise it is estimated
as the smallest (receipt - stamp) of the run, which assumes the node was up to date at least once.
"""
import json
import statistics
import sys
from pathlib import Path


def pct(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * (len(values) - 1) + 0.5))] if values else None


for run in sys.argv[1:]:
    rows, phases, origin = [], [], None
    for line in Path(run, 'probe.jsonl').read_text().splitlines():
        d = json.loads(line)
        if 'clock_origin' in d:
            origin = d['clock_origin']
        elif 'w' in d:
            rows.append(d)
        elif 'phase' in d:
            phases.append(d)
    if origin is None:  # older probe: take the node's own clock_origin from the watcher's final state
        try:
            final = json.loads(Path(run, 'watch.log').read_text().strip().splitlines()[-1])
            origin = final.get('final', {}).get('clock_origin')
        except (OSError, ValueError, IndexError):
            origin = None
    with_events = [r for r in rows if r['dmin'] is not None]
    estimate = min(r['dmin'] for r in with_events) if with_events else None
    base = origin if origin is not None else estimate
    lags = [r['dmax'] - base for r in with_events]
    active = [r for r in rows if r['phase'] not in (None, 'STOPPED') and r['rtf'] is not None]
    rtfs = [r['rtf'] for r in active]
    gaps = [r['state_gap'] for r in active if r['state_gap']]
    worst = sorted(with_events, key=lambda r: r['dmax'] - base, reverse=True)[:5]
    print(f'=== {run}')
    print(f'origin: {"recorded %.3f" % origin if origin is not None else "estimated"}'
          + (f' (estimate {estimate:.3f}, difference {estimate - origin:+.3f} s)' if origin is not None else f' {estimate:.3f}'))
    print('phases: ' + ' -> '.join(f"{p['phase']}@{p['sim']:.0f}s" if p['sim'] else str(p['phase']) for p in phases))
    if lags:
        print(f'node clock lag per second (max within each second): median {statistics.median(lags):.3f} s, '
              f'p95 {pct(lags, .95):.3f} s, max {max(lags):.3f} s; seconds with lag > 0.5 s: {sum(l > 0.5 for l in lags)}')
    if rtfs:
        print(f'real-time factor: median {statistics.median(rtfs):.2f}, p5 {pct(rtfs, .05):.2f}, min {min(rtfs):.2f}')
    if gaps:
        print(f'longest wall gap between mission ticks: {max(gaps):.2f} s; ticks > 1.0 s: {sum(g > 1.0 for g in gaps)}; '
              f'> 3.0 s: {sum(g > 3.0 for g in gaps)}')
    print('max wall gap between /clock messages: %.2f s' % max((r['clock_gap'] for r in active), default=0))
    for r in worst:
        print(f"  worst lag {r['dmax'] - base:.3f} s at wall {r['w']} s, sim {r['sim']}, phase {r['phase']}, "
              f"rtf {r['rtf']}, tick gap {r['state_gap']}")
