#!/usr/bin/env python3
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Turns the output of run_bench.py into a Markdown report.

    python3 tools/bench/report.py <results dir> > report.md

With several passes (--repeat), each figure is the median of the passes with its range
[min-max], and the comparison with ROS 2 is made pass by pass. When the ranges of a
combination and of ROS 2 overlap, the difference is within the noise of the machine.
"""

import json
import statistics
import sys
from pathlib import Path

BASELINE = 'ROS 2 -> ROS 2 (rmw_zenoh)'
SIZES = {
    'image_vga': 'image 640x480 RGB (0.9 MB)',
    'image_1080p': 'image 1920x1080 RGB (6.2 MB)',
    'cloud_lidar16': 'LIDAR cloud, 16 beams (0.5 MB)',
    'cloud_lidar64': 'LIDAR cloud, 64 beams (4.2 MB)',
    'cloud_rgbd': 'RGB-D camera cloud 640x480 (9.8 MB)',
}


def workload_title(name):
    if name in SIZES:
        return SIZES[name]
    size = int(name.split(':')[1])
    for unit, div in (('MiB', 1 << 20), ('KiB', 1 << 10)):
        if size >= div:
            return f'{size // div} {unit}'
    return f'{size} B'


def t(us):
    """A duration given in microseconds, in the unit that reads best."""
    if us >= 10000:
        return f'{us / 1000:.0f} ms'
    if us >= 1000:
        return f'{us / 1000:.1f} ms'
    return f'{us:.0f} µs'


def pct(x):
    return f'{x:.0f} %' if x >= 10 else f'{x:.1f} %'


def spread(values, show):
    """The median of the passes, and their range when there are several."""
    middle = show(statistics.median(values))
    if len(values) < 2 or min(values) == max(values):
        return middle
    return f'{middle} [{show(min(values))}–{show(max(values))}]'


def compare(mine, base):
    """How a combination compares with ROS 2, pass by pass: a ratio, or within the noise."""
    if not mine or not base:
        return '—'
    if len(mine) > 1 and max(mine) >= min(base) and min(mine) <= max(base):
        return 'within noise'
    x = statistics.median(m / b for m, b in zip(mine, base) if b > 0)
    return f'{1 / x:.1f}x faster' if x < 1 else f'{x:.1f}x slower'


def main():
    out = Path(sys.argv[1])
    records = [json.loads(line) for line in (out / 'results.jsonl').read_text().splitlines() if line.strip()]
    info = json.loads((out / 'machine.json').read_text())
    repeat = info.get('repeat', 1)

    print('## Conditions\n')
    if info['governor'] not in ('performance', 'unknown'):
        print(f"- **The CPU governor was `{info['governor']}`, not `performance`: the figures follow the "
              'frequency the processor chose, and are less repeatable.**')
    print(f"- Date: {info['date']}; {repeat} pass(es) of the plan, {info.get('elapsed_s', 0) / 60:.0f} min in all.")
    print(f"- Machine: {info['cpu']}, {info['cores']} threads; kernel {info['kernel']}"
          f"{' (PREEMPT_RT)' if info['preempt_rt'] else ' (not real time)'}; governor `{info['governor']}`.")
    print(f"- Load at the start: {info['loadavg_start'].split()[0]}; at the end: "
          f"{info.get('loadavg_end', '?').split()[0]}.")
    duration = records[0]['duration_s'] if records else 0
    print(f'- Each run: 1 s of warm-up left out and {duration:.0f} s measured.')
    print('- Latency: from the moment the publisher stamps the message to the moment the subscriber has it '
          'deserialized: serializing, carrying and deserializing.')
    if info.get('note'):
        print(f"- {info['note']}")
    if repeat > 1:
        print('- Figures: the median of the passes [and their range]; compared with ROS 2 pass by pass.')
    print()

    groups = {}
    for r in records:
        groups.setdefault((r['workload'], r['rate'], r['subs']), {}).setdefault(r['combo'], []).append(r)

    failed = [r for r in records if not r.get('summary')]
    for (workload, rate, subs), combos in groups.items():
        title = f'{workload_title(workload)} at {rate} Hz'
        if subs > 1:
            title += f', {subs} subscribers'
        print(f'### {title}\n')
        good = {c: [r['summary'] for r in runs if r.get('summary')] for c, runs in combos.items()}
        base = good.get(BASELINE, [])
        print('| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |')
        print('|---|---|---|---|---|---|---|---|---|')
        for combo, runs in combos.items():
            s = good[combo]
            if not s:
                print(f'| {combo} | failed | | | | | | | |')
                continue
            column = lambda key: [x[key] for x in s]
            versus = '—' if combo == BASELINE else compare(column('p50_us'), [b['p50_us'] for b in base])
            uses_cromd = runs[0]['middleware'] == 'zenoh' and 'CROM' in combo
            cromd = spread(column('cromd_cpu_pct'), pct) if uses_cromd else '—'
            print(f"| {combo} | {spread(column('p50_us'), t)} | {spread(column('p99_us'), t)} | "
                  f"{spread(column('max_us'), t)} | {100 * min(column('delivered')):.1f} % | {versus} | "
                  f"{spread(column('pub_cpu_pct'), pct)} | {spread(column('sub_cpu_pct'), pct)} | {cromd} |")
        print()

    if failed:
        print('## Failed runs\n')
        for r in failed:
            print(f"- pass {r.get('rep', 0) + 1}: {r['combo']}, {r['workload']} at {r['rate']} Hz x{r['subs']}: "
                  f"{r['errors']}")
        print()


if __name__ == '__main__':
    main()
