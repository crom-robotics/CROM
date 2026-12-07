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
"""

import json
import sys
from pathlib import Path

BASELINE = 'ROS 2 -> ROS 2 (rmw_zenoh)'
SIZES = {
    'image_vga': 'imagen 640x480 RGB (0,9 MB)',
    'image_1080p': 'imagen 1920x1080 RGB (6,2 MB)',
    'cloud_lidar16': 'nube LIDAR 16 haces (0,5 MB)',
    'cloud_lidar64': 'nube LIDAR 64 haces (4,2 MB)',
    'cloud_rgbd': 'nube cámara RGB-D 640x480 (9,8 MB)',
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


def main():
    out = Path(sys.argv[1])
    records = [json.loads(line) for line in (out / 'results.jsonl').read_text().splitlines() if line.strip()]
    info = json.loads((out / 'machine.json').read_text())

    print('## Condiciones\n')
    print(f"- Fecha: {info['date']}; duración total {info.get('elapsed_s', 0) / 60:.0f} min.")
    print(f"- Máquina: {info['cpu']}, {info['cores']} hilos; kernel {info['kernel']}"
          f"{' (PREEMPT_RT)' if info['preempt_rt'] else ' (sin tiempo real)'}; gobernador `{info['governor']}`.")
    print(f"- Carga al empezar: {info['loadavg_start'].split()[0]}; al terminar: "
          f"{info.get('loadavg_end', '?').split()[0]}.")
    duration = records[0]['duration_s'] if records else 0
    print(f'- Cada ejecución: 1 s de calentamiento descartado y {duration:.0f} s medidos.')
    print('- Latencia: desde que el publicador sella el mensaje hasta que el suscriptor lo tiene '
          'deserializado. Incluye serializar, transportar y deserializar.\n')

    groups = {}
    for r in records:
        groups.setdefault((r['workload'], r['rate'], r['subs']), []).append(r)

    failed = [r for r in records if not r.get('summary')]
    for (workload, rate, subs), runs in groups.items():
        title = f'{workload_title(workload)} a {rate} Hz'
        if subs > 1:
            title += f', {subs} suscriptores'
        print(f'### {title}\n')
        base = next((r['summary'] for r in runs if r['combo'] == BASELINE and r.get('summary')), None)
        print('| Combinación | p50 | p99 | p99,9 | máx | entregado | frente a ROS 2 | CPU pub | CPU sub | CPU cromd |')
        print('|---|---|---|---|---|---|---|---|---|---|')
        for r in runs:
            s = r.get('summary')
            if not s:
                print(f"| {r['combo']} | fallo | | | | | | | | |")
                continue
            ratio = '—'
            if base and base['p50_us'] > 0 and r['combo'] != BASELINE:
                x = s['p50_us'] / base['p50_us']
                ratio = f'{1 / x:.1f}x más rápido' if x < 1 else f'{x:.1f}x más lento'
            cromd = pct(s['cromd_cpu_pct']) if r['middleware'] == 'zenoh' and 'CROM' in r['combo'] else '—'
            print(f"| {r['combo']} | {t(s['p50_us'])} | {t(s['p99_us'])} | {t(s['p999_us'])} | {t(s['max_us'])} | "
                  f"{100 * s['delivered']:.1f} % | {ratio} | {pct(s['pub_cpu_pct'])} | {pct(s['sub_cpu_pct'])} | {cromd} |")
        print()

    if failed:
        print('## Ejecuciones fallidas\n')
        for r in failed:
            print(f"- {r['combo']}, {r['workload']} a {r['rate']} Hz x{r['subs']}: {r['errors']}")
        print()


if __name__ == '__main__':
    main()
