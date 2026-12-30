# Benchmark data

What CROM was measured to do, kept with the conditions it was measured in, so that
every figure can be checked and measured again. No machine names: only the processor,
the kernel and the governor.

## `latency/`: a topic end to end

One directory per measurement: `machine.json` (conditions), `results.jsonl` (one line per
run, with every subscriber's report) and `report.md` (the tables). Each run publishes one
load at one rate for some seconds and measures, in the subscriber, from the stamp the
publisher put to the message deserialized. Combinations: CROM to CROM, CROM to ROS 2,
ROS 2 to CROM and ROS 2 to ROS 2 (rmw_zenoh and Fast DDS), all on one machine, isolated
from any other ROS system on it.

To measure again (in the `bench` Pixi environment of the workspace):

```bash
tools/cargo.sh build --release -p cromd --bins && CROM_PKG=crom_bench tools/cargo.sh build --release
sudo cpupower frequency-set -g performance
pixi run -e bench python3 tools/bench/run_bench.py --plan full --out crom_bench/data/latency/<date>-full
python3 tools/bench/report.py crom_bench/data/latency/<date>-full > crom_bench/data/latency/<date>-full/report.md
```

The plan runs three times (`--repeat`, one pass after another): each figure of the report
is the median of the passes, with their range, and CROM is compared with ROS 2 pass by
pass. Where the ranges overlap the report says "within noise" instead of a ratio. The
governor must be `performance`; `--any-governor` runs anyway and the report says so first.

## `wcet/`: the primitives of a cycle

`crom_bench_wcet [rt] [seconds] --save crom_bench/data/wcet` measures each primitive of
the path of a cycle (set, get, checked or not, small and large) and the late start of the
cycles. Files that end in `-transcribed` hold figures published before they were kept here.

## The gates of the CI

`limits/latency_ci.csv` (a topic, CROM to CROM) is checked on every change, in a debug build
on a shared machine: generous limits that catch a call that blocks or a copy too many, not
microseconds. `limits/shared.csv` (the primitives) is checked by hand
(`crom_bench_wcet 1 --limits crom_bench/limits/shared.csv`): in the CI the load of the
runner decided it. Comparisons with ROS 2 stay out of
the CI: a shared machine is too noisy for them.
