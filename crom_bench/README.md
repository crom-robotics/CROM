# crom_bench

The same publisher and subscriber as CROM components (`crom_bench_pub`, `crom_bench_sub`, and
their C++ and Python versions) and as ROS 2 nodes, to measure latency and throughput between
any pair of them; and `crom_bench_wcet`, the worst case of each primitive of the data path.
The measures and the limits CI checks are in `data/` and `limits/`; `tools/bench` in the
repository runs a whole comparison and writes its report.
