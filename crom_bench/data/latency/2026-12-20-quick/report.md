## Conditions

- **The CPU governor was `powersave`, not `performance`: the figures follow the frequency the processor chose, and are less repeatable.**
- Date: 2026-12-20 00:33:56; 3 pass(es) of the plan, 6 min in all.
- Machine: Intel(R) Core(TM) Ultra 9 285H, 16 threads; kernel 7.1.1-070101-generic (not real time); governor `powersave`.
- Load at the start: 7.90; at the end: 2.09.
- Each run: 1 s of warm-up left out and 3 s measured.
- Latency: from the moment the publisher stamps the message to the moment the subscriber has it deserialized: serializing, carrying and deserializing.
- Figures: the median of the passes [and their range]; compared with ROS 2 pass by pass.

### 1 KiB at 1000 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> CROM | 10 µs [5 µs–95 µs] | 80 µs [15 µs–153 µs] | 158 µs [75 µs–177 µs] | 100.0 % | within noise | 1.0 % [0.5 %–1.0 %] | 2.0 % [1.0 %–4.0 %] | — |
| CROM -> ROS 2 | 217 µs [85 µs–277 µs] | 388 µs [263 µs–636 µs] | 499 µs [311 µs–750 µs] | 100.0 % | within noise | 1.0 % | 7.8 % [7.2 %–8.0 %] | 5.8 % [5.0 %–7.2 %] |
| ROS 2 -> CROM | 194 µs [67 µs–197 µs] | 389 µs [361 µs–405 µs] | 509 µs [469 µs–514 µs] | 100.0 % | within noise | 4.0 % [3.7 %–4.0 %] | 2.5 % [2.2 %–2.7 %] | 7.2 % [5.2 %–7.5 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 70 µs [67 µs–213 µs] | 328 µs [184 µs–382 µs] | 385 µs [327 µs–453 µs] | 100.0 % | — | 4.5 % [4.0 %–4.5 %] | 6.0 % [6.0 %–9.0 %] | — |
| ROS 2 -> ROS 2 (Fast DDS) | 40 µs [36 µs–65 µs] | 138 µs [122 µs–192 µs] | 252 µs [216 µs–643 µs] | 100.0 % | 1.9x faster | 4.7 % [4.5 %–6.5 %] | 4.5 % [4.5 %–4.7 %] | — |

### RGB-D camera cloud 640x480 (9.8 MB) at 30 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> CROM | 1.0 ms [987 µs–1.0 ms] | 1.2 ms [1.1 ms–1.4 ms] | 1.2 ms [1.1 ms–1.4 ms] | 100.0 % | 14.6x faster | 3.2 % | 0.2 % [0.0 %–0.2 %] | — |
| CROM -> ROS 2 | 12 ms [11 ms–13 ms] | 13 ms [13 ms–16 ms] | 13 ms [13 ms–16 ms] | 100.0 % | within noise | 3.2 % | 33 % [31 %–33 %] | 11 % [9.5 %–14 %] |
| ROS 2 -> CROM | 8.0 ms [7.8 ms–8.3 ms] | 9.5 ms [9.3 ms–10 ms] | 9.5 ms [9.3 ms–10 ms] | 100.0 % | 1.8x faster | 18 % [15 %–22 %] | 0.2 % [0.0 %–0.2 %] | 22 % [19 %–23 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 14 ms [12 ms–15 ms] | 17 ms [16 ms–21 ms] | 17 ms [16 ms–21 ms] | 100.0 % | — | 17 % [15 %–21 %] | 41 % [33 %–41 %] | — |
| ROS 2 -> ROS 2 (Fast DDS) | 34 ms [33 ms–35 ms] | 131 ms [69 ms–306 ms] | 131 ms [69 ms–306 ms] | 95.3 % | 2.3x slower | 11 % [10 %–11 %] | 11 % [11 %–12 %] | — |

### 1 KiB at 100 Hz, 4 subscribers

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> CROM | 128 µs [104 µs–132 µs] | 180 µs [152 µs–193 µs] | 230 µs [166 µs–297 µs] | 100.0 % | 4.0x faster | 0.2 % | 0.6 % [0.2 %–0.8 %] | — |
| CROM -> ROS 2 | 602 µs [540 µs–624 µs] | 869 µs [823 µs–872 µs] | 925 µs [896 µs–960 µs] | 100.0 % | within noise | 0.2 % [0.0 %–0.2 %] | 1.9 % [1.8 %–1.9 %] | 1.8 % [1.5 %–1.8 %] |
| ROS 2 -> CROM | 582 µs [492 µs–610 µs] | 686 µs [587 µs–740 µs] | 756 µs [606 µs–821 µs] | 100.0 % | within noise | 2.0 % [1.2 %–2.2 %] | 0.4 % [0.4 %–0.6 %] | 1.7 % [1.5 %–1.7 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 517 µs [515 µs–560 µs] | 699 µs [650 µs–788 µs] | 748 µs [722 µs–1.1 ms] | 100.0 % | — | 1.7 % [1.5 %–1.7 %] | 1.8 % [1.7 %–2.1 %] | — |
| ROS 2 -> ROS 2 (Fast DDS) | 321 µs [261 µs–360 µs] | 425 µs [400 µs–448 µs] | 481 µs [414 µs–481 µs] | 100.0 % | 1.6x faster | 1.5 % [1.2 %–1.7 %] | 2.1 % [2.0 %–2.3 %] | — |

