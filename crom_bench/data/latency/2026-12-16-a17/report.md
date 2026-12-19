## Conditions

- **The CPU governor was `powersave`, not `performance`: the figures follow the frequency the processor chose, and are less repeatable.**
- Date: 2026-12-16 22:22:35; 3 pass(es) of the plan, 12 min in all.
- Machine: Intel(R) Core(TM) Ultra 9 285H, 16 threads; kernel 7.1.1-070101-generic (not real time); governor `powersave`.
- Load at the start: 3.85; at the end: 1.70.
- Each run: 1 s of warm-up left out and 10 s measured.
- Latency: from the moment the publisher stamps the message to the moment the subscriber has it deserialized: serializing, carrying and deserializing.
- Three rounds of the A/B of D-115 (with lending), alternated with three rounds without it; passes merged afterwards.
- Figures: the median of the passes [and their range]; compared with ROS 2 pass by pass.

### 64 KiB at 10 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 670 µs [651 µs–706 µs] | 821 µs [781 µs–869 µs] | 821 µs [781 µs–869 µs] | 100.0 % | 1.1x slower | 0.0 % | 0.4 % [0.4 %–0.5 %] | 0.4 % [0.3 %–0.4 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 625 µs [614 µs–627 µs] | 808 µs [748 µs–825 µs] | 818 µs [813 µs–844 µs] | 100.0 % | — | 0.4 % [0.3 %–0.4 %] | 0.5 % | — |

### 64 KiB at 100 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 616 µs [574 µs–665 µs] | 866 µs [863 µs–870 µs] | 1.7 ms [982 µs–3.2 ms] | 100.0 % | 1.2x slower | 0.3 % [0.3 %–0.4 %] | 2.3 % [2.0 %–2.3 %] | 1.9 % [1.8 %–2.4 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 535 µs [464 µs–567 µs] | 760 µs [659 µs–808 µs] | 1.0 ms [808 µs–1.1 ms] | 100.0 % | — | 1.9 % [1.5 %–1.9 %] | 2.1 % [1.9 %–2.2 %] | — |

### 64 KiB at 1000 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 331 µs [279 µs–342 µs] | 684 µs [630 µs–708 µs] | 1.3 ms [926 µs–1.3 ms] | 100.0 % | within noise | 1.6 % [1.5 %–1.7 %] | 11 % [11 %–12 %] | 11 % [11 %–12 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 261 µs [210 µs–291 µs] | 525 µs [479 µs–555 µs] | 1.0 ms [689 µs–2.7 ms] | 100.0 % | — | 8.6 % [7.3 %–9.0 %] | 12 % [10 %–12 %] | — |

### 1 MiB at 10 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 1.9 ms [1.6 ms–2.1 ms] | 3.4 ms [2.9 ms–3.5 ms] | 3.4 ms [2.9 ms–3.5 ms] | 100.0 % | within noise | 0.1 % [0.1 %–0.1 %] | 1.2 % [1.1 %–1.3 %] | 0.9 % [0.7 %–1.2 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 1.9 ms [1.9 ms–1.9 ms] | 3.3 ms [3.1 ms–3.5 ms] | 3.4 ms [3.4 ms–3.6 ms] | 100.0 % | — | 1.0 % [1.0 %–1.2 %] | 1.3 % | — |

### 1 MiB at 100 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 1.3 ms [1.2 ms–1.4 ms] | 2.8 ms [2.3 ms–2.8 ms] | 3.2 ms [2.9 ms–3.2 ms] | 100.0 % | within noise | 1.3 % [1.2 %–1.8 %] | 8.5 % [7.5 %–8.8 %] | 6.4 % [5.0 %–7.4 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 1.2 ms [1.2 ms–1.4 ms] | 2.3 ms [2.3 ms–2.6 ms] | 3.4 ms [2.7 ms–4.6 ms] | 100.0 % | — | 7.1 % [6.6 %–8.3 %] | 8.5 % [7.5 %–8.7 %] | — |

### image 1920x1080 RGB (6.2 MB) at 30 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 5.9 ms [5.4 ms–7.3 ms] | 8.4 ms [8.2 ms–8.9 ms] | 8.7 ms [8.6 ms–9.5 ms] | 100.0 % | within noise | 1.9 % [1.9 %–2.0 %] | 14 % [14 %–18 %] | 9.7 % [7.5 %–10 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 5.3 ms [5.0 ms–7.1 ms] | 7.6 ms [7.5 ms–9.9 ms] | 8.8 ms [8.3 ms–11 ms] | 100.0 % | — | 8.5 % [8.4 %–11 %] | 13 % [13 %–18 %] | — |

### LIDAR cloud, 64 beams (4.2 MB) at 10 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 4.9 ms [4.4 ms–5.1 ms] | 7.1 ms [7.0 ms–7.5 ms] | 7.1 ms [7.0 ms–7.5 ms] | 100.0 % | within noise | 0.4 % | 4.0 % [3.8 %–4.1 %] | 2.4 % [2.2 %–2.4 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 4.6 ms [4.6 ms–5.2 ms] | 6.7 ms [6.2 ms–7.1 ms] | 6.9 ms [6.4 ms–7.4 ms] | 100.0 % | — | 3.1 % [2.8 %–3.6 %] | 3.8 % [3.5 %–3.8 %] | — |

### RGB-D camera cloud 640x480 (9.8 MB) at 30 Hz

| Combination | p50 | p99 | max | delivered | vs ROS 2 (p50) | CPU pub | CPU sub | CPU cromd |
|---|---|---|---|---|---|---|---|---|
| CROM -> ROS 2 | 13 ms [13 ms–15 ms] | 20 ms [16 ms–20 ms] | 20 ms [18 ms–25 ms] | 100.0 % | 1.1x slower | 3.0 % [3.0 %–3.1 %] | 35 % [35 %–41 %] | 13 % [11 %–14 %] |
| ROS 2 -> ROS 2 (rmw_zenoh) | 12 ms [12 ms–12 ms] | 16 ms [16 ms–17 ms] | 19 ms [17 ms–19 ms] | 100.0 % | — | 15 % [15 %–17 %] | 34 % [33 %–34 %] | — |

