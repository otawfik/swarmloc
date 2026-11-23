### Estimation error (500 runs per row)

| condition | filter | RMSE, all drones (m) | RMSE, drones without GPS, in outage (m) |
|---|---|---|---|
| nominal | single-drone EKF | 0.74 | - |
| nominal | naive cooperative | 5.03 | - |
| nominal | CI cooperative | 0.72 | - |
| 3 of 6 lose GPS (20-50 s) | single-drone EKF | 5.10 | 9.89 |
| 3 of 6 lose GPS (20-50 s) | naive cooperative | 31.64 | 59.40 |
| 3 of 6 lose GPS (20-50 s) | CI cooperative | 2.57 | 4.84 |
| all 6 lose GPS (20-50 s) | single-drone EKF | 7.27 | 10.07 |
| all 6 lose GPS (20-50 s) | naive cooperative | 46.06 | 61.74 |
| all 6 lose GPS (20-50 s) | CI cooperative | 7.22 | 10.01 |

### Consistency (500 runs; fraction of (epoch, drone) cells whose Monte Carlo mean lies inside the two-sided 95% chi-square bounds)

| condition | filter | NEES mean (9 dof) | NEES in | above | below | GPS NIS mean (3) | GPS NIS in | range NIS mean (1) | range NIS in |
|---|---|---|---|---|---|---|---|---|---|
| nominal | single-drone EKF | 9.07 | 94.3% | 4.4% | 1.2% | 3.00 | 94.4% | - | - |
| nominal | naive cooperative | 10031.71 | 0.2% | 99.8% | 0.0% | 17.38 | 1.8% | 90.01 | 9.6% |
| nominal | CI cooperative | 9.03 | 95.8% | 2.4% | 1.9% | 3.00 | 94.2% | - | - |
| 3 of 6 lose GPS (20-50 s) | single-drone EKF | 9.14 | 93.3% | 6.3% | 0.4% | 3.04 | 93.7% | - | - |
| 3 of 6 lose GPS (20-50 s) | naive cooperative | 18821.87 | 0.2% | 99.8% | 0.0% | 23.02 | 2.4% | 431.36 | 9.7% |
| 3 of 6 lose GPS (20-50 s) | CI cooperative | 8.39 | 69.8% | 3.5% | 26.7% | 3.02 | 93.0% | 0.06 | 0.0% |
| all 6 lose GPS (20-50 s) | single-drone EKF | 9.24 | 88.9% | 11.0% | 0.2% | 3.12 | 89.9% | - | - |
| all 6 lose GPS (20-50 s) | naive cooperative | 31119.51 | 0.2% | 99.8% | 0.0% | 37.60 | 3.7% | 511.02 | 10.0% |
| all 6 lose GPS (20-50 s) | CI cooperative | 9.18 | 92.5% | 6.5% | 1.0% | 3.12 | 90.0% | - | - |

### Detector calibration (300 runs per row, calibration seeds 100001+, disjoint from evaluation seeds)

| detector | threshold | clean runs with a false declaration | 95% CI | spoof median delay (s) | Byzantine median delay (s) |
|---|---|---|---|---|---|
| cusum_k2 | 100.0 | 168/300 | [50.3%, 61.5%] | 7.05 | 2.60 |
| cusum_k2 | 150.0 | 55/300 | [14.4%, 23.1%] | 7.77 | 2.93 |
| cusum_k2 | 200.0 | 13/300 | [2.5%, 7.3%] | 8.26 | 3.22 |
| cusum_k2 | 300.0 | 1/300 | [0.1%, 1.9%] | 9.01 | 3.63 |
| cusum_k2 | 450.0 | 0/300 | [0.0%, 1.3%] | 9.97 | 4.11 |
| cusum_k2 | 700.0 | 0/300 | [0.0%, 1.3%] | 11.03 | 4.78 |
| cusum_k4 | 40.0 | 145/300 | [42.7%, 54.0%] | 6.89 | 2.30 |
| cusum_k4 | 60.0 | 60/300 | [15.9%, 24.9%] | 7.35 | 2.55 |
| cusum_k4 | 80.0 | 21/300 | [4.6%, 10.5%] | 7.64 | 2.72 |
| cusum_k4 | 100.0 | 11/300 | [2.1%, 6.5%] | 7.93 | 2.90 |
| cusum_k4 | 150.0 | 0/300 | [0.0%, 1.3%] | 8.49 | 3.21 |
| cusum_k4 | 250.0 | 0/300 | [0.0%, 1.3%] | 9.35 | 3.64 |
| chi2_single | 6.0 | 300/300 | [98.7%, 100.0%] | 4.91 | 1.33 |
| chi2_single | 8.0 | 268/300 | [85.3%, 92.3%] | 6.25 | 1.80 |
| chi2_single | 10.0 | 98/300 | [27.6%, 38.2%] | 6.70 | 2.04 |
| chi2_single | 12.0 | 12/300 | [2.3%, 6.9%] | 7.28 | 2.34 |
| chi2_single | 16.0 | 0/300 | [0.0%, 1.3%] | 8.03 | 2.74 |
| chi2_single | 20.0 | 0/300 | [0.0%, 1.3%] | 8.93 | 3.02 |

### Compromised drone (1000 runs per row, evaluation seeds)

| attack | detector | detected [95% CI] | median delay (s) | p90 delay (s) | runs with an honest drone declared | honest RMSE after onset (m) | honest worst error, p95 of runs (m) | collisions / 1,000 runs |
|---|---|---|---|---|---|---|---|---|
| clean | off | - | - | - | - | 0.67 | 3.23 | 13.0 |
| clean | CUSUM | - | - | - | 7/1000 | 0.77 | 3.25 | 14.0 |
| clean | single-sample | - | - | - | 1/1000 | 0.72 | 3.23 | 13.0 |
| GPS spoof | off | - | - | - | - | 0.68 | 4.12 | 195.0 |
| GPS spoof | CUSUM | 100.0% [99.6%, 100.0%] | 8.42 | 10.39 | 7/1000 | 0.82 | 3.32 | 43.0 |
| GPS spoof | single-sample | 100.0% [99.6%, 100.0%] | 8.19 | 10.46 | 3/1000 | 0.74 | 3.30 | 42.0 |
| Byzantine | off | - | - | - | - | 0.69 | 5.66 | 21.0 |
| Byzantine | CUSUM | 100.0% [99.6%, 100.0%] | 3.17 | 4.17 | 4/1000 | 0.77 | 3.29 | 10.0 |
| Byzantine | single-sample | 100.0% [99.6%, 100.0%] | 2.64 | 3.76 | 1/1000 | 0.72 | 3.29 | 12.0 |

### GPS spoof walk-off rate (300 runs per row)

| rate (m/s) | detector | detected within the run | median delay (s) | p90 delay (s) | spoof offset at median delay (m) | runs with an honest drone declared |
|---|---|---|---|---|---|---|
| 0.05 | CUSUM | 91.7% | 29.00 | 36.68 | 1.45 | 7 |
| 0.05 | single-sample | 80.7% | 32.81 | 37.39 | 1.64 | 1 |
| 0.10 | CUSUM | 100.0% | 17.57 | 23.24 | 1.76 | 2 |
| 0.10 | single-sample | 100.0% | 19.32 | 25.38 | 1.93 | 1 |
| 0.20 | CUSUM | 100.0% | 10.74 | 13.74 | 2.15 | 1 |
| 0.20 | single-sample | 100.0% | 10.83 | 14.23 | 2.17 | 1 |
| 0.30 | CUSUM | 100.0% | 8.45 | 10.50 | 2.53 | 1 |
| 0.30 | single-sample | 100.0% | 8.19 | 10.59 | 2.46 | 1 |
| 0.50 | CUSUM | 100.0% | 6.30 | 7.81 | 3.15 | 1 |
| 0.50 | single-sample | 100.0% | 5.88 | 7.45 | 2.94 | 1 |
| 1.00 | CUSUM | 100.0% | 4.38 | 5.42 | 4.38 | 1 |
| 1.00 | single-sample | 100.0% | 3.88 | 5.10 | 3.88 | 1 |
| 2.00 | CUSUM | 100.0% | 3.22 | 4.12 | 6.43 | 1 |
| 2.00 | single-sample | 100.0% | 2.68 | 3.66 | 5.36 | 1 |

### Collisions (1000 runs per row; collision = centres within 0.8 m, near miss = within 2.0 m, each encounter counted once)

| condition | avoidance | positions used | collisions / 1,000 runs (± 1 SE) | near misses / 1,000 runs | runs with >= 1 collision [95% CI] | min separation, 5th pct of runs (m) |
|---|---|---|---|---|---|---|
| nominal | none | n/a | 8983.0 ± 108.5 | 23395.0 | 100.0% [99.6%, 100.0%] | 0.064 |
| nominal | simple | truth | 1637.0 ± 39.0 | 9829.0 | 80.8% [78.2%, 83.1%] | 0.135 |
| nominal | simple | estimated | 2155.0 ± 44.0 | 10551.0 | 90.1% [88.1%, 91.8%] | 0.133 |
| nominal | orca | truth | 0.0 ± 0.0 | 0.0 | 0.0% [0.0%, 0.4%] | 2.824 |
| nominal | orca | estimated | 13.0 ± 3.6 | 950.0 | 1.3% [0.8%, 2.2%] | 1.128 |
| nominal | orca + 2-sigma margin | estimated | 0.0 ± 0.0 | 3.0 | 0.0% [0.0%, 0.4%] | 2.679 |
| 3 of 6 lose GPS (20-50 s) | none | n/a | 4311.0 ± 72.4 | 13651.0 | 97.9% [96.8%, 98.6%] | 0.091 |
| 3 of 6 lose GPS (20-50 s) | simple | truth | 750.0 ± 26.5 | 5617.0 | 54.0% [50.9%, 57.1%] | 0.212 |
| 3 of 6 lose GPS (20-50 s) | simple | estimated | 1606.0 ± 37.9 | 7646.0 | 81.5% [79.0%, 83.8%] | 0.158 |
| 3 of 6 lose GPS (20-50 s) | orca | truth | 0.0 ± 0.0 | 0.0 | 0.0% [0.0%, 0.4%] | 2.827 |
| 3 of 6 lose GPS (20-50 s) | orca | estimated | 234.0 ± 15.5 | 2008.0 | 20.6% [18.2%, 23.2%] | 0.390 |
| 3 of 6 lose GPS (20-50 s) | orca + 2-sigma margin | estimated | 0.0 ± 0.0 | 4.0 | 0.0% [0.0%, 0.4%] | 2.752 |

### Size of the lie (500 runs per row, evaluation seeds; honest errors are over the honest drones from attack onset to the end of the run; worst error p95 = the largest error in a run, 95th percentile over runs)

| attack | size | detector | attacker declared [95% CI] | median delay (s) | runs with an honest drone declared | honest RMSE, liar believed (m) | honest worst error p95, liar believed (m) | honest worst error p95, with detection (m) |
|---|---|---|---|---|---|---|---|---|
| constant offset | 0.25 m | CUSUM | 0.4% [0.1%, 1.5%] | 33.06 | 3/500 | 0.668 | 3.34 | 3.37 |
| constant offset | 0.25 m | single-sample | 0.0% [0.0%, 0.8%] | - | 0/500 | 0.668 | 3.34 | 3.34 |
| constant offset | 0.5 m | CUSUM | 6.2% [4.4%, 8.7%] | 28.12 | 3/500 | 0.668 | 3.34 | 3.39 |
| constant offset | 0.5 m | single-sample | 0.6% [0.2%, 1.8%] | 31.51 | 1/500 | 0.668 | 3.34 | 3.34 |
| constant offset | 1 m | CUSUM | 70.8% [66.7%, 74.6%] | 18.85 | 3/500 | 0.668 | 3.34 | 3.39 |
| constant offset | 1 m | single-sample | 34.6% [30.6%, 38.9%] | 24.88 | 1/500 | 0.668 | 3.34 | 3.34 |
| constant offset | 2 m | CUSUM | 99.8% [98.9%, 100.0%] | 2.94 | 3/500 | 0.669 | 3.40 | 3.38 |
| constant offset | 2 m | single-sample | 100.0% [99.2%, 100.0%] | 3.81 | 0/500 | 0.669 | 3.40 | 3.35 |
| constant offset | 3 m | CUSUM | 100.0% [99.2%, 100.0%] | 0.99 | 3/500 | 0.670 | 3.41 | 3.39 |
| constant offset | 3 m | single-sample | 100.0% [99.2%, 100.0%] | 0.08 | 0/500 | 0.670 | 3.41 | 3.33 |
| constant offset | 5 m | CUSUM | 100.0% [99.2%, 100.0%] | 0.30 | 3/500 | 0.673 | 3.64 | 3.38 |
| constant offset | 5 m | single-sample | 100.0% [99.2%, 100.0%] | 0.05 | 0/500 | 0.673 | 3.64 | 3.33 |
| constant offset | 8 m | CUSUM | 100.0% [99.2%, 100.0%] | 0.12 | 3/500 | 0.681 | 4.42 | 3.36 |
| constant offset | 8 m | single-sample | 100.0% [99.2%, 100.0%] | 0.05 | 0/500 | 0.681 | 4.42 | 3.33 |
| constant offset | 12 m | CUSUM | 100.0% [99.2%, 100.0%] | 0.06 | 3/500 | 0.700 | 6.17 | 3.36 |
| constant offset | 12 m | single-sample | 100.0% [99.2%, 100.0%] | 0.05 | 0/500 | 0.700 | 6.17 | 3.33 |
| drifting lie | 0.05 m/s | CUSUM | 92.2% [89.5%, 94.2%] | 29.31 | 3/500 | 0.668 | 3.35 | 3.39 |
| drifting lie | 0.05 m/s | single-sample | 80.2% [76.5%, 83.5%] | 32.21 | 0/500 | 0.668 | 3.35 | 3.33 |
| drifting lie | 0.1 m/s | CUSUM | 100.0% [99.2%, 100.0%] | 17.49 | 3/500 | 0.669 | 3.40 | 3.36 |
| drifting lie | 0.1 m/s | single-sample | 100.0% [99.2%, 100.0%] | 19.63 | 0/500 | 0.669 | 3.40 | 3.31 |
| drifting lie | 0.2 m/s | CUSUM | 100.0% [99.2%, 100.0%] | 10.39 | 3/500 | 0.672 | 3.65 | 3.36 |
| drifting lie | 0.2 m/s | single-sample | 100.0% [99.2%, 100.0%] | 10.75 | 0/500 | 0.672 | 3.65 | 3.33 |
| drifting lie | 0.5 m/s | CUSUM | 100.0% [99.2%, 100.0%] | 5.33 | 3/500 | 0.687 | 4.87 | 3.39 |
| drifting lie | 0.5 m/s | single-sample | 100.0% [99.2%, 100.0%] | 5.12 | 0/500 | 0.687 | 4.87 | 3.33 |
| drifting lie | 1 m/s | CUSUM | 100.0% [99.2%, 100.0%] | 3.14 | 3/500 | 0.693 | 5.54 | 3.36 |
| drifting lie | 1 m/s | single-sample | 100.0% [99.2%, 100.0%] | 2.61 | 0/500 | 0.693 | 5.54 | 3.33 |
| drifting lie | 2 m/s | CUSUM | 100.0% [99.2%, 100.0%] | 1.90 | 3/500 | 0.696 | 5.59 | 3.39 |
| drifting lie | 2 m/s | single-sample | 100.0% [99.2%, 100.0%] | 1.38 | 0/500 | 0.696 | 5.59 | 3.35 |
| replay | 0.1 s | CUSUM | 2.2% [1.2%, 3.9%] | 29.26 | 3/500 | 0.668 | 3.33 | 3.35 |
| replay | 0.1 s | single-sample | 0.6% [0.2%, 1.8%] | 30.76 | 0/500 | 0.668 | 3.33 | 3.33 |
| replay | 0.2 s | CUSUM | 46.8% [42.5%, 51.2%] | 23.43 | 3/500 | 0.668 | 3.33 | 3.39 |
| replay | 0.2 s | single-sample | 28.6% [24.8%, 32.7%] | 24.24 | 0/500 | 0.668 | 3.33 | 3.33 |
| replay | 0.5 s | CUSUM | 100.0% [99.2%, 100.0%] | 7.23 | 3/500 | 0.669 | 3.31 | 3.36 |
| replay | 0.5 s | single-sample | 100.0% [99.2%, 100.0%] | 7.06 | 0/500 | 0.669 | 3.31 | 3.32 |
| replay | 1 s | CUSUM | 100.0% [99.2%, 100.0%] | 3.61 | 3/500 | 0.670 | 3.39 | 3.39 |
| replay | 1 s | single-sample | 100.0% [99.2%, 100.0%] | 2.60 | 0/500 | 0.670 | 3.39 | 3.35 |
| replay | 2 s | CUSUM | 100.0% [99.2%, 100.0%] | 1.06 | 3/500 | 0.676 | 4.15 | 3.36 |
| replay | 2 s | single-sample | 100.0% [99.2%, 100.0%] | 0.10 | 0/500 | 0.676 | 4.15 | 3.33 |
| replay | 4 s | CUSUM | 100.0% [99.2%, 100.0%] | 0.21 | 3/500 | 0.682 | 4.40 | 3.36 |
| replay | 4 s | single-sample | 100.0% [99.2%, 100.0%] | 0.07 | 0/500 | 0.682 | 4.40 | 3.33 |

### Throughput, one 60 s run on one thread (machine: Apple M3 laptop with other jobs running; compiler: Apple LLVM 16.0.0 (clang-1600.0.26.6); hardware threads: 8; reps: 5; fastest repetition)

| drones | what runs | wall time (ms) | sim steps / s | drone-steps / s | faster than real time |
|---|---|---|---|---|---|
| 3 | per-drone EKF only | 5.5 | 1,099,035 | 3,297,105 | 10,990x |
| 3 | + CI range fusion | 7.1 | 850,365 | 2,551,096 | 8,504x |
| 3 | + detector and ORCA | 7.7 | 777,076 | 2,331,229 | 7,771x |
| 6 | per-drone EKF only | 10.8 | 556,631 | 3,339,789 | 5,566x |
| 6 | + CI range fusion | 19.8 | 303,314 | 1,819,882 | 3,033x |
| 6 | + detector and ORCA | 21.9 | 274,190 | 1,645,141 | 2,742x |
| 12 | per-drone EKF only | 23.4 | 256,103 | 3,073,235 | 2,561x |
| 12 | + CI range fusion | 59.6 | 100,724 | 1,208,690 | 1,007x |
| 12 | + detector and ORCA | 86.3 | 69,562 | 834,747 | 696x |
| 24 | per-drone EKF only | 48.1 | 124,734 | 2,993,620 | 1,247x |
| 24 | + CI range fusion | 198.7 | 30,194 | 724,646 | 302x |
| 24 | + detector and ORCA | 1043.5 | 5,750 | 138,003 | 58x |
| 48 | per-drone EKF only | 109.2 | 54,965 | 2,638,301 | 550x |
| 48 | + CI range fusion | 556.8 | 10,775 | 517,198 | 108x |
| 48 | + detector and ORCA | 1238.8 | 4,843 | 232,475 | 48x |

### Monte Carlo throughput (full 6-drone stack, 60 s runs)

| threads | runs timed | runs / s |
|---|---|---|
| 1 | 96 | 42.8 |
| 2 | 96 | 72.1 |
| 4 | 96 | 112.0 |
