### Estimation error (500 runs per row)

| condition | filter | RMSE, all drones (m) | RMSE, drones without GPS, in outage (m) |
|---|---|---|---|
| nominal | single-drone EKF | 0.74 | - |
| nominal | naive cooperative | 87.90 | - |
| nominal | CI cooperative | 0.72 | - |
| 3 of 6 lose GPS (20-50 s) | single-drone EKF | 5.23 | 9.89 |
| 3 of 6 lose GPS (20-50 s) | naive cooperative | 88.13 | 75.45 |
| 3 of 6 lose GPS (20-50 s) | CI cooperative | 2.85 | 4.84 |
| all 6 lose GPS (20-50 s) | single-drone EKF | 7.44 | 10.07 |
| all 6 lose GPS (20-50 s) | naive cooperative | 88.47 | 75.34 |
| all 6 lose GPS (20-50 s) | CI cooperative | 7.39 | 10.01 |

### Consistency (500 runs; fraction of (epoch, drone) cells whose Monte Carlo mean lies inside the two-sided 95% chi-square bounds)

| condition | filter | NEES mean (9 dof) | NEES in | above | below | GPS NIS mean (3) | GPS NIS in | range NIS mean (1) | range NIS in |
|---|---|---|---|---|---|---|---|---|---|
| nominal | single-drone EKF | 9.07 | 94.3% | 4.4% | 1.2% | 3.00 | 94.4% | - | - |
| nominal | naive cooperative | 60863.87 | 0.2% | 99.8% | 0.0% | 404.21 | 1.8% | 592.41 | 12.4% |
| nominal | CI cooperative | 9.03 | 95.8% | 2.4% | 1.9% | 3.00 | 94.2% | - | - |
| 3 of 6 lose GPS (20-50 s) | single-drone EKF | 9.55 | 87.5% | 12.1% | 0.4% | 3.27 | 84.7% | - | - |
| 3 of 6 lose GPS (20-50 s) | naive cooperative | 60922.94 | 0.2% | 99.8% | 0.0% | 321.51 | 2.4% | 589.29 | 12.6% |
| 3 of 6 lose GPS (20-50 s) | CI cooperative | 8.92 | 68.7% | 7.6% | 23.8% | 3.25 | 86.9% | 0.46 | 0.0% |
| all 6 lose GPS (20-50 s) | single-drone EKF | 10.10 | 77.6% | 22.2% | 0.2% | 3.86 | 64.1% | - | - |
| all 6 lose GPS (20-50 s) | naive cooperative | 59698.81 | 0.2% | 99.8% | 0.0% | 177.16 | 3.7% | 579.98 | 12.8% |
| all 6 lose GPS (20-50 s) | CI cooperative | 10.83 | 80.5% | 19.1% | 0.4% | 4.22 | 64.1% | - | - |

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
| GPS spoof | off | - | - | - | - | 0.69 | 4.12 | 194.0 |
| GPS spoof | CUSUM | 100.0% [99.6%, 100.0%] | 8.42 | 10.39 | 7/1000 | 0.82 | 3.32 | 43.0 |
| GPS spoof | single-sample | 100.0% [99.6%, 100.0%] | 8.19 | 10.46 | 3/1000 | 0.74 | 3.30 | 42.0 |
| Byzantine | off | - | - | - | - | 1.12 | 5.66 | 21.0 |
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
| 1.00 | CUSUM | 99.0% | 4.37 | 5.37 | 4.37 | 1 |
| 1.00 | single-sample | 99.0% | 3.88 | 5.02 | 3.88 | 1 |
| 2.00 | CUSUM | 93.7% | 3.18 | 4.00 | 6.35 | 1 |
| 2.00 | single-sample | 93.0% | 2.63 | 3.45 | 5.27 | 1 |

### Collisions (1000 runs per row; collision = centres within 0.8 m, near miss = within 2.0 m, each encounter counted once)

| condition | avoidance | positions used | collisions / 1,000 runs | near misses / 1,000 runs | runs with >= 1 collision [95% CI] | min separation, 5th pct of runs (m) |
|---|---|---|---|---|---|---|
| nominal | none | n/a | 8983.0 | 23395.0 | 100.0% [99.6%, 100.0%] | 0.064 |
| nominal | simple | truth | 1637.0 | 9829.0 | 80.8% [78.2%, 83.1%] | 0.135 |
| nominal | simple | estimated | 2155.0 | 10551.0 | 90.1% [88.1%, 91.8%] | 0.133 |
| nominal | orca | truth | 0.0 | 0.0 | 0.0% [0.0%, 0.4%] | 2.824 |
| nominal | orca | estimated | 13.0 | 950.0 | 1.3% [0.8%, 2.2%] | 1.128 |
| nominal | orca + 2-sigma margin | estimated | 0.0 | 3.0 | 0.0% [0.0%, 0.4%] | 2.679 |
| 3 of 6 lose GPS (20-50 s) | none | n/a | 4311.0 | 13651.0 | 97.9% [96.8%, 98.6%] | 0.091 |
| 3 of 6 lose GPS (20-50 s) | simple | truth | 750.0 | 5617.0 | 54.0% [50.9%, 57.1%] | 0.212 |
| 3 of 6 lose GPS (20-50 s) | simple | estimated | 1606.0 | 7646.0 | 81.5% [79.0%, 83.8%] | 0.158 |
| 3 of 6 lose GPS (20-50 s) | orca | truth | 0.0 | 0.0 | 0.0% [0.0%, 0.4%] | 2.827 |
| 3 of 6 lose GPS (20-50 s) | orca | estimated | 234.0 | 2008.0 | 20.6% [18.2%, 23.2%] | 0.390 |
| 3 of 6 lose GPS (20-50 s) | orca + 2-sigma margin | estimated | 0.0 | 4.0 | 0.0% [0.0%, 0.4%] | 2.752 |
