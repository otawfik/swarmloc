# swarmloc

A C++20 simulator for cooperative localisation in a small drone swarm where one
drone may be lying.

Six drones fly crossing paths through a 60 m circle. Each one runs its own
extended Kalman filter on a noisy, biased IMU and an unreliable GPS. The drones
range to each other (UWB-style) and broadcast their position estimates, and each
drone uses those ranges and broadcasts to correct its own estimate. Midway
through some runs one drone is compromised: either its GPS is spoofed and pulls
it slowly off course, or it broadcasts false positions on purpose. The rest of
the swarm has to work out which drone is wrong using only range-vs-claimed-position
residuals, stop believing it, track it by range alone, and keep avoiding it.
All avoidance runs on estimated positions, not ground truth.

Every number below is written by `sweep` into `results/` and rendered into
these tables by `analysis/tables.py` and placed here by `analysis/readme.py`.
No table entry is typed in by hand.

![replay](docs/replay.gif)

*One seed, top view. Black dots are true positions, green rings are each
drone's own estimate, the orange cross is the position the compromised drone
broadcasts, the blue square is the swarm's range-only track of it after it is
declared.*

## What it found

The short version; the tables and figures are under [Results](#results).

- **Sharing helps when some drones still have GPS, and only then.** In a partial
  outage the drones without GPS hold about half the error they would alone. When
  every drone loses GPS, sharing is no better than flying alone.
- **Fusing the obvious way is worse than not fusing.** A filter that treats its
  neighbours' estimates as independent double-counts them and becomes wildly
  overconfident. Covariance intersection stays honest about its error, at the
  cost of using less of the information.
- **The swarm catches a lying drone from ranges alone,** by comparing each
  measured range with the position the drone claims. The cumulative test (CUSUM)
  is not better across the board: it wins on small, persistent lies and the
  plain single-sample test is as fast or faster on the rest.
- **A lie too small to detect does little damage on average.** The harm shows up
  in the worst case, not the mean.
- **What it is not:** real hardware, real radios, or a clever adversary. See
  [What this is not](#what-this-is-not).

## Layout

```
                      truth (100 Hz)
     ┌──────────────────────────────────────────────┐
     │ minimum-jerk shuttle paths, OU wind gusts,   │
     │ velocity loop flown on the drone's ESTIMATE  │
     └───┬──────────────┬───────────────┬───────────┘
         │ IMU 100 Hz   │ GPS 5 Hz      │ two-way ranges 10 Hz
         │ white noise  │ noise, drop-  │ sigma 0.10 m
         │ + bias walk  │ outs, outliers│
         ▼              ▼               ▼
   ┌───────────── per-drone EKF (9 states: p, v, accel bias) ─────────────┐
   │ predict ──► GPS update (chi-square gate) ──► range updates           │
   │                                              naive  or  CI           │
   └───────┬───────────────────────────────────────────▲──────────────────┘
           │ broadcast (p, v, P_pp) at 10 Hz           │ neighbours' broadcasts
           ▼                                           │
   ┌──────────────── trust layer (every drone, every neighbour) ──────────┐
   │ residual = range − |own estimate − neighbour's claim|                │
   │ CUSUM on residual²/S per ordered pair ──► accusation                 │
   │ majority of the other drones accuse j ──► j declared                 │
   │ declared: ignore its broadcasts, track it with a range-only CV filter│
   └───────┬──────────────────────────────────────────────────────────────┘
           ▼
   ┌──────── avoidance at 20 Hz on estimated positions ───────────────────┐
   │ none │ simple (climb/descend advisory) │ ORCA (3-D reciprocal VO)    │
   │ optional margin: k * sqrt(lambda_max(P_own) + lambda_max(P_other))   │
   └──────────────────────────────────────────────────────────────────────┘
```

| path | what |
|---|---|
| `include/swarmloc/ekf.hpp`, `src/ekf.cpp` | 9-state filter, gated GPS update, naive and CI range updates |
| `src/fusion.cpp` | naive fusion, covariance intersection, the scalar CI weight |
| `src/detector.cpp` | per-pair CUSUM / single-sample chi-square test, majority vote |
| `include/swarmloc/tracker.hpp` | range-only constant-velocity track of a declared drone |
| `src/avoidance.cpp` | CPA, ORCA half-spaces and an exact small-QP projection, simple rule |
| `src/sim.cpp` | truth, sensors, attacks, the loop, metrics |
| `src/experiment.cpp` | thread pool over seeds, NEES/NIS consistency, Wilson intervals |
| `apps/sweep.cpp` | every Monte Carlo experiment in this README |
| `apps/simulate.cpp` | one configuration from the command line, or a replay trace |
| `analysis/plot.py`, `analysis/tables.py` | figures and tables from `results/` |
| `analysis/readme.py` | puts the generated tables into this README |
| `apps/bench.cpp` | throughput by swarm size and thread count |
| `tests/` | 38 Catch2 test cases |

## How the filters work

**State and propagation.** Each drone estimates `x = [p, v, b]` (position,
velocity, accelerometer bias; 9 states) in a fixed world frame. The
accelerometer reading `a_m = a + b + w` is assumed already rotated into that
frame, so attitude is not estimated and propagation is linear:

```
p' = p + v dt + ½ (a_m − b) dt²     v' = v + (a_m − b) dt     b' = b + w_b
```

`tests/test_ekf.cpp` checks the transition matrix and the range Jacobian
against central finite differences of the functions they linearise.

`Q` comes from the white accelerometer noise density (0.02 m/s²/√Hz) and the
bias random-walk density (0.005 m/s³/√Hz). The truth uses the same model, plus
Ornstein-Uhlenbeck wind gusts that the IMU senses but no one commands.

**GPS.** A direct position fix, σ = 1.0 m horizontal and 1.5 m vertical. 1% of
fixes are outliers displaced 10-40 m in a random direction; half the drones get
one random 3-8 s dropout per run. The update is rejected when the normalised
innovation squared exceeds the 99.9% chi-square(3) quantile (16.27). Joseph-form
covariance update throughout.

**Ranges.** Drone *i* measures `r = ‖p_i − p_j‖ + v` (σ = 0.10 m) and receives
`(p̂_j, P_j)` from *j*. With `u` the unit vector from p̂_j to p̂_i, the
linearised measurement row is `H = [uᵀ 0 0]`. The two ways to use it:

* **Naive:** treat *j*'s error as independent of *i*'s and add its projected
  variance to the noise: `R = uᵀ P_j u + σ_r²`. This is wrong in a swarm. Every
  time *i* uses *j*'s estimate it absorbs *j*'s error, and *j* has already
  absorbed *i*'s error the same way, so the same information goes round the
  loop and gets counted again on every pass.
* **Covariance intersection.** The cross-covariance between *i*'s and *j*'s
  errors is unknown, but for any ω ∈ (0, 1)

  ```
  [P_i  X ]  ≤  [P_i/ω       0      ]
  [Xᵀ  P_j]     [  0   P_j/(1−ω)    ]
  ```

  holds for every feasible `X`. Running an ordinary Kalman update against the
  right-hand side is therefore consistent no matter what `X` is. For one scalar
  range that update is: inflate the own covariance to `P_i/ω`, use
  `R = uᵀ P_j u / (1−ω) + σ_r²`. The posterior determinant is

  ```
  det P⁺ = ω⁻ⁿ det P_i · R / (uᵀ P_i u / ω + R)
  ```

  and ω is picked by a 1-D search (grid, then golden section) to minimise it.
  If no ω < 1 makes `det P⁺ < det P_i`, the range is skipped. The two-estimate
  form used in the unit tests is the textbook one:
  `P⁻¹ = ω P_a⁻¹ + (1−ω) P_b⁻¹`, `x = P (ω P_a⁻¹ x_a + (1−ω) P_b⁻¹ x_b)`.

  `n` matters. The inflation `P_i/ω` hits velocity and bias as well as position,
  and one range does almost nothing to correct those. Choosing ω on the position
  block alone (`n = 3`) was tried: velocity and bias variance then grow by `1/ω`
  every range epoch and the filter diverges. ω is chosen on the full 9-state
  determinant (`n = 9`), which makes CI cautious: when GPS is healthy it rarely
  finds a range worth the inflation, and it uses ranges heavily when GPS is gone.

* **Linearisation guard.** The first-order range model ignores a bias of about
  (cross-range variance)/(2·distance). When that exceeds 0.3 innovation sigmas
  (close neighbours, vague estimates) the range is not used. Without this, a
  drone that has lost GPS and passes close to another takes a large, wrong step.

**Consistency tests.** NEES `eᵀ P⁻¹ e` (9 dof, full state) and NIS (3 dof for
GPS, 1 dof for ranges) are recorded at every epoch of every run. For each
(epoch, drone) cell the average over N runs is compared with the two-sided 95%
interval of `chi²(N·dof)/N`. A consistent filter has about 95% of cells inside.
"Above" means the filter is overconfident, "below" means it is conservative.
Under CI the range NIS is computed against the inflated innovation variance, so
it lands below its bounds by design. That is the price of the bound, not a fault.

## The compromised drone

* **GPS spoof:** from a random onset (15-25 s), the attacker's GPS fixes are
  pushed in a random horizontal direction by 0.3 m/s × (time since onset). The
  drone itself is honest. It believes its GPS, flies off course, and
  broadcasts the wrong position in good faith. Small steps get through its
  own innovation gate.
* **Byzantine (drifting lie):** the attacker's navigation is fine, but what it
  broadcasts is displaced by a lie that grows at 1 m/s up to 12 m, with an
  honest-looking covariance.
* **Constant offset:** the broadcast is displaced by a fixed distance from the
  onset. A step instead of a ramp.
* **Replay:** the attacker re-sends its own honest broadcast from some seconds
  ago as if it were fresh. Every field of the message was true once, so nothing
  in the message itself is wrong; only its age is.

The first two are the main cases. The last two are used in the sweep over the
size of the lie.

**Detector.** For each ordered pair (i, j) drone *i* computes the residual
`ν = r_ij − ‖p̂_i − p̂_j^claimed‖` and its predicted variance
`S = uᵀ P_i u + uᵀ P_j u + σ_r²`. If both drones are honest, `s = ν²/S` is
roughly chi-square(1). Each pair runs a one-sided CUSUM, `g ← max(0, g + s − k)`,
and *i* accuses *j* when `g ≥ h`. Drone *j* is declared compromised once a
strict majority of the others accuse it.

Why CUSUM rather than a single-sample chi-square test: a spoof that walks off
at 0.3 m/s produces a residual that is small at every epoch and only adds up
over time. A single-sample test needs a high threshold to avoid false alarms on
heavy-tailed honest residuals, and then misses the slow attack until it is
large. CUSUM integrates the excess. That is the argument; the results below
show the advantage is real but confined to small, persistent lies, and that a
well-calibrated single-sample test is as good or better elsewhere. Why the
majority vote: the liar disagrees
with everyone and collects N−1 accusations, while an honest drone collects at
most one, from the liar. The residual alone cannot tell *i* whether it or *j*
is wrong; the vote can.

Why `S` is not exactly right, and why `k` is 4 and not 1-2: `S` ignores the
correlation between *i*'s and *j*'s errors (it is unknown, the same problem
CI exists for), the broadcast is up to 0.1 s stale, and GPS outliers that slip
through the gate make the honest residual heavier-tailed than chi-square(1).
The calibration table shows what this costs: with `k = 2` a threshold that
gives no false declarations on clean runs is much slower than `k = 4`.

**After a declaration.** Everyone ignores the declared drone's broadcasts. A
constant-velocity range-only track of it is started from its last claim and
updated with ranges from the trusted drones. Avoidance uses that track and
takes full responsibility for the separation (ORCA responsibility 1 instead of
½). A GPS-spoofed drone is told it has been declared. It drops its GPS, inflates
its own position covariance and re-localises from ranges. A Byzantine drone is
assumed not to cooperate.

## Avoidance

* **Simple:** if a neighbour's predicted closest approach within 4 s is inside
  3 m, the higher drone climbs and the lower descends at 2 m/s. Horizontal
  motion is unchanged.
* **ORCA** (van den Berg et al. 2011, 3-D form): each neighbour gives a half-space
  of permitted velocities with a 4 s horizon and 3 m protected distance. The
  velocity closest to the preferred one inside all half-spaces is found exactly
  by enumerating active sets of 1-3 planes. If they are infeasible, all are
  relaxed by the same minimum amount. A collision is a centre-to-centre
  distance under 0.8 m, a near miss under 2.0 m, and each encounter counts once.
* **Uncertainty margin:** optionally the protected distance grows by
  `k·sqrt(λmax(P_own) + λmax(P_other))`.

The drones fly paths that all cross the centre of the circle, three times per
run. That is chosen to make avoidance necessary. Without avoidance, every run
has several collisions.

## Results

Monte Carlo over seeds, six drones, 60 s per run. Detection and collision rows
use 1,000 runs, estimation rows 500. Rates carry 95% Wilson intervals.

### Does cooperation help, and is the filter honest about its error?

![error over time](docs/error_over_time.png)

**Estimation error (500 runs per row)**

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

With GPS available, ranges add almost nothing: CI declines to use them because
the inflation costs more than one range gives back. When three of the six lose
GPS for 30 s, the drones without GPS hold roughly half the error with CI that
they do alone, because the other three still know where they are. When all six
lose GPS there is no one to lean on and CI is no better than flying alone.
The naive filter is worse than not cooperating at all in every condition.

![trajectory with covariance ellipses](docs/trajectory_ellipses.png)

*One drone, one seed (seed 5), top view, through the 3-of-6 outage. The
ellipses are the filter's own 95% region. Alone, the region balloons; with CI
it stays smaller and still contains the truth. On this particular seed the
single-drone error happens to be the smaller of the two. The table above is
the average over 500 seeds.*

![NEES](docs/nees.png)

**Consistency (500 runs; fraction of (epoch, drone) cells whose Monte Carlo mean lies inside the two-sided 95% chi-square bounds)**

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

The single-drone EKF and CI sit on the chi-square bounds when GPS is healthy.
The naive filter's NEES is three orders of magnitude above its 9 degrees of
freedom: it believes it is far more accurate than it is, which is exactly the
double counting described above. CI during the 3-of-6 outage errs the other
way. About a quarter of its cells fall *below* the bounds, meaning it claims
less accuracy than it has. That is the conservative side of the CI bound.

### Catching the compromised drone

**Detector calibration (300 runs per row, calibration seeds 100001+, disjoint from evaluation seeds)**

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

Thresholds were picked from this table: the lowest one with no false
declaration in 300 clean runs (CUSUM `k = 4, h = 150`; single-sample `s ≥ 16`).
Everything below is evaluated on different seeds.

![detection](docs/detection.png)

**Compromised drone (1000 runs per row, evaluation seeds)**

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

Both detectors declare the attacker in every one of 1,000 runs for both
attacks, the Byzantine liar in about 3 s and the 0.3 m/s spoof in about 8 s.
The cost is a small number of runs in which an honest drone is declared as
well. With a spoofed drone and no detection, collisions rise by more than ten
times, because the others avoid the place it says it is. Isolating it and
tracking it by range brings most of that back, not all of it.

CUSUM was expected to beat the single-sample test clearly. It does not. At
thresholds calibrated to the same false-alarm level, the single-sample test is
as fast or faster on everything except the slowest attacks, and it declares
fewer honest drones. CUSUM only wins where the lie is small and persistent:

**GPS spoof walk-off rate (300 runs per row)**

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

### How big does the lie have to be?

![attack magnitude](docs/attack_magnitude.png)

**Size of the lie (500 runs per row, evaluation seeds; honest errors are over the honest drones from attack onset to the end of the run; worst error p95 = the largest error in a run, 95th percentile over runs)**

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

Three ways of falsifying a broadcast, swept over size. The detection threshold
is sharp: a constant offset of 0.5 m is almost never caught and 2 m almost
always is. Around the threshold CUSUM catches clearly more than the
single-sample test (about twice as many at a 1 m offset), which is the regime
it is built for. A replay becomes visible once the drone has moved far enough in the
replayed interval, around half a second at these speeds.

The lies that go undetected are also the ones that do no measurable harm: the
honest drones' worst-case error does not move until the offset is several
metres, well past where detection is certain. Average error barely moves at
all, because with GPS healthy the honest drones lean on ranges very little.
The damage a liar does here is to the tail, and to avoidance.

### Avoidance on estimated positions

![collisions](docs/collisions.png)

**Collisions (1000 runs per row; collision = centres within 0.8 m, near miss = within 2.0 m, each encounter counted once)**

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

ORCA on true positions never collides in 1,000 runs. On estimated positions it
does, and badly once half the swarm has lost GPS: each drone avoids where it
thinks the others are. Growing the protected distance by two sigma of the
combined position uncertainty removes the collisions in both conditions, at
the cost of wider detours.

### Throughput

![scaling](docs/scaling.png)

**Throughput, one 60 s run on one thread (machine: Apple M3 laptop with other jobs running; compiler: Apple LLVM 16.0.0 (clang-1600.0.26.6); hardware threads: 8; reps: 5; fastest repetition)**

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

**Monte Carlo throughput (full 6-drone stack, 60 s runs)**

| threads | runs timed | runs / s |
|---|---|---|
| 1 | 96 | 42.8 |
| 2 | 96 | 72.1 |
| 4 | 96 | 112.0 |

Timed on a laptop that was running other work, so treat these as a lower
bound; the fastest of five repetitions is reported. The filter alone is linear
in the number of drones. CI fusion is quadratic (every pair ranges). The full
stack falls off sharply at 24 drones, and that is ORCA, not the filter: all
paths cross the centre, so every drone has every other as an active
constraint at once, and the exact active-set solve enumerates triples of
constraints. A spatial cut-off or an incremental LP would be the fix for
larger swarms. Six drones, the size every other result uses, run about 2,700
times faster than real time on one thread.
## Build and reproduce

Needs a C++20 compiler and CMake 3.24 or newer. Eigen 3.4 is used from the
system if it is installed and downloaded otherwise; Catch2 is downloaded.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure

./build/sweep --out results            # every experiment, full sample sizes
./build/sweep --quick --out results/ci # a tenth of the seeds, what CI runs
./build/bench --out results/benchmark.csv --machine "your machine"

# one configuration from the command line
./build/simulate --runs 20 attack=replay replay_delay=1.0 detection=on avoidance=orca

# figures, tables and this README
python3 -m venv .venv && .venv/bin/pip install numpy pandas matplotlib pillow
./build/simulate --seed 5 --trace results/replay_trace.csv attack=byzantine detection=on avoidance=orca
for f in solo ci; do
  ./build/simulate --seed 5 --trace results/trace_outage_$f.csv --trace-every 50 filter=$f outage_count=3
done
.venv/bin/python analysis/plot.py
python3 analysis/tables.py results > results/tables.md
python3 analysis/readme.py
```

**Reproducibility.** The simulator has its own generator (xoshiro256++ seeded
through splitmix64) and its own normal transform, and every run draws from
streams derived from its seed, so a seed gives the same run on one machine
whatever the thread count; a unit test checks that bit for bit. Across
platforms the last bit of `log`, `sin` and `cos` differs, and the closed loop
amplifies that, so a seed on Linux is a different sample from the same
distribution as that seed on macOS. The committed `results/` come from
macOS/arm64. CI runs the quick sweep on Linux/x86-64 and compares it with
`results/quick` statistically (`analysis/check_quick.py` states the tolerance
for each quantity and why).

**CI** builds with `-Wall -Wextra -Werror`, runs the unit tests, runs the quick
sweep and that comparison, repeats the tests and a few short simulations under
AddressSanitizer and UBSan, and checks formatting with clang-format.

## What this is not

* It is a simulation. No flight hardware, no radio model, no real GPS receiver.
  Ranges arrive on time and without loss; broadcasts are at most one epoch old.
* Attitude is not estimated. The accelerometer is taken as already resolved in
  the world frame, which is what makes propagation linear. A real vehicle needs
  the attitude states and their coupling into the accelerometer.
* The truth and the filter share the IMU error model. The wind gusts are the
  only unmodelled disturbance, so the consistency numbers are the best case.
* One attacker, and it does not adapt. The majority vote needs honest drones to
  outnumber liars; colluding attackers, or one that keeps its lie just under
  the threshold on purpose, are outside what is tested. The size-of-the-lie
  sweep shows where that threshold sits.
* Detector thresholds were chosen on one set of seeds and evaluated on another,
  but both sets come from this simulator with these noise levels.
* Six drones for every accuracy and detection result. The larger swarms in the
  throughput table are timed, not evaluated for accuracy.
