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
