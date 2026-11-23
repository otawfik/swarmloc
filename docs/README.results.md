## Results

Monte Carlo over seeds, six drones, 60 s per run. Detection and collision rows
use 1,000 runs, estimation rows 500. Rates carry 95% Wilson intervals.

### Does cooperation help, and is the filter honest about its error?

![error over time](docs/error_over_time.png)

{{table: Estimation error}}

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

{{table: Consistency}}

The single-drone EKF and CI sit on the chi-square bounds when GPS is healthy.
The naive filter's NEES is three orders of magnitude above its 9 degrees of
freedom: it believes it is far more accurate than it is, which is exactly the
double counting described above. CI during the 3-of-6 outage errs the other
way. About a quarter of its cells fall *below* the bounds, meaning it claims
less accuracy than it has. That is the conservative side of the CI bound.

### Catching the compromised drone

{{table: Detector calibration}}

Thresholds were picked from this table: the lowest one with no false
declaration in 300 clean runs (CUSUM `k = 4, h = 150`; single-sample `s ≥ 16`).
Everything below is evaluated on different seeds.

![detection](docs/detection.png)

{{table: Compromised drone}}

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

{{table: GPS spoof walk-off rate}}

### How big does the lie have to be?

![attack magnitude](docs/attack_magnitude.png)

{{table: Size of the lie}}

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

{{table: Collisions}}

ORCA on true positions never collides in 1,000 runs. On estimated positions it
does, and badly once half the swarm has lost GPS: each drone avoids where it
thinks the others are. Growing the protected distance by two sigma of the
combined position uncertainty removes the collisions in both conditions, at
the cost of wider detours.

### Throughput

![scaling](docs/scaling.png)

{{table: Throughput}}

{{table: Monte Carlo throughput}}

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
