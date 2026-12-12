# The output inertia changes the design

A fitted 12 V motor model with load-dependent friction best
reproduced the unpowered measurements. The low-inertia substitution
missed the response on every release. Recheck the jaw drive before
using its simulated approach for a grasp.

![Feetech pendulum motion and mean errors](figures/pendulum.svg)

## F33a · unpowered intervals

Use only the first observation of each disabled interval as a
boundary condition. Each row below uses 24 releases at a 0.5 ms
integration step. The early error is sampled at 100 ms.

| Apparent plant | J kg m² | Passes | Mean early rad | Mean MAE rad | Worst MAE rad | Wrong drop |
|---|---:|---:|---:|---:|---:|---:|
| M1 with light rotor | 0.000008 | 0/24 | 0.1290 | 0.3132 | 0.4569 | 4 |
| M1 | 0.027982 | 12/24 | 0.0040 | 0.0891 | 0.3637 | 4 |
| M6 | 0.023423 | 19/24 | 0.0055 | 0.0283 | 0.0964 | 0 |

## F33b · replay the recorded targets

Use every log, including any disabled intervals. The fitted
electrical effort is a model output. Extrapolation above the
proposed motor’s stall rating disqualifies its use for sizing.

| Fit | Passes | Mean MAE rad | Worst p95 rad | Peak N m | Logs over stall | Worst time over ms |
|---|---:|---:|---:|---:|---:|---:|
| M1 | 88/97 | 0.0238 | 0.5486 | 5.992 | 9 | 386.50 |
| M6 | 95/97 | 0.0119 | 0.1525 | 5.453 | 8 | 347.50 |

M6 misses motortrack-0156-a59e406b (angle, p95), motortrack-0160-88fa411a (angle, p95).

The figure uses log 94, the largest test load at 150 mm
with gain 32 before release. [Input and model provenance](../design/pendulum.md).

### Step refinement

Compare 0.50 and 0.25 ms with exactly the same target data.
Every passive interval is included. Powered repeats cover
the unloaded motion and all 610 g motions at gain 32.

| Task | Model | Matched within gate | Decisions changed | Largest ΔMAE rad |
|---|---|---:|---:|---:|
| Drop | M1 with light rotor | 24/24 | 0 | 0.000145 |
| Drop | M1 | 24/24 | 0 | 0.000056 |
| Drop | M6 | 24/24 | 0 | 0.000129 |
| Targets | M1 | 9/9 | 0 | 0.000141 |
| Targets | M6 | 9/9 | 0 | 0.000174 |

## F33c · estimate inertia using only the 100 mm drops

Overlapping windows share measurements. Each offset reuses
the same releases. The 150 mm trials use the same apparatus
and are an exploratory transfer test. Errors in the last two
columns refer only to the longer arm.

| Zero rad | Windows | J kg m² | Dry N m | Viscous N m s/rad | Residual RMS N m | 100 mm | 150 mm | Early rad | MAE rad |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| -0.10 | 228 | 0.028237 | 0.1869 | 0.0433 | 0.0233 | 3/12 | 7/12 | 0.0030 | 0.0424 |
| +0.00 | 228 | 0.030637 | 0.1722 | 0.0337 | 0.0213 | 3/12 | 2/12 | 0.0049 | 0.1366 |
| +0.10 | 228 | 0.032676 | 0.1558 | 0.0238 | 0.0210 | 4/12 | 1/12 | 0.0070 | 0.2211 |

The initial acceleration is much less sensitive to the
gravity offset than the full swing and final resting angle.
Even the smallest of the three inertia estimates is thousands
of times the old two-slider armature. Treat the two published
fits as competing hypotheses for the real hand. Test one
loaded rack with independent force and travel measurements.

[All attempts](pendulum.csv) · [Protocol](../paper/experiments.md).
Run `python -m robot.motor_data` then `python -m scripts.motor_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [motordrop](configs/motordrop.json) | [1](runs/motordrop.0000.jsonl) · [2](runs/motordrop.0001.jsonl) | 144 | 62 | 0 | 0 |
| [motorfit](configs/motorfit.json) | [1](runs/motorfit.0000.jsonl) | 72 | 20 | 0 | 0 |
| [motortrack](configs/motortrack.json) | [1](runs/motortrack.0000.jsonl) · [2](runs/motortrack.0001.jsonl) · [3](runs/motortrack.0002.jsonl) | 212 | 201 | 0 | 0 |
