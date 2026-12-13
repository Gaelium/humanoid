# F39k and l · what happens after a shaft gets a stop signal

![Peak force and breakaway window](figures/shaft_energy.svg)

**65/256 conditional tests stay within both limits.**
In 88 the model exceeds 36 N or reaches the mechanical stop.
Of these, 55 touch the stop and have no bounded peak load.
The remaining failures miss a tighter task limit. These counts
compare chosen conditions. They are not failure probabilities.
No setting here licenses powered motion.

## Where the energy goes

Start at the latest threshold in [the earlier monitor test](padsense.md).
Use either an ideal sensor or the assumed warm 10 kg error with
0.5% residual coupling. Prescribe speed until the threshold or
for 5.125 ms longer. These are impact conditions. For 36 delayed
motor entries at least one corner already needs more torque
than the modeled drive has, even ignoring extra load friction.
Keep them, flagged, to test what an imposed incoming motion
could do. Other entries have no guarantee of tracking.

Each test covers the [128 cartridge corners](cell.md) to first
zero velocity or first touch at 2.65 mm. The fixed jaw load is
the nonlinear spring response plus an 18 N s/m damper per side.
The two [motor fits](../design/pendulum.md) retain reflected inertia,
friction and 0.82 transmission efficiency. Coast removes electrical
effort. Damp retains the modeled speed term at zero command.
Brake applies the full opposing 1.2 N m at once. It is an ideal limit.
These accelerations and the motor response require bench checks.

The [prior plate](../hardware/cad/fit.json) and four pins weigh 7.728 g
in CAD. Concentrating that mass at 25.37 mm gives 4.974 × 10⁻⁶
kg m². The free cases assume 10 or 50 × 10⁻⁶ kg m², including
possible attachments, with neither motor drag nor mesh losses.
The motor and its kinetic energy are assumed to be disconnected
instantly at the end of the delay. Where the detached motor stops
is unsolved. No tested part yet provides that action.

| Response | Clear / 32 | Stop hits | Failed 36 N gate incl. hits | Pre-delay motion conflicts | Largest impact (mJ) |
|---|---:|---:|---:|---:|---:|
| M1 coast | 3 | 14 | 19 | 6 | 166.396 |
| M1 damp | 5 | 8 | 13 | 6 | 152.526 |
| M1 brake | 6 | 7 | 11 | 6 | 152.526 |
| M6 coast | 4 | 13 | 16 | 6 | 136.089 |
| M6 damp | 5 | 7 | 12 | 6 | 122.225 |
| M6 brake | 6 | 6 | 11 | 6 | 122.225 |
| Free 10 | 18 | 0 | 3 | — | 0.000 |
| Free 50 | 18 | 0 | 3 | — | 0.000 |

The conflict column tests commanded speed through the delay
using an upper bound on available torque. It applies only to
the named attached motor. The CSV gives both motor bounds for
the disconnected scenarios as well.

## At 15 mm/s on the high setting

All values are per side and keep the 31.5 N request,
34.65 N task ceiling and 36 N machine ceiling. Compare the
same starting speed with and without monitor error and lag.
The maximum includes the force just before deceleration.

| Response | Incoming (mJ) | Perfect now (N) | Perfect late (N) | Warm now (N) | Warm late (N) |
|---|---:|---:|---:|---:|---:|
| M1 coast | 31.4795 | 40.759 | hit | 41.995 | hit |
| M1 damp | 31.4795 | 37.621 | 39.993 | 39.007 | 41.383 |
| M1 brake | 31.4795 | 35.976 | 38.455 | 37.425 | 39.902 |
| M6 coast | 26.3511 | 38.969 | 41.148 | 40.238 | hit |
| M6 damp | 26.3511 | 36.457 | 38.856 | 37.859 | 40.262 |
| M6 brake | 26.3511 | 35.135 | 37.629 | 36.594 | 39.085 |
| Free 10 | 0.0112 | 31.500 | 34.124 | 33.035 | 35.654 |
| Free 50 | 0.0563 | 31.500 | 34.124 | 33.035 | 35.654 |

The ideal brake barely clears 36 N on M1 with no error or delay,
and still misses the task limit. The delayed warm case already
reaches 35.654 N before any brake can act. At the light
2.3 N threshold even an immediate warm reading can arrive at 2.820 N,
outside the 2.76 N task ceiling. Disconnecting the mass
cannot correct an inaccurate threshold.

### Numerical checks

A midpoint torque update resolves the first zero of angular
speed or interpolates the remaining kinetic energy at first
touch. Compare 100 and 50 µs on the motors, 2 and 1 µs after
disconnection. All 32,768 corner decisions agree between grids.
Peak changes are 0.000054 N and 0.000762 µm.
The energy check integrates the exact loaded portion of each
spring channel analytically, separating stored energy from its
signed friction sensitivity. The maximum work imbalance is
0.0902 µJ. These are discretization checks, not calibration.

## Can a passive release transmit the load?

Let η be the fraction of input torque delivered after the
release location and e its fractional breakaway variation.
A nominal setting T must be at least 2 RF / [η (1 − e)]
and at most 2 R × 36 / (1 + e), where R = 10 mm and F is
the required force on each pad. The model assumes equal
loading and symmetric breakaway in either direction.

| Required (N) | Delivered | Required input (N m) | Max tolerance | Feasible tested errors |
|---|---:|---:|---:|---|
| 31.50 | 100% | 0.6300 | 6.67% | 0%, 1%, 2%, 5% |
| 31.50 | 91% | 0.6923 | 1.96% | 0%, 1% |
| 31.50 | 82% | 0.7683 | no window | none |
| 28.35 | 100% | 0.5670 | 11.89% | 0%, 1%, 2%, 5%, 10% |
| 28.35 | 91% | 0.6231 | 7.22% | 0%, 1%, 2%, 5% |
| 28.35 | 82% | 0.6915 | 2.02% | 0%, 1%, 2% |
| 20.00 | 100% | 0.4000 | 28.57% | 0%, 1%, 2%, 5%, 10% |
| 20.00 | 91% | 0.4396 | 24.19% | 0%, 1%, 2%, 5%, 10% |
| 20.00 | 82% | 0.4878 | 19.22% | 0%, 1%, 2%, 5%, 10% |

33/45 combinations have some static setting. If the full 18%
loss is downstream the 31.5 N setting would need 0.7683 N m
against a 0.7200 N m cap. Even accepting the 28.35 N low end
leaves only about ±2.02%. Measure bidirectional transmission,
breakaway variation and pad imbalance on a passive rig before
adding an input clutch. Also investigate restricting elastic
travel or decoupling closer to the slides. A release could
drop a plate. Neither holding after power loss, re-engagement,
recoil, clutch heating nor human contact is covered.

[256 compressions](inertstop.csv) include the F39j match where
available, counts across all corners and the energy allocation
for maximum impact or maximum bounded reaction.
[45 static windows](triplimit.csv) include the required setting
range. Rebuild with `python -m scripts.shaft_energy`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [inertstop](configs/inertstop.json) | [1](runs/inertstop.0000.jsonl) · [2](runs/inertstop.0001.jsonl) · [3](runs/inertstop.0002.jsonl) | 256 | 65 | 0 | 0 |
| [triplimit](configs/triplimit.json) | [1](runs/triplimit.0000.jsonl) | 45 | 33 | 0 | 0 |
