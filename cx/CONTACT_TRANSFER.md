# cxpush01 · Is a support patch good enough to predict a moving object?

Integrated recovery makes a camera decision after an object moves.
The [ballistic forecasts](WATCH_PULSE.md) and [table release](MUG_PREDICTION.md)
already disagree between engines on support transitions. Agreement
between simulators alone cannot establish the drift or even the
direction of a real object. Test this on an external measured system
before considering the use of a single predicted pose in recovery.

## Physical reference and scope

Use the [MIT MCube lab](https://mcube.mit.edu/push-dataset/)
**repeated** experiment, not the shorter pushes in the main set.
[Yu et al., Tables III and IV and sections V–VII](https://arxiv.org/pdf/1604.04038)
supply an aggregate physical target for a 90 mm square steel slider
13 mm thick, 837 g and yaw inertia 0.00113 kg m². They report the
four final displacement means and dispersion after a straight 150 mm
push at 20 mm/s with a 9.5 mm diameter steel rod. Use friction 0.25
at the rod. Use their rounded initial and run-in sliding coefficients
for each surface as separate sensitivity cases. These are scan results,
not friction readings synchronized to the repeated pushes. The
paper's rounded numbers and percent changes differ slightly.

| Surface | Initial and run-in μ | Mean x, y in mm | Mean yaw | Translation spread | Yaw spread |
|---|---|---|---|---|---|
| ABS | 0.15, 0.13 | 40.1, −67.6 | 74.7° | 5.5 mm | 3.2° |
| Acetal | 0.16, 0.12 | 38.8, −50.7 | 78.5° | 3.4 mm | 1.3° |
| Plywood | 0.28, 0.24 | 36.4, −93.6 | 70.2° | 8.1 mm | 4.2° |
| Polyurethane | 0.29, 0.28 | 40.2, −85.0 | 69.3° | 11.7 mm | 4.5° |

Report Euclidean distance to the mean in the table plane and shortest
yaw error. Show each separately in units of its reported spread.
Neither spread is an uncertainty on the mean, a Gaussian error model,
a tolerance on the household robot, or a calibration of grip friction.
The empirical position and rotation distributions can have multiple
modes. A model with one deterministic trajectory cannot reproduce them.

## Fixed approximations

- Set the slider center to (0, 0), rod center at (−22.5, 49.75) mm,
  and push along −y for positive yaw. Model the projected rod with a
  4.75 mm radius sphere at half thickness. Use the measured yaw
  inertia, uniform-box estimates for roll and pitch, no reset washer
  geometry and no initial velocity of the article. Record maximum
  article tilt, center height change and imposed path residual.
  The article is free in 3D. The probe has a 1,000 kg effective
  mass per slide, a numerical proxy for a prescribed velocity.
  Reset only its position and velocity at 5 ms boundaries. Report
  drift before resetting. A residual over 0.1 mm, tilt over 1° or
  center height change over 0.5 mm invalidates the planar approximation.
- Use the integrated solver settings from the measured G8 fixture
  including 250 µs step, implicit fast, elliptic cones, ratio 8,
  35 iterations, tolerance 1e−9 and the default contact parameters
  0.005 / 1 and 0.94 / 0.99 / 0.001. Use three contact components.
  Give the floor and rod priority so the intended friction is active.
  Do not tune to Table IV.
- Compare ordinary box contact to a four-point support estimate.
  At uniform pressure the area average of squared radius on a square
  of half side a is 2a²/3. Four corners give 2a². Sampling at
  (±a/√3, ±a/√3) integrates that second moment exactly. Use four
  virtual 1 mm radius floor contacts at those offsets in the second
  model. Retain the identical full box against the rod, mass, inertia
  and solver. This is an approximation to frictional leverage.
  It does not guarantee uniform pressure or integrate Coulomb torque
  exactly. It also changes the tipping polygon. Never use it to
  certify a grasp, obstacle clearance, balance or support.

## Controls and falsification

Use central starts, ±0.5 mm tangential offsets and ±0.5° direction
perturbations separately as sensitivity checks at the scale of the
reported tracking accuracy. These are deliberate perturbations, not
sampled execution errors. Keep the stroke length fixed. Evaluate
the seven distinct friction settings only once per start and model,
sharing 0.28 across two material labels. There are 70 distinct
trajectories of 30,000 steps per engine and 80 labeled comparisons.
No optimization, parameter search or CPU speed trial.

Run the same XML in native MuJoCo 3.3.7 and 4.1.0 as independent
double-precision controls. Use the existing guarded CUDA path with
MuJoCo Warp in batches, all finite state and overflow checks and
an exact repeat. Record 5 ms and every 100 ms through 7.5 s.
At each sample compare both CPU controls to one another and to
the accelerator. Preserve the article thresholds of 0.25 mm, 0.25°,
0.05 m/s and 0.1 rad/s. There is no robot or pad in this test.
Report onset of any departure. Do not promote any engine based
on its closeness to the physical mean when it disagrees numerically.

Only consider carrying an alternative to another **simulation** if
the planar checks pass, median central translation and yaw errors
both decrease for each friction condition on both CPU engines,
and neither error worsens by more than one reported spread on
any material. Report individual changes and all probe sensitivities.
GPU use additionally needs full numerical agreement and repeatability.
This comparison can veto a modeling shortcut. It cannot validate the
mug, the gripper or any robot task. Leave all registered comparisons,
including the later camera checks, untouched.

## Limits of the published target

Use the written Section VII contact specification for the offset,
halfway between the center of an edge and its end, or 22.5 mm
for the 90 mm square. Figure 9 supports the left-of-center approach,
downward stroke and positive rotation. The drawn offsets differ
slightly between panels. Treat them as illustrative. The repeated
data link from the dataset page did not supply raw trajectories
during this review. Keep the stated nominal input and sensitivity
cases. Do not fit an effective offset to the final mean.

[Ma and Rodriguez, 2018, sections II–III](https://arxiv.org/pdf/1802.10089#page=3)
found systematic dependence on initial global orientation and
the repeated repositioning procedure on the same experiment.
A deterministic isotropic simulation in the initial object frame
cannot represent this variation. Report Cartesian components
alongside the preregistered endpoint errors. For any later
authorized household measurement, log initial orientation in the
worktop frame, location, reset order and surface identity. Use
paired orientations and retain reset history before attributing
variation to a solver or pad design.
