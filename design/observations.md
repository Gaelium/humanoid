# From a calibrated station to motor setpoints

This is a synthetic sensor and timing experiment. All three modes use
the same R1.1 articulated body, compliant actuator model, finite effort,
grasp contacts, surface and free tool. The camera lives on a stationary
mount. It moves between work cells during manual setup. Assume a surveyed
robot home at x = 190 mm in the floor scene, a measured angle stop and
diameter, and a known shaft family. This test begins at the station.

## Signal boundaries

| Channel | M, mechanical | E, execution | A, autonomous station |
|---|---|---|---|
| Initial handle reference | Given | Given | Depth fit |
| Terrain | Given | Given | Marked seam, depth profile in F12f onward |
| Motor balance | Simulation bias | Nominal gravity model | Same as E |
| Base | Pose feedback | Wheel encoders | Wheel encoders |
| Joint and gap measurements | Drive feedback | Quantized and biased | Same as E |
| Contact gate | Scored | Four touch strips | Four touch strips |
| Button travel | Scored | Jaw aperture estimate | Jaw aperture estimate |
| Final pose | Scored | Scored | Second depth fit plus independent scoring |

The host's plan is a time-indexed, two-hand reference. It begins with the
tool free of the jaws. Correction from the estimated pose blends in before
the approach and back out during handle lowering. The work stroke stays
in station coordinates. The measured parking mark is restored during the
last tilt. A plans only this assigned task in a clear, calibrated bay.
No policy is trained. No floor coverage, motor operation, dirt removal or
autonomous travel to a distant room is tested here.

## Range sensing

[Camera and injection](../robot/depth.py) construct a 512 × 384 optical
depth image, 375 px focal length in each direction, sensor at
(1.81, −1.18, 1.24) m looking toward (0.83, 0, 0.56). Its 0.28–3 m mask,
5.5% independent missing pixels, ±1.5 mm positional error and ±0.7 mrad
per-axis rotation error are design assumptions. Z is rounded to 1 mm
after Gaussian noise of 1.2 × (0.5 + 0.5 z²) mm with z in metres. Only
the first opaque surface is returned. The intersection IDs stay in the
simulator. No object labels, world coordinates from the model, or color
masks enter the [estimator](../robot/register.py).

Use `Camera.cloud` on aligned uint16 millimetre data with the surveyed
intrinsics and extrinsics. The default calibration is a simulation
example. Masks are broad fixed regions for the free shaft and head.
Fit x(z) and y(z) by minimizing radial distance to a tube of measured
diameter, rejecting incomplete fits. For the head, compare the visible
surface to an oriented rectangle of measured dimensions. A simple
principal axis was biased under asymmetric sampling. A disagreement
over 28 mm between the two centers inhibits pickup. The revised
consistency check uses averages of 2nd and 98th percentiles in each
horizontal direction. Re-observe once at each endpoint on unavailable
fits. A second missing estimate ends the attempt. Repeated observations
share calibration error. No robot motion occurs between those frames.

The seam detector uses y positions 200–520 mm away from the mark.
Measure median height in strips 85–50 and 28–12 mm before and 20–55 mm
past x = 942 mm. Require at least 80 samples in each strip. Steps between
2.5 and 4.65 mm are considered only when the intermediate band identifies
a sharp edge or the expected gradual ramp. At lower than 1 mm use level
motion. Reject unknown profiles, and reject sharp steps with the mop.
This is only a check at a known straight edge. It cannot replace obstacle
sensing on an unknown floor. Real height noise, calibration drift,
missing-depth patterns and surface properties remain unmeasured.

## Physical draw and local control

[Manufacturing and feedback model](../robot/instruments.py) perturbs each
link by up to 0.35 mm, main moving masses by 2%, joint friction and play
by 15%, and proportional and damping gains by 4%. Peak effort is 95–100%
of nominal and finger drive gain 94–100%. Each set of twins uses the
same robot draw and XML digest. This tests variation across builds.
There are no measured population distributions.

At 200 Hz the arm servo uses a nominal model of gravity. For one lift,
subtract the 1.8 kg counterweight from the masses of carriage, two links,
palm and fingers before multiplying by g. Pitch torque uses a 46.7 g m
first moment times g and cosine of measured pitch. The inner position
loop models encoder residuals, speed and effort limits. It remains an
implicit PD drive with ideal internal velocity damping. This does not
prove a stepper driver can attain that response. Test for missed steps.
Joint readings assume 4096 counts per turn, the 5:3 pitch reduction and
100 mm lift travel per measured pulley turn. Residual zeros span ±0.3 mm
at lift, ±0.8 mrad at shoulder and elbow, ±1 mrad at the wrist. The
independent wheel scales have ±0.3% error. Side slip is unobserved by
the controller. Jaw aperture is measured to 0.1 mm per side. Ideal
binary contact strips report only touch, with no identification of the
object. Their missing detection, debounce and waterproofing need tests.

Use 10–25 ms command delay and independent 1–5% packet loss. A stale
stream at 60 ms ends the simulation at the inhibit request. The
[separate stop model](stops.md) tests mechanical braking. Early exits
here do not demonstrate release or recovery under loss of power.
The C++ command gate and Python drive are separate implementations.

## Button check and release

Close the lower hand first. Apply 1.6 N per upper finger for 650 ms.
Compare the last 100 ms of aperture readings with the settled 120 ms
window at full pressure. A difference outside 0.9–4.0 mm inhibits the
departure. Keep the lower hand closed another 180 ms after requesting
upper release. A simulated press at 170 ms or later, or during the light
probe, fails the order test. That external scoring signal is absent from
the controller. The delayed aperture loop produced five late activations
in 54 development tasks. Moving the aperture target and pressure mode
over the link while keeping actual gap feedback local eliminated them
on the same 54 tasks. The switch is a spring model. A soft sleeve can
mimic travel, and a latching switch requires a different sequence.

Treat a departure inhibit as a failed attempt with potentially loaded
jaws. The current motion trial stops there. Until a separate, verified
release is available, keep switch tests on an unpowered instrumented
stand-in. Calibrate with the real tool de-energized before any powered
test. See [tables and figure](../evidence/registration.md).
