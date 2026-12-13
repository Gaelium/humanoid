# One compliant drive for probing and holding

**Working choice, R1.3 simulation.** Keep the transverse floating
guide, paired slides and hard backing. A second spring between the
motor and pinion gives a weak approach and a stiffer working grip.
Test both the broad R8 face and its 14 mm projection. The
[loaded comparison](../evidence/series.md) has unresolved speed
and release flags. Treat the [motor estimates](pendulum.md) as two
plausible plants. Do not order parts on this evidence.

## Load path and coordinates

A supported output pinion drives two opposed racks. The gear
reaction closes through two bearings in the moving palm. The guide
allows both fingers to shift sideways together. The rack sets their
separation. Positive slide travel opens each jaw. Let q be the
mean slide position, θ the geared motor angle and R = 10 mm the
pitch radius. The stretch x = q − Rθ excludes common wrist motion
and lateral float. The low-level servo commands the shaft. The
simulator multiplies both jaw actuator transmissions by zero.
The measured rack velocities can exceed the shaft velocity during
a release, including motion in the opposite direction.

Each side has the following passive effort law. Use SI units and
a positive magnitude for the spring load. The computed signed force
F acts on each slide, with the gear feeling −2RF.

```text
s = max(0, |x| − 0.000045)
P = 1500 s + 28500 max(0, s − 0.0011)
F = −sign(x) P − 18 dx/dt
```

The two [MuJoCo tendons](../robot/series.py) have twice the
per-side stiffness. Each slider has a 1/2 length coefficient.
Differentiating the potential with respect to either slide returns
the per-side elastic force. Differentiating in θ gives the shaft
reaction. The viscous term dissipates 36 (dx/dt)² W. The extra
64 N s/m variant in the comparison replaces the 18 N s/m term.
The separate 18 N s/m rail damping and 0.28 N nominal rail friction
remain. The assumed 82% efficiency enters through an additional
resisting torque, |2RF| (1/0.82 − 1). This approximation needs
a backdrive test under load.

| Per-side load | Stretch including play | Shaft twist | Pinion torque | Motor sizing torque before internal drag |
|---|---:|---:|---:|---:|
| 1.07 N probe | 0.758 mm | 4.35° | 0.0214 N m | 0.0261 N m |
| 1.65 N transition | 1.145 mm | 6.56° | 0.0330 N m | 0.0402 N m |
| 31.5 N working limit | 2.140 mm | 12.26° | 0.6300 N m | 0.7683 N m |
| 36 N gate | 2.290 mm | 13.12° | 0.7200 N m | 0.8780 N m |

The [drive data](drives.md) give a nominal rated load of 0.981 N m.
The last column excludes breakaway torque and acceleration. The
small reserve at full load makes direct thermal and force tests
decisive. Treat a 1.2 N m peak ceiling, whole-trial RMS and a
linear speed versus torque check as preliminary screens only.
A long idle interval can conceal a short hot hold.

## Build hypothesis

A concentric, two-piece spring hub would need 0.30 N m/rad
initially, then 6.00 N m/rad, with bilateral second-stage engagement
after 0.110 rad beyond play. At 15 mm action radius a single
tangential path in each direction would require 1.33 N/mm plus
25.33 N/mm after 1.65 mm travel and about 48 N at the force gate.
These are small-angle equivalents. Check exact plunger angle,
bearing and cam friction, preload, radial reaction, coil bind,
positive capture, wear and return symmetry. Include both signs
of motion and shield the stored energy. The permissible lost
motion at that radius is only 0.0675 mm per side. A printed
clearance fit alone has no evidence for this tolerance.

Measure relative twist independently across the coupling. A
4096-count motor output resolves 0.01534 mm at the pitch circle.
The assumed 0.1 mm slide encoder increment is equivalent to 3 N
on the high branch. Calibrate both sides under load and after
reversal. A commanded width cannot serve as a force reading.
The simulation assumes a delayed 200 Hz target, 1 kHz output
servo and equivalent gain 35 N m/rad. These are hypotheses.
No proof of bus timing, backdrive, fatigue, connector clearance
or available volume. Update the [cost model](../hardware/BOM.md)
when these parts and their sensors are specified. The new coupling
is outside the priced build today.

## How to falsify the design

Start with a passive, restrained hub, opposing racks, dial indicator
and a scale. Sweep both directions past engagement and back ten
times. Reject on sticking, asymmetry, neutral play above 0.045 mm
equivalent on either side, inability to reach 31.5 N before 3 mm,
or early engagement that defeats the weak probe. Report the actual
force curve and hysteresis. A scale with 10 g increments gives
about 0.10 N nominal resolution, adequate for gross faults.
It cannot resolve a fast release. Follow with the
[guarded single-servo test](pendulum.md) measuring actual voltage,
slide motion at both ends, contact, torque proxy and release timing
against an inert switch and a retained unbreakable test disk.
Never credit wet grip, impact safety or fabric retention from the
standalone hub. No test here authorizes powering a mechanism.

### The command understates grip on an elastic stop

[Axis comparison](../evidence/shaft.md). At 48 kHz the M1
2.3 N pulse equilibrates at 3.154 N on the native bench
and 3.457 N with the projected rack model. M6 yields 3.087
and 3.360 N. Use the reaction in the cloth calculation.
At 20 N the M6 torque RMS is 0.421 N m versus 0.340 N m.
The corresponding heating estimates based on squared torque
would differ by a factor of about 1.53 at equal motor constant
and coil resistance. Compare both estimates and retain the
larger in thermal planning. Measure current, position at
the slide and motor, and the external reaction together.

A low-cost discriminator is a single spring stop with a scale.
Repeat at the same starting gap and approach direction.
A 2.3 N request that supports about 315 to 352 g equivalent
load instead of the nominal 235 g would already affect a weak
contact. This predicts a range on the simulated stop only.
The slow test cannot recover torque ripple or friction at
reversal. Use the guarded drive test for those measurements.

## F36j–k · moving the engagement point

Keep the profiles above as the Staged baseline. Test this new
bilateral law for Middle against the same clock and geometry.

```text
s = max(0, |x| − 0.000045)
P = 2400 s + 27600 max(0, s − 0.0015)
F = −sign(x) P − 18 dx/dt
```

At the 10 mm pinion radius, the effective shaft stiffness
is 0.48 N m/rad up to the 3.60 N transition, then 6 N m/rad.
At a nominal 15 mm arm the small-angle rates of a single
active path are 2.133 and 24.533 N/mm in parallel after
2.25 mm plus 0.0675 mm play. Exact geometry and preload
still need checks. Static travel includes one side of play.

| Reaction on each jaw | Elastic travel | Relative angle | Pinion torque |
|---|---:|---:|---:|
| 1.07 N | 0.491 mm | 2.81° | 0.0214 N m |
| 2.30 N | 1.003 mm | 5.75° | 0.0460 N m |
| 3.60 N | 1.545 mm | 8.85° | 0.0720 N m |
| 31.50 N | 2.475 mm | 14.18° | 0.6300 N m |
| 36.00 N | 2.625 mm | 15.04° | 0.7200 N m |

The 36 N extension leaves 0.375 mm within the modeled
3 mm stop. Displacement at a constant peak load shortens
available travel relative to Staged. A rigid hardshell
needs a separate overload path for energy at a stop.
Verify assembly tolerance and wind-up in both senses.
The [stop comparison](../evidence/knee.md) supports the
current 100 µm scale only at the tested load, stiffness
and clearances. The selectivity of a real scale, and the
cost of the hub and scale, remain open. Test the complete
transmission before using it near dishes.

A passive bench screen can use a single spring path and
a lever with a known radius, indexed in both directions.
At 15 mm the equivalent tangential loads at 2.3 and 3.6 N
per jaw are approximately 3.07 and 4.80 N. Measure torque
from the actual perpendicular lever distance and force.
Reject early engagement, binding, failure to return through
free play, or travel above 2.90 mm equivalent before buying
the paired wrist motors. A passing unloaded template says
nothing about powered control or repeated service.

### F39a–b · estimating the two-spring cartridge

The [component screen](../evidence/hub.md) selects two round
pins, one at 14.55 mm and one at 17.90 mm. Each drives a flat
follower against one of two opposed compression springs.
Closed direction and opening direction each use separate
springs. The peripheral channels rotate with the output.
A loaded pin slides radially against each follower by up to
r(1 − cos θ). Capture a loose plunger on both sides of the
engagement point. Verify the fit before considering use.

Restrained static calibration improves the best layout
from 74/128 to 128/128 corners through ±25 µm extra travel
error but 0/128 at ±50 µm. This envelope is smaller than
the combined scale and motor uncertainties under simple
rounding. At a 10 mm radius the 25.78 µm limit is about
0.148° relative. A tighter sensor requires characterization
at each rotation, temperature and load. This is a different
test from the two forces on the idealized F36k stop.

A candidate for sensing the output is the [AS5048A](https://www.infineon.com/part/AS5048A).
Its 14-bit code corresponds to 3.83 µm at the pitch radius.
The [system specification](https://www.mouser.com/datasheet/2/588/asset_pdf_25493108-3418798.pdf#page=9)
lists 0.06° output noise and up to ±0.8° nonlinearity even
at optimum placement at 25 °C. These correspond to roughly
10 and 140 µm. Propagation is about 100 µs. Require a mapped
residual over the full motor sweep and both load directions.
The assumed dead axle obstructs a central rotating magnet.
Do not credit this part with adequate accuracy or a fit.
Compare direct load sensing and a translation scale. A
[single bare IC](https://www.digikey.com/en/products/detail/ams-osram-usa-inc/as5048a-htsp-500/3188615)
was listed at $8.30 on 2026-12-13 UTC, excluding magnet,
board and installation. The existing machine total lacks
the complete calibrated jaw.

## F39c–e · from the cartridge to the fingertips

Keep two independent 100 mm rails under a common output.
The [slide screen](../evidence/gear.md) eliminates the
short 9 mm carriage at 36 N. The long 9H meets the static
screen at 2.306 with a shorter web and a mass allowance of
128 g for two guides including blocks. This is below a
factor of three. Limit impact and measure loaded twist
before accepting the change. For the first fit, the
center of the shaft is 11.10 mm off the wrist axis,
the rack midplane at x = 99.65 mm. Use a module 1 pinion
with twenty teeth. See [clearances](../evidence/toothfit.csv)
and [planar check](../hardware/cad/rack_check.json).

The first cartridge estimates travel between the motor
and the drum. After that, each output rack can have a
different angular contact point. With assumed 20 µm
center and flank errors, the chosen fit has up to
78.03 µm of downstream clearance each way. A ruler on
the motor cannot tell which face is carrying load.
An output scale sees jaw travel but mixes mesh take-up
with spring deflection. Test that distinction dynamically,
especially on a free jaw reversing onto cloth. Measure
position on both sides of the compliant element and load
at each fingertip for the first restrained tests.

### F39f · fit release

Use the [passive model and assembly order](../hardware/cad/README.md)
for the first geometric checks. The yoke now has the 0.8 mm
relief required by the rotating plate and pins. Keep the
[old collision and mass record](../evidence/fit.md). The
two limit pins and two spring pins share the same 3 mm
diameter. Measure the follower clearance and reversal
motion on a single unpowered coupon first. Shoulder
retention, spring alignment, punch-through, water exclusion
and roller alignment need physical checks.

Use [the replacement ledger](../hardware/hand-cost.md)
for a complete price scenario. A two-stage lubricated hub
is worth pursuing only if its precision and contamination
risks survive a comparison with a simpler transmission.
Measure position before and after the spring. A removable
dry sleeve cannot substitute for sealing the drive.

### F39g–h · advancing secondary engagement

[Early 14 with wide calibration](../evidence/cell.md)
retains 14.55 and 17.90 mm pins, changes secondary
clearance to 2.133963 mm and stops at ±0.27 rad.
Leave the F39f CAD at its original stops. Do not put
a 2.134 mm gap into that drum with the old stop.
The modeled worst compression would exceed available
travel by 0.245 mm. With a shorter stop, peak modeled
load before it can still reach 56.92 N per jaw. Need
separate jam sensing and a force-limited load path.

The ±25 µm budget is only justified at four static test
loads, across both loading directions. A 2.7 N request
can produce 4.22 N. A raw 100 µm displacement scale or a
central magnet with a large angular error cannot certify
intermediate loads. Investigate direct load measurement,
off-axis rejection and failure detection on the same bench.
Keep the drive interlocks and the grip force limit local.

### F39i–j · direct normal force and stopping distance

[Direct sensing](../evidence/padsense.md) helps on the
ideal dry bench. A warm 10 kg bar misses 33/610 requests
at the stepped pad under an assumed 0.5% residual response
to other loads. A blocked approach at 15 mm/s reaches the
36 N ceiling in 5.805 ms in the worst supported case after
a 31.5 N threshold. Both statements assume ideal control
outside the modeled errors and delay. A physical delay
or inertial peak could be worse. Do not count a slower
electronic monitor as a mechanical overload release.

Retain the axial cells and the output position requirement.
Reject the [four additional bars](../hardware/pad_sense.csv).
They add a projected $92.34, 5.7 mm thickness and unsupported
moments. The 20 kg listing has a conflicting 1–10 kg drawing.
Compare a passive torque release with the tolerance needed
to transmit normal loads, and a thin flexure arrangement.
Measure off-center and shear errors before using any
force value in the control loop. Power cuts still require
positive support of the object or controlled unloading.

### F39k–l · stored rotation

[One blocked compression](../evidence/shaft_energy.md) can
exceed the spring and task limits even with instant sensing.
At 31.5 N and 15 mm/s the largest perfect-sensor M1 coast
peak is 40.76 N. Even an ideal full opposing brake gives
35.98 N and misses the 34.65 N task ceiling. Breaking the
connection removes motor inertia only in a model. A real
disconnect must retain the object, avoid uncontrolled
motor travel and handle reversal and re-engagement.

At 0.82 efficiency after a torque limiter there is no static
setting that provides 31.5 N per pad while limiting internal
load to 36 N. The low end of the allowed load still needs
±2.02% breakaway repeatability or better. Measure input
and output separately on an unpowered coupon. Evaluate
a local load path, a smaller approach velocity and force
margin before choosing a clutch. Bench measurement needs
support under the object, both directions and eccentric
pad load. The modeled forces give no human exposure limit.

### F39m · follower orientation

A 1 × 4.8 × 4.88 mm shoe can turn in the 5.30 mm closed
depth. A 1.5 × 4.8 × 5.18 mm shoe stops the two planar turns
with 70 and 90 µm minimum total sliding gaps at the selected
±15 µm part allowance. Use the 1.80 and 2.15 mm inner lips
in the next Early geometry. [Screen](../evidence/follower.md)
and [free fit kit](../hardware/cad/strip.md). The spring
seat mismatch still reaches ±45 µm along the track. Treat
the shoulder engagement and the beginning of transmitted
force as two measurements. Preserve the original fit CAD
and postpone any powered build.

### F39n · measure the coil inside the seat

[Observed model sensitivity](../evidence/seats.md) to a
short seat reaches a 2.64 N equivalent load step at the
second pin with ±100 µm assumed free length error. Reject
an uncontrolled seat. Try the fitted range 0–45 µm free
of preload on both sides. Require actual measured onset
in each direction, shim access and remaining wall stock.
The four-load pass leaves less than 1 µm to the assumed
position error. The response between loads misses 173 of
610 requests. A physical wrist needs a wider load margin
and independent overload protection.

### F41a · separate the two stops

The [new assembly](../evidence/early_fit.md) clears the
nine geometric checks. The 6.0344 mm half-window sets
a nominal 0.270 rad limit. Match it to the 14.55 and
17.90 mm pins, both new shoulders and all four 5.18 mm
followers. Retain 0.20 mm under the lid. Neither a part
from the old cartridge nor the modeled limit of 47.50 N
per jaw is acceptable as load protection. Carry forward
the 56.92 N uncertainty case. The central shaft occupies
the desired axis for sensing. Check access, eccentricity,
independent overload protection and assembly order before
making any loaded recommendation.

### F39z · measured rate intervals

[The first rate rectangle](../evidence/ratewindow.md)
allows a maximum measurement uncertainty of ±0.056 N/mm
and ±0.4595 N/mm at the primary and secondary midpoints.
Reduce each by the absolute displacement of the reading
from the midpoint. Hold this rule for both polarities.
Spring rates need separate repeated estimates over the
loaded stroke, including fixture compliance and hysteresis.
No stock yield has been measured. Keep nominal free play
in the drawing as one reference within the wider rule.

### F41b–c · read spring twist across the obstruction

Keep the [first reader boards](../hardware/cad/optical.json)
as failures. The [revised supports](../hardware/cad/readers.md)
pass nine poses and leave at least 0.60 mm around
the sensor bodies. The upper board is just 0.10 mm
inside the palm envelope. Packaging, wiring, rotating
film retention and splash protection are open.

At the chosen ten periods, the [simulated optical
budget](../evidence/opposed.md) depends on cancellation
between opposite sides, a measured zero and synchronous
acquisition. Preserve the separate motor angle reading.
Reject an invalid channel, a missed update or a bad zero
before estimating spring force. Calibrate stroke to load
in both directions separately. The estimate cannot
replace passive containment or a direct normal-load
measurement. No robot controller is using this sensor.
[Full cost impact](../hardware/readout.md) is adverse.

### F41d · provisional target selection

[The printed pattern screen](../evidence/read_pattern.md)
rejects simple stripes and the 600 dpi halftone. A
1,200 dpi screen survives nine nominal and decenter
settings under assumed optics, but fails three shifted
board tests. Keep the tabs mechanically linked where
possible, calibrate only after assembly, test drift and
check each channel. Combined amplitude accepts most
samples of a simulated obscured reader. Never rely on
a paper target for load limiting. The [passive kit
generator](../scripts/print_cards.py) is for visual
registration checks only.
