# Twin with reduced stepper drives · R1

Use the belt-reduced pair on each arm as the working build. Replacing all
four with CAN joints costs another $337.56 in the [estimate](../hardware/BOM.md).
[Results](../evidence/drives.md) give each option nine nominal analytical passes.
CAN reduces modeled stress rack error from 9.38 to 5.0 mm. Its advantage does
not remove the need for endpoint feedback, adequate grip or safe contact.
The common low-cost wrist, not the elbow, sets the 15 N dynamic roll limit.
The belt option regained that pass by using the right hand higher and by
reducing speed. Neither variant passed the 40 N stroke.

## Provisional hardware inputs · checked 2026-12-12

* The [23HE30](https://www.omc-stepperonline.com/e-series-nema-23-bipolar-1-8deg-1-9nm-269oz-in-2-8a-3-2v-57x57x76mm-4-wires-23he30-2804s)
  listing mixes 1.85 and 2 N m holding values. The model assumes 0.80 N m
  sustainable, 1.2 N m transient at up to 172 rpm under actual bus voltage.
  These must be verified as a pair on a dynamometer. Two 3M stages, 16/48
  and 18/60, give 10:1 nominal and 0.85 combined efficiency assumed. This
  yields 6.8/10.2 N m at 1.8 rad/s. Output encoders and pretension are
  essential. Static play proxy 3.5 mrad. Wheel reduction is 4:1.
* [DM4340P](https://www.seeedstudio.com/DM4340P-Actuator-p-6663.html)
  lists 9 N m at 36 rpm with 27 N m peak. Model uses 8.1/16 N m and
  2.5–3 rad/s, including derating. Use the [actual manual p. 4](https://doc.switch-science.com/media/files/5e033168-99f1-4d2d-b758-e03192a1f071.pdf)
  if building that alternative. The seller's 2D link resolves to a 4310.
  The 4340P has 57 mm body diameter and 56.5 mm nominal depth, front
  housing 6 × M3 on 50 mm PCD (5 mm hole depth), output 6 × M3 on 27 mm
  PCD (6 mm depth). Check boss, connector and hole depths against the exact
  unit before making plates. Do not assume its bearing moment rating.
* [ST3215 12 V](https://docs.waveshare.com/ST3215_Servo) lists 10 kgf cm
  rated load (0.981 N m), 30 kgf cm stall and 0.222 s/60° no-load speed.
  Model two per wrist axis with shared direct yaw/roll effort of 1.54 N m
  continuous, 4 N m short pulse. Use 5:3 pitch reduction at 90% for 2.30
  N m modeled duty, limit pitch to ±1.83 rad. Use one more per hand with
  opposed racks and 10 mm pitch radius. Two 36 N fingers require 0.88 N m
  at 82% efficiency. A 54 mm stroke needs 309° travel. The design has no
  evidence of full squeeze life. Test current, saturation and heat with
  preload. Use mechanical guides to take side loads.
* [Braked lift motor](https://www.omc-stepperonline.com/nema-23-stepper-motor-2-0nm-283-22oz-in-with-24v-4-5w-electromagnetic-brake-23hs30-5004d-b280)
  uses a [DM542T](https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t)
  below motor rated current. Hypothesize 0.70/1.0 N m with 2:1 reduction,
  0.85 efficiency and a 20 tooth 5M lift pulley. Limit to 74/106 N and
  180 mm/s. A 1.8 kg enclosed steel weight runs in opposition to each
  carriage on a separate line. MuJoCo uses two sliding masses and a
  compliant equal-and-opposite constraint, valid only with taut cable.
  No holding-torque rating substitutes for a loaded motion test.
* Gravity, friction, inertia, limits and sample rates are active. Costs,
  stiffness, speed caps, compliance, angular play, control dynamics, loaded
  torque and modeled masses in [machine.py](../robot/machine.py) are inputs.
  A static effort clip misses current slew, motor driver dead time, structural
  resonance, backlash inside multistage joints and voltage sag. Do not transfer
  the nominal 43 kg model results to this heavier machine without replay.

## F3 feedback assumptions

The relative marker channel is an observation model at 30 Hz, measured
before the hand stops. The controller estimates load-dependent error from
the timestamped reference minus delayed wrist observation and clips the
correction. No force estimate in the held-out condition. Pose relative to
the rack must be visible despite occlusion. The supplied camera's resolution,
intrinsics, range, viewing angle and marker fit are unknown. The other
feedback term in F3a uses a known fraction of an external wrench and serves
only as a diagnostic. Drive-internal joint feedback remains ideal aside from
play, home offsets and the modeled dynamics. Neither test demonstrates
dropping a plate safely or actual camera precision.

R1.1 adds the [spring-applied retention concept](stops.md) after the
unpowered swing and coast tests. The original $2,481 number excludes it.
The [current one-build estimate](../hardware/BOM.md) includes it.

## R1.4 · wrist load review, 2026-12-13 UTC

[Measured simulation limits](../evidence/wrist.md). With the 155 mm
hand all 24 selected mop motions clip the pitch drive on the
upper hand as it parks. Requested torque peaks at 5.335 N m
versus an installed 4.927 N m. The 12 stick vacuum motions
stay below the joint cap. During the turn, a 60% motor share
would require up to 2.301 N m for roll at the assumed 90%
transmission efficiency. The heaviest motor can carry at most
52.16% of that peak under the 2 N m screen. All 36 pass the
electrical envelope under equal sharing. Eight transition
mop motions also exceed a voltage fraction of 0.79 on upper
yaw at 19.24 s with uneven sharing. None exceeds 1.

This is sufficient to withhold a paired-drive recommendation.
Retain the bench test in [pendulum](pendulum.md). Prioritize
the 5/3 pitch path and direct roll. Measure the torque split
over both senses of approach with one representative load.
A single unloaded positioning test cannot resolve this.
Compare the paired armature and drag first, then change the
ratio or torque path. Check the travel budget before increasing
a reduction. Minimize sustained downforce on return while
maintaining floor contact and trigger behavior.

## F38b–c · what both wrists must deliver

[Gear and timing data](../evidence/plant.md). Changing
only motor inertia and passive drag raises worst upper pitch
demand from the known-state reference to 5.647 N m and
the longest total axis clip to 1.173 s. The working ratios
are 44/36 yaw, 44/20 pitch and 44/34 roll, driven teeth first.
The center distances are 40, 32 and 39 mm for module 1 gears.
Index pitch at 0.40 rad and preserve ±(π − 0.05) rad at the
motor. Confirm the positive quarter turn under load. Gear and
pinion are represented explicitly for pitch. The enclosed
yaw and roll packages still require a fit check at these sizes.

Using 1.40 times the previous stroke duration clears the
36 selected assisted stand checks. Vacuum A and E barely pass.
On E case 30 the lower yaw requests 3.5379 N m against an
installed limit of 3.5572 N m. Just 0.54% of joint capacity
remains there. The ideal loop leaves 0.185 rad of motor
command range across the selection. Include manufacturing,
joint play and real current control before assigning a
mechanical margin. The direct unloaded test at just one
speed is insufficient. Test at both vacuum turn and mop
speed with a load cell on each drive path.

### F38d · feedback clock

[Held PWM](../evidence/pwm.md) reproduced all 12 control
outcomes at the integration clock. At 5 ms with quantization
all 36 M/E/A checks passed. The least joint reserve at 4 kHz
is 0.0597 N m at 23.87 s of the vacuum turn. The greatest
peak difference after halving the integration step is 0.0702
N m across the known-state cases. Those occur on different
trials. Record the actual shaft position, phase delay, voltage
and current in both directions before relying on this reserve.

Allow for at least 1.805 A at one armature and a modeled
9.378 A absolute simultaneous sum at 5 ms. Neither predicts
battery demand. A continuous RMS below 0.9 A can conceal
bursts over rating. Measure controller cutback, temperature,
gear settling, mismatch and bus timing with paired motors.
Keep power available for the other axes and stop circuit.

### Valve approach

[Valve timing](../evidence/valve.md) reveals a speed limit
on the unloaded A wrist. Six of 24 early commands exceeded
the voltage ceiling despite more than 2.57 N m of estimated
minimum joint reserve. Keep the revised 2.30 s approach,
including the local timing check with both motor buses.
Recheck if a wand or sponge adds inertia or prevents using
this approach. A software cap cannot prove usable motor
speed, current margin or thermal duty.

### Wire timing for the next build model

Use [three independent serial buses](../evidence/wire.md)
as a trial configuration with a local timer. Give each
six-motor wrist 2 ms from start of polls to applied command
every 5 ms. Group two jaw motors separately at 1 ms. A reads
at zero, B at 250 µs and both apply at 750 µs. Use measured
turnaround and sensor latency before specifying the actual
bridge. The modeled margin in the vacuum turn is only
0.0629 N m. The jaw regulator reaches 79% even on passing
motions. Test response, heat, cable length, stale reads,
brownout behavior and clock jitter on the loaded hand before
free operation. No UART or device was opened for these tests.

### F38e · transfer of the sampled drive

[240 paired starts](../evidence/transfer.md) set two limiting
conditions. Require the proposed 155 mm wrist to reverse in
a floor turn with only 0.0597 N m modeled reserve, and avoid
clipping even in an unloaded valve turn. The latter failed
six times at the initial timing. Retain F38f's earlier
free-arm approach. Neither a larger jaw nor a higher wrist
current limit follows from that result. Peak absolute current
summed across wrist motors was 9.378 A. Converting this to
pack current or driver temperature requires PWM, regeneration,
quiescent loads, wiring drops and a measured duty cycle.

For the next jaw test preserve the 36 N per-side design case.
A 35.77 N spring peak leaves little allowance for uncertainty.
Check travel and play with the lower-force laundry stage as
well. Cross-check any replacement on the wet plate, whose
drift approaches its limit even when the drive passes.
