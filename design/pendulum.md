# Jaw actuator evidence and limits

## Which hardware was measured?

The [public 12 V Feetech STS3215 release](https://github.com/T-K-233/bam/releases/tag/sts3215-12v-bam-data-v1)
records 97 encoder logs on a third-party pendulum bench. The
reported firmware is 3.10. Our proposed part is sold as the
[Waveshare ST3215](https://docs.waveshare.com/ST3215_Servo).
Its housing, firmware, exact motor, regulator, production spread,
gear wear and data filtering still need checking. No physical
robot or physical jaw test has been conducted for this project.
[Agreement and transfer results](../evidence/pendulum.md).

Run `python -m robot.motor_data` once with network access. A
3,804,200 byte ZIP stays in `.local/references`. Verify the whole
archive with [the pinned SHA-256](../robot/motor_data.py) and
each sorted JSON member with the digest in the run record. No
raw readings, address or file locations from the source bench
are needed in Git. Use `python -m scripts.pendulum_trials` to
check the registered inputs and reproduce the three weak fits.
The working equations are in [pendulum.py](../robot/pendulum.py).

## What the fit can establish

The [BAM project](https://bam.readthedocs.io/en/latest/usage/actuators.html)
provides actuator identification. Sources for our independent
replay are the [simple model](https://github.com/Rhoban/bam/blob/a3d02daa3d97c0af5736bc9f47b3209537db7141/bam/params/feetech_sts3215_12V/m1.json),
[load-dependent model](https://github.com/Rhoban/bam/blob/a3d02daa3d97c0af5736bc9f47b3209537db7141/bam/params/feetech_sts3215_12V/m6.json)
and [actuator conventions](https://github.com/Rhoban/bam/blob/a3d02daa3d97c0af5736bc9f47b3209537db7141/bam/feetech/actuator.py).
The published fits already used the data. Only the separate 100 mm
angle fit excludes the longer arm from coefficient estimation.
No test estimates between-unit variation.

For tip mass m, rod mass h and length L, integrate a forward
momentum balance including gravity −9.81 L (m + h/2) sin(θ + δ)
and external inertia (m + h/3) L². Initialize angle and speed at
the first sample. Hold logged setpoints. Apply viscous and
electrical damping implicitly and project the remaining impulse
through dry friction. Compare predicted angle to each timestamp.
The disabled model drops electrical damping, so regeneration or
firmware-dependent braking would bias the fitted parameters.
The observed speed is itself an estimated encoder signal.

As a check using only angles after release, integrate the moment
balance against a raised cosine on sliding 120 ms windows. Move
both derivatives of angle onto the weight by integration by parts.
The boundary terms vanish. Fit J, dry loss and viscous loss with
nonnegative least squares. This assumes one direction within each
selected window. Shared windows and a single apparatus preclude
using the row count as independent sample size. The initial-tilt
offset materially changes the long-horizon resting angle.

## What this means at a 10 mm rack radius

For two equal slider speeds v = Rω, match kinetic energies
Jω²/2 = 2 m v²/2. M1 implies 140 kg of apparent inertia per side
and M6 gives 117 kg. These are reflected inertia values seen at
the rack. They do not add to chassis mass. A 1.07 N approach
requires approximately 0.026 N m before gearbox drag, below
the 0.149–0.200 N m dry torque estimates. The earlier motor
model represented only 40 g of reflected inertia per side.

Use rated, stall and no-load data as separate design inputs in
[drives](drives.md). The published fit can predict transient
efforts beyond catalogue stall. Keep its inertia and friction
as alternatives while imposing the conservative voltage envelope.
The [generic register map](https://docs.waveshare.com/Memory_Map_Explanation/ST_Servo_Memory_Map_Explanation)
does not establish the actual internal sampling period, velocity
filtering, stiffness, latency, current ceiling or thermal protection.
The proposed 1 ms position loop is a hypothesis requiring a
direct measurement on the exact part and bus. The [switch
comparison](../paper/experiments.md) retains both plants.

## Cheapest discriminating check before fabrication

First borrow one specified 12 V unit if possible. Compare measured
angle, command and timing against one light and one heavy guarded
pendulum release with known lengths, mass, rod inertia and encoder
zero. Measure the effective breakaway torque in each direction.
Use only rated mounts, constrained travel, a capture enclosure
and supervised power isolation in any later authorized trial.
Stop on fixture motion, abnormal heat, noise, unexpected current,
lost feedback or a limit excursion. Repeatability across reversals
matters more than a single trace. Then use a short paired rack
and scales or a load cell to measure the staged hand’s 1.07 N
approach, 31.5 N hold, overshoot, hysteresis, backdrive and release.
Record supply and winding temperature proxy separately. Do not
commit to a full arm on agreement with this pendulum alone.
