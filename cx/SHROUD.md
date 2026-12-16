# cxcase04 · Fit the cover to the drive

K was rejected. Its widened yaw guard created three new penetrations
against wall returns during drawer or cupboard motions. Test whether
the rear corners matter. The [fit check](CHANNEL.md) leaves 26.8 mm from the rear
of the guard to the motor. Test the cheapest change, reducing that
unused length without moving a shaft or thinning the side cover.
This is a follow-up on disclosed development observations.

## Fixed primary and sensitivity checks

Keep K's beam, belt volume, motor and gear positions. Retain all
other components and all nominal K assumptions. Coordinates use
millimetres in the forearm frame. A nominal 3 mm reserve around
the bounding motor and gear solids is a screening assumption.
Test complete envelopes. Do not omit the wider pinion tips.

| Label | Enclosing box from x to x | Outside y | Outside z | Rear motor reserve |
|---|---|---|---|---:|
| K, rejected control | 63 to 157 | ±62 | 45 to 123 | 26.8 |
| L, primary | 76 to 157 | ±62 | 45 to 123 | 13.8 |
| long | 71 to 157 | ±62 | 45 to 123 | 18.8 |
| short | 81 to 157 | ±62 | 45 to 123 | 8.8 |
| step | 76 to 157 with wider top at 102 to 148 | ±56, ±62 at top | 45 to 123, top 105 to 123 | 13.8 |

L retains roughly half of the modeled K rear space. No verification
of plug and bend space, sealing, cover attachments, bearings, motor
airflow or tooth capacity. Reject even a nominal cover if any
assigned solid has <3 mm edge distance in its cover. The complete
new envelope must fit inside the rejected K box. For the step,
the center cover contains the wheel, while the extended cover
contains the two pinions. Use the union for wall screening.
The ±5 mm alternatives and top step diagnose sensitivity. Do not
substitute a better diagnostic for the fixed L result.

## Tests before consideration of motion

Replay the same [135 selected routes](CASE02.md) and preserve
the [C, J and K observations](results/cxcase03_full.json). Check
every original nearest time, part and wall, and minima within
10⁻⁷ mm. Use the same upright separating planes, 147,056 pairs,
all individual poses, eight alternating timed CPU and CUDA pairs,
identical signs at zero and 4 mm including near ties, exact repeats
per device and ≤10⁻⁹ m error. Reject any clearance reduction
against K exceeding 10⁻⁷ mm. Record K-relative data on all 35
witnesses and any other baseline K minimum below 4 mm, plus all
applicable and inapplicable counts. No task credit is awarded.

Apply the unchanged K motion gate to L. Require ≥18 original
witnesses crossing 4 mm versus C, at most two lost thresholds
among original gains and no added penetrations versus J.
Additionally require at least the 33 clearances J reached on the
witnesses. Investigate remaining beam and packaging issues even
if L passes. A later motion experiment must separately verify the
compiled body, actuator reactions and all contacts. No basis here
for removing material from any real robot.

Run `tests.test_cx_shroud` on the guarded host, then
`bash cx/gpu.sh shroud` with the frozen input panel present. Verify
the fresh `.local/cxjobs/cxcase04/full.json`. No reserved layouts
or additional design search are involved.
