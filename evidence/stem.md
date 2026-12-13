# Give the fingertips another 4 mm

[36 runs](stem.csv) · [Prior full regression](loaded.md) · [Fingertip design](../design/gripper.md)

![Unloading with longer fingertips](figures/stem.svg)

## F37a · one unload from an assisted dishwasher

All twelve 151 mm controls reproduce the MJCF, measurements,
prior flags and event times in F34j. We record extra distance
bounds without modifying the dynamics. The six margin failures
also have an upper bound below 2 mm. None has measured guide
force. A near miss can be repeatable even if contact is absent.

Extend each 24 mm stem at unchanged cross section. Keep
8 mm overlap with its pad. Each extra 4 mm adds 7.33 g
per slide, 29.33 g over both hands. The table shows the
extra static pitch moment per horizontal hand excluding the
object. The simulated arm also carries that object, whose
grasp is farther from the wrist. Keep the same dish, surface,
guide, drive, spring, load limits and motion targets.

| Face | Reach mm | Pass | Minimum lower mm | Worst slip mm | Lowest P05 | Peak duty | Slowest s | Added pitch N m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Full | 151 | 4/6 | 0.148 | 1.313 | 4.102 | 0.5491 | 136.535 | 0.0000 |
| Full | 155 | 6/6 | 6.629 | 1.101 | 4.073 | 0.5510 | 136.365 | 0.0241 |
| Full | 159 | 6/6 | 4.222 | 1.297 | 4.078 | 0.5525 | 136.595 | 0.0488 |
| Step | 151 | 2/6 | 0.602 | 5.569 | 3.926 | 0.5488 | 136.395 | 0.0000 |
| Step | 155 | 6/6 | 4.624 | 6.372 | 3.945 | 0.5507 | 136.545 | 0.0241 |
| Step | 159 | 6/6 | 6.431 | 3.579 | 3.965 | 0.5522 | 136.595 | 0.0488 |

Both faces qualify at 155 mm for this first screen.
Choose the shortest passing option for the next task matrix.
The 159 mm variant reduced peak slip on the stepped hand.
Retain it as a comparison. More reach does not always improve
the minimum gap. The closest instant can move by about 15 s
as the trajectory changes. Verify on a second seed, the reverse
transfer, the loaded cleaning tools and cloth before machining.

## What was measured

The CSV gives the original bound at 200 Hz and the interval
at every integration step of the plate transfer. For each
observed pose a separating plane bounds the distance below.
A point in the moving guide and a point in the plate bound
it above. Minimize over samples on each side. The raw record
preserves the transform and closest point pair. Rechecking
the logged frame allows 0.0002 mm in the shapes for rounding
of the unit vector. The maximum computed interval width is
9.321 µm across 3,398,400 samples.
This constrains only the discretized trajectory. Housing play,
flex, printed geometry and motion between steps remain open.

| Prior case | Mode | Face | Motor | Lower to upper at 151 mm | At 155 mm | At 159 mm |
|---:|---|---|---|---:|---:|---:|
| 132 | M | Full | M1 | 7.1348–7.1441 | 7.4715–7.4729 | 9.1069–9.1134 |
| 133 | M | Full | M6 | 3.5581–3.5664 | 7.4984–7.5051 | 10.4527–10.4603 |
| 134 | M | Step | M1 | 6.9181–6.9265 | 7.4630–7.4631 | 9.0708–9.0709 |
| 135 | M | Step | M6 | 5.9901–5.9901 | 7.4599–7.4599 | 7.8708–7.8708 |
| 136 | E | Full | M1 | 3.1826–3.1826 | 6.9141–6.9220 | 5.2766–5.2775 |
| 137 | E | Full | M6 | 0.1484–0.1550 | 8.0140–8.0223 | 7.5144–7.5144 |
| 138 | E | Step | M1 | 0.8132–0.8194 | 7.3982–7.4033 | 6.9312–6.9313 |
| 139 | E | Step | M6 | 0.6018–0.6080 | 4.6240–4.6246 | 6.4309–6.4309 |
| 140 | A | Full | M1 | 2.8189–2.8195 | 6.6287–6.6373 | 4.2215–4.2230 |
| 141 | A | Full | M6 | 0.2907–0.2970 | 7.9293–7.9380 | 7.0925–7.0925 |
| 142 | A | Step | M1 | 1.0926–1.0988 | 7.8301–7.8354 | 6.7574–6.7574 |
| 143 | A | Step | M6 | 0.8485–0.8546 | 4.9825–4.9830 | 6.8034–6.8035 |

No evidence of generalization follows from one object and
one rack layout. Rebuild with `python -m scripts.stem_report`.
A process termination kept all unfinished attempts as separate
records and the resumed cases used the original code snapshot.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [stempilot](configs/stempilot.json) | [1](runs/stempilot.0000.jsonl) · [2](runs/stempilot.0001.jsonl) · [3](runs/stempilot.0002.jsonl) | 36 | 30 | 0 | 14 |
