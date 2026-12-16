# cxcloth11 · Inspecting material between the finger ends

**The supported cuff stayed below the opening in the R2 control.**
The [registered test](protocol11.md) and [reader](gather.py) at
`9f50c0d0e11c519fb8663a80b597b7903a3cdd18` process existing
[cxcloth09](results09.md) records. The first observation comes from
the saved, independently authenticated Grip diagnostic. Its parent
worker was killed after saving. Retain the supervisor failure.

| Prefix | Open frames | At least 4 mm opening | Occupied prism | Highest z, mm | Highest rise, mm | Center area, mm² | Raised area, mm² | Combined |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [nodes2](results/cxcloth11_nodes2.json) | 32/40 | 28/40 | 32/40 | −3.986 | 0.00179 | 0 | 0 | 0/40 |
| [stagger2](results/cxcloth11_stagger2.json) | 32/40 | 28/40 | 32/40 | −3.987 | 0.00085 | 0 | 0 | 0/40 |

In the original control, all 32 open observations contained part of the top within the plan
footprint between the two noses. The highest of those points still
lay 3.986 mm below their center plane. The largest rise from the
9.56 s reference was below 0.002 mm. No clipped triangle reached
the center plane. A 16 mm² patch with at least 2 mm rise therefore
never formed at the sampled instants. Outboard top and lower loads
were absent. At first Lift, the measured signed gap was −0.00191 mm,
consistent with rigid contact. This is a closed opening for the
diagnostic. It does not establish material penetration.

The first CPU check verified all 296 display slots and took 1.65 s
including 0.05 s of rests, with a 70 °C package peak. No new
simulation or rendering ran. The material chart preserves upright
fold area and includes partially intersected triangles. Measurement
uses stored single-precision world coordinates, and the very small
rise is descriptive. The stronger result is the several-millimetre
clearance below the center plane. A shorter transient, soft compressed
edge or partial wrap below that plane remains possible. Frames share
one trajectory. Use the [original acquisition score](results09.md)
for success and the [registered commands](protocol11.md#controls-and-reproduction)
for reproduction. The second observation uses matched stagger12
integration with unchanged geometry and commands.

A [geometric estimate](engagement.md) distinguishes the 7 mm surface
opening from the 11 or 23 mm separation between pressure centers at
nominal outboard alignment. It suggests a conditional earlier-aim
study if the paired pressure and depth changes fail to gather material.

## Matched stagger12 check

The [second area measurement](results/cxcloth11_stagger2.json)
confirmed the same 32 occupied open samples and zero raised patches.
At first Lift the inboard pad still exerted 11.13 mN on the top,
while the outboard and lower reactions were zero and the opening
was closed. Both [sampled geometry](results09.md) and [reaction
direction](results12.md) remain consistent with sliding over a
supported top. This check ran at `9d4229c` and took 1.87 s including
0.20 s rest, with 75 °C peak CPU package temperature.
