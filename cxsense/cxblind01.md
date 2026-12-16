# cxblind01 · A hidden mug loop can matter less than a common grasp

Three of eight matched loop pairs met the full invisibility criterion
on two right exposures. The opposite view recovered the handle direction
on three of the six hidden signs and yielded two clear open-grip
proposals. A body-directed fallback cleared **four** hidden signs
without observing the handle. A command that fits the body can serve
both signs, even when their headings differ by 36°. No purchase or
dynamic follow-up is supported by the registered gate.

## Optical evidence

Each entry gives the two raw visible loop pixel counts (−18°, +18°)
on the right then the left. Hidden requires zero on the right with
matching ideal depth and identical noisy observations for each of the
two right exposures. R2 uses fresh noise.

| Layout | Stock R | Stock L | Lower R | Lower L | Hidden lower | UV clears stock / lower |
|---|---:|---:|---:|---:|---|---|
| Table | 30,30 | 10,0 | 6,8 | 2,0 | no | ± / neither |
| Bench | 9,8 | 10,105 | 0,0 | 2,56 | yes | + / + |
| Counter | 6,6 | 4,122 | 0,0 | 0,68 | yes | + / + |
| Bar | 7,6 | 9,129 | 0,0 | 0,55 | yes | neither / neither |

Both lower bench and counter passes also cleared the other sign when
the exact same joints were tested. No direction was inferred on the
hidden negative signs. On the lower bar the positive direction was
correct within 2.61° but yielded no proposal. All 32 casts agreed
with CPU 4.1 on the specified optical checks. Maximum depth difference
was below 6.37 × 10⁻¹³ m. Timings sum to 11,283 ms for CPU and 122 ms
for CUDA. The intervals include thermal holds. The renderer took 14.296 s
under supervision, with 7.884 s suspended, 160 MiB peak worker allocation,
7,075 MiB minimum free and 47 °C GPU peak.

## Decision and limitations

| Method | Accepted / 16 | Target / 16 | Proposed | Clear | Hidden target / 6 | Hidden clear / 6 |
|---|---:|---:|---:|---:|---:|---:|
| S | 16 | 8 | 12 | 11 | 3 | 4 |
| U0 axis | 16 | 8 | 12 | 11 | 3 | 4 |
| U stem | 2 | 2 | 2 | 2 | 0 | 0 |
| UT repeat | 2 | 2 | 2 | 2 | 0 | 0 |
| UV opposite view | 8 | 8 | 6 | 6 | 3 | 2 |
| C body assumption | 16 | 2 | 12 | 12 | 0 | 4 |

UT and UV each requested 14 extra frames. UV gained four clear
proposals over UT and lost none, including two gains on hidden signs.
Compared with C it gained none and lost six, including two on hidden
signs. No sign had a qualifying gain against both controls. C accepted
14 inaccurate estimates. It cannot serve as a heading estimator.
Investigate a robust command across an explicit range of possible
loop poses. Keep refusals when a task needs an observed heading.

The [paired protocol](blind_protocol.md), [summary](cxblind01.json)
and [all 96 rows](cxblind01.csv) separate image generation on modern
CUDA from the frozen Fable open-grip and stow checks on 3.3.7. Use
`bash cx/gpu.sh blind` then the original host guard with
`cxsense.blind score`, `report` and `csv` at
`8633341a48540c6301f39c2fcc15ea10e0b7f0c2`. These synthetic loops
share four layouts, so frequencies do not describe ordinary homes.
No trajectory, closing, carrying, compliance or purchase decision was
tested.
