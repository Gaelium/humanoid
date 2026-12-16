# cxcloth05 · The pad closes past an almost stationary cuff

**The opposing finger never registered a top load in either control.**
The inboard finger moved over 18 mm while the observed patch moved
less than 0.00165 mm between the two available material observations.
Both simulated pickups still failed. The evidence supports studying
contact coverage and earlier engagement before choosing either hand.

## What the replay recovers

The [registered procedure](protocol05.md) and [code](reaction.py)
were frozen at `131d7cb063e462ff4f6e7f5ae16270da4492504f`. Both cases
ran at `85771424b3a507ff13c5a3127aa9bf8fce4fd4cc`. The two complete
4 mm [pilelift controls](../evidence/runs/pilelift.0000.jsonl)
originated at `571035aa28a031a524d1b057d56d8bd48e84223e` and were
read from checkpoint `0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`.

Each replay reproduced the exact saved 17.75 s rigid state after
71,001 rigid steps, including 33,482 recorded reaction exchanges.
Both passed all room, chart, asset, orientation, event and initial
state checks. Errors against the 89 public pose observations were
below 0.00050 mm per component. All 168 public jaw observations
agreed to recorded precision. This authenticates the trajectory on
which the original moving cloth acted. The cloth motion itself was
not independently simulated.

| Recorded quantity | [R2](results/cxcloth05_0.json) | [R8](results/cxcloth05_1.json) |
|---|---:|---:|
| First pad-to-pad contact, s | 11.44450 | 11.44450 |
| Inboard first >0.001 N, s | 10.31450 | 10.31100 |
| Inboard peak top normal, N | 0.03618 | 0.03836 |
| Inboard impulse on top, N·s | 0.006836 | 0.011122 |
| Inboard positive ticks | 2,084/5,698 | 2,861/5,698 |
| Outboard positive ticks | 0/5,698 | 0/5,698 |
| Bilateral ≥0.05 N in final 120 ms | 0/480 | 0/480 |
| Original acquisition gate at 200 Hz | 0/24 | 0/24 |
| Lower-article peak normal, N | 0 | 0 |
| Lower-article peak lift, mm | 0.15433 | 0.15433 |

The 4 kHz observations average 60 cloth substeps each. The primary
window starts at Touch, 10.02 s, and ends just before first mapped
pad contact. All earlier 2,561 exchanges were unloaded. The 200 Hz
monitor backdated its sustained collision to 11.44 s in both cases.
Neither control carried a recorded top load on either finger in the
last 120 ms before Lift. The original collision, acquisition,
bilateral support, lift and slip failures remain in the record.

## Separating geometric access from intermittent force

The full attitude measurement changes the upright estimate by under
0.00066 mm. The largest end-to-end height change is 0.00044 mm. Tilt
therefore cannot account for the roughly quarter-millimetre loss of
the intended vertical overlap in the [earlier estimate](results04.md).

| Nominal stationary top at 9 mm | R2 | R8 |
|---|---:|---:|
| Maximum inboard overlap witness, mm | 0.01295 | 0.01297 |
| Inboard overlap during closure | 4,978/4,978 | 4,978/4,978 |
| Best outboard overlap upper bound, mm | −0.04908 | −2.02858 |
| Possible outboard overlap during closure | 0/4,978 | 0/4,978 |
| Outboard center x at first 4 mm gap, mm | −2.86171 | −8.86038 |
| Inboard center x at first 4 mm gap, mm | 5.13296 | 11.13438 |

The outboard nose misses even the bounding rectangle around a level
sock in every closing tick. Its nearest shortfall is smaller for R2.
A moving or wrinkled edge could still enter the pinch. On the inboard
side, geometric overlap stays positive against the ideal plane, yet
both recorded normals are zero at the first sampled 8, 4 and 0 mm
openings. The zero-opening sample includes the first pad contact.
A small pressure band can fit between the sampled material sites.
The real local height can also change during loading. Distinguish
these mechanisms using the same moving poses on a fixed, measured
surface before modifying the coupled integrator.

## Material endpoints and decision

At 9.55 s the 47 selected IDs spanned 30.32 mm of the cuff width
and the first 15.90 mm along the article. Their midsurface elevations
were 6.99831–6.99906 mm. Recovering those IDs at Lift, 11.8 s, gives
the following displacements.

| Endpoint measure | R2 | R8 |
|---|---:|---:|
| Inboard travel toward closure, mm | 18.0841 | 18.0829 |
| Inboard axis passed across IDs | 36/47 | 15/47 |
| Outboard axis passed across IDs | 0/47 | 0/47 |
| Median motion into article, mm | −0.001501 | −0.001495 |
| 90th percentile displacement, mm | 0.001579 | 0.001609 |
| Maximum displacement, mm | 0.001610 | 0.001643 |

These are numerical results on one layout. Submicrometre differences
between columns carry no physical ranking. The near-hand patch
remained nearly stationary at the endpoints under the registered
criterion. Both inboard fingers swept across material IDs and both
outboard fingers lacked a resolved touch. Selection at Lift can omit
material pushed out of that neighborhood. Motion away and back,
sliding speed and the identity of individual loaded sites remain
unmeasured. Preserve the original aim alongside any candidate until
those mechanisms and lower-layer disturbance are checked. No
generalization claim or new robot credit follows from these two
replays.

## Cost and reproduction

The [local procedure](protocol05.md#local-reproduction) requires
the original simulation journals. The published JSON summaries
contain their hashes. Use the [thermal launcher](../cx/cool.py)
by inserting `cx.cool` after `-m` before `cxcloth.reaction`. One CPU
core ran each case in sequence. R2 and R8 took 13.54 and 18.71 s
inside the replay process with 136,104 and 136,528 KiB peak RSS.
The outer launcher sampled package peaks of 74 and 85 °C and suspended
the runs for 0.10 and 5.21 s respectively. Its higher-rate observations
supplement the inner guard values in the JSON. No GPU, physical work
or intervention. All original archives and generated pose arrays
remain local.
