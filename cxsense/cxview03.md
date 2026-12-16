# cxview03 · A better view at dusk still needs a motion check

On the native 3.3.7 optical benchmark, adding the opposite post to a
two-exposure right camera increased complete scene estimates at dusk
from **27 to 35 of 75**. Nine gains and one loss gave +10.67 percentage
points [1.33, 21.33].
No robot executed a grasp. The panel reuses the public G8 development
requests. Check the [independent runtime](paircast_protocol.md)
because the legacy renderer can omit nearby geometry.

## Correct scenes / accepted wrong scenes

| Profile | Requests | Right H | Temporal T | Two posts V | Temporal plus left TV |
|---|---:|---:|---:|---:|---:|
| Nominal | 75 | 70 / 2 | 68 / 2 | 72 / 0 | 70 / 0 |
| Drift | 75 | 70 / 2 | 70 / 2 | 73 / 0 | 73 / 0 |
| Dusk | 75 | 21 / 8 | 27 / 11 | 32 / 6 | 35 / 6 |
| Glare | 75 | 30 / 6 | 32 / 4 | 37 / 3 | 40 / 2 |
| Glass | 35 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| Forward and positive turn | 75 | 68 / 4 | 0 / 0 | 71 / 2 | 0 / 0 |
| Reverse and negative turn | 75 | 1 / 72 | 1 / 1 | 1 / 72 | 1 / 1 |
| Forward and negative turn | 75 | 13 / 59 | 0 / 0 | 12 / 58 | 0 / 0 |
| Reverse and positive turn | 75 | 42 / 30 | 0 / 0 | 42 / 31 | 0 / 0 |
| Stationary vibration | 75 | 66 / 6 | 67 / 4 | 71 / 2 | 69 / 2 |

Each remainder is a refusal, including explicit pauses. TV's Wilson
95% intervals were 35.82–57.84% at dusk and 85.32–97.12% in nominal
light. Paired difference intervals resample whole tasks on fixed
requests. No population of independent homes is represented.

**Static gate met.** T to TV improved nominal scenes by two, with
two gains, zero losses and a +2.67 point change [0, 8.00]. Wrong
targets were unchanged at zero nominally and fell from seven to
four at dusk. Every TV glass request was refused. That explains
the zero wrong acceptances. Six bad scene proposals at dusk still
preclude relying on these estimates alone.

**Two exposures each.** T to V gained four and lost zero nominally
[0, 13.33] points, then gained 14 and lost nine at dusk [−9.33,
21.33]. V omits a temporal check. Against older pooling, RL to V
gained seven and lost one nominally but gained four and lost twelve
at dusk. RR to T gained three and lost two nominally but gained one
and lost seven at dusk. A cleaner static estimate can reduce coverage.

**Motion gate failed.** Both temporal policies paused on 75/75 in
three travel profiles and 71/75 while reversing with a negative
turn. The [protocol](pairs_protocol.md) requires at least 72 per
profile. Two unpaused shelf requests refused for an unknown approach.
Two cupboard proposals passed the optical check. The item variant
missed the target tolerance at 10.147 mm horizontal error. Neither
method paused nominally. Both paused on 4/75 under vibration.
Fitting a single direction of base motion would have missed this
failure. Test whether a spatially distributed optical check or
independent stationary confirmation improves rejection while
retaining usable static estimates.

## Evidence and cost

[Report](cxview03.json) and [3,740 decisions](cxview03.csv) join
[2,460 historical observations](cxview01.csv) after input digest
checks. Native cost was 333.766 CPU seconds and 619.990 seconds
under the supervisor, including 283.870 seconds of thermal rests.
Peak resident memory was 449,708 KiB. Median nominal policy times
were 52.0 ms for T and 82.8 ms for TV including host interruptions.
The dusk medians were 37.0 and 51.8 ms. Neither timing includes
transport, exposure, planning or actuation.

Use [the frozen procedure](pairs_protocol.md) from
`407abf0fc3fe34864f8f31c8af1ade8ecb6c9ad3`. On the public branch
`unittest tests.test_cxsense_view03` under the native guard recomputes
the scores, intervals and decisions without raw images. No second
camera purchase is justified by a simulated optical screen alone.
