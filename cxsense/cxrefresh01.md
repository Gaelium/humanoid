# cxrefresh01 · A final image catches earlier movement only

**Advance the direct depth check D to a stationary action test under
nominal optics.** Both D and the second S fit F detected each of the
three visible changes on every request. Neither paused unnecessarily
on an ordinary repeat. D used less processing time, but it paused on
all degraded exposures. There is no basis for replacing F unconditionally.

## Matched outcomes

All forty original S fits were available across eight categories and
five public requests each. No plan was executed. Every cell below gives
**changed / unknown / unflagged** decisions out of forty. Both changed
and unknown cause a pause. The no-check control left every case
unflagged. V pauses whenever either method pauses.

| At final exposure | F, second S fit | D, direct depth | V, combined |
|---|---:|---:|---:|
| Unchanged | 0 / 0 / 40 | 0 / 0 / 40 | 0 / 0 / 40 |
| Target +20 mm forward | 40 / 0 / 0 | 40 / 0 / 0 | 40 / 0 / 0 |
| Target −20 mm lateral | 40 / 0 / 0 | 40 / 0 / 0 | 40 / 0 / 0 |
| New 58 mm canister | 40 / 0 / 0 | 40 / 0 / 0 | 40 / 0 / 0 |
| Same scene, dusk | 4 / 13 / 23 | 0 / 40 / 0 | 4 / 36 / 0 |
| Same scene, glare | 6 / 6 / 28 | 0 / 40 / 0 | 6 / 34 / 0 |
| Same scene, calibration drift | 1 / 0 / 39 | 40 / 0 / 0 | 40 / 0 / 0 |
| No depth | 0 / 40 / 0 | 0 / 40 / 0 | 0 / 40 / 0 |

Each 40/40 result has a descriptive Wilson 95% interval of 91.24–100%.
There were zero D gains or losses against F on ordinary repeats, visible
changes and outage. The nominally 5 mm spoon model still triggered D on both
20 mm translations in all five requests. This test establishes no
minimum detectable displacement.

Under drift, D raised forty false scene-change alarms. F flagged only
scrubber/both, where fitted center moved 10.64 mm. Relative to F,
D left 39 fewer unchanged scenes unflagged under drift (−97.5 points,
paired task-mix 95% interval −100 to −92.5), 23 fewer in dusk (−57.5,
−75 to −42.5) and 28 fewer in glare (−70, −85 to −55). The last two
D effects were uncertainty pauses on missing returns. This study did
not combine movement with degraded optics, so F's higher availability
under those conditions cannot establish superior change detection.

**Movement after the check remains unobservable.** Every lateral shift
and every new canister introduced after the final exposure went
unflagged, 40/40 in each counterfactual. The check used exactly the
same bytes and answer as repeat. These scenarios expose a blind interval
and contribute no additional trials. A faster check shortens just one
part of that interval. No result authorizes motion or establishes safety.

## Timing and evidence

Median / p95 CPU time was 11.7 / 12.9 ms for D, 19.0 / 27.2 ms for F
and 19.8 / 26.9 ms for the initial S estimate. D met its 50 ms p95
CPU criterion. D wall p95 was 12.9 ms but the slowest call took
472 ms, including any thermal pause. The host supervisor logged
74.79 s elapsed and 35.35 s suspended. The worker measured 38.851 CPU
seconds and 300,560 KiB peak RSS. These figures exclude a physical
camera, image transport and stereo processing.

Source `63f79260c6049a597e1da9cb4d3248265ddfd0df`, 2026-12-16 UTC.
The [protocol](refresh_protocol.md), [decisions](cxrefresh01.csv)
and [summary](cxrefresh01.json) document a CPU reference using
MuJoCo 3.3.7 raycasts. The archived synthetic frames remain local.
The [CUDA comparison](depth_protocol.md) checks both backends on
those exact bytes. No fresh evaluation seeds or physical observations
were used.
