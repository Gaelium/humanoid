# cxview01 · The second viewpoint helped in dim light and introduced new errors

**Keep the existing fixed camera.** The opposite post passed the
predeclared screen for further investigation under synthetic low light.
It introduced false target estimates under nominal conditions and on
glass. The screen measures estimates only. It awards no manipulation
credits or grounds for buying another camera.

The [registered protocol](protocol.md) and software were frozen at
`79070e256471fe9194fa311af6ce79ecb47518d8`. All 410 groups completed
on 2026-12-16 UTC. The 2,460 decisions share matched scenes, stowed
states and a two-post physical plant. All 75 nominal right-image digests
match the checkpoint despite the packaging change. No Fable implementation
ran in this screen. Review the [case table](cxview01.csv) and
[paired summary](cxview01.json) for reproduction, timing and intervals.

## Targets, wrong commitments and refusals

Each entry gives **correct / wrong accepted / refused**. A target must
meet the checkpoint pose criteria and resolve the directed handle on a mug.
S is the checkpoint estimator with side panels. R0 adds filtering,
approach evidence and handle direction. R also fits the floor. L applies
the same policy on the opposite post. RR repeats the right view and RL
pools both posts. The two-frame policies use identical logic.

| Profile | Cases | S | R0 | R | L | RR | RL |
|---|---:|---:|---:|---:|---:|---:|---:|
| Nominal | 75 | 71/4/0 | 69/0/6 | 69/0/6 | 59/0/16 | 71/0/4 | 66/5/4 |
| Dusk | 75 | 41/9/25 | 21/5/49 | 21/7/47 | 23/6/46 | 38/6/31 | 40/4/31 |
| Drift | 75 | 70/5/0 | 67/1/7 | 69/0/6 | 61/0/14 | 70/0/5 | 68/4/3 |
| Moving | 75 | 49/26/0 | 49/20/6 | 67/2/6 | 0/60/15 | 16/47/12 | 30/38/7 |
| Glare | 75 | 52/14/9 | 35/0/40 | 35/0/40 | 32/5/38 | 36/1/38 | 41/6/28 |
| Glass | 35 | 3/2/30 | 0/0/35 | 0/0/35 | 0/0/35 | 0/0/35 | 0/1/34 |

## Estimates including sides and clutter

Scene credit also requires no extra or missing side panel, bounded
uncovered extent and matched neighbouring objects. A passing scene can
still contain an unsafe approach, misplaced support or hidden obstruction.

| Profile | S | R0 | R | L | RR | RL |
|---|---:|---:|---:|---:|---:|---:|
| Nominal | 69 | 65 | 67 | 51 | 67 | 66 |
| Dusk | 34 | 20 | 20 | 18 | 33 | 40 |
| Drift | 69 | 66 | 67 | 51 | 66 | 68 |
| Moving | 48 | 48 | 65 | 0 | 14 | 30 |
| Glare | 46 | 29 | 29 | 28 | 32 | 39 |
| Glass | 3 | 0 | 0 | 0 | 0 | 0 |

## Decisions and limitations

- **Keep a single-camera control.** Nominal R gave 69/75 correct
  (Wilson 95% 83.63–96.28%) versus S at 71/75 (87.07–97.91%).
  R gains two directed mug estimates and loses four previously correct
  targets. Its six refusals comprise three ambiguous mugs, two shelves and
  one rack. R and S miss the spoon-side panel in room and both. S's
  unmodified pose count was 73/75. Its two additional directed errors are
  mugs whose handles are flipped by almost 180°. RR restores two mug
  estimates with zero accepted target errors. Geometry priors remain
  strong in every method.
- **Investigate opposing views for low light.** In dusk RL gains 21 scenes
  and loses one against R, +26.67 points [14.67, 37.33]. Against RR it
  gains 14 and loses seven, +9.33 points [−5.33, 22.67]. Accepted wrong
  targets fall to four from seven and six. This meets the registration
  criterion, but the task-mix interval against repeating one exposure
  includes zero. The two-view target count also trails S by one.
- **Reject unconditional point-cloud pooling.** On nominal data RL
  removes the missing side panels, yet both changed spoon and palmbrush
  cases exceed width tolerance. The rack with changed item jumps 119.6 mm
  in XY. On glass the same rack error recurs at 119.1 mm while the other
  34 observations are refusals. Every other Codex method refuses all
  glass cases. On glare RL makes six false commitments versus zero for R
  and one for RR. A stronger gate must compare the per-view object and
  obstacles before fusing them. A different shutter or active projector
  may alter the result and needs a separate test.
- **Treat moving frames as unqualified.** Relative to S, R gained 21 and
  lost three targets, +24.00 points [10.67, 37.33]. The floor fit alone
  recovered 18 targets against R0 with no losses. However, that fit
  cannot observe platform translation or yaw. A shared trajectory and
  vibration phase can cancel bias. L fails every moving target and RR
  increases wrong commitments to 47. Reversing velocity, varying phase
  and checking image age are priorities. Prefer stationary reacquisition
  until robust registration is demonstrated.
- **Compute.** The run used 177.43 CPU s, 177.44 s summed group wall
  time, 583,640 KiB peak process RSS and no GPU. Nominal median estimation
  took 19.6 ms for S, 23.6 ms for R, 47.9 ms for RR and 48.4 ms for RL.
  These times exclude image formation, SDK inference, bus latency,
  waiting for a second frame and planning. The software measures the
  estimation routine once per condition on a shared machine.

Intervals for changes are descriptive 95% paired resamples of entire task
categories conditional on these few reused rooms. Profiles overlap. No
multiple-comparison correction was applied. No result predicts a success
rate in an unfamiliar home.
