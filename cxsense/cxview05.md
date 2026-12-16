# cxview05 · A second veto catches the reverse misses and exposes a slow approach gap

The added [local plane check](still.py) paused on **75/75** reverse
cases, up from 71. It recovered four explicit pauses in straight
forward travel too. It lost zero nominal or dusk estimates. These
are the [registered](still_protocol.md) conditions for testing it
inside a simulated controller. **It missed every slow forward
approach and many turns in place.** Keep an independent stop check.
No motion should be authorized from these estimates alone.

## Explicit pauses

| Motion or optical fault | Original | With veto | Added | Still clear |
|---|---:|---:|---:|---:|
| Reverse, negative turn | 71 | 75 | 4 | 0 |
| Other three original travel profiles, each | 75 | 75 | 0 | 0 |
| Forward 0.20 m/s | 71 | 75 | 4 | 0 |
| Backward 0.20 m/s | 75 | 75 | 0 | 0 |
| Forward 0.08 m/s | 0 | 0 | 0 | 75 |
| Backward 0.08 m/s | 0 | 75 | 75 | 0 |
| Turn in place +12°/s | 0 | 28 | 28 | 47 |
| Turn in place −12°/s | 0 | 52 | 52 | 23 |
| Nominal, drift, dusk and glare, each | 0 | 0 | 0 | 75 |
| Glass | 0 | 0 | 0 | 35 |
| Stationary vibration at 90° | 4 | 4 | 0 | 71 |
| Stationary vibration at 0° and 180°, each | 0 | 0 | 0 | 75 |

Denominator 75 per profile except 35 glass. A clear decision only
permits the later fit. In particular the glass fits still all refused.
On reverse, T and TV now reject two geometrically correct moving
cupboard proposals. The two shelf requests already refused later
in the old policy. Neither displaced success is scored as a grasp.
The +5.33 point detection gains on reverse and straight forward each
have paired 95% task-mix intervals [0, 13.33]. A 75/75 panel gives
a Wilson interval of 95.13–100%. The same cases recur across the
profiles. No reliability inference across unfamiliar homes follows.

At 30 Hz the 0.08 m/s travel is only 2.67 mm between exposures,
below the 4 mm threshold. Vibration, plane orientation and rotation
can add to or cancel this shift. The opposite signs and the missed
turns show why a single direction is insufficient. These observations
motivate a longer temporal baseline, keeping the threshold and the
existing short check as controls.

## Execution and interruption history

The 710 current controls matched the full digest of each of their
1,420 right-post images in [cxview04](cxview04.md). The 600
additional diagnostic groups used the same rig. The registered CPU
checks on 240 added frames confirmed the GPU path within
3.29 × 10⁻¹² m, retaining 35 different geometry labels. The study
processed 515,112,960 primary rays on CUDA. Median detector time
was 4.05 ms nominal and 2.17 ms on reverse, where many requests
already stopped on the first check. The reverse 95th percentile
was 161.33 ms including host suspensions. Wall timers span two
schedules and cannot establish controller deadlines.

The [first device attempt](../cx/results/cxthermal08_stop.json)
stopped after 525 of 1,310 rows at the CPU package limit. No data
were removed. Independent readback retained the prefix digest and
all sensor and study sources. A [lower-load continuation](../cx/GPU.md)
added 785 rows. Combined guard time was 506.039 s including 334.642 s
of suspension. First and resumed package peaks were 94 and 82 °C.
GPU peaks were 48 and 46 °C, with 7,304 MiB or more free, 160 MiB
worker peak and 47% and 54% peak activity. These are different
parts of the experiment. No matched rate advantage is claimed.

Use [source and commands](still_protocol.md) at
`e5190cbfaba25a0dec4b4ffa9c6b6593cbd86a85` with the additional
`--paced` option from `4b06f73a3c5905607d921703c4f598111e465f0e`
on the continuation. [Results](cxview05.json), [all decisions](cxview05.csv)
and [portable tests](../tests/test_cxsense_view05.py) expose
both gains and limitations.
