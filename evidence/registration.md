# F12 · acquiring, verifying and releasing

## Static images

100 fresh placements per tool, one synthetic depth image each. The
principal axis is compared with a rectangular outline on exactly
the same returns. Error pairs show median / maximum among estimates
with sufficient support. Rejections count against the gate. A short
fixed calibration test cannot establish motion reliability.

| Tool | ≤5 mm and ≤1° | 95% Wilson | Rejected | Base mm | PCA heading ° | Outline heading ° |
|---|---:|---:|---:|---:|---:|---:|
| stick | 94/100 | 87.5%–97.2% | 6 | 1.32 / 3.28 | 7.53 / 9.85 | 0.15 / 0.59 |
| swiffer | 100/100 | 96.3%–100.0% | 0 | 1.40 / 3.40 | 2.31 / 4.07 | 0.17 / 0.58 |

[Static inputs](configs/staticview.json). Each row contains the image digest.
The six rejected vacuum frames failed the agreement check between
the shaft and the center of the visible head. For subsequent runs
use opposite outline quantiles to estimate the center.

On the [floor profile check](configs/floorview.json), four surfaces
share the same 50 mop starts. The surveyed edge is visible next to
the head. All heights are measured relative to nearby bare floor.

| True profile | Expected | Correct | Median observed rise mm |
|---|---|---:|---:|
| level | go | 50/50 | -0.02 |
| bevel | go | 50/50 | 3.99 |
| square | stop | 50/50 | 3.99 |
| unknown | stop | 50/50 | Rejected |

The unknown profile is an 8 mm vertical step. None of these tests
is a moving mop success. Color, object identity, depth on glossy or
transparent materials and a cluttered view are outside this test.

## Complete motion pilots

Development only. One retry is a new image without a second pickup.
Safety stops and failed verification remain in the denominator.
Flags can overlap. A dash indicates that the mode was absent.

| Group | M | E | A | Retries | Frequent flags |
|---|---:|---:|---:|---:|---|
| [Initial trajectories](runs/stationdev.0000.jsonl) | 5/6 | 5/6 | 4/6 | 0 | park ×3, ground ×3, unverified ×2 |
| [centerhead at 0.63 rad](runs/centerhead.0000.jsonl) | 3/4 | — | 3/4 | 0 | park ×2, unverified ×1 |
| [centerhead at 0.75 rad](runs/centerhead.0000.jsonl) | 3/4 | — | 3/4 | 0 | park ×1, unverified ×1 |
| [centerhead at 0.89 rad](runs/centerhead.0000.jsonl) | 4/4 | — | 3/4 | 0 | ground ×1 |
| [presspark at 0.89 rad](runs/presspark.0000.jsonl) | 8/8 | — | 8/8 | 0 |  |
| [presspark at 1.03 rad](runs/presspark.0000.jsonl) | 0/8 | — | 0/8 | 8 | park ×16, speed ×16, reach ×16 |
| [Blind / distant / dropout / switch](runs/stationfault.0000.jsonl) | — | — | 1/5 | 3 | unregistered ×2, timeout ×1, trigger ×1 |
| [Compression diagnostic](runs/feelswitch.0000.jsonl) | — | — | 8/18 | 0 | trigger ×9, switch_order ×1 |
| [Delayed aperture feedback](runs/routepilot.0000.jsonl) | 18/18 | 15/18 | 16/18 | 0 | switch_order ×5 |
| [Local aperture feedback](runs/localjaw.0000.jsonl) | 18/18 | 18/18 | 18/18 | 0 |  |
| [Displaced, delayed](runs/nohandle.0000.jsonl) | — | — | 0/6 | 0 | trigger_abort ×6 |
| [Displaced, local](runs/tripjaw.0000.jsonl) | — | — | 0/6 | 0 | trigger_abort ×6 |
| [Protocol deviation, stick](runs/scan.0000.jsonl) | — | — | 99/100 | 14 | unverified ×1 |
| [Protocol deviation, swiffer](runs/scan.0000.jsonl) | — | — | 0/100 | 100 | tip ×100, path ×100, slip ×100 |

The scan batch was launched with the full standing module by mistake.
The mop received the stick stroke and square edge. These extra trials
are exploratory. They are separate from both the calibration and the
moving holdouts. [Second scan shard](runs/scan.0001.jsonl).

## Measuring compliance before departure

The pressure ramp closes the lower hand first. Compare aperture
between light and full squeeze. The command gate admits 0.9–4.0 mm.
Diagnostic trials leave the gate inactive. A 2 mm switch press during
preload or after the release window also fails a separate score.

| Light squeeze per finger | Switch location | Travel range mm | Admitted | Complete pass |
|---|---|---:|---:|---:|
| 1.1 N | 0 mm | 2.95–6.40 | 2/3 | 3/3 |
| 1.1 N | 95 mm | 0.00–1.15 | 1/3 | 0/3 |
| 1.6 N | 0 mm | 1.40–1.80 | 3/3 | 3/3 |
| 1.6 N | 95 mm | 0.00–0.20 | 0/3 | 0/3 |
| 2.2 N | 0 mm | 0.80–1.40 | 2/3 | 2/3 |
| 2.2 N | 95 mm | 0.00–0.20 | 0/3 | 0/3 |

All six later displaced controls with each controller stopped before
departure. Their contact signal can establish compliance at the
modeled location. Another soft object could fool this test. Confirm
motor operation independently on the real tool.

## Late activation

In the delayed pilot, all five failures were excess trigger travel
after release. Compare the same seeds with the same physical plant.
There is no departure abort here. The initial light test succeeded.

| Mode and seed | Delay ms | Original late peak mm | Local late peak mm | Outcome |
|---|---:|---:|---:|---|
| E 8200 | 25 | 2.5071 | 0.0007 | pass |
| E 8202 | 20 | 2.1784 | 0.0002 | pass |
| E 8205 | 25 | 2.8424 | 0.0003 | pass |
| A 8200 | 25 | 2.6665 | 0.0009 | pass |
| A 8205 | 25 | 2.7655 | 0.0003 | pass |

The 200 Hz scoring trace captures some presses that 20 fps video
misses. All 18 M rows had identical outcomes and metrics. This
isolates the proposed timing change in the simulation. An MCU loop
still needs to reproduce the local aperture response.

[Figure](figures/registration.svg) · [Analysis](../scripts/registration_report.py) · [Method and limits](../design/observations.md) · [Protocol](../paper/experiments.md)
