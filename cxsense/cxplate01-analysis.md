# cxplate01 supplement · What a support monitor could miss

**Keep the historical 200 Hz score and report the solver trace
separately.** The R/native plate exceeded the 10 N support limit
in three isolated 0.25 ms samples. The total time was 0.75 ms, the
longest interval 0.25 ms and the integrated excess beyond the limit
0.000321 N·s. The official sampler saw the peak. Seventeen other
possible alignments out of twenty would have missed the breach.

Seven of the eight largest support reactions have a width of **one
solver tick** at half their peak height above weight. S/staged,
whose peak occurred at release, spans two ticks. These observations
cannot distinguish a brief physical impact from numerical contact
switching at the current resolution. A finer integration test is
needed before interpreting force or specifying a physical sensor.

## Sampling the R/native trajectory

All rates use the original 4 kHz signal after the same 300 ms startup
exclusion. The last column takes the largest peak over all phases
after averaging total load over one period, then subtracting plate
weight and clipping at zero.

| Hz | Direct >10 N phases | Direct peak range, N | Median peak, N | Largest period mean, N |
|---:|---:|---:|---:|---:|
| 50 | 3/80 | 1.055–10.684 | 1.220 | 1.161 |
| 100 | 3/40 | 1.190–10.684 | 1.282 | 1.198 |
| 200 | 3/20 | 1.230–10.684 | 1.691 | 1.248 |
| 250 | 3/16 | 1.285–10.684 | 2.278 | 1.260 |
| 500 | 3/8 | 1.327–10.684 | 5.949 | 1.691 |
| 1,000 | 2/4 | 2.414–10.684 | 9.962 | 2.043 |
| 2,000 | 2/2 | 10.439–10.684 | 10.561 | 4.636 |
| 4,000 | 1/1 | 10.684 | 10.684 | 10.684 |

At 200 Hz, 4/20 phases recovered at least 90% of the native peak
for each of S and R. For slow9 the corresponding counts were 3/20
on S and 2/20 on R. No 200 Hz averaged signal reached 90% of its
solver peak on any of the eight transfers. These are alignments of
the same samples, with no independent evidence about other homes.

## Support and individual pad normal loads

The gap is the sum of measured slider displacements in each hand
at the largest support excess. The first four-pad load precedes
the planned lift by the lead time shown. All four transfers below
obtained the full 120 ms acquisition window.

| Estimate | Rate per side | Support peak, N | Gap A / B, mm | Four-pad lead, ms |
|---|---:|---:|---:|---:|
| S | 15 mm/s | 8.996 | 23.18 / 22.35 | 971.00 |
| S | 9 mm/s | 4.768 | 23.47 / 22.65 | 598.50 |
| R | 15 mm/s | 10.684 | 23.86 / 23.00 | 962.25 |
| R | 9 mm/s | 6.019 | 22.63 / 21.80 | 591.00 |

Only R/native crossed the support limit. All four S pad maxima rose
with slower closure. The largest proportional rise was 5.02% at AR,
although BL remained the worst pad. No individual pad exceeded 12 N
in these runs. That threshold is solely descriptive.

| Estimate | Pad | Native peak, N | 9 mm/s peak, N | Signed change, N |
|---|---|---:|---:|---:|
| S | AL | 10.4189 | 10.5134 | +0.0945 |
| S | AR | 4.5894 | 4.8195 | +0.2302 |
| S | BL | 10.7213 | 10.7946 | +0.0734 |
| S | BR | 5.9230 | 6.0348 | +0.1118 |
| R | AL | 11.1427 | 11.0667 | −0.0760 |
| R | AR | 5.6794 | 5.6785 | −0.0009 |
| R | BL | 11.3375 | 11.2713 | −0.0663 |
| R | BR | 6.1386 | 6.1270 | −0.0116 |

Each maximum is taken independently over the whole trajectory.
They cannot be added to give a simultaneous contact force. At
R/native's support peak, only AL carried positive force. AR first
carried load 717.75 ms after the delayed closing command, with
13.54 mm remaining aperture, well after the critical support event.

## Evidence and scope

This is a post-analysis of [cxplate01](cxplate01.md), one changed-room
plate request and two camera estimates. No historical results were
replaced. Use `python -m cx.cool cxsense.plate_panel pilot` with
the original local signals, under the shared guards. The
[postprocessor](sampling.py) and [analysis plan](plate_panel_protocol.md)
at `0343477dae191e16275dc3a84511c7b9cd976fdd` were registered
after the pilot. [All channels and phase summaries](cxplate01-analysis.json)
link to the same original row digest as [cxplate01.json](cxplate01.json).
The pilot does not count toward the four new S requests. No controlled
hardware observations or sensor bandwidth measurements were made.
