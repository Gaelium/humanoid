# What changed when the hand gained its full housing?

F40b · 725 new non-plate simulations and 199 original controls.
All meet their original task and drive limits. All 456 matched
4 and 8 kHz pairs agree on grip drift within 0.0653 mm.
The 1.50 mm switch target misses 4 of 156 additional switch
observations. Keep the 1.60 mm result and the tighter misses separate.
These repeated starts cannot estimate success rates in unseen homes.

![Hand changes and vacuum switch](figures/houseguard.svg)

## Matched starts

Return the synthetic stick vacuum or Swiffer, scrub the counter
or present a supported plate to the stationary sink implement.
Fixtures, dock, assumed tool envelope, marking and reference paths
remain in place. Interpret the wash as assisted. The counter
test measures swept cells and pressure. Neither establishes soil
removal. Stick includes the standard return. Switch is a separate
panel of button, marking and registration conditions.

Each level has 96 ordinary vacuum observations, 48 Swiffer, 24
counter, 24 sink and 39 switch. The 32 missing 8 kHz controls
are counted once. M uses the exact reference. E adds execution
error. A includes limited synthetic registration. None is general
autonomy. No new search, grasp, transfer, release, stroke, support,
coverage or pressure faults. No retries or human corrections.

| Motion | Runs | Rate pairs | Δ drift mm | Drift mm | Spring N | Speed mm/s | Wrist Nm | Min tip margin mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Stick | 384 | 192 | 0.0123 | 3.543 | 35.216 | 29.944 | 4.926 | 70.3 |
| Level | 96 | 48 | 0.0543 | 6.713 | 34.988 | 26.086 | 5.191 | 57.9 |
| Bevel | 96 | 48 | 0.0653 | 7.299 | 34.923 | 26.076 | 4.864 | 59.5 |
| Counter | 96 | 48 | 0.0489 | 3.385 | 35.206 | 25.909 | 2.298 | 80.8 |
| Sink | 96 | 48 | 0.0241 | 5.846 | 35.271 | 25.821 | 2.377 | 87.0 |
| Switch | 156 | 72 | 0.0089 | 3.316 | 35.540 | 29.897 | 4.845 | 74.8 |

Columns after rate pairs give worst values over all builds, modes
and clocks. Speed is the larger of shaft and slide linear speeds.
The largest drift leaves 0.701 mm to the 8 mm screen.
Minimum counter coverage is 96.34%,
minimum pressure-band fraction 94.95%,
and highest instantaneous counter force 13.87 N.
The sink brush metric spans 2.96–5.74 N.

## Build changes

[Original](common.md) has the previous mass estimate. Assembly
uses the wrapper, core and the computed inertias. Enclosure grows
the two carrier envelopes. Allowance includes the uncertain masses.
The fixed tensors predate the small F41a carrier change. Keep
[plate transfer failures](plateguard.md) in their original study.

| Build | Rate pairs | Spring N | Largest Δ N | Largest Δ drift mm | Button mm | ≤1.50 mm |
|---|---:|---:|---:|---:|---:|---:|
| Original | 114/114 | 35.512 | 0.000 | 0.000 | 1.4774 | 39/39 |
| Assembly | 114/114 | 35.434 | 0.273 | 0.194 | 1.5063 | 37/39 |
| Enclosure | 114/114 | 35.433 | 0.273 | 0.155 | 1.5163 | 38/39 |
| Allowance | 114/114 | 35.540 | 1.152 | 0.310 | 1.5254 | 38/39 |

Changes are absolute differences from the prior estimate on the
same start. Compile every XML, compare the recorded asset hashes
and check gains, damping, limits, friction and all geometries.
Only the two carrier boxes can change when the guard is added.
Recover 4,851 body tensors across the three revised builds.
Maximum relative inertia error 8.59e-07 in the 3.3.7 audit.
The sink trajectories use CPU MuJoCo 4.1.0. Recompile those 96
models separately in that pinned environment as a control.

## When the tighter switch target misses

All button returns meet 1.60 mm and 36 mm/s. These additional misses
occur on A at 36 mm diameter with a −20 mm switch offset and 1,200 N/m
return spring. The mark column is assumed diameter error. Compare
to the same observation with original inertias.

| ID | Build | kHz | Mark mm | Excursion mm | Change mm |
|---|---|---:|---:|---:|---:|
| guardsense-0024-aee96b30 | Assembly | 4 | -0.4 | 1.503177 | +0.095430 |
| guardsense-0038-cbfa5564 | Allowance | 4 | +0.4 | 1.525419 | +0.143364 |
| guardsense-0072-fa6060b2 | Assembly | 8 | -0.4 | 1.506329 | +0.097295 |
| guardsense-0085-c707fcfd | Enclosure | 8 | +0.4 | 1.516326 | +0.165716 |

The registered 16 kHz starts instead use +20 mm and −0.4 mm
mark error. Here is the larger of early and late button excursion
at each clock and the signed change from 8 to 16 kHz.

| Build | Mode | 4 kHz | 8 kHz | 16 kHz | Change mm |
|---|---|---:|---:|---:|---:|
| Original | A | 1.41423 | 1.41789 | 1.42091 | +0.00302 |
| Assembly | A | 1.37230 | 1.37351 | 1.37471 | +0.00120 |
| Enclosure | A | 1.43185 | 1.43528 | 1.43627 | +0.00099 |
| Allowance | A | 1.43131 | 1.43280 | 1.43387 | +0.00107 |
| Original | M | 1.19956 | 1.19942 | 1.19796 | -0.00146 |
| Assembly | M | 1.19700 | 1.19657 | 1.19717 | +0.00060 |
| Enclosure | M | 1.19700 | 1.19657 | 1.19717 | +0.00060 |
| Allowance | M | 1.19370 | 1.19491 | 1.19537 | +0.00046 |
| Original | E | 1.47630 | 1.47744 | 1.47293 | -0.00451 |
| Assembly | E | 1.46600 | 1.44948 | 1.45899 | +0.00951 |
| Enclosure | E | 1.46600 | 1.44948 | 1.45899 | +0.00951 |
| Allowance | E | 1.45909 | 1.46527 | 1.46135 | -0.00391 |

Refine the negative offset at both mark errors, holding every
other command fixed. Check the effect on the whole return before
changing a release spring or accepting a measurement tolerance.

```bash
python -m scripts.house_report
source scripts/gpu-env.sh
"$GPU_PYTHON" -c 'from scripts.house_report import compile_sink; compile_sink()'
```

[All observations](houseguard.csv) · [Clock pairs](houseclock.csv)
· [Task and control stratum](household.csv) · [Fine controls](switch16.csv)

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [widewash](configs/widewash.json) | [1](runs/widewash.0000.jsonl) | 16 | 16 | 0 | 4 |
| [widetools](configs/widetools.json) | [1](runs/widetools.0000.jsonl) · [2](runs/widetools.0001.jsonl) | 48 | 48 | 0 | 0 |
| [widestick](configs/widestick.json) | [1](runs/widestick.0000.jsonl) · [2](runs/widestick.0001.jsonl) · [3](runs/widestick.0002.jsonl) · [4](runs/widestick.0003.jsonl) | 96 | 96 | 0 | 0 |
| [wideswitch](configs/wideswitch.json) | [1](runs/wideswitch.0000.jsonl) · [2](runs/wideswitch.0001.jsonl) · [3](runs/wideswitch.0002.jsonl) | 39 | 39 | 0 | 0 |
| [guardwash](configs/guardwash.json) | [1](runs/guardwash.0000.jsonl) · [2](runs/guardwash.0001.jsonl) · [3](runs/guardwash.0002.jsonl) · [4](runs/guardwash.0003.jsonl) · [5](runs/guardwash.0004.jsonl) | 80 | 80 | 0 | 18 |
| [guardtools](configs/guardtools.json) | [1](runs/guardtools.0000.jsonl) · [2](runs/guardtools.0001.jsonl) · [3](runs/guardtools.0002.jsonl) · [4](runs/guardtools.0003.jsonl) · [5](runs/guardtools.0004.jsonl) · [6](runs/guardtools.0005.jsonl) · [7](runs/guardtools.0006.jsonl) · [8](runs/guardtools.0007.jsonl) · [9](runs/guardtools.0008.jsonl) | 240 | 240 | 0 | 41 |
| [guardstick](configs/guardstick.json) | [1](runs/guardstick.0000.jsonl) · [2](runs/guardstick.0001.jsonl) · [3](runs/guardstick.0002.jsonl) · [4](runs/guardstick.0003.jsonl) · [5](runs/guardstick.0004.jsonl) · [6](runs/guardstick.0005.jsonl) · [7](runs/guardstick.0006.jsonl) · [8](runs/guardstick.0007.jsonl) · [9](runs/guardstick.0008.jsonl) · [10](runs/guardstick.0009.jsonl) · [11](runs/guardstick.0010.jsonl) | 288 | 288 | 0 | 19 |
| [guardsense](configs/guardsense.json) | [1](runs/guardsense.0000.jsonl) · [2](runs/guardsense.0001.jsonl) · [3](runs/guardsense.0002.jsonl) · [4](runs/guardsense.0003.jsonl) · [5](runs/guardsense.0004.jsonl) · [6](runs/guardsense.0005.jsonl) · [7](runs/guardsense.0006.jsonl) | 117 | 117 | 0 | 8 |
