# Can the same drive tap a switch and hold a dish?

The two-stage spring distinguished first touch from full compression.
The complete motions exposed two release problems. Faster opening
helped the switch. The wet jaw speed depends strongly on integration
step. These are simulations of the packaged arms with assumed motor
control, spring properties and an assisted wash station.

![Series coupling and release velocity](figures/series.svg)

## F34a–b · probe without an early press

A single shaft drives the linked jaw slides through a spring.
The M1 and M6 estimates come from [third-party pendulum data](pendulum.md).
Use 1.07 N per finger on the upper hand, then full grip. Each
row includes both plants and six starts including two camera
commands. All twelve must pass including the other hand and
the drive limits. The first two couplings could barely move the
upper jaws against modeled breakaway friction.

| Coupling | Closing mm/s | Limit N | Seated | Passed | Max early mm | Max transmitted N | Max slider mm/s | Worst RMS N m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| stiff | 29 | 31.5 | 0/12 | 0/12 | 0.009 | 44.03 | 42.11 | 0.533 |
| linear | 29 | 31.5 | 0/12 | 0/12 | 0.008 | 36.15 | 41.90 | 0.479 |
| staged | 29 | 31.5 | 12/12 | 0/12 | 1.233 | 40.86 | 41.92 | 0.525 |
| staged | 29 | 28 | 12/12 | 4/12 | 1.230 | 37.90 | 41.92 | 0.488 |
| staged | 21 | 31.5 | 12/12 | 6/12 | 1.223 | 37.22 | 30.97 | 0.440 |
| staged | 21 | 28 | 12/12 | 12/12 | 1.224 | 33.97 | 30.97 | 0.395 |
| staged | 15 | 31.5 | 12/12 | 12/12 | 1.219 | 34.89 | 21.67 | 0.562 |
| staged | 15 | 28 | 12/12 | 12/12 | 1.221 | 31.90 | 21.67 | 0.447 |

The staged spring starts at 1.5 N/mm and rises to 30 N/mm
after 1.1 mm. It seated all twelve on the first test, but
the lower hand exceeded 36 N. Selecting the highest working
force then speed gives 31.5 N at 15 mm/s. All twelve repeated
at 0.25 ms. Maximum changes in early travel, aperture change
and shaft speed were 0.0039 mm, 0.0035 mm and 0.144 mm/s.

## F34c · hold through the complete return

The shoe changes from full 104 mm support to a 44 mm wide
working end extending 14 mm from that backing. Each row below
compares the two inertia and friction estimates. M uses the
privileged reference, E the delayed instrumented command and
A the camera pipeline. These ten selected starts are development
cases. F34 uses the floor rail, heel and switch when applicable,
an assisted scrub pickup, one lower rack, and a brush insert.

| Route | Mode | Seed | Lip mm | M1 first flag | M6 first flag | Drift mm | Peak N | Slider mm/s | Late switch mm |
|---|---|---:|---:|---|---|---:|---:|---:|---:|
| Stick | M | 31000 | 0 | pass | pass | 2.73 | 34.74 | 25.18 | 1.373 |
| Mop level | M | 20000 | 0 | pass | pass | 7.12 | 34.38 | 19.16 | — |
| Mop bevel | M | 21000 | 0 | pass | pass | 7.00 | 34.13 | 19.05 | — |
| Scrub | M | 29000 | 0 | pass | pass | 3.76 | 34.36 | 19.12 | — |
| Load | M | 23000 | 0 | pass | pass | 2.12 | 35.16 | 36.14 | — |
| Unload | M | 24000 | 0 | pass | pass | 2.31 | 35.20 | 30.84 | — |
| Wash | M | 42000 | 0 | slider_speed | slider_speed | 2.06 | 34.58 | 70.85 | — |
| Load | E | 23001 | 0 | pass | pass | 0.74 | 35.14 | 19.22 | — |
| Stick | A | 41066 | 0 | switch_margin | pass | 3.19 | 34.68 | 25.06 | 1.934 |
| Stick | A | 41095 | 0 | switch_margin | pass | 2.96 | 34.33 | 24.40 | 1.842 |
| Stick | M | 31000 | 14 | pass | pass | 2.72 | 34.76 | 24.38 | 1.375 |
| Mop level | M | 20000 | 14 | pass | pass | 7.11 | 34.38 | 19.16 | — |
| Mop bevel | M | 21000 | 14 | pass | pass | 7.00 | 34.13 | 19.05 | — |
| Scrub | M | 29000 | 14 | pass | pass | 2.74 | 34.75 | 19.12 | — |
| Load | M | 23000 | 14 | pass | pass | 3.16 | 35.30 | 24.85 | — |
| Unload | M | 24000 | 14 | pass | pass | 3.71 | 35.21 | 19.12 | — |
| Wash | M | 42000 | 14 | slider_speed | slider_speed | 5.01 | 34.71 | 75.37 | — |
| Load | E | 23001 | 14 | pass | pass | 1.58 | 35.13 | 19.20 | — |
| Stick | A | 41066 | 14 | switch_margin | switch_margin | 3.18 | 34.68 | 24.09 | 1.926 |
| Stick | A | 41095 | 14 | switch_margin | switch_margin | 2.94 | 34.33 | 24.39 | 1.922 |

Full 16/20, stepped 14/20. Entries report the worse of
the two plants per metric. All wet rack motions completed with
at least 3.66 mm certified guide separation at sampled instants.
The wash failed the slider speed gate, and the late switch
check failed 170 ms after commanded opening on six camera
motions. Perception was not the scored cause. The most
marginal full-face M6 return cleared the 1.8 mm switch
threshold by less than a micrometer. This provides no useful
hardware margin. Check release before scoring qualification.

## F34d · which link moves too quickly?

Diagnostic repeats of the first four failures matched the
original MJCF digest, scores and events exactly. The assembly
separates into a rotating output, the two opposed slides and
an independent transverse guide. The following release-window
maxima can occur at different times. Differential means half
the difference in signed jaw speeds, each positive on opening.
Delay measures the time until the first opening effort.

| Case | Route | Seed | Motor | Damping N s/m | Open mm/s | Delay ms | Shaft mm/s | Jaw mm/s | Differential mm/s | Late mm | First flag |
|---:|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | Wash | 42000 | M1 | 18 | 15 | 0 | 17.88 | 70.85 | 0.64 | — | slider_speed |
| 1 | Wash | 42000 | M6 | 18 | 15 | 0 | 18.02 | 69.97 | 0.72 | — | slider_speed |
| 2 | Stick | 41066 | M1 | 18 | 15 | 25 | 18.05 | 25.06 | 0.69 | 1.934 | switch_margin |
| 3 | Stick | 41095 | M1 | 18 | 15 | 25 | 18.15 | 24.37 | 0.63 | 1.842 | switch_margin |
| 4 | Wash | 42000 | M1 | 18 | 21 | 0 | 25.39 | 64.38 | 0.59 | — | slider_speed |
| 5 | Wash | 42000 | M6 | 18 | 21 | 0 | 25.25 | 63.86 | 0.66 | — | slider_speed |
| 6 | Stick | 41066 | M1 | 18 | 21 | 25 | 25.46 | 36.40 | 0.78 | 1.431 | pass |
| 7 | Stick | 41095 | M1 | 18 | 21 | 25 | 25.62 | 33.73 | 0.77 | 1.176 | pass |
| 8 | Wash | 42000 | M1 | 64 | 15 | 0 | 17.85 | 59.58 | 0.54 | — | slider_speed |
| 9 | Wash | 42000 | M6 | 64 | 15 | 0 | 18.04 | 59.27 | 0.53 | — | slider_speed |
| 10 | Stick | 41066 | M1 | 64 | 15 | 25 | 18.04 | 20.81 | 0.57 | 1.928 | switch_margin |
| 11 | Stick | 41095 | M1 | 64 | 15 | 25 | 18.14 | 20.90 | 0.45 | 1.820 | switch_margin |
| 12 | Wash | 42000 | M1 | 64 | 21 | 0 | 25.34 | 53.75 | 0.53 | — | slider_speed |
| 13 | Wash | 42000 | M6 | 64 | 21 | 0 | 25.21 | 52.66 | 0.46 | — | slider_speed |
| 14 | Stick | 41066 | M1 | 64 | 21 | 25 | 25.52 | 29.53 | 0.67 | 1.267 | pass |
| 15 | Stick | 41095 | M1 | 64 | 21 | 25 | 25.65 | 31.64 | 0.64 | 1.076 | pass |

At 84.0 ms on the first wash release, the shaft opened
at 17.41 mm/s while the jaws **closed** at 70.36 and
70.85 mm/s. The spring was still exerting 12.09 N
inward at the start of that step. The direction excludes a
simple explanation by the commanded shaft speed alone. Adding
damping and increasing opening speed passed the two vacuum
returns but left both wash releases above the speed limit.

### F34d refinement

Absolute changes, 0.50 to 0.25 ms. Within tolerance requires
unchanged events and at most 0.1 mm change on switches, 1 mm on
slip and 2 mm/s on each speed. Agreement can retain a failure.

| Original | Repeat | Finer result | Early mm | Late mm | Slip mm | Shaft mm/s | Slider mm/s | Outside tolerance |
|---:|---:|---|---:|---:|---:|---:|---:|---|
| 0 | 0 | pass | — | — | 0.140 | 0.042 | 35.770 | events, slide |
| 1 | 1 | pass | — | — | 0.170 | 0.044 | 35.898 | events, slide |
| 2 | 2 | fail | 0.004 | 0.007 | 0.003 | 0.032 | 2.114 | slide |
| 3 | 3 | fail | 0.002 | 0.056 | 0.009 | 0.049 | 0.205 | none |
| 12 | 4 | pass | — | — | 0.154 | 0.060 | 25.148 | events, slide |
| 13 | 5 | pass | — | — | 0.135 | 0.059 | 24.509 | events, slide |
| 14 | 6 | pass | 0.000 | 0.026 | 0.000 | 0.035 | 1.112 | none |
| 15 | 7 | pass | 0.000 | 0.012 | 0.006 | 0.047 | 0.981 | none |

At the finer step all four wash releases met speed limits.
The failed returns on the slower vacuum setting still failed.
A nominal 25 ms delay consumed part of the 170 ms budget on
these camera commands. The wet speed limit is a numerical
sensitivity question pending finer checks.

## F34e · allow the contact shoe to compress

Keep 65 g in the pad and 44 g in the carrier. At 0.50 ms
and a 21 mm/s opening demand, adding 40 or 80 N/mm axial
compliance lets the working face move faster than the rack.
The speed check applies to both. A dash indicates an absent
sensor or an inapplicable measurement.

| Case | Route | Seed | Lip mm | Mount N/mm | Compression mm | Back mm/s | Face mm/s | Late mm | Grip p05 | Flags |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0 | Wash | 42000 | 0 | 0 | — | 64.382 | — | — | 6.399 | slider_speed |
| 1 | Stick | 41066 | 0 | 0 | — | 36.399 | — | 1.431 | — | pass |
| 2 | Stick | 41095 | 0 | 0 | — | 34.601 | — | 1.187 | — | pass |
| 3 | Wash | 42000 | 14 | 0 | — | 71.981 | — | — | 6.494 | slider_speed |
| 4 | Stick | 41066 | 14 | 0 | — | 36.414 | — | 1.379 | — | pass |
| 5 | Stick | 41095 | 14 | 0 | — | 32.287 | — | 1.301 | — | pass |
| 6 | Wash | 42000 | 0 | 80 | 0.418 | 69.190 | 114.105 | — | 6.675 | face_speed, slider_speed |
| 7 | Stick | 41066 | 0 | 80 | 0.452 | 30.062 | 34.142 | 1.357 | — | pass |
| 8 | Stick | 41095 | 0 | 80 | 0.446 | 33.011 | 38.531 | 1.673 | — | pass |
| 9 | Wash | 42000 | 14 | 80 | 0.415 | 50.916 | 88.119 | — | 6.444 | face_speed, slider_speed |
| 10 | Stick | 41066 | 14 | 80 | 0.455 | 30.539 | 35.112 | 1.343 | — | pass |
| 11 | Stick | 41095 | 14 | 80 | 0.443 | 33.796 | 39.940 | 1.645 | — | pass |
| 12 | Wash | 42000 | 0 | 40 | 0.833 | 55.902 | 126.227 | — | 6.598 | face_speed, slider_speed |
| 13 | Stick | 41066 | 0 | 40 | 0.891 | 29.192 | 33.562 | 1.848 | — | switch_margin |
| 14 | Stick | 41095 | 0 | 40 | 0.864 | 26.377 | 31.068 | 1.930 | — | switch_margin |
| 15 | Wash | 42000 | 14 | 40 | 0.824 | 39.031 | 96.440 | — | 6.492 | face_speed |
| 16 | Stick | 41066 | 14 | 40 | 0.894 | 31.235 | 37.614 | 1.883 | — | switch_margin |
| 17 | Stick | 41095 | 14 | 40 | 0.855 | 28.361 | 35.955 | 1.935 | — | switch_margin |

The speeds in this table are on the upper hand, relative
to the sled. The lower hand remains subject to all gates.
The lowest 5th percentile static grip proxy was 6.40
times the plate weight. This uses pad normal reactions at
200 Hz during the unsupported wash and rinse. It omits
moments, acceleration and brush drag. The older grip_ratio
field in the CSV uses nominal capacity and cannot substitute
for measured force. Keep rigid backing for the numerical
investigation. Test the actual pad compliance on the bench.

[Per-attempt results](series.csv) · [Design](../design/transmission.md) ·
[Protocols](../paper/experiments.md). Run `python -m scripts.series_report`.
Sources include six interrupted starts separate from completed trials.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [seriesprobe](configs/seriesprobe.json) | [1](runs/seriesprobe.0000.jsonl) | 36 | 0 | 0 | 0 |
| [seriesrate](configs/seriesrate.json) | [1](runs/seriesrate.0000.jsonl) | 60 | 46 | 0 | 0 |
| [seriesstep](configs/seriesstep.json) | [1](runs/seriesstep.0000.jsonl) | 12 | 12 | 0 | 0 |
| [seriesarm](configs/seriesarm.json) | [1](runs/seriesarm.0000.jsonl) | 40 | 30 | 0 | 6 |
| [seriesopen](configs/seriesopen.json) | [1](runs/seriesopen.0000.jsonl) | 16 | 4 | 0 | 0 |
| [openstep](configs/openstep.json) | [1](runs/openstep.0000.jsonl) | 8 | 6 | 0 | 0 |
| [seriesface](configs/seriesface.json) | [1](runs/seriesface.0000.jsonl) | 18 | 8 | 0 | 0 |
