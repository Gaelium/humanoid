# Ordinary-surface pickup with simulated two-way contact

**9/10 single-sheet and 0/4 three-layer pickups on the coupled model.** The corrected native model passed 0/6. These are model, end and integration variants on three nominal starts. They are unsuitable for estimating household reliability.

The simulated arms can lift a free edge from a single flat article.
The decision depends on the model. The narrow end on the towel
changes from failure to pass when the contact region is refined.
Do not select a jaw or size its motor from these runs.

G3b–d use a complete outboard robot with wheel, arm, wrist and
hand dynamics, finite actuator force and an unmodified floor or table.
Each M request starts with empty hands and a known target. The G8
camera is absent. R8 is the rounded end. R2 has a smaller working
radius. Both hands work on the towel. One works on a solid flat
tapered approximation to a collapsed sock. The laws below are
uncalibrated. Neither model represents a hollow sock, seams or pile yarn.
No trajectory attaches the cloth to a finger.

![Movement, retention and release](figures/coupled.svg)

## Scored simulation attempts by model

Lift is the minimum over 350 ms of the highest point of the article.
The area column gives the minimum mass-weighted fraction at least
25 mm up. Require 40 mm lift, 5% area, 90% bilateral loading in
each interval, ≤12 mm tracked patch drift, release, settling and
40 mm withdrawal. In a failed pickup the drift metric can be nearly
the whole hand stroke. In that case drift measures a missed grasp.
Raised edges do not establish transport or a useful fold.

| Attempt | Item | End | Pitch, mm | Rigid kHz | Vertices | Peak / hold, mm | Area, % | Drift, mm | Contact, N | Result |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| `flexresume-0005-14ba66b3` | pile | R2 | 25 | 4 | 340 | 0.00 / 0.00 | 0.0 | 67.47 | 0.000 | collision, acquire, pair, lift, slip |
| `pilelift-0000-acd8cae3` | pile | R2 | 4 | 4 | 10,644 | 0.00 / 0.00 | 0.0 | 67.47 | 0.036 | collision, acquire, pair, lift, slip |
| `pileband-0000-45bf4267` | pile | R2 | 2 | 4 | 13,894 | 0.00 / 0.00 | 0.0 | 67.47 | 0.020 | collision, acquire, pair, lift, slip |
| `flexresume-0004-36af6c6b` | pile | R8 | 25 | 4 | 340 | 0.00 / 0.00 | 0.0 | 67.47 | 0.000 | collision, acquire, pair, lift, slip |
| `pilelift-0001-2214c8c0` | pile | R8 | 4 | 4 | 10,644 | 0.00 / 0.00 | 0.0 | 67.47 | 0.038 | collision, acquire, pair, lift, slip |
| `pileband-0001-08864a30` | pile | R8 | 2 | 4 | 13,894 | 0.00 / 0.00 | 0.0 | 67.47 | 0.021 | collision, acquire, pair, lift, slip |
| `flexplane-0001-99c53212` | sock | R2 | 25 | 4 | 50 | 0.01 / 0.00 | 0.0 | 67.18 | 1.086 | collision, pair, lift, slip |
| `sockpair-0001-67973708` | sock | R2 | 4 | 4 | 1,166 | 74.40 / 74.29 | 31.1 | 11.72 | 3.773 | pass |
| `socklocal-0001-bbc63113` | sock | R2 | 2 | 4 | 1,848 | 74.94 / 74.82 | 31.1 | 9.56 | 3.932 | pass |
| `sockclock-0000-10eac634` | sock | R2 | 2 | 8 | 1,848 | 74.94 / 74.82 | 31.1 | 9.56 | 3.930 | pass |
| `flexplane-0000-43034b7e` | sock | R8 | 25 | 4 | 50 | 0.01 / 0.00 | 0.0 | 67.11 | 1.417 | collision, pair, lift, slip |
| `sockpair-0000-06caf3f7` | sock | R8 | 4 | 4 | 1,166 | 75.13 / 75.02 | 32.9 | 7.68 | 7.082 | pass |
| `socklocal-0000-7cf536bd` | sock | R8 | 2 | 4 | 1,848 | 74.45 / 74.34 | 32.9 | 8.21 | 7.513 | pass |
| `sockround-0000-1f6913f3` | sock | R8 | 2 | 8 | 1,848 | 74.45 / 74.34 | 32.9 | 8.21 | 7.623 | pass |
| `flexplane-0003-7fc22a15` | towel | R2 | 25 | 4 | 154 | 6.78 / 0.00 | 0.0 | 67.21 | 0.404 | collision, pair, lift, slip |
| `towelink-0001-098ddda4` | towel | R2 | 4 | 4 | 4,941 | 75.08 / 74.97 | 27.5 | 12.30 | 3.414 | slip |
| `towelband-0000-b2a2a6e9` | towel | R2 | 2 | 4 | 7,147 | 75.47 / 75.36 | 27.5 | 11.34 | 3.900 | pass |
| `flexplane-0002-c3b6db7a` | towel | R8 | 25 | 4 | 154 | 11.98 / 0.00 | 0.0 | 67.16 | 0.744 | collision, pair, lift, slip |
| `towelink-0000-f277c78b` | towel | R8 | 4 | 4 | 4,941 | 75.76 / 75.65 | 29.2 | 7.08 | 4.403 | pass |
| `towelmate-0000-403f111b` | towel | R8 | 2 | 4 | 7,147 | 75.42 / 75.31 | 29.2 | 8.11 | 4.281 | pass |

## Which conclusions survive the numerical checks?

Mesh rows change nominal contact spacing from 4 to 2 mm at the
same 4 kHz exchange rate. Exchange rows hold 2 mm local spacing
and halve the rigid step from 250 to 125 µs. The full pattern retains
a 4 mm background. Values are second minus first. Require the same
decision and changes ≤5 mm in height and drift and ≤5 percentage
points in area. Matching losses do not qualify a working pickup.

| Item | End | Change | Δ hold, mm | Δ drift, mm | Δ area, pp | Same decision | Within bounds | Δ normal, % | Δ resultant, % |
|---|---|---|---:|---:|---:|---|---|---:|---:|
| sock | R8 | mesh | -0.685 | 0.523 | 0.001 | yes | yes | 6.1 | 0.4 |
| sock | R8 | exchange | -0.001 | 0.000 | 0.000 | yes | yes | 1.5 | 0.7 |
| sock | R2 | mesh | 0.534 | -2.159 | 0.001 | yes | yes | 4.2 | -18.5 |
| sock | R2 | exchange | -0.000 | 0.000 | 0.000 | yes | yes | -0.0 | -0.1 |
| towel | R8 | mesh | -0.337 | 1.028 | 0.000 | yes | yes | -2.8 | -5.6 |
| towel | R2 | mesh | 0.387 | -0.965 | 0.000 | no | no | 14.2 | 6.4 |
| pile | R8 | mesh | 0.000 | -0.000 | 0.000 | yes | yes | -44.9 | -44.9 |
| pile | R2 | mesh | -0.000 | -0.000 | 0.000 | yes | yes | -45.3 | -45.4 |

The normal column is a single-finger normal sum at the 200 Hz
observation. The resultant uses the norm of averaged force vectors
over every exchange. Opposing normals can cancel in the vector sum.
Use neither as a true high-frequency peak. Reject load sizing from
comparisons changing either peak by more than 10%. The R2 towel
drift changes from 12.302 to 11.337 mm.
The two sock time-step controls agree in pickup decision and drift,
but the contact resolution still matters. The two checks probe
different errors. No mesh-independent grip is established.

Across the 8 pairs, 7 meet the pickup agreement rule and 4 keep both load changes within 10%. The two pile comparisons agree on failing to acquire. They cannot establish agreement on force during a successful lift.

## Three independently moving articles

The stack places a flat 25.8 g sock over a skewed 21.5 g cloth
and a 38.7 g towel. Record jaw loads on each side of the top versus
the two other articles. A lower article moving up by 8 mm or its
center moving 10 mm on the table invalidates singulation. A force
of 0.05 N on the other layers during hold also disqualifies it.

| End | Local mm | Top peak, N | Lower peak, N | Lower rise, mm | Lower drag, mm | Raised area, % |
|---|---:|---:|---:|---:|---:|---:|
| R2 | 4 | 0.0361 | 0.0000 | 0.1543 | 0.00007 | 0.00 |
| R2 | 2 | 0.0198 | 0.0000 | 0.1543 | 0.00003 | 0.00 |
| R8 | 4 | 0.0383 | 0.0000 | 0.1543 | 0.00007 | 0.00 |
| R8 | 2 | 0.0211 | 0.0000 | 0.1543 | 0.00003 | 0.00 |

The coupled robot passed 0/4 stack requests. There were 0 numerical flags.
At both resolutions neither profile acquired the sock. The opposing pads met.
Measured top loads at the observation times were below 0.05 N.
Leaving the other layers alone is insufficient. The nominal 0.85 mm
descent below the initial pattern surface is comparable to the
0.60 mm sum of the initial layer separations before settling.
Test whether closed-loop surface finding would change first contact
before selecting another end. Verify on a passive fixture since
contact height and material thickness have not been measured.

## Numerical scope and runtime

The 25 mm control uses native MuJoCo 3.3.7 flex and two tangential
directions. The finer model uses a MuJoCo 4.1.0 rigid system with
240,000 Warp shell updates per simulated second after activation,
second-order area quadrature, self-contact and reaction force
and moment fed back to the wrist at every rigid step. Only the plane
and active fingers exchange forces with the sheet. The arms start
at reset. The shell activates 160 ms before the final descent.
Compare the two systems as different models. Cell pitch, constitutive
law, physics stack and integration all change together.

The corrected 25 mm native controls also missed both pile pickups.
The two native pile integrators completed 71,720 rigid steps each.
The first disallowed pair was pad against pad in both trials. Neither
raised any top area 25 mm. Agreement on these failures does not
validate either solver. The table below includes the resumed cases
in outcome counts and omits them from speed ranges.

The original four single-item `flexpickup` records retained mixed
torsional contact dimensions, with unresolved replication differences.
Their records are preserved below but excluded from the geometry
comparison. The three-layer `flexresume` successor keeps their
indices and runs just the remaining two starts.

| Solver | Cases scored | Successful | Wall seconds, min–max | Sim s per wall s, min–max |
|---|---:|---:|---:|---:|
| Native flex | 6 | 0 | 109.3–2406.9 | 0.0074–0.2445 |
| Coupled single | 10 | 9 | 239.3–609.8 | 0.0438–0.0883 |
| Coupled pile | 4 | 0 | 1113.8–1122.0 | 0.0160–0.0161 |

Wall-time ranges exclude resumed runs. A resumed shell process
includes restoring the rigid path and omits earlier computation.
The native wall total includes saved time from prior segments.
See the [full table](coupled.csv) for replay IDs, solver clocks, resume
points, minimum wheel and support margins, jaw indentation, power
error, peak contact, memory and sampled device measurements. A native
step and a shell step cover very different durations. See the
[paired changes](coupled_pairs.csv) and [material controls](earlier.md).

## Device measurements

14 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 66,346 readings the device averaged 83.5% utilization.
Maxima were 100%, 73 °C, 55.8 W and 198 MiB for the process.
The whole device used up to 1180 MiB. Host worker peak was
866.6 MiB. The driver reported
3233 software and 0 hardware thermal samples.
Recorded guard waits totaled 124.8 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Independent recordings

Physics re-executions with capture enabled are checked against each
source event, asset and score. No recording increases the trial count.
The mesh is a rendered midsurface. [Video index](contactfilm.json).

| Original | Source | View | Frames | Result |
|---|---|---|---:|---|
| `loosefilm-0000-70c326a6` | `flexplane-0001-99c53212` | sock R2 | 535 | fail |
| `joinfilm-0000-4772e372` | `socklocal-0001-bbc63113` | sock R2 | 535 | pass |
| `joinmesh-0001-d6343320` | `towelink-0000-f277c78b` | towel R8 | 359 | pass |
| `tipmesh-0000-50672821` | `towelink-0001-098ddda4` | towel R2 | 359 | fail |
| `pileview-0000-e691c6c2` | `pilelift-0000-acd8cae3` | pile R2 | 359 | fail |
| `pileview-0001-d1c5ad7e` | `pilelift-0001-2214c8c0` | pile R8 | 359 | fail |

Regenerate with `python -m scripts.coupled_report`. For an individual
run, use its recorded command in the full table. A camera view is
never used to waive a dynamics, numerical or grip failure.

The source ledger below also includes four superseded single-item
decisions, the six film repeats and all interrupted attempts.
The 20 primary contact comparisons above exclude those rows.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [socklink](configs/socklink.json) | [1](runs/socklink.0000.jsonl) | 0 | 0 | 0 | 1 |
| [sockpair](configs/sockpair.json) | [1](runs/sockpair.0000.jsonl) | 2 | 2 | 0 | 0 |
| [socklocal](configs/socklocal.json) | [1](runs/socklocal.0000.jsonl) | 2 | 2 | 0 | 2 |
| [sockclock](configs/sockclock.json) | [1](runs/sockclock.0000.jsonl) | 1 | 1 | 0 | 1 |
| [sockround](configs/sockround.json) | [1](runs/sockround.0000.jsonl) | 1 | 1 | 0 | 0 |
| [towelink](configs/towelink.json) | [1](runs/towelink.0000.jsonl) | 2 | 1 | 0 | 2 |
| [towelfine](configs/towelfine.json) | [1](runs/towelfine.0000.jsonl) | 0 | 0 | 0 | 1 |
| [towelband](configs/towelband.json) | [1](runs/towelband.0000.jsonl) | 1 | 1 | 0 | 0 |
| [towelmate](configs/towelmate.json) | [1](runs/towelmate.0000.jsonl) | 1 | 1 | 0 | 0 |
| [joinfilm](configs/joinfilm.json) | [1](runs/joinfilm.0000.jsonl) | 1 | 1 | 0 | 1 |
| [joinmesh](configs/joinmesh.json) | [1](runs/joinmesh.0000.jsonl) | 1 | 1 | 0 | 0 |
| [tipmesh](configs/tipmesh.json) | [1](runs/tipmesh.0000.jsonl) | 1 | 0 | 0 | 0 |
| [loosefilm](configs/loosefilm.json) | [1](runs/loosefilm.0000.jsonl) | 1 | 0 | 0 | 1 |
| [pilelift](configs/pilelift.json) | [1](runs/pilelift.0000.jsonl) | 2 | 0 | 0 | 2 |
| [pileband](configs/pileband.json) | [1](runs/pileband.0000.jsonl) | 2 | 0 | 0 | 0 |
| [flexplane](configs/flexplane.json) | [1](runs/flexplane.0000.jsonl) | 4 | 0 | 0 | 3 |
| [flexpickup](configs/flexpickup.json) | [1](runs/flexpickup.0000.jsonl) | 4 | 0 | 0 | 10 |
| [flexresume](configs/flexresume.json) | [1](runs/flexresume.0000.jsonl) | 2 | 0 | 0 | 6 |
| [pileview](configs/pileview.json) | [1](runs/pileview.0000.jsonl) | 2 | 0 | 0 | 1 |
