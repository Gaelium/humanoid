# Simulation evidence for household decisions

Working register on `codex-development`. Local `SIM_TO_REAL_AMENDMENT.md`
approved 18 December 2026 Central time. Baseline Codex `575e323`,
Fable `9824e71`. A1 denotes the first registered amendment protocol
at SHA-256 `cd8bdfee6db643b2f67ac79e398fec428f0b0a10c813626f481a3eed2e4e36ca`.
Levels follow section 5 and apply only to the stated comparison.
Evidence gives level, source type and independent physical group count.
A dash means unmeasured. Open entries have no reviewer yet. Codex
prepared provisional entries for Fable to challenge. No final sets
have been opened. Device runtime and numerical agreement do not count
as physical calibration. Keep all individual readings private.

| ID | Quantity and units | Simulated | Measured | Error and uncertainty | Evidence | Outcome | Review | Decision changed |
|---|---|---|---|---|---|---|---|---|
| R1a A1 | Separated box distance, mm | — | — | Analytic control due | 0 none n=0 | unresolved | open | Keep original distance check |
| R1b A1 | Margin after geometry change, mm | — | — | Recompiled control due | 0 none n=0 | unresolved | open | No broad-phase assumption |
| R1c A1 | Jar to shelf penetration per step, mm | — | — | Analytic control due | 0 none n=0 | unresolved | open | Keep original shelf monitor |
| R1d A1 | Bristle to worktop penetration per step, mm | — | — | Analytic control due | 0 none n=0 | unresolved | open | Keep brush monitor |
| R1e A1 | Missing multi-ray hits, count | — | — | Compare single rays | 0 none n=0 | unresolved | open | Keep original G8 camera control |
| R1f A1 | Box edge crossings of a 2D flex, count | — | — | Version controls pending | 0 none n=0 | unresolved | open | No engine change |
| R2a A1 | Invalid stereo depth by material, % | — | — | K1 required per setup | 0 none n=0 | unresolved | open | No sensor substitution |
| R2b A1 | Boundary depth error by material, mm | — | — | K1 independent reference required | 0 none n=0 | unresolved | open | Preserve occlusion veto |
| R2c A1 | New false clearances, count | — | — | No labeled pairs | 0 none n=0 | unresolved | open | Any unresolved new case blocks adoption |
| R2d A1 | Paired placement on 75 public G8 requests, count | — | — | [Eight selected mugs](cx/INTEGRATED_RESULTS.md) do not cover these pairs | 0 none n=0 | unresolved | open | Retain single right housing |
| R3a [03](cxcloth/results03.md) a063237 | Corrected scalar FAST drape coefficient, unitless | 0/9 within 0.05 | 9 published fabrics | MAE 0.1885, Wilson success 0–29.9% | 0 published n=9 | fail | provisional | Reject calibrated drape claim |
| R3b [03](cxcloth/results03.md) a063237 | Tensor KES drape coefficient, unitless | 2/9 within 0.05 | Same 9 fabrics | 1 numerical failure, Wilson 6.3–54.7% | 0 published n=9 | fail | provisional | No general KES switch |
| R3c A1 | Free overhang, mm | — | — | K2 limit 20% | 0 none n=0 | unresolved | open | No stiffness choice |
| R3d A1 | Two-point hanging outline, mm RMS | — | — | K2 limit 15 mm | 0 none n=0 | unresolved | open | Keep shape model unvalidated |
| R3e A1 | Slide onset on counter, degrees | — | — | K2 limit 3° | 0 none n=0 | unresolved | open | No counter friction fit |
| R3f A1 | Slide onset on same fabric, degrees | — | — | K2 limit 3° | 0 none n=0 | unresolved | open | No cloth friction fit |
| R3g A1 | One half fold, layer crossings | — | — | K2 limit zero | 0 none n=0 | unresolved | open | No folding claim |
| R4a [A1](design/pendulum.md) | Additional jaw delay, ms | — | — | 97 third-party logs, no installed unit | 0 published n=0 installed | unresolved | open | Keep current jaw response pending M1/M6 |
| R4b A1 | Wrist play, degrees | — | — | Installed spread unknown | 0 none n=0 | unresolved | open | Keep play and delay separate |
| R5a A1 | Cabinet underside clearance, mm | — | — | K3 same datum twice | 0 none n=0 | unresolved | open | Bracket base approach before reach change |
| R5b A1 | Overhead projection, mm | — | — | K3 same datum twice | 0 none n=0 | unresolved | open | Check wrist path in private scene |
| R5c A1 | Clear turning rectangle, mm | — | — | K3 same datum twice | 0 none n=0 | unresolved | open | No new chassis envelope |
| K5a [A1](hardware/cx_gripper/FACES.md) | Bare PLA blanket retention | No matched test | Acquired then slipped | Uncontrolled force | 0 own n unknown | unresolved | provisional | Separate pickup from retention |
| K5b A1 | Local tape blanket lift height, mm | No matched test | Greater partial lift | No force match or slip trace | 0 own n unknown | unresolved | provisional | Prioritize a replaceable local cap |
| K5c A1 | Taped sock losses, count | — | None observed | Unknown denominator | 0 own n unknown | unresolved | provisional | No rate estimate |
| K5d A1 | Jaw-relative material slip, mm | [Short 12.781](cxcloth/results15.md) vs 12 | — | Manual lift height is a separate quantity | 0 none n=0 matched | unresolved | open | Preserve simulated failure and limit |
| K5e A1 | Sticking, marking or residue on release, count | Adhesion absent | — | No instrumented observations | 0 none n=0 matched | unresolved | open | No material selected |
| K5f [19](cxcloth/results19.md) 575e323 + ee06f69 | Short higher motion, μ 0.975, tracked displacement, mm | 9.961 vs 12 | — | One matched simulated case, no force-matched measurement | 0 none n=0 matched | unresolved | provisional | Retain replaceable cap and require Long |
| K5g [19](cxcloth/results19.md) 575e323 + ee06f69 | Short higher motion, μ 0.975, residual load, N | 0 | — | Adhesion and fabric damage unmodeled | 0 none n=0 matched | unresolved | provisional | Keep clean release a physical gate |
| K5h [19](cxcloth/results19.md) 575e323 + cf02d2a | Long higher motion, μ 0.975, tracked displacement, mm | 7.161 vs 12 | — | No matched jaw-relative trace or force | 0 none n=0 matched | unresolved | provisional | Preserve geometry and prioritize a flush replaceable face on both patterns |
| K5i [19](cxcloth/results19.md) 575e323 + cf02d2a | Long higher motion, μ 0.975, residual load, N | 0 | — | Adhesion, edge lift, residue and marking remain unmeasured | 0 none n=0 matched | unresolved | provisional | Keep physical release and seam checks open |

R1 is for Fable's separate review shift. Include 3.3.7, 4.1.0 and
4.2.0 separately, including unsupported operations. For R2 and R3
expand the pending entries per material, method, condition and split
before entering measurements. A failed comparison with published
data cannot earn level 3 agreement. Do not add evidence levels.

The [R3 and R4 comparison plan](cxreal/CLOTH_SERVO.md) fixes the cloth landmarks, crossing check, contact comparisons and delayed actuator requests before further scoring. The two-step combined Long force control checks the implementation only. It supplies no physical material coefficient or grip result. No new K1–K5 measurements or installed servo data have been used.

[Long acquisition](cxcloth/results20.md) verified 480/480 opposed checks, zero lower load, 74 loaded jaw observations and 6.512 mm minimum heel clearance for the combined face. It stops before lift. K5 material slip and clean physical release remain unresolved at level 0.

## Which part of the finger should change first?

Prioritize the [flush local cap](hardware/cx_gripper/FACES.md) at the
existing 64 mm tip width. Keep the broad heel and include the
continuous face as the comparison at equal material and thickness.

* In the [friction-only lifts](cxcloth/results19.md), the minimum
  sampled distances to the heel and insert end were 6.483 and
  3.317 mm on Short, 5.625 and 11.423 mm on Long. All 529 loaded
  finger samples cleared the 0.02 mm uncertainty band. The uniform
  law leaves a seam and its effect on release untested.
* The [two integrated mug carries](cx/results/cxplace03_opening.json)
  showed no tip or strip contact at any of 215 sampled instants.
  The local cap leaves the heel unchanged. There is no evidence
  here that it would fix the mug's 12.304 mm drift. Check grasp
  geometry independently.
* All 4,637 [G9 spoon contacts](cx/results/cxspan03_recovery.json)
  landed on the flat tip strip (2,620) or its rounded nose (2,017).
  A 48 mm span would lose recorded opposing
  support on 251 of 375 opposed frames. Keep the full width and
  inspect both end radii and edge lift in a future fit comparison.

These are simulated contact observations on known tasks. They do
not establish a seam tolerance, material choice, safe load or
measured retention benefit. A sticking or snagging join still vetoes
the cap even if grip improves. Keep K5 at level 0.
