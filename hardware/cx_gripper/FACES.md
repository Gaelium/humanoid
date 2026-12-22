# R2 · Replaceable contact faces for textiles

**First candidate for a measured comparison** — a smooth, low-tack
silicone face on the rounded end, compared with smooth nitrile
rubber and a polyurethane elastomer of the same installed outline.
Keep the rigid control. Test actual resistance to tangential slip,
unloaded separation and fabric damage together. A measured clean
release is a condition for choosing a surface.

This is a design and verification plan. No physical work, prints,
purchases, adhesives, powered motion or added loads are requested.
The open-top [fit kit](README.md) has freely removable slides and
must never be used as a load fixture. Manual observations stay in
the private engineering log. They motivate comparing contact faces
without assigning coefficients or trial counts to them.

## The same installed silhouette

Use the [existing installed R2](../cad/surface_pair.py), with its
1 mm skin allowance, not a coating over a finished replica. The
finished toe is 4 mm thick with a 2 mm end radius and 64 mm span.
Its rigid insert has a 1 mm radius. The heel is 16 mm thick and
104 mm wide on the reference hand. Keep the inside contact plane
at Y = 0 and the end at X = 184 mm. A layer of thickness t over
each finished jaw would reduce the opening by 2t, change the radius
and confound the material comparison. The CAD identity of an
observed physical part must be checked separately.

| Candidate | Exchangeable portion | Decision it resolves |
|---|---|---|
| Local cap | Last 12 mm of each flat at the toe and its half-round end. Starts at the shoulder at X = 170 mm. | Preserve the heel for rigid work, minimize consumable material and keep the fasteners on their existing service path. Check the transverse join on the grasping side for snags. |
| Continuous face | Entire inside plane from X = 126 mm through the toe, around the end and back to X = 170 mm. | Remove the transverse join from the pinch. Inspect support over recessed heads and remove the face before servicing them. |

Both options allocate 0.90 mm to the exposed elastomer and 0.10 mm
to a recessed, replaceable attachment layer. These are nominal dry
envelopes. A real backing, primer, pocket, stretch, adhesive squeeze
and dimensional change must fit **inside** the same millimetre. No
adhesive may be presented to the article. Reject proud joins, curled
edges or detached skins. A preformed cap avoids assuming that a flat
strip can bend to this radius without springback. At the elastomer
mid-plane a flat 0.90 mm strip bent to a 1.55 mm radius would see
about 29% outer-fiber engineering strain under simple pure bending.
That estimate gives neither a material limit nor a service life.

Keep the guide, stem, core and two opposing closing planes unchanged.
The dry CAD check compares material volumes against the original,
tests for missing volume and overlap, reads the STEP bodies back
and checks a deliberately misplaced cap. This is a nominal fit check.
It does not establish peel resistance, fastening, structural strength,
clearance while changing a skin or access inside the complete robot.

## Which surface to compare

| Surface | Acquisition question | Retention question | Clean release or veto |
|---|---|---|---|
| Bare rigid control and existing tape observation | Did a fold enter both sides or only one? | How much load was actually supported when motion first appeared? | Keep as references only. Uncontrolled force or a thickness change prevents attribution to composition. |
| Smooth silicone elastomer with low surface tack | Can it conform to a thin fold without pushing it away or picking a second ply? | Measure first sliding and sustained resistance after dwell. Check creep at the rounded end. | Reject sticking after opening, lint pickup, residue or drag on withdrawal. |
| Smooth nitrile rubber (NBR) | Does a firmer face preserve the edge while gathering it? | Compare slip on the same material in both yarn directions and at equal normal load. | Check transfer, marking and visible wear. Reject if extra squeeze is required for the same task. |
| Smooth polyurethane elastomer | Can a thin, supported face roll onto the fold without plowing it? | Compare resistance before and after repeated contact. Measure permanent set and edge lift. | Reject binding, shear-induced peeling or a slow return to the nominal datum. |
| Soft closed-cell backing under a smooth film | A secondary option only if contact area remains inadequate. | Determine how much travel and time-dependent compression consume the 1 mm allowance. | Reject delayed recovery and trapped folds. No extra thickness or exposed cellular edge. |

These are testable questions. Surface finish, textile weave, load
and direction can reverse a ranking. Avoid exposed hooks, harsh
ribs, aggressive knurling, loose particles and tack as the means of
retention. Leave the opposing surfaces smooth for the first comparison.

### Evidence that changes the test

[Donaire et al., Table II](https://www.iri.upc.edu/files/scidoc/2360-A-Versatile-Gripper-for-Cloth-Manipulation.pdf#page=6)
reported that a 15 g silk sample with another 70.5 g held through
the 20 s observation with the high-friction surface active and
slipped immediately in their other setting. At another 125 g the
activated condition averaged 13.33 s. The towel responded differently.
The apparatus and load path differ from R2. Keep time to slip and
an explicit observation cutoff, separately by fabric.

[Herz and Kyosev](https://cdatp.publia.org/cdatp/article/view/140)
examined fabric bending and compressibility alongside friction.
[Experiments with shaped contacts](https://zkks.w3.kanazawa-u.ac.jp/papers/ICRA2014.pdf#page=1)
found the preferred stiffness depended on surface curvature. This
motivates separating compliance from friction and distinguishing
flat contact from the rounded end. [PFA's gripper pad overview](https://www.pfa-inc.com/gripper-pads-overview/)
identifies commercial nitrile and silicone options. Its metal test
values cannot calibrate textiles. [Spiers et al.](https://www.eng.yale.edu/grablab/pubs/Spiers_RAL2018.pdf#page=2)
used a deformable urethane surface to change friction for manipulation.
No actuator or material specification transfers from those devices.

## Measurements in order of value

1. **From existing observations**, identify the part version, which
   finger and surfaces were covered, whether the curved end was covered,
   whether the tape was smooth side out, and any bunching at its edge.
   Record any known change in gap, backing thickness or layer count.
   Unknown entries stay blank. No new lift is needed.
2. **At slip onset**, distinguish fabric sliding on a face, a fold
   pulling out between plies, the entire article moving on its support,
   and the fingers opening. Note the portion still supported, any
   known elapsed time, whether fabric followed one face on release,
   and any transfer or visible damage. A partial lift cannot supply
   suspended weight from the whole article's mass.
3. **From existing dimensions**, prioritize unloaded toe thickness,
   radius and actual closed gap, then fabric identification, dry mass
   if available, fold or hem, thickness, direction and support type.
   Preserve labels or measurements privately. No product purchase,
   operation or added test is needed.
4. **Future instrumented work, separate authorization required.**
   Compare the same articles and support, pose and fold in
   counterbalanced order, including unsuccessful pickups. Specify
   a retained, force-limited fixture, instrumentation, safe loads,
   material compatibility and stop conditions before approving it.
   Measure both normal forces, tangential force at onset and during
   motion, motion relative to each face, pressure distribution if
   available, compression and recovery, and force after opening.
   Include a supported flat sample and a rounded fold. At least five
   paired repeats per condition would screen variability. A separate
   unfamiliar sample is needed to evaluate transfer.

Report acquisition, maximum partial rise in the world frame,
jaw-relative slip, time to first motion, time to loss, hold duration,
opening, separation, any continued following or recontact, damage
and lower-ply pickup in separate fields. A held sample at the
observation cutoff gives a lower bound on time to loss. A release
unobserved stays unknown. Do not substitute the commanded stroke,
a rise estimate or the user's hand effort for tracked displacement.

The [fixed-geometry Warp comparison](../../cx/CUFF_FACE.md) first
tests effective friction and compliance individually and together.
The 12 mm gate applies to the tracked material patch relative to the
tool. It includes rotation and strain and cannot be equated with
surface sliding or the rise of a blanket. The current nonadhesive
contact law requires a separate release check on real surfaces.
Treat any measured sticking, residue or persistent pull-off force
as a model discrepancy. Keep the part and bill unapproved.

## Digital inspection package

Use the four STEP bodies for **one** option in their original
coordinates. Combine `reference_core.step` with the `surface`,
`attachment` and `retained` files sharing the same prefix, either
`cap` or `continuous`. The retained material fills the rest of the
original R2 cover. The other option is a separate replacement.
The parts do not define manufacturing allowances. These are
engineering reference solids for one jaw. No assembly movement,
fabrication or load test is implied.

`check.json` records the original checksums, volumes, pairwise
overlap tests, independent section area checks through the geometry
reader and STEP readback. `blank_retention.csv` separates rise bounds
from slip displacement, with distinct references, both pad forces,
observation cutoff and release. Keep blank entries for unknowns
and filled rows in private storage.
