# A flat seat for a removable jaw end

F45a,b · Dry inspection parts. Keep all actuators disconnected.
Refer to [the original assembly](cad/README.md) and
[the revised tab](fea/README.md). The local inspection archive
contains matching short and long parts plus a digital assembly
for each and a blank measurement log. No build or load rating.

![Shoe seating surfaces](../evidence/figures/seat_inspection.svg)

## Geometry in the positive jaw frame

X points forward from the pitch axis, Y out from the grip plane
and Z across the hand. A longer seat can still use the same
8 mm radius tip, 64 mm nose and 104 mm heel. Both bearing faces
meet at Y = 5 mm. The outside of the smooth 1 mm skin at Y = 0
remains the contact datum. Moving the old shoe up against its
support instead would change the pair's opening by 0.40 mm.

| Dimension in mm | Short | Long |
|---|---:|---:|
| Stem end X | 134 | 164 |
| Pocket end X | 134.2 | 164.2 |
| Bearing over solid core X | 126–134 | 126–164 |
| Stem and slot half width Z | 19 / 19.2 | 19 / 19.2 |
| Support depth Y beyond X = 134 | — | 5–12.5 |
| Core clearance axes X | 130 | 130, 158 |
| Axes Z at each X | −11, +11 | −11, +11 |
| Stem pilot Ø | 2.5 | 2.5 |
| Head recess to core clearance Ø | 6.2–3.3 | 6.2–3.3 |
| Axial depth of cone | 1.45 | 1.45 |
| Straight bore depth into stem at X = 130 | 9 | 9 |
| Straight bore depth into stem at X = 158 | — | 6.75 |

STLs have individual origins. For assembly add the base vector
in the corresponding `fit.json` file entry in millimeters. The STEP
files retain their part coordinates. Use the STEP assemblies for
fit and the full-scale PDF to identify the pilots. The projected
tip outline is an envelope. Compare the flat bearing on the bare
parts, independent of any coating or fastening.

## Cheapest rejection test

1. With scrap material, inspect one unpowered section or mockup.
   If printing, start with the long stem and a rigid core. Leave
   off the skin. Check scale against the 50 mm gauge. Keep the
   older pair as a control if available.
2. Inspect both straight service grooves with the core off.
   They are cut at Y = 6, Z = −18 and −3, with a 3.05 mm
   radius. First access the carriage. Fit the matching core
   from the inside with no force. The planned head paths require
   removal of the skin for service. The digital access probes
   are undersized and establish only nominal geometry.
3. Check for rocking, a visible gap, blocked access or head
   protrusion. Measure the slot, end relief and unloaded
   position at X = 155. Record three independent reseatings,
   uncertainty and any binding. Stop on interference. Do
   not force mismatched pairs. If measurement uncertainty is
   similar to the gap, leave the result unresolved.
4. Reject a change in inside datum over 0.10 mm per shoe,
   any rocking above that level at X = 155 or any occupied
   access path. The 0.10 mm screen reserves half the old
   gap for fabrication error. It cannot qualify compliance.
   Require an instrumented retained fixture and a separate
   engineering review before any load or powered test.

CAD uses pilot voids, head envelopes and point masses. It does
not include screw elasticity, threads, pullout, bearing strength,
washers, inserts or the contact this fastening creates.
Never use the [balance estimates](../evidence/seated.md)
to size a torque or set preload. Dry fit is the first rejection
screen. The rear opening around the long support needs a removable
seal. Do not expose this sample to food, liquid or live machinery.

## Cost and replication

The [hand estimate](hand-cost.md) already allows for original
hardware. The longer version introduces eight extra fastener
positions per robot, plus a change in the seal. For sensitivity
only, allowing $0.10–0.50 per extra fastening increases the
$2,736.10 optical scenario to $2,736.90–2,740.10 before any
fabrication, thread retention or seal changes. These are assumed
allowances. Nothing has been purchased or qualified. The model
adds about 16.3 g for the four slides combined.

After the [prerequisite CAD exports](fea/README.md), run from
the repository root with the native environment active.

```bash
.local/cad/bin/python -m hardware.cad.seated
python -m hardware.cad.seated_check
python -m scripts.seated_report
python -m scripts.seat_kit
```

The folder `.local/fit/seated` holds the inspection archive,
assemblies and per-pose caches. Only the hashes, compact digital
fit data, source and review figures are published. Keep actual
household measurements local.
