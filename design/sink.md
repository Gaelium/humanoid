# Sink insert and wet grip

The [sink experiment](../robot/sink.py) uses two arms, one freely moving
disc, two independent spring-loaded brush rails, two upright trays and
a separate spring-return button. The right hand lifts a 250 g or 600 g
flat disc from the dirty V tray. The two rails press on opposite sides
of the moving disc. After two down-and-up passes the arm moves to a
separate rinse area. The left hand presses a normally closed valve with
its pads, then withdraws. After a 1.2 s drain dwell the right hand seats
the disc and pulls clear. This assumes an empty work area and prepared
trays. It does not include a faucet retrofit or manual mixing of detergent.

## Candidate dimensions

All dimensions are in millimeters. The fixture is aligned to the robot
and centered laterally. Front and back refer to x, measured forward from
the nominal chassis origin. The interior bottom is at 505. The clean
cradle is 32 lower than the dirty cradle. The active station relies on
two separate washable pads. Keep the washing and rinse zones separated,
provide an unobstructed drain and shield powered equipment from spray.
Only use simulated loads until a supervised cold, unpowered fixture test.

| Component | Center x | Center y | Working z | Assumptions |
|---|---:|---:|---:|---|
| Dirty tray | 520 | 280 | 820 | 30 clear slot on two V faces |
| Drain tray | 520 | −280 | 788 | Same support, separate base |
| Brush pair | 665 | ±15 | 780 | 26 diameter, 246 centerline length, 4 unloaded gap |
| Rinse pair | 400 | ±118 | 780 | Two opposing 248 × 32 projected sprays |
| Water control | 324 | 285 | 684 | 8 stroke, 900 N/m, 3 to open |

Each brush translates outward up to 32 mm against 700 N/m and 4 N s/m
damping. Brush contact, reaction, trigger travel, dish motion and release
are simulated. The station assumes rigid supports for these slides, ideal
fluid supply and a constant wet contact coefficient. There is no hydraulic
model. A watertight feed, backflow protection, measured pressure and
regulated temperature require a physical installation review. A real
insert needs low-friction slide guides or flexures, compliant bristles,
drainage, cleaning access and fit to the actual sink. The cost ledger
must include this insert before purchase.

## What the proxies count

Both faces use 5 mm cells covering the entire projected disc. While the
simulated rail has 1–8 N normal force, cells in its 26 mm band accumulate
in-plane travel. The brush score counts cells accumulating 20 mm or more.
It generously assumes bristles across the full rail wherever its projected
band intersects the dish. This can overstate scrubbed area if the rail
touches only at a rim. The rinse counts 50 ms of fan exposure with the
valve open, excluding the area occupied by the fingers. Raised rims,
dishes touching other dishes and actual water transport can change the
result. Neither proxy measures cleanliness. No claims about breakables,
utensils, bowls, detergent, sanitation or water protection.

The [results](../evidence/sink.md) show why low-speed grip must be measured.
The 250 g disc drifted more than 10 mm during both 1 ms static holds at
μ = 0.15. At 0.5 ms both passed. The deliberately overloaded 600 g cases
lost the plate at both steps. See the
[MuJoCo contact guidance](https://mujoco.readthedocs.io/en/3.3.7/modeling.html#preventing-slip).
Use both timesteps and the unfavorable result pending wet pull tests.
The new pinch center is 32 mm above the top rim with 20 mm overlap.

## Reproduction

```sh
source scripts/env.sh
python -m robot.run batch rinsevalve --dev --workers 4
python -m robot.run batch valvecheck --dev --workers 4
python -m robot.run replay valvefilm-0001-953c9ac2 --capture
python -m scripts.sink_report
```

The direct approach is an intentional regression case. At the side
approach the left hand first clears the basin, then pitches forward.

## Contact limits in simulation

A [frozen-pose check](../evidence/contact.md) found both an
impossible pad penetration and a reversed brush normal on
3.3.7. Require independently bounded distance and a consistent
direction for all claimed wet-contact loads. Keep integration-step
peaks. A 5 ms moving average can be far lower. Check the second
CPU engine on the complete motion with the same command clocks
and then refine the time step. Continue to treat the sprung
rails as an assisted baseline. The [roadmap](roadmap.md)
also requires unassisted handheld washing in unfamiliar sinks.

## Signed endpoints and a second binding

The [54 release checks](../evidence/wash.md) reproduce all 38
historical scores with signed coordinates. Using the default
4.1.0 settings the 8 to 16 kHz comparison passes all four
pairs. At 1 nm it passes one. In those three disagreements
the final centers moved at most 0.003 mm while the first
unloaded reading moved up to 10.56 ms. Keep both first and
sustained clearance and sample load at the physics rate.
Do not size a release damper from unconverged loads.

The 4.1.0 multi-ray interface requires a normal output buffer
argument. Leave it empty. Both pinned versions must see a
fronto-parallel target at 1000 mm across the test image.
Depth, noise and dropout remain the only observation input.
Retain the established CPU baseline and test each version
against the same contacts before selecting one.

### Brush directions and first clearance

The [paired contact test](../evidence/wet.md) kept the native
multiple contacts between pad and dish. A scoped single brush
contact on each rail gave 24/24 at 4 kHz, compared with 5/24
original paths on the same 4.1.0 build and 0/24 with global
single contact. Confirm the actual pair dispatch when using
this CPU model. Other runtimes need their own check.

Treat the first 0.05 N crossing as an unloaded sample only.
In every scoped case both pads fell below that threshold and
at least one regained it. In case 173 the force reached 5.07 N
again and one side was loaded at the last observation. Extend
the force and clearance logs through withdrawal. Cross-check
actual separation using opposing load cells and calibrated
gaps before assigning a physical meaning to chatter.

### Lead time for the free arm

Start the pitch rotation 250 ms earlier on this [assisted
wash](../evidence/valve.md). Preserve the disc motion, button
press and brush geometry. It reduces the highest quantized
drive request to 72% while retaining the 5 ms held command.
In the revised runs a released pad can still touch again
with up to 5.75 N. Verify the actual hand has cleared the
dish before a handoff. These are the same two disc scenarios
and a fixed valve pose. For handheld washing and upper-rack
transfer plan new motions and check both wrists throughout.
