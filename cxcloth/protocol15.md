# cxcloth15 · Transfer the same pickup to two different sock patterns

## What can this change?

The combined R2 pickup on one simulated cuff survived pressure
discretization tests. The original R8 reference again lost the
sock. Neither tests transfer to other garments. Before selecting
finger geometry, test whether the small-radius controller can
lift a smaller and a larger item from the same pile. Use public
development conditions only. The dimensions and masses below
are engineering perturbations. They do not represent measured
textiles or the population of garments in a home.

## Fixed panel

Keep the two lower articles, table, machine and coordinate system
of [cxcloth09](protocol09.md). Change only the upper article's
pattern dimensions, mass and initial pose relative to the bottom
towel. Use the same tapered toe and offset heel chart. Each top
article is a collapsed, single-surface model at 4 mm thickness.
All layers are dry, initially flat, unpinned and free to move.
Use the same friction, material law, nominal 4 mm maximum pitch,
gravity, refits, internal contact checks and Stagger12 integration.
Regenerate mesh and mass fractions. Never resize the rendered
geometry after simulation.

| Pattern | Length × width mm | Mass g | Center offset mm | Yaw offset rad |
|---|---:|---:|---:|---:|
| Earlier, for comparison only | 202.76 × 83.79 | 25.8 | +8, −14 | +0.13 |
| Short | 168 × 70 | 18 | −10, −21 | +0.04 |
| Long | 228 × 80 | 32 | +12, +4 | +0.21 |

The two new patterns remain inside the width range of the
existing isolated barrel verification. Wider items reaching the
end caps require an additional numerical control. No tuning,
resampling or replacement on a failed cell.

Run short control, short combined, long combined, long control.
Recompute approach geometry from true pose as in original
M mode. Compare the earlier motion (1 mm aim and 0.85 mm
compression) against the combined motion (5.5 mm aim and
1.10 mm compression). Both use the same R2 hand with 36 mm
opening and 2.3 N effort command, the same staggered material
sites and the full original motion timing. Retain infeasibility,
early loss, added faults and any lower-article pickup.

## Verification and gates

1. Confirm the nominal R2 reconstruction. Per pattern require
   identical initial mesh, mass, placement and rigid assets for
   both paths and a changed upper mesh from nominal. Verify
   every integrated vertex weight, fixed accumulation bound,
   actuator feasibility, and independent CPU checks of the two
   consecutive loaded contact steps and release. Keep any path
   fault as a refusal. Use authenticated setup records before
   GPU execution.
2. Run all admissible Grip stages first with the blocking-wait
   Warp solver and the original native feedback. Check the
   complete saved prefix, continuous films, 9,682 exchanges,
   grip closure and the original 50 mN diagnostics. Preserve
   margins, missed samples and early flags.
3. Continue to complete Hold, Release, Withdraw and Settle for
   every valid numerical prefix, even after a missed acquisition.
   Read back all 172 blocks, 34,201 exchanges and 449 simulation
   frames. Require exact hashes, no warnings, positive coverage
   margin, and preserve the original pickup, support, slip,
   lower article, release and numerical gates. Keep the nominal
   archived reactions only as a provenance and distinctness
   check. They are not a target for the changed patterns.
4. Require both combined attempts to pass, at least one paired
   gain and no loss before proposing broader *simulation* tests
   on this basis. Score each full motion once. A geometry
   refusal is a failure. A safety interruption is incomplete
   pending explicit review. Never credit a grip or force sample
   as a pickup. Report paired counts and individual outcomes.
   The two deliberately different patterns do not provide
   population confidence intervals.

This protocol concerns pickup, carry and return. It supplies
no evidence for unfolding or folding, acquisition from a
wrinkled pile, physical material calibration or camera-guided
execution. Neither branch's holdout is used.
