# F39m · passive fit strip

The first question is whether a longer shoe will run between the
rails without tipping or wedging. Keep the comparison unpowered.
Use no spring, pin, lubricant or fastener. The loose parts are
small. Work over a tray, keep them away from children and pets
and account for all six after the check.

## Local files

The archive contains a drawing (`strip.pdf`), eight STEP solids in
test orientation, eight STL meshes in print orientation, this guide,
blank `measurements.csv`, `checks.json` and `SHA256SUMS`. Keep the
files together. Verify with `sha256sum -c SHA256SUMS` after extracting.
Keep filled copies separately in local storage. Use millimeters at
100% scale and check the strip is 40 × 42 mm. Print the strip open
side up, the lid flat and the six test blocks as supplied. The 2 mm
cut goes in the upper left of both strip and cap. There are no
printed labels. Mark the ends on a separate work mat before removing
the pieces.

Start with one set in the intended process. With every part solid,
the eight shapes use 12.44 cm³. Assuming 1.24 g/cm³ plastic, 25% extra
and $20 per kg gives about $0.39 for material if the printer and
filament are already available. Substitute the actual spool and slicer
estimate. This excludes setup, metrology, labor and failed parts.
The decimal places on the drawing only identify the model geometry.
Do not assume the process holds ±15 µm.

## Compare all four channels

1. Record the process, orientation, copy ID, instrument, uncertainty
   and any edge flare or bow. Measure the individual blocks and each
   pocket before fitting. Use a flat reference for the cap and both
   rails. Check actual channel depth from the rail tops to the floor.
   Mark unresolved dimensions as unknown. Keep the first sample as
   made. Any deburring, sanding or scale change starts a new copy.
2. Check each side separately at X = −9 or +9 mm from the vertical
   centerline. Lay one depth piece on the 4 × 3.5 mm face. Set the cap
   down gently without pushing. At nominal heights, Short clears by
   0.12 mm, Flush touches and Reject holds the cap up 0.15 mm over the
   block. A tilted cap can give another reading at the rail. Measure
   above the block and note rocking. Remove the block before continuing.
3. Stand Wide Reject with 1.50 mm along X and 5.05 across Y. It must
   stay out of the 4.90 mm pocket. Never force it in. If the width
   or depth controls do not separate as expected, stop there and
   record a failed or unresolved process check. Record observed
   dimensions before interpreting any difference between the shoes.
4. Stand Old in A and C, Long in B and D. The thinnest dimension
   follows X and 4.80 goes across Y. Inspect each loose fit with
   the cap off first. Then set the cap down and retain it lightly at
   the rails. Gently tilt the strip along X from side to side over the
   tray, keeping the open face upward. Observe travel from end to
   shoulder through a clear lid if available, or lift the lid after
   each direction to confirm the resting position. Count only
   confirmed complete round trips. Note partial trips and the
   tilt used. Stop on binding, escape, cap lift, damage, tipped
   parts or a test that cannot be observed.
5. Try up to five round trips per side. Repeat with the two shoes
   exchanged between channels to help distinguish the channel from
   the block. Use the same tilt and cap handling. Log missing
   observations rather than filling them as successes.

A failure of either long shoe assignment on B or D rejects this fit
for that process. Even 20/20 confirmed primary round trips on B and D
are only a reason to measure repeatability on another copy. Sliding
under gravity depends on surface friction. A stopped part alone does
not establish why it stopped. A nominal pass gives no information
about spring force, fatigue, operation near a hand or food contact.
This strip cannot test the drive.

## Rebuild in the repository

From the project root with the CPU environment and local CAD setup
installed, run the following commands. Use `bash scripts/cad-setup.sh`
if the local CAD environment is absent.

```sh
source scripts/env.sh
.local/cad/bin/python -m hardware.cad.follower
python -m hardware.cad.strip_audit --local
python -m scripts.strip_kit
```

The zip lives in `.local/fit/follower/strip-kit.zip`. Its STEP headers
include rebuild times. The geometry audit compares independent
volumes and bounds, step re-import and intersection, stored STL hashes
and poses. Preserve the public record when regenerating.
