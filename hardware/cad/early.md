# Early cartridge · F41a unpowered fit

This revision is for checking geometry only. The assembly is a CAD
reference. It does not authorize a physical build, purchase or powered
test. Do not use working springs, a motor or an external load. Keep
the small loose parts contained and accounted for. The modeled force
at a hard stop exceeds the proposed 36 N limit. The structure, stop
strength, retention, sealing, sensing and failure response are open.

## Identify the revision

The new drum has stop openings with half-height 6.0344 mm and
a 0.270 rad angular limit on the 17 mm stop orbit. The prior
housing uses a 0.300 rad limit. Keep the parts separate. A longer
follower, different shoulder and shorter stop are a set. The
new secondary would reach solid height before the earlier stop.
The symbols B and D refer to [the unpowered fit strip](strip.md).
B is on the positive Z side and D on negative Z. Values in the
drawing are nominal geometry. They do not express achievable
printing precision.

The local archive `.local/fit/early/early-fit.zip` contains

- `early.pdf` and this document.
- `reference.step`, the complete neutral 41-solid assembly in
  wrist coordinates. It includes keep-outs and idealized drive
  parts. Never send it as a combined print or machine file.
- `early_drum_pinion.step` and `early_shoe_0_pos.step`, the
  changed output and one new follower in their installed poses.
  All four followers have the same dimensions.
- Corresponding STL files translated to nonnegative coordinates.
  STL units are mm. The drum axis is X in these files.
  Select orientation and support for the process, or inspect it
  digitally. A flat view of the pockets cannot verify axial depth.
- `early.json` for source and file digests, `measurements.csv`
  for a future cold fit and `SHA256SUMS` to check the package.

## Suggested order for a later cold fit

Use the strip and its negative controls first. It costs much less
to reject an unsuitable process there. If those controls cannot
resolve the long follower, label the full fit unresolved. Check
all dimensions including seam, burr, support damage, warp and lid
flatness. The proposed 0.10 mm across-slot and 0.12 mm axial play
are total clearances. The intended spring-length allowance is
only 0.0225 mm. It cannot be inferred from a sliding print.

For a future authorized unpowered check use only the empty
drum, loose blocks and a flat reference for the lid. Seat neither
pins nor springs. Use a tray and a separate labeled space for each
piece. Check the short and long dimensions of each loose block
against the sheet. With the pockets facing up, each block belongs
across its own slot, 1.50 mm along the slot and 5.18 mm deep.
Record whether the shoe can translate without tipping or forcing
and whether the narrowed center retains it. Measure the axial play
under a flat reference that reproduces the modeled 0.20 mm lid
stand-off above the drum face. Resting a lid directly on the drum
would reduce depth to 5.10 mm and give a misleading failure.
Retain the first readings before any finishing. Keep filled sheets
and process data in ignored local storage.

A loose fit under gravity cannot prove a loaded follower will
return, survive wear, resist moisture or hold a selected spring
length. The fit strip remains the first suggested print. The
[passive guide experiment](../slide.md) addresses a separate
uncertainty.

## Reproduce the modeled fit

Use the local CAD environment described in [the CAD guide](README.md).
The direct checks and drawing use the ordinary CPU environment.

```sh
source scripts/env.sh
.local/cad/bin/python -m hardware.cad.early_model
python -m hardware.cad.early_audit --local
python -m scripts.early_kit
```

The generator compares the entire result with the published record
before replacing any prior geometry. Verify `sha256sum -c SHA256SUMS`
inside a separate local extraction. The earlier Middle kit remains
unchanged.
