# cxguide02 · Can the longer guide actually be assembled?

The [first fit study](guide-option.md) omitted mounting heads
and tool paths. Use the same solid geometry to check a nominal
assembly. This is a computer-only clearance calculation. No
fabrication files, instructions to operate hardware or authorization
to assemble, purchase or change the working hand.

## Limit the short stroke

The [manufacturer's short-stroke guidance](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/01_Linear-_and_profiled_guideways/02_Miniature_guideways/MINI-X_Product_catalogue_EN.pdf#page=18)
applies below twice the carriage length. The length with wipers
is 50 mm. Both the 52 mm usable and 54 mm protected travel are
below 100 mm. A 115 mm rail supports at most 65 mm before end
allowances. Even using the 47 mm steel length gives 94 mm.
Do not extend commanded travel to compensate.

[Sections 8.1 and 8.3](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/01_Linear-_and_profiled_guideways/02_Miniature_guideways/MINI-X_Product_catalogue_EN.pdf#page=35)
describe an internal oil reservoir (LS) with clearance wipers and
a customer-defined push force (VD). The reservoir preserves outer
dimensions. Seek an explicit short-stroke solution, actual matched
breakaway and running force, wiper contamination protection and
service requirements before any substitution. Confirm compatibility
with the selected preload and dry household use. No lifetime,
cleanliness or friction guarantee is assumed.

## What fits through the bracket?

The [size 9 drawing and tables](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/01_Linear-_and_profiled_guideways/02_Miniature_guideways/MINI-X_Product_catalogue_EN.pdf#page=30)
give six M3 seats at 13 mm pitch on a 15 mm transverse pattern,
3 mm thread depth, and 3.5 / 6 mm rail bores on 20 mm spacing.
[The rail tolerance table](https://www.schneeberger.com/fileadmin/documents/downloadcenter/01_product_catalogues_company_brochures/01_Linear-_and_profiled_guideways/02_Miniature_guideways/MINI-X_Product_catalogue_EN.pdf#page=29)
lists hole position tolerance t of 0.3 mm and length ±0.3 mm
for this size of rail. Confirm the datum and zone convention.
A 3.0 mm shank leaves 0.25 mm radial play. A 5.5 mm head leaves
0.25 mm in the recess. A radial error of 0.30 would exceed both,
while a diametral zone of 0.30 would consume 0.15 mm before adding
spine and screw errors. Do not treat either as a guaranteed fit.

Use a 5.60 mm diameter carriage access path and ideal flat-top
90° seated envelope over a nominal 3 mm shank. The diameter and
1.65 mm overall head height are illustrated by a
[DIN 965 reference](https://static.mercateo.com/a0/a9ebb46da4d94f64a151322fe6150be5/pdf/tds_din_965.pdf?v=1#page=1).
A [5 mm reference screw](https://www.tme.com/us/en-us/details/b3x5_bn661/bolts/bossard/1212788/)
lists a 5.5 mm head. Even nominal parts need the actual taper,
shank transitions, driver diameter and thickness stack checked.
[Böllhoff's M3 ISO 10642 data](https://eshop.boellhoff.de/out/media/pdf/ISO_10642_Stahl_10.9___en.pdf#page=1)
give a 5.54 to 6.72 mm diameter range. Use the upper value as an
adverse **envelope** only. A failed check excludes interchange by
standard name alone. It cannot reject every manufactured screw.

Compute ideal flush projection at 5 and 6 mm overall length through
the 2.7 and 3.0 mm sections. Treat 3 mm as the maximum available
hole depth. Thread runout, incomplete lead, required bottom clearance
and actual length tolerance reduce useful engagement. A nonnegative
nominal gap alone cannot qualify retention or thread strength.

## Dry geometric checks fixed in advance

Reuse the [original access method](../cad/access.py). Check both
mirrored slides. For each rail hole screen the 5.9 mm axial envelope
against the spine, yoke, axle, both rails and both blocks with
the blocks at 0 or 52 mm travel. One unobstructed position per
hole is necessary. Keep the blocks on the rails. Record which
holes are covered at each position. Check an oversized rail tool
as a positive interference control.

At the maximum **usable** opening of 104 mm test full paths to
the twelve bracket seats with the stems and racks present, prior
to adding the core and skin. Include ideal nominal seated heads
and the 6.72 mm approach separately. Record paths blocked by the
subsequent pads. Check the existing rack and sleeve tool envelopes
with the changed guide. Check both slides and require
the nominal accesses to be unobstructed. Report every intersection
greater than 0.001 mm³ and the limiting nominal clearances.

Keep the previous load and edge vetoes. No test of thread fit,
load transfer, preload, driver handle, attachment of the outer
cartridge, motion between positions, machining or actual parts.
