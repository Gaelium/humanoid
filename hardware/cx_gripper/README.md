# Open-top gripper fit model · cxgrip01

**For passive fit assessment on a level tabletop only.** These are
rigid replicas on two freely sliding, gravity-seated shoes. The
operator sets the opening by hand. No motor, spring, screw clamp,
rack, power, fastener or purchased guide is needed. The jaws lift
out freely. Nothing holds a payload or limits applied force. Do
not attach to the robot. No parts have been made or tested.

The first decision is whether to keep a broad working face for
both hands or give one hand a narrower nose for side access. Use
the same guide, the same starting gap and the same resting object
for each comparison. Check both entry and withdrawal. A shape that
can get in but cannot let go fails this fit check.

## Start with dimensions

Open **Guide.pdf** for the four illustrated reference sheets. Page
four is a fillable form. Print the paper reference at actual size if
desired and confirm the 100 mm bar first. The drawings use nominal
dimensions. They are independent of the print scale of the parts.

Open **Fit.html** from the unpacked kit in a modern browser for
an interactive inspection. The local page reads the actual triangle
coordinates embedded when the package was built. No network access
or browser storage is required. Select a pair, change its opening
and rotate the assembly. “Explode” lifts out the slides and stops.
The side-space calculator uses centered, parallel geometry and
screens for obvious obstructions. Inspect both the heel and toe.
A positive result gives nominal margins, never a validated grasp.
The page contains no controller or printer interface.

Use the [prioritized measurements](MEASURE.md) even without a
printer. A plain cardboard or paper outline at the specified
dimensions can rule out an opening. No home layout, image, serial
number or name is needed. Keep filled records in private storage.

## What the files mean

The generated **plates** directory contains complete 3MF layouts.
The **parts** directory contains the equivalent individual binary
STLs, one solid each. Choose one format. All lengths are mm. Keep
100% scale and the supplied print orientation. The STEP files in
**reference** show assemblies with touching surfaces. Do not slice
the assemblies as one part. No printer settings or machine commands
are embedded.

| Plate in order | STL equivalent | Purpose |
|---|---|---|
| 01_coupon | coupon and key, one each | Check lateral fit cheaply |
| 02_tray | tray_40, one | Default 0.40 mm clearance on each side |
| 03_broad_pair | jaw_broad, two identical | Reference working faces |
| 04_stop_pairs | stop_36 and stop_92, two of each | Opening limits behind the shoes |
| option_slim_pair | jaw_slim, two | 48 mm heel, 48 mm nose |
| option_wide_seat_pair | jaw_wide_seat, two | 64 mm heel, 48 mm nose |
| option_medium_pair | jaw_medium, two | 64 mm heel, 64 mm nose |
| alternative_tray_20 or 60 | one corresponding tray | 0.20 or 0.60 mm per side |

The tray is 164 × 112 mm. Allow at least 174 × 122 mm of **usable**
bed plus any extra process clearance. Check slicer placement, keep
each part on its own flat underside and inspect every layer before
any later fabrication. No splitting, stretching, embedded supports
or automatic mesh repair is intended. Select a compatible dry
filament and profile if a future build is authorized. A 0.4 mm
nozzle, 0.20 mm layers, three perimeters and four top and bottom
layers are starting assumptions. The 4 mm thick toe needs continuous
walls. A cost estimate based on effective filled volume is independent
of the slicer's infill percentage. Confirm mass and print time in the
actual slicer. No load rating follows from material choice.

## Planning estimate

At an assumed $22 per kg of PLA, 1.24 g/cm³, 40% effective solid
volume, 15% extra material and 8% tax, the reference set of plates
01 through 04 uses about **246 g or $5.85**. The same geometry at
full density uses 616 g or $14.64 under those assumptions. The
coupon and key alone are about 12 g or $0.29 in the working estimate.
The additional slim pair is about 97 g or $2.30. Print time, energy,
labor, delivery and additional attempts are excluded. These are
planning calculations without a slicer run, quotation or purchase.

## Fit sequence for a later authorized bench check

1. **Check the coupon first.** Its key is nominally 16 × 28 × 19 mm.
   Channels with one, two and three raised dots are 16.40, 16.80
   and 17.20 mm wide. The dots indicate **per-side** allowances of
   0.20, 0.40 and 0.60 mm. The key slides lengthwise in the channels.
   Use the middle option if free in both directions. Try the next
   wider option only if it binds. Prefer the smaller allowance if
   the middle option rocks and the tighter fit moves freely. If
   none works, record dimensions and stop. A coupon cannot predict
   warping over the 104 mm shoe span. Keep jaw scale fixed.
2. **Set up on a flat, empty surface.** The guide stays on the table
   with the raised marks up. Seat one shoe at each end. Rotate the
   second identical piece half a turn about the vertical axis. Flat
   contact planes face each other, thumb tabs face outward. Both
   shoes must sit flat, slide freely and lift out without force.
   At rest the top of the jaw is 87.2 mm above the table. The
   tabletop datum is unrelated to the robot's wrist height.
3. **Set an unloaded gap.** Install two equal spacers between the
   short end walls and the **outer** backs of the shoes. Move both
   shoes outward until they just touch the spacers. The wide spacers
   are 34 mm each for 36 mm opening. The thin spacers are 6 mm each
   for 92 mm. Removing both gives 104 mm. The spacers limit opening
   only. There is no latch and no automatic centering. Never stack
   spacers. The rail marks indicate 0, ±18, ±46 and ±52 mm from
   center. Read the inner faces above the shoe, not the recessed foot.
4. **Check the empty motion.** Keep hands on the outer backs and
   clear of the working faces. On five slow outward approaches record
   the gap near both ends of the heel for each setting. Stop at first
   contact when checking closure. Never squeeze. Reject a trial for
   rocking, binding, visible damage, a shoe lifting or an obstructed
   release. As a proposed screening gate, reject the fixture if any
   gap error exceeds 1.0 mm, end-to-end difference exceeds 1.0 mm,
   spread over repeats exceeds 0.5 mm or the zero-gap residual
   exceeds 0.5 mm. If measurement uncertainty crosses a limit mark
   the result unresolved. These gates apply to this jig alone.
5. **Compare access only after the empty check.** A later assessment
   can use a lightweight dry paper or foam proxy resting on separate
   supports. Keep the guide and sample supported throughout. Check
   both sides for approach, open separation and return to the start.
   No lifting, suspended mass, liquid, glass, blade, sharp implement,
   fragile finish or appliance operation. Loose parts must stay away
   from children and pets. Stop at any pinch risk or instability.
   Record each obstruction and which part caused it. Do not count
   hand assistance as robot success.

## Where the robot begins

The working section starts 26 mm above each shoe's underside. In
the robot it runs from X = 126 to 184 mm from the pitch axis.
On the jig the opening runs along x, span along y, reach along z.
Before assembly these map to robot Y, Z and X − 100. The left
piece is the same geometry rotated 180° around the vertical axis.
The 44 mm long heel is 16 mm thick. The 12 mm toe flat is 4 mm
thick and ends in a radius 2 mm half-cylinder. Broad spans are
104 and 64 mm. Each profile uses the same active 58 mm length.
The low base, thumb tabs, guides and spacers replace wrist hardware
for this measurement only. They have no robot inertia or force model.

The narrower comparison uses the working geometry of the Fable
slim hand. It does not demonstrate that its narrower palm, guard,
drive or cable routing fits. The full reference keeps the 160 mm
palm and 164 mm carrier. The tray's matching 164 mm dimension is
an overall width, not an assembly interface. A rigid printed face
cannot reproduce the grip coating, friction, flex, pad compliance,
force control or textile interaction. The monitored G8 and G9
simulations do not validate this fixture.

## Source and verification

The repository source is under `hardware/cx_gripper/`. The
separate `verification.json` records the checks and estimates for
the delivered solids. The CAD readback found no positive-volume
intersection in 140 pair checks across 28 centered assemblies.
Moving one shoe 0.5 mm beyond each of the three opening limits
produced the expected solid interference. The three guide allowances
and coupon walls also caught lateral overtravel. Every STL passed
independent checks of closed edges and vertex fans, orientation,
connectedness, bounds and volume. The 3MF reader recovered the
same vertices, faces and intended copies above the build plane.
All six STEP assemblies reopened with the expected body geometry.
The check cannot assess an actual slicer, bed, filament or print.

The kit includes the parametric solids in `source/model.py`.
Keep the original locked CadQuery 2.6.1
environment for regeneration. The generator uses the checkpoint
surface drawing as an independent reference. Each assembled position
is a rigid fit example. Collision-free motion in the ideal centered
guide follows from parallel planar translation between the two
end walls. The checks do not cover a skewed or deformed part.
Use `sha256sum --check SHA256SUMS` inside the unpacked package to
verify its contents. Store any filled forms outside the package.
