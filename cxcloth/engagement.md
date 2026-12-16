# Cuff engagement · choosing the next reversible test

The [control](results09.md) gives the inboard pad intermittent
traction. The opposite pad misses the sock, the median edge hardly
moves, and the top [stays below the slot](results11.md). The existing
[aim comparison](protocol09.md) tests contact near closure. If that
improves normal load without lifting the edge, would earlier opposing
contact provide a useful change in geometry? The following calculations
scope a later sensitivity test. They do not change the current
experiments or define success.

## Available material

Use a level cross-section in mm. Let A be the hand center's distance
inboard of a straight edge, R the end radius, g the opening between
the end surfaces and t = 4 the nominal top thickness. Directly below
the outboard and inboard barrel centers, the material coordinates of
an undeformed stationary sheet would be

    x_out = A − R − g/2
    x_in  = A + R + g/2.

At the first nominal alignment x_out = 0, the opening is 2(A−R).
The separation between **centers** is g + 2R = 2A. It is this
separation that estimates the initial line of material between
opposing bottom contacts. It differs substantially from the opening
itself. The 1 mm reference aim leaves the outboard center beyond the
edge through nominal closure at both radii. The inward aims of 5.5
and 11.5 mm align at a 7 mm opening with 11 and 23 mm of material
respectively. A finite pressure band can engage earlier, and either
finger can move material before this alignment.

## An idealized geometric bound

Suppose the two material points initially below the barrel centers
stay there during horizontal closure. Allow no new feed, compression,
rotation, stretch or transverse motion. The mid-surface must remain
outside disks of radius r = R + t/2. What length is needed between
those anchors for a ridge to reach the line of centers inside the
gap? This is an idealization of gathering a loop between two
contacts. A single free edge rolling into one finger has different
geometry.

From the point directly under one barrel to a point on the line of
centers, distance d from that barrel's center, a shortest admissible
path follows a circular arc and then a straight tangent. For d ≥ r,

    F(d) = r asin(r/d) + √(d²−r²)
    F′(d) = √(d²−r²)/d
    F″(d) = r² / (d²√(d²−r²))  for d > r.

The two horizontal distances from a crest between the barrels to the
centers sum to 2R + g. Convexity makes their minimum combined path
length 2F(R+g/2) at the midpoint. Since g ≥ t for a full-thickness
crossing, the minimum over such openings is πr. This lower bound
permits a sharp return at the crest. For two distinct upright
branches already separated by at least t at that plane, the two
side paths each require at least πr/2 and the connecting material
at least t, with g ≥ 2t. These conditions alone cannot guarantee a
realizable bend.

| Cross-section | R2 | R8 |
|---|---:|---:|
| Nominal effective radius r, mm | 4 | 10 |
| Available line at the current inward aim, mm | 11 | 23 |
| Minimum to reach center plane in this idealization, mm | 12.57 | 31.42 |
| Additional length, mm | 1.57 | 8.42 |
| Additional length as a fraction of the original line | 14.2% | 36.6% |
| Minimum with two distinct branches spaced by t, mm | 16.57 | 35.42 |

The denominator in the percentage row is the line originally
available between the anchored bottom points. This gives a geometric
shortfall. Tensile strain remains unmeasured by this calculation. Rolling,
sliding, pressure bands, lower-layer motion, oblique wrinkles, loops
present before contact and through-thickness compression all change
the assumptions. The simulated 4 mm top is a single mid-surface
representing a sock. A sewn opening, elastic hem or multiple plies can
change engagement. No measured household transfer follows.

## Next decision

Only if the paired aim and depth controls motivate it, test an earlier
aim on the same arm. As a screening calculation allow 2 mm aiming
error toward the free edge, using the [earlier static
range](protocol04.md). Choose the smallest whole mm A satisfying
2(A−2) ≥ πr+t. This gives 11 mm for R2 and 20 mm for R8.
The corresponding nominal first alignments occur at openings of
18 and 24 mm, compared with 7 mm. The gap may be large enough to
allow a fold to begin earlier. It also gives a longer opportunity
to push the entire top or catch another layer. Assess all outcomes.

The R2 option falls within the current path parameter range. R8
needs a separate verified path generator. At 36 mm starting opening
its inboard center would reach 46 mm. Allow 2 mm aiming error,
10 mm effective radius and 4 mm material travel before accounting
for the projected cylinder axis. The nominal 62 mm extent exceeds
the current 56 mm hand focus. A matched 64 mm starting focus for
the affected control and variant would give 17 of 51 strips of the
same chart, or 17 × 42 × 12 + 69 × 43 + 37,454 = 48,989 hand sites.
Check actual projection and positive sampled margin, and increase
the focus identically for both if the coverage test is inconclusive.
A later 2 mm comparison needs identical mesh windows in both arms.

Preserve the original efforts, machine, solver and task criteria.
Before spending another GPU interval verify reference feasibility,
site counts and coverage. Register a separate matched protocol.
Judge both sliding and whole-article movement from the
[material observer](pickup.md), the [actual rise](protocol11.md)
and the unmodified pickup, collision and strain checks. An earlier
aim is an experimental condition. The decision between changing
aim, changing hand mechanics and abandoning this grasp remains open.

## Distinguishing pressure from support

The nominal [pile](../robot/home_layout.py) has mass 86 g,
of which the [top article](../robot/laundry_room.py) accounts for
30%. Its nominal weight under the [solver gravity](../robot/traction.py)
is 0.2531 N. The simulated hand coefficient is 0.78. If both fingers
were exactly at the original 0.05 N normal threshold and the contact
normals were horizontal, their combined upward friction capacity
would be 2 × 0.05 × 0.78 = 0.078 N. With arbitrary surface orientation,
the triangle inequality and local Coulomb bound give at most
2 × 0.05 × √(1 + 0.78²) = 0.127 N for the total force magnitude.
Even ideal alignment at the threshold cannot support the whole top
article on the hand alone. Larger actual loads can change this
conclusion.

For example, a symmetric pinch with horizontal normals would need
at least 0.162 N per finger to counter gravity alone. The historical
[partial-lift criterion](../robot/laundry_contact.py) calls for a
peak height and a minimum mass fraction of 5% raised at least 25 mm
during Hold. Much of the article may still rest on the pile.
Keep that score unchanged and distinguish it from complete separation
or transport of the article. At Grip the fingers may still be pressing
down. Interpreting their upward support requires the signed forces,
which the saved reaction journals retain.
