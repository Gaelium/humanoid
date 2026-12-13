# From an ideal jaw to an unpowered fit check

The F39f bench model holds the 155 mm wrist reach and the same contact planes. The first yoke collided with three other solids in **every** assembled pose. A 0.8 mm recess removed the nominal interference. A 0.05 mm gap at a spring follower and a 0.15 mm retaining lip still need measurement. The assembly is for checking geometry before ordering or powering a hand.

![Assembled disk, springs and rack](figures/hand_sections.svg)

## How the collision was found

Test all pairs among 41 valid single solids. Reject disjoint bounding boxes from the expensive calculation and intersect the rest with OpenCascade. Sum common solid volumes and flag any result above 0.001 mm³. No part pair is exempted. The old plate crossed the crossbars from X = 87.2 to 87.6 mm. Two of the four moving pins also crossed it at each test angle. Shorten the bars to X = 86.8 within ±34 mm of the center. The pin and plate rotate within 32.6 mm of that center there. The remainder of the plate at X ≥ 88.2 mm clears the original 87.6 mm bar.

| Pad and aperture | Float (mm) | Input lead (rad) | Prior plate (mm³) | Prior two pins (mm³) | Revised intersections tested | Revised conflicts |
|---|---:|---:|---:|---:|---:|---:|
| Stepped 36 mm | 0 | −0.13 | 67.489 | 1.633 + 1.633 | 99 / 820 | 0 |
| Full closed | +3.5 | +0.30 | 68.168 | 1.175 + 1.413 | 104 / 820 | 0 |
| Full 108 mm | −3.5 | −0.30 | 65.195 | 2.780 + 2.780 | 88 / 820 | 0 |

Read the [manifest](../hardware/cad/fit.json) for exact volumes, masses, bounds, source digests, tool paths and mesh records. The [first shape](../hardware/cad/parts.py) remains available by passing `recess=False`. Use `.local/cad/bin/python -m hardware.cad.inspect_fit --original --label collision` to repeat the rejection. It exits nonzero by design. The resulting report stays in `.local/fit/collision.json`. For the full comparison follow the [build and insertion sequence](../hardware/cad/README.md). The [planar checks](gear.md) include deliberate interference at both rack flanks. The three assembly poses sample the two slider extremes and one interior point. They cannot certify continuous clearance for the robot or cutter access.

## What still constrains manufacture

The [running gaps](../hardware/cad/clearance.py) use the circular pin sweep in the drum frame, for either sign of rotation. If r is the pin-center radius, a = 1.5 mm and h is the half width of the neck along the channel, the radial distance at the inner edge in the neck is at least √((r − a)² − h²). Elsewhere check the full pocket against r cos(0.30) − a. Check the outer wall against the corner radius at the spring seat.

| Feature | Smallest calculated distance (mm) |
|---|---:|
| Follower to channel, each side | 0.050 |
| Follower lip capture, adverse side of secondary | 0.150 |
| Pin to pocket floor in the transverse section | 0.151 |
| Pin to neck over full sweep | 0.189 |
| Remaining secondary compression before catalog solid height, assumed adverse geometry | 0.463 |
| Material beyond spring pocket | 1.084 |
| Driver against recessed crossbar | 0.400 |
| Ear screw head under the rail | 0.150 |
| Between opposing brackets | 0.240 |
| Block against end of rail | 2.550 |

A slot 0.05 mm narrower and shoe 0.05 mm wider would use all nominal lateral clearance. Sliding wear, print variation, surface roughness and deformation have yet to be measured. The [gear fit](gear.md) can consume a further 78 µm of one-way motion downstream. The motion studies assume 45 µm total free travel. Treat that as a sensitivity case. The spring pockets correspond to the Middle proposal, with an ideal second engagement at 1.545 mm including hub lost motion. A different pickup needs another fit check.

The [access cylinders](../hardware/cad/access.py) cleared 281 solid checks across 35 positions in assembly order. Bit radius, insertion depth and present solids are explicit in the script. Axle retention, clamp fasteners, countersink purchase, actual carriage installation and locking remain open. The [assembly export](../hardware/cad/build.py) read back 41 valid solids. Twelve custom STL meshes contain 64,662 facets. Independent binary parsing verified face orientation, signed volume, edge pairing, vertex neighborhoods and millimetre bounds. The largest relative volume error was 0.0111% rounded up and the largest bound error 0.00199 mm. This validates the files, without assigning achievable tolerances to any process.

## Effect on the moving hand

Group `fixed` in the geometry manifest moves with the common lateral guide. It includes the 55 g jaw motor. The roll pair stays attached to the wrist. The mass estimates use the catalog-format carriage and rail, 55 g motor envelopes and model densities of 7.85, 2.70, 1.41, 1.24, 1.12 and 0.52 g/cm³ for steel, aluminum, acetal, the yoke and bracket, skin and partially filled core respectively.

| Group | Stepped (g) | Full (g) |
|---|---:|---:|
| Common carriage including motor | 236.133 | 236.133 |
| Roll motors | 110.000 | 110.000 |
| Positive slide | 94.835 | 105.018 |
| Negative slide | 97.417 | 107.600 |
| Accounted total | 538.386 | 558.751 |

The [rigid comparison](../robot/package.py) carries 365 g in the palm, 120 g for the common guide including drive inertia represented by the rotor body, and 116.33 g per finger at the 155 mm reach. If the other 200 g of the palm stays unchanged, the net increase is **20.7 g stepped or 41.1 g full per hand** before omissions. Simply adding the new 236 g to the model would double count the motor and the old guide. Eleven solids lack a mass estimate, including the springs, horn hardware and bearings. More mass comes from mounts, guides for the common motion, sensors, screws, covers and wiring. The revised 118.4 mm block face and 121.4 mm bracket extend beyond the old guide front at 106 mm. Repeat whole-body collisions and load tests using enlarged volumes before substituting the hand.

The [incremental cost study](../hardware/hand-cost.md) replaces the first jaw estimate. The lower pooled total is $2,693.06 and leaves a $193.06 gap to target even with unqualified rails and bearings. The [guide calculation](gear.md) gives the nominal load margin for a particular catalog geometry. A seller's matching size code cannot establish that capacity.

## Cheapest first disproof

Make one unpowered strip coupon containing the 4.90 mm slot, a 4.80 mm follower and the two lip widths. Include a 3 mm gauge pin and both rack phases on the same print. Reuse available scraps, check nominal dimensions with a borrowed micrometer and compare five repetitions across the actual build surface. Record max and min widths along each slot. Hand-slide from both ends with no spring, then repeat after turning it over. Reject any binding, out-of-plane escape or loss of capture. Record scale and limiter at each reversal. A clean print would justify a gauged single channel and a restrained load test. It cannot clear strength, calibration or food contact. Do this before buying two full sets of guides.
