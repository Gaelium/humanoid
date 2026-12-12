# Counter implement and pressure loop

The counter-only holder has a 150 × 108 mm footprint. Its nine independent
50 × 36 mm tiles model segmented foam with 12 mm travel. The nominal 350 N/m
per-tile stiffness gives 3.17 mm static compression at 10 N centered.
A 42 × 32 mm hollow post sits 60 mm toward the robot from pad center,
with the grip center 165 mm above the unloaded surface. The pressure
target divided by the whole footprint is 617 Pa. Actual local pressures
vary with the load distribution. Moving the grip raised the modeled
forearm, at the cost of more wrist moment. Characterize the foam's
shear, compression set, drag and wet bond before choosing material.
Tool mass target 220 g, including 95 g for the handle and 71 g backing.
These dimensions and mass are design targets.

The 100 Hz loop reads a tared normal force proxy with 0.1 N quantization
and 0.15 N noise. A one-pole filter with update weight 0.28 feeds a
velocity-limited integral height correction (2.5 mm per N per second,
±12 mm/s and ±12 mm total). During travel only the wrist-normal
measurement, tare and reference are required. Contact forces on individual
tiles are privileged scoring inputs. Dynamic wrist inertia, strain gauge
mounting, tare error, bandwidth, hysteresis and temperature need test.
The [source](../robot/counter.py) recomputes the load independently for
scoring. A 5 mm grid credits motion beneath touching tiles with ≥0.2 N
and at least 20 mm cumulative travel in the 7–13 N band. Tilted tiles are
approximated by their planar projections. Pad travel includes reversals.

For the one-cup demonstration the center passes at least 130 mm to either
side or 104 mm in front of the known cup center. The depth endpoints
overhang the target by 20 mm to keep moving at corners. A padded counter
edge is assumed clear. Check for walls, appliances and projecting handles
before any use. A straight pass with the taller grip still hits a cup.
No route in this experiment moves an object deliberately. The static
freeboard check omits acceleration-induced slosh, flex and liquid contact.
See [F5](../evidence/counter.md) for adverse and failed cases.
