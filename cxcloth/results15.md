# cxcloth15 · Public shape and mass variation

The [panel](protocol15.md) changes the upper pattern, mass and
pose without changing the two lower articles. Each controller
pair used the same initial state and pressure sites. Both kept
the registered 1:7 light guard for setup on the CPU. The earlier
nominal pickup and these two new sizes must be counted separately.

## Initial checks

All four planned trajectories passed the native reference checks.
The [verified meshes and kernel results](results/cxcloth15_setup.json)
have 10,317 vertices and 45,611 pressure sites for Short, and
10,718 vertices and 47,741 sites for Long. The lower articles
retain all 37,454 lower sites in each case. The two motions
differ in the approach displacements only. Maximum isolated
barrel force error was 2.82 µN and maximum residual when
summing hand and textile force was 8.67 nN. The tangential
state cleared on separation. No complete pickup is implied.

Run `bash cx/garment.sh check` inside the prepared checkout.
The native reference intentionally hides CUDA and uses Warp on
CPU. Warp can write initialization messages before the JSON.
Read the object beginning with the first standalone opening
brace. The private log and cache paths stay off Git.
This run took 102.03 s with 92.31 s suspended. CPU peak was 77 °C.

The separate [registration](../cx/garment_guard.py) adds only
the four known motion names to the existing supervisors in a
fresh process. Use `bash cx/garment.sh cloth-garment-short0-grip`
for the first device trial, `bash cx/garment.sh audit-grip short0`
for verification, and `cloth-garment-short0-full-resume` followed
by `audit-full short0` after all prefix checks. The other three
motion names follow the schedule. A stopped prefix requires
explicit review before appending `-resume`. Do not restart
a completed stage. The unchanged nominal archive serves only
as a source link on these changed geometries.
