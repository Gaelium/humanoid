# cxray01 · An accelerated simulator for the stowed depth camera

[cxdepth01](cxdepth01.md) showed that a direct two-frame check takes
less than a millisecond on CUDA. Generating the test images still
requires a full first-hit query per pixel. Before expanding the
camera study, compare two ray implementations on identical physical
models and check the resulting depth images against the prior
MuJoCo 3.3.7 fixtures. No motion credit or hardware recommendation
comes from this benchmark.

## Inputs and comparison

Use the same 40 public [worktop requests](refresh_protocol.md). Keep
the checkpoint single right mount, robot and stow. Use the original
camera calibration, exact depth units, 512 × 384 pixels and complete
synthetic fault model for every static exposure. Freeze all 40 cases
at every condition. No fresh evaluation data. Compare on each
compiled scene in the same MuJoCo 4.1.0 process.

- CPU control is `mj_multiRay` through `optics._cast`, all visible
  static and mobile geometry, no body excluded, original 3.2 m cutoff.
- GPU treatment uses Warp on CUDA. Enclose finite primitives in
  world-aligned float32 boxes enlarged by 10 µm per face and build
  a bounding volume hierarchy. Test candidate intersections in
  local coordinates using float64 arithmetic. Keep the nearest
  nonnegative ray parameter. Break exact ties by lower geometry
  index. Include the same visible bodies. Raise an error for
  unsupported visible types, flex, infinite planes or malformed bounds.
  Accepted types are box, sphere, capsule, cylinder, ellipsoid and
  finite front-facing plane. No geometric labels reach the camera
  controller.

Only optical depth inside the original (0.28, 3) m interval can
produce a measured return. Compare these masks exactly and record
maximum absolute depth error on jointly valid rays. Count geometry
identifier disagreements separately and distinguish those crossing
the article boundary. Report discrepancies in final integer depth
and missing masks. No correction from CPU labels, depth or validity
is permitted. Check sensor noise using separate, identical random
streams. A mask mismatch can change subsequent noise assignments
and is grounds to reject. Avoid assuming raw far-hit clipping
semantics match outside the sensor interval.

## Five ray sets and eight exposures per request

| Ray set | Scene and calibration | Resulting exposures |
|---|---|---|
| original | Original scene | R, R2 repeat, R2 dusk, R2 glare |
| forward | Move target +20 mm in X | R2 |
| lateral | Move target −20 mm in Y | R2 |
| can | Add one 58 mm diameter canister | R2 |
| drift | Original scene, changed calibration | R2 drift |

The reference and repeated stationary exposures share rays but have
their original independent noise and dropout. Dusk and glare affect
returns on these same rays. Calibration drift rotates the rays
and scales depth as before. Outage is a zero array and the late
cases are exact repeat aliases. None of these three requires a cast,
so exclude them from sample counts and timings. This gives 200 paired
casts, 39,321,600 unique ray queries per backend and 320 paired input
images including the forty initial frames. Repeat the original CUDA
cast once per request for a bitwise determinism check, outside timing.

Retain the room, state, model and image digest links to cxrefresh01.
Record differing XML or initial-state digests across simulator versions
and distinguish these from ray disagreements on the same scene.
Reconstruct the exact archived 16-bit frames independently with each
backend. Run the GPU D check on the 280 re-rendered R and R2 pairs,
including missing returns. Compare its counts, decisions and reasons
to the original optical records with absolute score tolerance 10⁻⁸.
Run no new controller policy or motion.

## Timing and gate

Warm up using a disjoint six-primitive test scene and the depth
kernel smoke test. Alternate first backend by request and cast index.
Use monotonic wall time including allocation, host preparation of
bounds, CUDA transfers, tree construction, kernel execution,
synchronization and readback of both distances and identifiers.
Exclude common model compilation, camera ray construction, post-cast
photometric effects, D checks and logging. Report those costs separately
from the ray comparison. Preserve all thermal pauses and outliers.

Advance only if every in-range mask matches, each valid optical depth
differs by ≤10⁻⁸ m, article attribution agrees, all 320 integer images
match both their paired control and their original archive, all 280 D
checks match, and 40 original casts repeat bitwise. Require a ratio
of CPU to CUDA median cast times ≥2 and CUDA p95 ≤15 ms. This
engineering target bounds the isolated cast within half of a nominal
30 Hz frame period. It cannot establish end-to-end latency. If an
archive link differs, report within-version results separately and
keep the original control available.

Report a Wilson 95% summary for identical image pairs and the mean
within-task median wall saving, with a conditional 95% interval from
10,000 whole-task resamples. Shared rooms and noise do not represent
independent homes. Budget about 20–45 s on a single CUDA worker plus
thermal delays. No images, kernels or compiled models enter Git.

## Reproduction

Start with archived cxrefresh01 inputs. Use the common storage and
GPU supervisor with both thermal guards. Keep CUDA and CPU runs
separate. Use the registered resume job only for a supported
interruption on identical inputs.

```sh
taskset -c 24,28 .local/gpu/bin/python -m cx.device ray-smoke
taskset -c 24,28 .local/gpu/bin/python -m cx.device ray
taskset -c 28 python -m cx.cool cxsense.raybench report
taskset -c 28 python -m cx.cool cxsense.raybench csv
```
