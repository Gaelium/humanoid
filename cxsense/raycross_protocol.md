# cxray02 · Isolate the camera crossover failure

[cxray01](cxray01.md) disagreed with the older archive even on the
MuJoCo 4.1.0 CPU control. The 3.3.7 comparison remains failed. Probe
two development inputs, cup/nominal (the first known mismatch) and
plate/room (needed for the motion study). Use the same original and
calibration-drift rays. Keep initial, repeat, dusk, glare and drift,
giving four ray sets and ten observations. This is causal diagnosis,
without any new performance or success-rate claim.

## Mechanisms and controls

Compare the upstream [3.3.7 candidate tests](https://github.com/google-deepmind/mujoco/blob/3.3.7/src/engine/engine_ray.c#L1085-L1229)
and [4.1.0 candidate tests](https://github.com/google-deepmind/mujoco/blob/4.1.0/src/engine/engine_ray.c#L1320-L1497).
3.3.7 bounds a primitive's angular extent from its box corners.
4.1.0 adds an angular margin to account for curvature. The later body
sphere test also rotates its center offset into the world frame. These
changes could expose closer surfaces with identical input XML.

- Legacy control uses 3.3.7, the unmodified request loader, model,
  sensor and `mj_multiRay`. Rebuild the registered sensor outputs
  from those distances and compare every byte against cxrefresh01.
- In a dedicated disposable legacy model, alter only candidate
  rejection during each call to `mj_multiRay`. A expands each
  primitive's *search box* so the eye lies inside it, disabling angular
  pruning. B rotates each sphere offset once using the body inertia
  frame. AB combines the two. Open bypasses both body and per-primitive
  box tests by using the engine's no-root case. It also skips the
  candidate distance cutoff. No visible material, physical primitive,
  pose or transform changes. Restore all acceleration fields after
  each cast and require the unmodified rays to repeat exactly. Use
  only finite rigid geometry. Check up to 64 evenly spaced differing
  rays per set against the separate 3.3.7 `mj_ray` query.
- Save a private hash-bound snapshot per task with the exact UTF-8
  XML, generalized state, actuator inputs, visible primitive ids,
  types, sizes, world positions, rotations, camera vectors, cosine
  projection and old/open distances plus geometry IDs. Load without
  pickle. In MuJoCo 4.1.0 compile the stored XML, restore state and
  apply a single forward kinematic update. Compare every visible
  primitive with the snapshot. Check regenerated camera origin,
  vectors and cosine projection independently. Never load a native
  binary model into a different version.
- Use the serialized 3.3.7 rays for both the unmodified 4.1.0 control
  and CUDA. Reconstruct all exposures using the archived and open
  distances, then the two new renderers. Independently reproduce
  `optics.observe` on the 4.1.0 control. Compare the archived,
  unpruned, 4.1.0 native, 4.1.0 reconstructed and CUDA image bytes.
  Check CPU and GPU D on the same images across repeat, dusk, glare
  and drift against the respective prior records. No geometry labels
  or simulator flags may enter a D comparison.
- For the complete earlier cxray01, separately count exact matches
  of the three-way decision, reason and coverage measurements against
  cxrefresh01. Preserve the full-record failure in every report.

## Decisions

Support a pruning explanation on this panel only if both initial
states and calibrations match, Open agrees with the sampled scalar
rays, and Open agrees with both 4.1.0 backends. Require identical
in-range masks and article attribution plus maximum joint range
difference ≤10⁻⁸ m. Compare A, B and AB to Open separately, keeping
any residuals. Check exact equality for all ten archived observations
on the legacy distances and all ten modern observations on the Open
distances, including the drift and missing masks. D counts, decision
and reason must match within each stream, score tolerance 10⁻⁸.
The old and new streams must demonstrably differ. Otherwise report
the discrepancies and leave the mechanism unresolved.

The result can authorize a **separate** 4.1.0 motion diagnostic with
a matched control. It cannot qualify a replacement for 3.3.7.
No physics rollout or action. Budget under 30 active CPU seconds,
under 10 GPU seconds and 80 MB of local snapshots. Run once per
environment, sequentially under the storage and thermal supervisors.

```sh
taskset -c 28 python -m cx.cool cxsense.raycross legacy
taskset -c 24,28 .local/gpu/bin/python -m cx.device ray-cross
taskset -c 28 python -m cx.cool cxsense.raycross report
```
