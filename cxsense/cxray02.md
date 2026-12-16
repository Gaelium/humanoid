# cxray02 · Why the same camera saw a different scene

**Two ray rejection tests explain the crossover error on these
fixtures.** The original 3.3.7 multi-ray query skipped nearer arm
and furniture surfaces. Changing both tests in disposable models
removed all 34,794 raw discrepancies. This supports a separate motion
study with MuJoCo 4.1.0 and a matched control. The [cxray01 archive
gate](cxray01.md) remains failed. Preserve the historical camera input
stream for checkpoint and Fable comparisons.

## Discrepant optical depths relative to an unpruned control

A disables per-primitive angular rejection in 3.3.7. B rotates the
body bounding sphere's offset from its local inertia frame. Each uses
the same visible geometry, cutoff and noise. Open skips both stages
and the associated distance cutoff. See [the registered interventions
and upstream source](raycross_protocol.md).

| Fixture | Original 3.3.7 | A only | B only | Both | 4.1 CPU | CUDA |
|---|---:|---:|---:|---:|---:|---:|
| Cup, nominal | 11,142 | 3,593 | 7,572 | 0 | 0 | 0 |
| Cup, drift | 11,191 | 3,599 | 7,616 | 0 | 0 | 0 |
| Plate, changed room | 6,195 | 3,545 | 2,673 | 0 | 0 | 0 |
| Plate, drift | 6,266 | 3,549 | 2,740 | 0 | 0 | 0 |
| Total | 34,794 | 14,286 | 20,601 | 0 | 0 | 0 |

Among 786,432 rays, 14,165 previously valid returns became invalid
and 20,629 changed depth on jointly valid rays. Zero previously
invalid returns became valid. The individual intervention counts
overlap. Open agreed exactly on distance and label with all 256
sampled scalar `mj_ray` calls. Maximum valid-depth discrepancies
against Open were 1.12 × 10⁻¹⁵ m or less on 4.1 CPU and
1.78 × 10⁻¹² m or less on CUDA. Both masks and article labels matched.

Compiling the original serialized XML and loading its original stowed
state in 4.1 preserved every visible primitive type, size and position.
Maximum rotation-matrix entry change was 1.12 × 10⁻¹⁶. Regenerated eye
position, ray directions and cosine factors matched exactly, including
the drift profile. Both environments reproduced all ten historical
images from the original distances and all ten modern images from
Open distances. D also matched each stream's own records, including
its CPU and GPU counts and scores.

**Effect on observations.** In the changed plate room, 2,520 altered
rays now hit the right forearm's belt housing and 823 hit the forearm.
The initial image lost 3,317 returns but 80,819 pixels changed. Range
noise is drawn on surviving pixels in order, so a changed mask can
also change the draw applied to later pixels. A new study must
separate geometric visibility and noise reassignment when judging
small differences in estimates.

**Effect on decisions.** Across the full earlier 280 paired D checks,
the three-way decision and reason agreed 280/280. Coverage agreed
0/280 and no complete record matched. The two diagnostic requests
again passed on repeats, returned unknown on dusk and glare, and
reported a change under calibration drift. D is a scene recheck.
Equal D decisions do not establish equal pose estimates, controls or
motion. These are four matched ray sets from only two scenes.

## Provenance and resources

Source `8da1a13c5de0cf23d11f23937a7953c555d47bf6`, 2026-12-16 UTC.
The [machine-readable result](cxray02.json) records surface counts,
image differences, sensor calibration, archived hashes and both
runtime identities. The two local snapshot files totaled 44,138,295
bytes. The legacy rows used 2.712 CPU and 5.567 wall seconds.
The modern rows used 2.258 CPU and 2.990 wall seconds. The CUDA
supervisor measured 4.290 s elapsed including 0.731 s suspended,
GPU peak 46 °C, CPU peak 75 °C, worker 160 MiB and at least 7,075 MiB
free VRAM. Legacy supervision reached 76 °C. No action was attempted.
