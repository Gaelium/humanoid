# cxcloth08 · Does stagger12 still help when the cuff can move?

## Decision

The [static comparison](results07.md) found that every resolved
inboard dropout in the sampled pilelift poses could be reproduced
by spatial undersampling on the settled top. The proposed sites
stay attached to material as it slides and bends. Before spending a
full three-article GPU run on them, test whether that improvement
survives contact with a compliant moving top. Check how much of the
original response a reduced model can actually explain.

These are deterministic numerical controls. They cannot award a new
grasp, certify kinetic slip in the original solver, validate a real
sock, authorize a purchase or establish generalization to other
laundry. The original two pile attempts remain failures.

## Fixed controls

Use the two authenticated 4 mm [replays](results05.md) of
`pilelift-0000-acd8cae3` and `pilelift-0001-2214c8c0` at checkpoint
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. Require matching
journal, trajectory, saved rigid state and chart hashes. Use all
4,978 exchanges from the start of Grip at 10.20 s up to but excluding
the first mapped pad contact at 11.44450 s. Drive both recorded
barrels with the measured poses and twists, retaining the original
1 mm aim and height. Advance center and axis by the linearized twist
within each 250 µs exchange, normalizing the axis. The reduced cloth
receives those motions but cannot change the arm reaction trajectory.
All rules see the same inputs.

| Cell per radius | Cloth steps per exchange | Purpose |
|---|---:|---|
| Original nodes | 60 and 30 | Historical rule and timing sensitivity |
| Stagger12 | 60 and 30 | Smallest rule to clear cxcloth07 |
| Stagger48 | 60 and 30 | Denser moving reference and timing sensitivity |
| Aligned48 | 60 | Check dependence on sample phase at high density |

Fourteen cells in the [fixed order](strip_study.py). First run the
R2 original and stagger12 at 60 as a cost and stability pilot. They
count once in the full matrix. No replacements or changes based on
pilot scores. The primary phase remains a separate scheduling decision.
Keep any interrupted or failed observations. Use no reserved scenes,
randomization, hardware or GPU.

## Moving model

[The C++17 kernel](strip.cpp) and [Python adapter](strip_model.py)
use SI units. They retain all 52 longitudinal stations of the 202.76 mm
sock. Each transverse section translates freely in longitudinal x
and vertical z. Its original material y coordinates and section width
are fixed. All original mass is represented by summing the triangular
lumped areas per station. No end is pinned. Contact uses the complete
sock chart and the same [fixed material sites](material_sites.py)
as cxcloth07. Each point interpolates between its two neighboring
stations. Distribute force by the transpose. Transverse reaction is
carried by the imposed section constraint.

For reference spacing h, segment length l and undeformed segment area
A, the axial energy is

    ½ [E/(1−ν²)] A (l/h − 1)².

For neighboring segment directions differing by θ, bending energy at
a section of width b is

    ½ B (b/h) θ².

The width-constrained motion makes the transverse stretch and shear
strains zero. All nonzero rest-chart hinge rotations lie along transverse
edges. This reduction agrees with the checkpoint's
[full triangular energy](../robot/constitutive.py) on these motions.
The full elastic parameters are E = 1,800 N/m, ν = 0.25 and
B = 4 × 10⁻⁵ N·m. Add the original strain-rate and bending-rate
terms with times 4 and 50 µs. Use symplectic Euler and the original
60 substeps per exchange, 4.167 µs each, for scoring. The 30-step
control doubles that time step.

For the hand keep the original thickness 4 mm, 64 mm finite barrel,
2 or 8 mm end radius, penalty 5 × 10⁷ N/m³, damping ratio 0.35 and
friction 0.78. Apply the checkpoint's [shear spring and return to
the Coulomb disk](../robot/traction.py) separately at each active
material site. Project retained shear onto the current tangent
plane. The tangential spring has half the normal stiffness. Reset
memory on separation, including sites outside the current search
interval. Use the full relative velocity, including rotation, and
the finite cap distance. The broad phase retains the conservative
projected bound from [cxcloth07](protocol07.md).

Replace the two lower articles and table by one unilateral support
at the nominal 7 mm top midsurface. Three equal contact penalties in
series motivate an effective stiffness of one third of the hand
penalty. Use the same damping ratio and the historical interlayer
friction coefficient 0.35. Apply the support law to each station's
lumped area with its own shear memory. Start flat and motionless at
the exact gravity equilibrium z = 0.007 − ρg/k, with top areal density
ρ, support stiffness k and g = 9.81 m/s². The archive supplies no
complete internal state at Grip. This equilibrium is an explicit
model assumption. There is no fit to the measured reactions.

The model omits transverse wrinkling, evolving lower-layer shape,
self-contact, axial twist, release and feedback into the arm. It
cannot judge recruitment of a second article. It is restricted to
small, single-valued displacements beneath the round ends. Reject
overturned elements, absolute strain >5%, local turn >0.5 rad, speed
>1 m/s, failure of the distal barrel separation bounds, nonfinite
values or invalid pose clocks. Keep any rejected cell in the matrix.

## Scoring and release criteria

[Scores](strip_scores.py) use exchange averages at 4 kHz. Compare
the inboard normal load series and shear magnitude impulses. Use
root-mean-square normal error divided by the larger of 0.001 N and
the reference mean normal load. For motion compare peak absolute
differences over time in edge x, mass-weighted x and edge z. Require
peak difference in outboard normal ≤0.001 N for each comparison below.

1. Require every cell to finish, all normal loads nonnegative, total
   shear magnitude within μ times normal plus 10⁻¹² N, and the norm
   of the full-window linear momentum residual ≤10⁻¹⁰ N·s. Compare
   against hand and support impulses plus gravity in x and z.
2. For each original-node 60-step control compare normal loads with
   the archived moving three-layer reaction. Require F1 ≥0.80 for
   observations >0.001 N, normal impulse error ≤25%, and outboard
   peaks ≤0.001 N on both histories. This guard checks whether the
   simplified support and constrained motion reproduce the original
   mechanism. The proposed rule is intentionally free to change it.
3. Compare 30 against 60 steps within nodes, stagger12 and stagger48.
   Require normalized load error ≤0.05, relative errors in normal
   and shear impulses each ≤3%, and all three motion differences
   ≤0.01 mm.
4. Compare aligned48 against stagger48 at 60 steps. Require normalized
   load error ≤0.10, impulse errors each ≤5% and motion differences
   ≤0.01 mm. Agreement tests only the sensitivity to sampling phase
   in the same mechanical reduction.
5. Compare stagger12 against stagger48 at 60 steps. Require normalized
   load error ≤0.12 and at most one quarter of the corresponding
   original-node error. Require both impulse errors ≤5%, motion
   differences ≤0.01 mm and zero complete dropouts (≤10⁻¹² N) where
   stagger48 exceeds 0.002 N. Report regressions as well as gains.

Advance to a full coupled trial on this evidence only if both radii
pass all gates. A failure of the archive comparison limits conclusions
to the reduced problem. Preserve all original thresholds for a later
full trial. Physical validation of the dense control remains open.

Report slip and transport separately. In each exchange above 0.001 N
compute the load-weighted mean relative tangential speed and its
signed component opposite closing travel. Integrate these rates only
over included exchanges. Their paths can involve different sites.
Also report the normal-impulse fraction for which the local trial
shear exceeded the friction disk, weighted shear utilization, both
edge and mass-center travel and any sustained excursion of at least
4 mm over 20 ms. These diagnostics cannot certify physical sticking,
folding or successful pickup.

## Reproduction and interruptions

Use the same CPU-only paths, read-only local simulation journals and
cache variables as [cxcloth05](protocol05.md#local-reproduction).
The C++ compiler uses one process and writes only to the local project
cache. Run the pilot first, leaving clearance for the primary phase
to the shared thermal scheduler. On the original host the designated
core for this campaign is 28. Use the CPU package guard and one
worker. Stored numerical observations and state stay local.

```bash
taskset -c 28 nice -n 10 "$MJ41_PYTHON" -m cx.cool unittest \
  tests.test_cxcloth_strip tests.test_cxcloth_strip_study
taskset -c 28 nice -n 10 "$MJ41_PYTHON" -m cx.cool cxcloth.strip_study \
  --phase pilot --progress "$CODEX_PROGRESS_DIR" --replays "$TMPDIR" \
  --out "$TMPDIR/cxcloth08"
taskset -c 28 nice -n 10 "$MJ41_PYTHON" -m cx.cool cxcloth.strip_study \
  --phase primary --progress "$CODEX_PROGRESS_DIR" --replays "$TMPDIR" \
  --out "$TMPDIR/cxcloth08"
```

The runner links a fresh 200-tick block (50 ms simulated) only after
flushing it to local storage. It retains every completed block, the
section states, both pads' active friction memories, 4 kHz integrated
signals and 200 Hz section profiles. The last block covers 178 ticks.
Each block includes a digest over its arrays, previous digest and
a chain rooted in the source, compiler, model and input hashes.
On thermal interruption, repeat the same phase and directory with
`--resume`. The runner verifies the whole prefix and resumes at its
first missing block. Use `--max-blocks N` to stop voluntarily after N
new blocks. Never reuse a completed phase. A phase report includes
per-case elapsed kernel times, which may contain thermal pauses, and
the duration and memory of its final process. Retain the external
thermal logs for full elapsed time.
