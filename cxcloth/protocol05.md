# cxcloth05 · Reaction replay and top-layer movement · 16 December 2026 UTC

## Decision and scope

At [20 Hz](results04.md) all four pile attempts showed no outboard
force before a pad collision. At 5 Hz the projected upright height
left almost no overlap. Neither rate resolves a moving finger on a
curved edge. An inward aim might miss vertically, pass over the sock,
or push material out of reach. First recover the actual pose, high-rate
load and net material displacement of the two existing 4 mm controls.
Changing the target would change the contact forces. Never use a
recorded force history to certify a new target.

Register only the completed R2 and R8 controls
`pilelift-0000-acd8cae3` and `pilelift-0001-2214c8c0` from
[the checkpoint](../evidence/runs/pilelift.0000.jsonl)
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee`. Keep historical failures
and interruptions. No new task credit, tuning, human intervention,
replacement or probability estimate. The 2 mm pair is deferred. A
separate coupled study would require a new registration and resource
window.

## Method

[The replay](reaction.py) uses the original
[controller loop](../robot/hybrid_pick.py),
[journal format](../robot/shell_resume.py),
[rigid interface](../robot/coupled_room.py) and
[averaged reactions](../robot/coupling.py). Use the exact order of
guide and wrist updates, start-of-step pose measurement, force and
moment application and removal, both MuJoCo substeps and the 200 Hz
monitor. The archived labels for the original cloth device are only
used to verify the asset hash. Disable rendering and CUDA. Do not
import Warp, run a textile solver or update any historical progress.

Read the two local simulation checkpoints by their canonical keys
derived from revision, config hash, asset hash and case. Verify each
internal numeric signature without unpickling and require the exact
run ID. Record SHA-256 of each local archive and its signed buffers.
These are the **last** saved prefixes. A source digest recorded during
an earlier resume refers to a different prefix. Validation must cover
the corresponding last prefix and the public observations.

- Require unchanged room, chart, initial rigid and asset digests, 250 µs
  clock and activation tick 37,519. Require 33,482 contiguous exchanges
  per case. Replay ticks 0 through 71,000 inclusive, ending at the last
  saved state. This is a prefix of the original program.
- Require exact final-prefix rigid state digest, each original 5 Hz
  phase, TCP component errors ≤0.00051 mm, 20 Hz gap errors ≤0.000051 mm
  and finger normal errors ≤0.000051 N. These bounds allow original
  rounding. Compare the exact original 200 Hz collision time and pair.
  Record the first actual contact between the mapped pair separately
  at 4 kHz. Reject warnings or nonfinite values. Require a complete
  24-sample acquisition window and agreement with the original
  bilateral fraction to 0.00000051.
- Confirm end radius and 64 mm span in the collision geometry. Require
  center positions reconstructed from the shell contact packet to
  agree to 10⁻⁹ m and oriented axes to 10⁻⁹ in Euclidean norm. Keep
  the measured tool frame, actual cylinder poses and gaps local. If a
  consistency check fails, retain the failed attempt and withhold the
  interpretation. No substitution of an unloaded arm path.

## Registered diagnostic limits

[Geometry and material functions](transport.py) use millimetres from
the initial cuff midpoint at the table. Positive x goes into the article.

1. For each end during Grip before the first mapped rigid contact,
   calculate the minimum elevation of the inclined cylindrical barrel.
   With axis a, radius R and half span H it is
   z(center) − R √(1−a_z²) − H |a_z|.
   Compare midspan, lower end and the upright estimate at the same
   times. Record measured poses at the first openings ≤8, ≤4 and ≤0 mm
   up to first pad contact. Mark a missed threshold explicitly.
2. Bound positive overlap with the **ideal level** cuff. At 7 mm
   midsurface and 2 mm shell radius, use the rectangular front through
   the last full 4 mm background column before the width taper. Check
   each corner is on the rounded distal half. Bound the true finite
   cylinder by a capsule. Minimize squared distance from the capsule
   axis segment to the rectangle with 36 bisections of its monotone
   derivative. Add the remaining half interval to the overlap bound.
   Evaluate exact finite-cylinder distance at the corresponding
   point as a lower witness. Include a second upper bound using
   the full length and twice the cuff width to enclose the level sock.
   Values within 10⁻⁷ mm of zero are unresolved. A negative upper
   bound excludes only the specified stationary geometry. A positive
   witness locates possible pressure under those assumptions.
3. Report all positive and >0.001 N top-layer exchange loads before
   Touch and from Touch to the first pad contact. Include the 4 kHz
   bilateral fraction ≥0.05 N per finger during the final 120 ms before
   Lift. Separate it from the original 200 Hz gate requiring ≥90%.
   Each 4 kHz point averages 60 cloth substeps. These numbers cannot
   bound individual substep spikes.
4. Recover material positions from the archived
   [patch IDs and offsets](../robot/laundry_contact.py) relative to
   the measured TCP at the first Lift sample. Compare those **same IDs**
   to the recorded positions 650 ms before Grip. This selects material
   within 18 mm of the checkpoint's hand-relative reference at Lift.
   Report the initial x range, span, height, median translation, 90th
   percentile and maximum displacement, and maximum rise. The selection
   may omit edges that escaped and cannot recover intervening motion.
5. Use the 4 mm top thickness as a scale for nonexclusive warnings.
   Median x movement ≥4 mm signals inward patch translation, ≤−4 mm
   outward translation, and maximum rise ≥4 mm signals local elevation.
   If the 90th percentile displacement and all vertical changes each
   stay within 1 mm, call the observed patch nearly stationary at the
   two endpoints. A finger sweeping ≥4 mm over that patch, crossing
   at least one ID in the closing direction with ≥0.5 mm guard on
   each side, touching over 0.001 N and missing 90% bilateral loading
   is a **sweep signature**. Resolve no touch separately. Contact
   identity and kinetic slip require better telemetry. Preserve the
   original lower-layer lift, drag, load and failures.

Neither a favorable static overlap nor a sweep signature warrants an
aim or hardware recommendation. Follow with a registered dynamic test
of relative movement at actual loaded sites, transient pushing of the
edge and body, lower-layer motion, qualified lift and release.

## Local reproduction

In a clean source snapshot with MuJoCo 4.1.0, use one available CPU
core, the original Codex simulation progress directory and fresh
output folders. This host reserves core 20 for these checks. Read
`x86_pkg_temp` by name and pause at 84 °C until ≤76 °C. Stop after
120 s of continuous cooling or 300 s elapsed per case. Preserve start
records and all failures. Budget under 100 MB additional storage for
both local traces.

```bash
source scripts/env.sh
export CUDA_VISIBLE_DEVICES="" MUJOCO_GL=disable
export TMPDIR="$PWD/.local/cxcloth" XDG_CACHE_HOME="$PWD/.local/cxcloth/cache"
export MPLCONFIGDIR="$XDG_CACHE_HOME/matplotlib" MUJOCO_LOG_FILE="$TMPDIR/MUJOCO_LOG.TXT"
mkdir -p "$TMPDIR" "$XDG_CACHE_HOME"
taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m unittest tests.test_cxcloth_transport
for case_id in 0 1
do
  taskset -c 20 nice -n 10 "$MJ41_PYTHON" -m cxcloth.reaction \
    --case "$case_id" --progress "$CODEX_PROGRESS_DIR" \
    --out "$TMPDIR/cxcloth05_$case_id"
done
```

Only the short JSON reports are intended for review in Git. The
tracked source and synthetic unit tests are portable. The reaction
replays require the original, read-only local simulation archives.
