# cxblind01 · Does a hidden mug loop change the grasp?

[The earlier 48 views](cxangle01.md) contained no indistinguishable
pairs. [A second post](cxangle02.md) recovered four pose estimates.
Test whether occlusion can make two directed headings indistinguishable,
whether a 470 mm lateral view resolves them and whether that changes an
actual proposed grasp. Development fixtures only. Freeze before running.

## Matched pairs

Use all four public [layouts](angles.py) at offset zero. Keep shell
facets, pose, inertia, taper, neighbours, seeded errors, stow and the
paired camera bodies fixed. Rotate **only the loop** ±18° around the
vertical axis. Its two true headings are 36° apart, so one heading
cannot satisfy both ±15° tests. Use the stock four 6 mm radius capsule
chain and separately a small lower loop, also 6 mm radius. Its five
heights are 12, 16, 41, 52 and 54% of mug height. Interior points
extend 25, 31 and 25 mm beyond the rim radius. Sink the two roots
1 mm into the local wall, allowing for taper. These invented shapes
isolate visibility. Frequency in real homes is unknown.

Render the 16 resets on guarded CUDA under MuJoCo 4.1.0. Require
same-version CPU agreement on in-range masks, ≤10 nm axial error,
handle first hits and final depth bytes. Retain a failed match.
Use [nominal exposures](optics.py) R and R2 on the right post with
independent noise, and L on the left. Call a pair **hidden** only if
both R casts have zero in-range first hits on the loop before dropout,
identical valid masks and axial ranges within 10 nm, and both R and
R2 match byte for byte between signs. Report body-fit failures
separately. Score L visibility and remaining aliases. This bound
concerns these sampled depth observations at rest.

## Commands before scoring

Lock each method's estimate and command before any labels or peer
geometry reach the scorer. The sole inputs are the mug request,
calibration and requested depth frames. Use [the prior fits](axis.py)
S, U0 (axis), U (stem), UT (one extra R2 if needed) and UV (L instead).
Add C, a one-frame action control. Use U when resolved. On an unknown
stem only, use the bearing from the calibrated right post through the
estimated body as a pinch direction. Report this as an assumption,
never as an observed stem. Retain all refusals.

Use frozen Fable [PickPlace](../INDEPENDENT_REVIEW.md) at
`9824e719022a6a34198d291a9e92998af14a4aaa` on each estimated
room with its ordinary loop and the same camera bodies. Select the
first top grasp, native squeeze, open gap and the first allowed stop,
arm and elbow branch in frozen order that clear stow, joint bounds,
hand fit and the open grip keyframe. Record base, both arms, TCP, gap,
effort and rejection. Score the **identical joint proposal** on each
true sign using the frozen clearance checks at stow and grip. Include
the 4 mm stow, 2.5 mm grip room, 4 mm self, 6 mm housing and 2 mm
hand thresholds with the existing 0.8 mm fingertip allowance. No
true-scene replanning. Check identical inputs give identical decisions.

## Decision

For each profile list all four pairs and both signs. Show hidden and
visible counts, target errors, false accepts, extra views, changed
commands and clearance witnesses. Separate a common command clearing
both signs from a command that needs heading evidence. Compare UV
against UT and C, preserving all gains and losses. Prioritize a
separately registered dynamics check only if a verified hidden pair
has a UV clearance gain over **both** controls on the same sign,
correct directed heading and no new failed clearance in the hidden
set. Report any regression. A changed yaw alone earns no gain.
This is a bounded open-grip check. It establishes neither a traversable
approach nor closure, lifting, task credit or a reason to buy a camera.

Budget 32 CPU/CUDA paired casts and 96 bounded requests, one guarded
worker. Use `python -m cxsense.blind run` under `cx.device` on 4.1.0,
saving hashed local bytes under `.local/cxsense/cxblind01pixels`.
Then `score` on the 3.3.7 CPU guard, requiring identical model XML,
robot and reset before checks. Keep `.local/cxsense/cxblind01` local.
Use `report` and `csv` on the CPU guard. Explicit `resume` or
`score-resume` requires matching source. No prior tape has these
altered loops. No held-out data, hardware or task score.
