# cxorder03 · Preserve the full ordered clearance calculation

The [deferred sequence](GRASP_DEFER.md) reached the correct grips,
yet at −90° the native geometric checks still consumed most of the
time. Keep the exact authenticated GPU order, candidate sequence,
search budget and thresholds. Speed up the per-point clearance
calculation by moving two **existing** unconditional exclusions to
the box pair list for that call only.

Frozen World.clearance at 9824e71 first computes all box distances
and then discards the following pairs when both bodies are robot
parts. Exclude a pair at entry only when the frozen clearance
function would unconditionally skip it for every context.

* A construction pair in the frozen world's original built-in list,
  established by the full native checker at reset.
* Opposed fingers of the same hand under the original name test.

Never omit a room, article or other self pair. Preserve the ordered
native contacts, Jacobians, housing checks, actuator controls,
collision monitor, arm queries and physical scoring. Apply only on
the original independent-lift robot during static planning after
the first grip fails. Keep the original first-candidate branch in
the other six G8 images. Leave the simulated plant unchanged.

On each of the three bar inputs verify every eligible box query
against the original contacts on the same joint state. Compare all
remaining ordered contact triples exactly, including non-box entries,
and keep the original numerical vetoes. Follow with one timed plan
using the reduced list only. Both plans must match the verified
cxorder02 commands, screens, force, opening, duration, candidate
and check counts, complete cache statistics and query sequence.
Use the original integration times from G8 for the comparison with
the same elapsed budget and ≥10% aggregate warm reduction on the two
registered slow cases. Include GPU proposal and retrieval costs.
Also report cold setup and the separate prospective angle. The
untimed pass is needed to check the geometry on every point without
optimistically assuming early exclusions are harmless. These are
static checks on the recorded camera inputs. No task credit.

Only after explicit review allow one separate −78.75° bar motion,
conditional on identical camera input and exact full native plan
revalidation before driving. Any safety event, failed gate, changed
command or interference vetoes success. Never replace a primary
study or rerun a terminal action.
