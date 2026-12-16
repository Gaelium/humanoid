# cxwheel01 · Test standstill evidence against complete action recordings

## Decision

The [two-image veto](cxview05.md) cleared all slow forward trials
and many turns. Before buying sensing hardware or weakening its
threshold, measure whether the existing encoders and last applied
drive requests offer complementary evidence. The decision is whether
to add them to the next **simulated** observation gate. Neither
channel can validate rigid sliding with stationary wheels. Do not
replace the optical veto, change historical scores or claim safe
physical stopping.

Use every unique executed [cxview02](cxview02.md) tape exactly
once, including failures. Check its bytes against the original
digest and published ledger. There are 20 tapes in nine requests
including a request without execution. Preserve source identification
for reused records. The tapes use MuJoCo 3.3.7, delayed control and
20 Hz state snapshots. They omit inter-frame commands and possible
short motion. No interpolation or rescoring at a fictitious higher
sample rate. Do not infer joint performance on the synthetic moving
camera panel from these different actions.

## Three readouts

Consume only the last three consecutive 50 ms snapshots including
the current one. Missing, future, stale or discontinuous data must
withhold permission. Quantize axle angles to 4,096 counts per
revolution as in [Sensors](../robot/instruments.py), using 85 mm
nominal tyres and 430 mm track. Consider both extremes of ±0.3%
scale error for each wheel. For differences of rounded counts add
an envelope of one count in either direction per wheel. At each
scale and count corner compute the absolute average travel plus
the largest horizontal radius of the optical anchors times the
absolute differential travel divided by track. This surrogate for
planar image motion assumes rolling and small changes in heading.

- **C** uses the latest applied wheel velocity command projected
  over 100 ms. This intentionally weak control ignores history.
- **O** uses encoder differences for every pair among the last
  three samples. Returning to the starting count does not clear a
  sampled excursion.
- **P** requires O and all three projected command samples clear.
  A command describes intended speed. It is never measured speed.

For all three, veto at **4 mm or more**, the registered optical
scale. Hold on unavailable data. Keep C, O and P fixed before
examining any outcomes. Report the effect of using the previous
window's P decision one sample late as a fault diagnostic only.
Do not use that result as a live decision.

## Independent scoring

Use the recorded free-joint chassis poses only for scoring. Carry
nine virtual points at optical depth 1 m through the full rigid
motion of the nominal right camera. Set horizontal image offsets to
−150, 0, +150 pixels and vertical offsets to −112.5, 0, +112.5.
Score motion if **any** point moves ≥4 mm between any two of the
three snapshots. These are reference points, independent of observed
scene content. This measures misregistration of a rigid local map,
without camera vibration, latency, flex or object motion.

Report all intervals, first and last bad cases per tape, peak motion
missed, tapes with any miss and excess holds on quiet windows.
Retain uncertainty by resampling complete requests together across
policies. Overlapping windows are highly correlated. No independent
sample interval per frame. Report shifts against both C and O.
Separate blindness to uncommanded sliding with a synthetic test,
including stationary wheels. Require **zero missed moving windows**
and ≤10% extra holds among reference-quiet windows for P to advance
to a paired simulation. Any miss keeps the full gate in development.

Reproduce with `python -m cx.cool --paced cxsense.wheels` inside
the native project storage guard with CUDA hidden. It reads the
original private recordings under `.local/cxsense/cxview02` without
replaying controller code. Only aggregate and per-tape counts,
times, displacement summaries and digests are public.
