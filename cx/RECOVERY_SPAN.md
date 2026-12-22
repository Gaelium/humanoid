# cxspan03 · Will the shorter heel support the recovery grasps?

The original [span reader](CONTACT_SPAN.md) stopped before measurement.
Its one-machine requirement rejected three distinct robot fingerprints
in G9. Preserve that result and the G8 record. This supplemental check
uses the same contact algorithm on **three separate groups**. No pooling
by silently dropping a robot difference.

* Require all thirteen original integrated G9 results, all guards,
  hardware, original cameras and continuous tapes. Retain the original
  frame and comparison hashes. Verify the nominal machine for indices
  0–8, the cup side condition for 9–10 and the block side condition
  for 11–12. Within each group require a single exact raw fingerprint.
  Check the original [two-way wheel comparison](SIDE_CONDITION.md) in
  each side case and require its planning robot to match the G8 original.
  Confirm the physical tire coefficients on each binary model and
  identical compiled finger shapes, poses, masses and contact settings.
  Any other change, missing case, unpaired record or novel machine stops
  the comparison. Retain failures and no-contact frames.
* Read the sealed 20 Hz poses of the original robot. Run only native
  MuJoCo 3.3.7 forward position. Call the original span measurement and
  limits on every pose. No dynamics, GPU approximation or new task
  result. Sum opposed frames, definite and possible losses by article
  and wheel condition. Count A and B separately for decisions about
  trimming A. Record every active contact locally.
* A lost pair blocks inferring that a shortened span keeps that grasp.
  If an A grip crosses the 64 mm heel boundary, prioritize a changed-
  geometry collision check before any extension beyond the three G8
  heel trials. Even intact sampled pairs give no transfer credit.
  A small sample cannot settle grasp forces, release or guide sizing.

Run the guarded CPU reader on the live checkout with
`python -B -s -m cx.recovery_span report` under the same storage, CPU
affinity, priority and environment as the G8 contact reader.
