# cxrigid08 · Test the cup referral rule on block and spoon

The [integrated cup](DELAY.md) produced eight conflicting command
pairs during support transitions and one decision disagreement
on steady support. The union of two existing device checks caught
all nine after inspection. Test that fixed union on **all** command
pairs in the original G9 integrated block, early, index 2, and
integrated spoon, late, index 3. Select only i. Freeze this rule
before any of these G9 actions. A missing tape, unavailable
article or refusal is its own outcome. Do not replace a recording.

## Test and controls

1. Require the entire G9 comparison for each case to have been
   checked before using its tape. Verify each selected observation
   independently through its original native reader. Reconstruct
   the exact plant from the frozen generator. Require its model,
   payload, tape, version and frame hashes, including the complete
   motion on a failed placement. Treat every pair as correlated
   within that task. Neither controller reads the predictions.
2. Use every position and velocity with the recorded command.
   At each frame after zero add the same state with the preceding
   20 Hz command. Use last time's [5 ms test](DELAY.md) including
   20 steps of 250 µs, reset, both native engines, contact counts,
   endpoint kinematics, response thresholds and CUDA graph.
   Deduplicate only identical double inputs. Split a long tape
   into chronological chunks of at most 456 pairs so that no
   graph exceeds 913 positions. Keep consecutive command pairs
   together. Include the unpaired frame zero once. Charge any
   repeated states and scratch per graph. One warm pass and
   repeated timed launches, with exact repetition required.
3. Refer a pair if either prediction includes simultaneous moving
   and fixed article contact, a change of active contact count,
   or if the normalized pair response is in [0.9, 1.1] or distinct
   commands collapse in float32. Compare the original three rules
   and the proposed union. Use no object names, clock positions,
   true trajectories, outcomes or CPU results to select referrals.
   Keep 0.25 mm article and pad, 0.25° rotation, 0.05 m/s linear
   and 0.10 rad/s angular limits. Count both current and delayed
   endpoints and compare **every** prediction to both references.
   Count every CPU disagreement, even for a referred case.
4. A missed endpoint or label disagreement on either article vetoes
   the narrower referral. Call the coverage useful only if that
   rule retains more pairs on each article than referring all
   fixed support, and retains an agreed positive response somewhere
   if any exist. If no positive exists, positive detection remains
   untested. An endpoint outside both limits, a failed independent
   control or a response disagreement precludes replacing native
   physics. Even a clean comparison permits only further shadow
   use. Record absolute coverage, validation expense, physical
   time, worker utilization, VRAM and timed versus distinct steps.
   Do not claim a faster robot or an extra household action.
