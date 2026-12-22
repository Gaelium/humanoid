# cxorder04 · Find nearby boxes before computing exact distances

The [earlier exclusion](GRASP_CLEARANCE.md) eliminated just 18
pairs out of 1,687. At every remaining clearance query the frozen
calculation gathers four arrays with three columns per pair and
takes a row maximum. Only a small fraction of pairs should reach
the exact distance routine. The last two studies preserved the
three slow plans but missed the elapsed target.

Keep the once-computed GPU ranking, the exact two exclusion tests
and all contacts used by the original clearance calculation.
Test the three axes separately, first z, then x, then y over the
surviving indices. In every dimension use the same world-space box
centre, the same rotated half extent, subtraction order, float64
and strict less-than test. Keep the native pair order throughout.
Require finite poses and half extents. Invoke the original frozen
contact function, including its full collider, its own bounds test
and its exact distance calculation, on those same retained pairs.
Restore the original arrays even after an exception. Never install
this in dynamics, online recovery or on any new machine.

The independent shadow pass checks every candidate list against the
full three-column reduction and every remaining contact triple in
order against the complete native list before both filters. Match
the cxorder03 per-query state and answer digest, the GPU rule and
the complete plan for each of the three bar requests. Execute one
timed static replan per request. It uses the same independent-lift
planner and still requires the frozen narrow phase. Check the counts,
digest and all non-time fields again. Report fraction admitted to
the exact test alongside warm and cold planning times. Include the
original GPU costs. Keep the six authenticated first-grasp cases
unchanged. No additional timing attempts if a completed measurement
falls short.

Only an exact result everywhere and at least 10% lower combined
warm elapsed time on the two original slow cases under the same
pacing warrants review for a separate −78.75° bar motion. Its
camera image, both complete native and proposed plans and commands
must agree with the registered inputs before motion. No change to
the primary comparisons, physical scoring or case budgets.
