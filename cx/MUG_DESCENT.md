# cxrigid11 · Can a held command change how far the mug moves down the hand?

The [changed-room mug](results/cxplace03_both.json) lost opposing
contact on descent. Both changed mugs stayed close to the acquired
grasp through Transfer. [The sampled movement](results/cxplace03_hold.json)
in Place was mostly axial. Check the stored opening and actuator
samples first. If the integrated controller was already commanding
opening during carry, investigate that command before running any
forecast. Neither a 20 Hz sample nor a motor setting measures force
on the skin.

## Decision defined before any predictions

Use only the two completed integrated records, changed room first,
item only second. Preserve the [original loss and success](MUG_RETURN.md).
Include every recorded state of each, independently, with the exact
execution model, seed, actual physical tires and original delays.
No replanning, substitute transfer or change to force, geometry,
time step, screen, score or held-out data. Keep labels and saved
task metrics outside the forecast.

Apply the [bar forecast](BAR_RESPONSE.md) unchanged. From the same
recorded pose and velocity, integrate 20 steps (5 ms) holding either
the latest recorded control or the preceding one, separated by 50 ms.
Use the real initial control alone at frame zero. Deduplicate within
each model only. This is a command sensitivity test. A stale control
does not represent the actual link history, a new servo law or a
slower continuous path. A signal here would justify designing a
placement profile that avoids large setpoint changes under load.

Keep 3.3.7 and 4.1.0 native controls, then the deterministic CUDA
graph for the same worlds. The two one-pass CPU references are
necessary because both the original solvers and the GPU disagree
at some contacts. Preserve the 913-world, 192-contact, 160-slot,
144-row and 1,984 MiB scratch bounds, all warning and clock checks,
the warm pass and five bitwise reproducibility passes. No additional
timing trials. Record unique work separately. Use the exclusive
1:7 guards, fresh admission and the PID sampler.

## Additional read on the same endpoints

For each endpoint project the vector from mug origin to midpoint
of the two A pad centers onto the mug's positive local Z. A larger
value means the mug is lower relative to that midpoint. Subtract the
previous-control result from the current-control result. This cancels
the common starting point. Count a difference above +0.25 mm or
below −0.25 mm separately. Within that band report unresolved.
This is a paired sensitivity measure. The original high-rate TCP
drift test, pad-pair test and 8 mm slip gate remain intact.

Compute on the GPU without reference outputs. Independently check the
projection using native quaternion conversion and every stored GPU
endpoint. Reject a projection discrepancy above 1 nm on identical
inputs or a changed classification. Compare the two native engines,
device and independent forward projection over all pairs. Preserve all
[existing endpoint and response limits](DELAY.md) and every referral
from mask 5. Also refer for independent review any disagreement on
the additional test. Report it as a miss if the device mask failed
to refer it. Never use the new labels to change that mask.

Report Lift, Transfer and Place separately including the largest
signed differences and any observed cases outside the band. To use
this approach in future off-line placement planning, require no
missed numerical dispute, better coverage than unconditional fixed
support referral, and at least one retained agreed nonzero direction
during Place on each motion. A missing signal means there is no
evidence for changing the trajectory from this test. Any overall
numerical discrepancy still vetoes substitution for either native
engine. No new task success, loss recovery, hardware or real-time
claim follows from a forecast.
