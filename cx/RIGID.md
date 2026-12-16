# cxrigid01 · Short-horizon prediction in a two-arm plate transfer

## Question

The batched towel replay demonstrated aggregate throughput on repeated
copies of one stationary configuration. That leaves the value of CUDA
for household motion unresolved. Can a batch of **distinct** real
simulation states support a fast, approximate prediction of the next
controller interval with the same full robot and plate geometry?

Register these development controls before measuring. No physical
household observation enters this study. It cannot establish force,
safety, full motion or task equivalence.

## Inputs and limits

Take the original S/native [cxplate01](../cxsense/cxplate01.md)
recorded tape at 20 Hz. Bind its source digest and the committed
[CSV](../cxsense/cxplate01.csv). Use eight evenly spaced indices including
both endpoints, rounded down, in each of Approach, Reach, Grip, Lift,
Transfer, Land, Release and Withdraw. This gives 64 different joint
states. Preflight confirms that the plate request at seed 610420 and
cell room reconstructs the same plant XML byte for byte. Require the
same joint, control, body and geometry names in order, time step,
robot and dimensions. No mesh reductions or solver option changes.
Use 0.25 ms steps with the original implicitfast integration. Order
contacts and constraints on the Warp device.

Initialize each world independently at zero time with its measured
qpos, qvel and ctrl. Hold that command constant for 20 steps (5 ms).
All other state including acceleration warm start is reset to model
defaults. Do not run the controller, reapply time-varying wrist and
jaw friction, or supply missing force or controller histories. The
experiment measures agreement among solvers on these new predictions.
The tape samples do not contain intermediate ground truth at 5 ms.

## Comparisons and timing

Compare 3.3.7 CPU double, 4.1.0 CPU double and 4.1.0 MuJoCo Warp single
precision in that order. Check identical inputs, command, every model
label and output shape. Require finite results, 5 ms on all clocks
and no overflow or simulator warnings. Compare the plate origin, angular
distance with quaternion sign equivalence, all four pad centers and
plate linear and angular velocities on the terminal states. Use a
host forward pass outside the timers for all geometry. Record all
64 errors privately and public maxima, offending indices and counts
per phase over every repetition.

One discarded warm up and five measured repetitions per solver.
Report median batch wall time, process CPU, integration time and
world-steps per second. The batch wall includes reset, input population,
host transfers, launch, synchronization and retrieval. Model build,
context creation, compilation and warm up are separate. Preserve
guard delays and unexpected outliers. CPU integration uses
`mj_step(..., nstep=20)` and Warp uses twenty launches of a one-step
graph including the per-step stability and contact checks. An event
interval may include idle device time. Record NVML independently.
The CPU baseline runs sequentially in a single process on one core.

A screening candidate must predict each plate and pad position within
0.25 mm, plate angle within 0.25°, linear velocity within 0.05 m/s and
angular velocity within 0.10 rad/s. These are engineering screening
limits selected for a submillimeter, 5 ms horizon. Require every lane
in every repeat against both CPU versions and repeat stability, with
at least 1.5× throughput vs native 4.1 CPU. Assess the CPU version change
independently against the original. A failure retains the disagreement
and disallows unqualified substitution. Even a pass permits only
further shadow tests before using predictions for planning. No clearance
or contact rule can be relaxed. These samples are correlated within
one trajectory and do not support independent reliability intervals.

## Reproduction

Use a new checkout with the original cxplate01 local tape or reproduce
that study according to its exact protocol. The two CPU lanes for the
GPU wrapper are the monitor and a single worker. The host and native
controls each use only one worker with CUDA disabled. Run each completed
mode once, preserving any interruptions.

```bash
source scripts/gpu-env.sh
python -m robot.storage --gb .4 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.rigid native
python -m robot.storage --gb .4 taskset -c 28 nice -n 15 "$GPU_PYTHON" -B -s -m cx.cool cx.rigid host
bash cx/gpu.sh rigid
```
