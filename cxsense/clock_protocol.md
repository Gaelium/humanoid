# cxwheel03 · Check sampling phase and alarm timing before any simulated intervention

## Motivation

The [20 Hz joint test](cxwheel02.md) raised two saturation alarms
and none on 18 collision-free recordings. The bin alarm at 6.70 s
came **after** the first tip flag at 6.685 s. A zero miss count
on rolling camera windows therefore cannot demonstrate a timely
response to contact. With an unmodified sensor law, compare
different read intervals on the same physical trajectories.

## Reproduce and observe

Use the complete cxwheel02 selection. Prepare the isolated frozen
Fable subset at `9824e719022a6a34198d291a9e92998af14a4aaa`.
Rebuild each ordinary public right image, its exact A or S estimate
or Codex R or H alternative, the plan and delayed execution. No
copied action contributes twice. Use only the frozen camera,
controls, physical scene, 20 ms channel and original time step.

Capture the full sequence with the existing film callback at the
200 Hz servo rate. It runs after the drive update and first
physics step at that tick. Check every retained 20 Hz qpos, qvel,
control, timestamp and object position against the private tape.
Require identity of seed, room, XML, original image, estimate,
path, execution start, end, events and event times. Also require
the original 20 Hz phase-zero detector result from cxwheel02.
Preserve all unexpected results and stop dependent interpretation
on any replay mismatch.

At each tick read the six installed lift, shoulder and elbow
encoder channels and applied position inputs. Persist the inputs
privately. No future sample can alter an earlier decision.
Use the unchanged [static demand latch](overload.py). Require two
successive same-direction demands at or above the static effort
limit on the same drive and at most two encoder counts of travel
between them. Do not scale the count threshold or add a tuned
dwell time when changing frequency.

## Compare all phases

Test 200, 100, 50, 40 and 20 Hz. For stride 1, 2, 4, 5 and 10
servo ticks respectively, use every offset 0 through stride minus
one. Count only the first persistent alarm relative to the original
nominal simulation clock used by the scorer. Keep the 20 Hz
phase-zero control as one of the 22 paired observations per tape.
These share two collisions. They cannot be treated as additional
trials. No rejection, collision or recovery label enters the detector.

Report every premature, missing and late detection, every false
alarm, worst and best latency and margin to the earliest recorded
tip or traction event. Retain the original 250 ms alarm screen.
Evaluate two possible response budgets separately.

- Local uses the observed time plus one full 5 ms servo tick for
  the earliest subsequent action.
- Remote adds a further 40 ms to represent a nominal round trip
  across two 20 ms links. This is an optimistic diagnostic with
  no additional packet loss, processing delay or actuator settling.

Only a rate with zero false or premature alarms, timely detection
in every phase and **positive time remaining** before both first
tip and traction flags in every phase can advance for that budget.
Prefer the slowest rate meeting all criteria, without changing
sensor thresholds. The lead time is a comparison against fixed
uninterrupted trajectories. It cannot establish that a response
would have prevented either event. No controller is changed here.
A later simulation must test what the machine actually does after
a command change and check new hazards. No human safety rating.

## Reproduce

From the native environment with CUDA hidden, use the project
storage guard and `cx.cool --paced` with `cxsense.clock_study run`,
then `cxsense.clock_study report`. Use `resume` after a reviewed
interruption only. For incremental review use
`prefix` to start with both contact records. Use `resume` to
complete the 18 other recordings after checking the prefix.
Count the two records once in the final table. Publish paired
summaries and timing tables. Keep all continuous states and
drive telemetry locally.
