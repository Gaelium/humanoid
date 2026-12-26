# Humanoid · household manipulation lab

Design study for one mobile, two-handed household robot around USD 2,500.
The name is the repository name. The machine must handle separate household
tools. Physical compatibility, cost and reliability are open questions.

**Checkpoint `codex-checkpoint-01`, 13 December 2026.** Development
is paused at the owner's request. Preserve the tag and full history.
No robot has been built or physically qualified. The right-post camera
design is provisionally priced at $2,777.56 before a possible data relay.

| If you want to… | Start here |
|---|---|
| Inspect the current robot, costs, capabilities and requirements | [Engineering handoff](ENGINEERING_HANDOFF.md) |
| Reproduce the results or compare a redesign on the same requests | [Benchmarks](BENCHMARKS.md) |
| Install dependencies and regenerate footage, CAD or reference data | [Local artifacts](LOCAL_ARTIFACTS.md) |
| Reconsider the design and challenge its assumptions | [Open questions](OPEN_QUESTIONS.md) |
| Restore this baseline and evaluate an independent line of work | [Resume instructions](RESUME.md) |

Run `python -m scripts.watch_checkpoint` after setup and open
`.local/checkpoint-01.html`. On the source laptop it links to 23
selected movies. On a clean installation it lists the sources,
replay commands and [available figures](evidence/index.md).
Original recordings, private inputs and working drafts stay local.

Read [the brief](Household_Robot_Codex.md) and [current status](STATUS.md) first.
See the [household roadmap](design/roadmap.md), [requirements](design/coverage.md),
[test plan](paper/experiments.md), [AhaRobot reconstruction](design/baseline.md),
[measurement sheet](design/measurements.md), [research outline](paper/outline.md),
[evidence index](evidence/index.md) and [storyboard](video/storyboard.md).

**Held-out household requests.** The same robot completed
[869 of 1,500](evidence/unseen.md) with delayed control and 872 with
reference feedback. Both modes had exact scene geometry. On new draws
in familiar ranges it completed 345/375 with delay. Changing objects
alone gave 336/375. Changing rooms gave 94/375, as did changing
both. [Results by action](evidence/figures/unseen.svg) show how
shelves, overhead cabinets and two-arm clearance constrain the machine.
The [nine uncut recordings](evidence/unseenfilm.json) include a cup
transfer and the same task hitting an upper cabinet. After setup use
`python -m robot.run replay homesone-0301-af1d10a3` and
`python -m robot.run replay homesone-0302-004ce36b`. The 3,000 runs
tested individual rigid actions in synthetic scenes. Treat them as
a public regression set for future work.

**Development benchmark.** The [same mechanism](evidence/twin.md)
passes 14 of 15 nominal actions and 49 of 60 varied starts with
known poses in each control mode. The [paired figure](evidence/figures/twin.svg)
shows the misses and the changes since the [first kitchen trials](evidence/home.md).
One 62.86 s execution opens a drawer, removes a loose block with the
other hand and turns a cup continuously. Separate trials include
a plate striking clutter and the free sponge losing work contact.
See the [originals](evidence/twinfilm.json) and [edit list](evidence/twin_cut.json).
Media stay local. After setup run `python -m robot.run replay twintray-0002-471482f0`
for the kitchen and `python -m robot.run replay twinrooms-0015-b6b149db`
for the plate. These are known-scene development tests.
The [generalization plan](design/household.md) separates unfamiliar
items, environments, their combination and perception.

**Can the robot see enough to act?** With a [right-post depth camera](evidence/onboard.md)
the same robot completes [54 of 75 requests](evidence/sight.md)
from one noisy observation. With known geometry it completes 63.
Five of the nine additional misses start with a wrist hitting a
side wall. Inspect the [ten originals](evidence/sightfilm.json)
and [side-by-side edit](evidence/sight_cut.json), or run
`python -m robot.run replay sightmove-0179-e4c73564` for the plate.
These are synthetic opaque objects of known categories in development
scenes. The [camera and host costs](hardware/view.md) remain provisional.
[Including near walls](evidence/sides.md) from the same image
recovers all five wrist strikes, raises the score to 60 of 75 and
adds one new refusal on a previously successful mug. The 20 ms
delay in these runs affects motor commands. The diagnostic grip
check reads local strips and opening without a transport delay.
[Delaying hand and wrist observations](evidence/readback.md) left all
225 decisions unchanged. Peak reaction increased by up to 5.467 N.
[Older appliance and cloth tests](evidence/earlier.md) are scored
separately, including the three-rate plate comparison.

**If the object moves**, [one withdrawal and retry](evidence/recovery.md)
recovered the block and spoon, but the hand descended onto the cup
before it detected an empty grip. [Checking after parking](evidence/park_watch.md)
worked on all nine repeated starts. Two spoon plans exceeded the
one-second computation allowance. See the [paired edit](evidence/retry_cut.json)
and [uncut cup and spoon](evidence/parkview.json).

**Can it separate laundry?** [Simulated moving arms](evidence/coupled.md)
lifted and released flat single articles in 9/10 coupled model variants.
Neither end got the top article off a three-layer stack at either
resolution. The narrow end’s towel result reverses with refinement.
Inspect the [paired results](evidence/coupled_pairs.csv),
[plot](evidence/figures/coupled.svg) and [six originals](evidence/contactfilm.json).
Each contact test supplies the target location. The separate
[passive kit](hardware/surface.md) is a proposed physical check.

**Current hand** — A [two-stage elastic coupling](design/transmission.md)
links the motor and paired slides. The 155 mm hand retains
a broad heel and a narrower fingertip for comparison. See
[staged pickup](evidence/inset.md), [cloth contact](evidence/intrusion.md),
[drive timing](evidence/wire.md) and [assisted rinse](evidence/valve.md).
[Plate motion on the rack](evidence/outbound.md) also changes
the [required cover clearance](evidence/covercheck.md).
The latest cloth runs still show significant drift and contact sensitivity.
The [original assembly](hardware/cad/README.md) and [revised tab](hardware/fea/README.md)
have local, unpowered fit models. The [remote contact response](evidence/decay.md)
can exceed the deflection at the drive. The [seat test](hardware/seat.md)
covers two removable ends with matching [force bounds](evidence/seated.md).
The [hand comparison](hardware/hand-cost.md)
exceeds target by at least $193.06. With the [provisional optical readout](hardware/readout.md)
the lowest scenario reaches $2,736.10. The [outboard frame](hardware/access.md)
adds $29.91 for an estimated $2,766.01, $266.01 above target.
The [passive hand pair](hardware/surface.md) is a separate $22.02 bench option.
The [1 mm local textile study](evidence/micro.md) finds load sensitivity
even when held height agrees.
Sensor performance, durability and real tool compatibility remain open.

## Local setup

From this directory on x86-64 Ubuntu 22.04 with CPython 3.10, venv, pip,
Git and a C++17 compiler, run

```sh
bash scripts/setup.sh
source scripts/env.sh
python -m unittest discover -v
python -m robot.storage
```

Source the environment in each new shell. It isolates Python from ROS,
limits nested numerical threads, and puts caches and temporary files in
`.local/`. Wheels are locked by version and digest for this platform.
The bootstrap uses the distribution pip to seed pip 25.2 in a local venv.
The default simulations run headlessly on CPU. No display or ROS is required.
See [GPU setup, checks and physical references](accelerated/README.md) for
the separate CUDA runtime and named v4 controls.
Only simulation is authorized. Never connect these experimental controllers to hardware.

## Space and evidence

The storage guard measures allocated bytes including Git, dependencies,
temporary copies and local evidence. Keep all outputs under the checkout.
Declare any extra project-only directories in an ignored `.local/external.json`
as an array of absolute paths before use. Reserve per destination with
`Budget.reserve(bytes, kind, target)` or use
`python -m robot.storage --gb 0.1 --kind optional command args...` for
the checkout. One lock covers all workers. Estimates include temporary copies.
Report actual and projected decimal GB. Keep a further 1 GB free on each
writing drive. The 80/90/100 GB thresholds restrict optional/bulk/all
jobs. Inspect category totals and reduce batches at the first warning.
Stop new capture before reclaiming disposable caches. Preserve user inputs,
evidence and cited versions. There is no automatic deletion.

Do not commit household measurements, logs, large artifacts or unpublished
drafts. Local data belongs under `.local/` or `private/`. Keep the small
public inputs synthetic and review changes before pushing.

## Vacuum experiment

```sh
source scripts/env.sh
python -m robot.run batch pilot --dev --verbose
python -m robot.run batch vacuum --dev --workers 6
python -m robot.run batch linked --dev --workers 6
python -m robot.run batch pilot --dev --capture
```

The independent-jaw pilot is an expected negative result. See the
[mechanical model](design/floor.md). Use `--dev` to keep new batches local.
Published batches use a clean source revision and named inputs in `scenes/`.
A rerun of a finished named batch skips completed cases. Replays use the
compact records in `evidence/runs`. Add `--capture` to a replay to create
a labeled MP4 and a 20 Hz trace locally. Rendering uses EGL (Mesa llvmpipe
works without a GPU), with ffmpeg supplied by the locked wheel.

## Other screens

```sh
source scripts/env.sh
python -m robot.run batch retimed --dev --workers 6
python -m robot.run batch plates --dev --workers 6
python -m robot.run replay fixedslotv2-0008-3c016a9d
python -m scripts.dish_report
python -m scripts.verify
```

A development run uses the current source. To reproduce a cited result,
use its replay ID with full Git history. The runner retrieves a verified
source snapshot from the local Git object database if the code changed.
See [coverage](design/coverage.md), [costed build](hardware/BOM.md),
[experiment registry](paper/experiments.md) and [evidence](evidence/index.md).

## Local protection and evidence checks

The command gate needs a C++17 compiler (tested with g++ 11.4). Its
host harness runs on generated streams with no hardware I/O.

```sh
source scripts/env.sh
python -m robot.run replay watchdog-0278-804ec00d
python -m scripts.link_report
python -m scripts.stop_report
python -m unittest discover -q
python -m scripts.verify
```

Add `--media` on the capture machine to check local originals. During
concurrent experiments `--tracked` audits only Git-indexed evidence and
reports each additional configuration left outside that audit. Run the
full check after all current batches have finished.

## Household stations

The [towel](design/towel.md) and [dishwasher](design/appliance.md) notes
include the scene assumptions and replay commands. The 106.65 s nominal
load and unload include the door, rack, plate and release on one timeline.
A manual door sleeve is required in this model.

```sh
source scripts/env.sh
python -m robot.run batch clearbar --dev --workers 2
python -m robot.run replay cyclefilm-0001-3a89e91c --capture
python -m scripts.appliance_report
python -m scripts.fold_report
```

## From open hands to release

```sh
source scripts/env.sh
python -m robot.run batch stand --dev --workers 4
python -m robot.run batch valvecheck --dev --workers 4
python -m robot.run replay standfilm-0000-e53e9e56 --capture
python -m scripts.stand_report
python -m scripts.sink_report
```

Read the [standing-tool](design/stand.md) assumptions and [sink](design/sink.md)
fixture description before interpreting the results. The free-body vacuum
test includes a spring trigger. A working stroke at 20 N exceeded the
assumed continuous wrist capacity. Use 15 N provisionally. The free mop
failed the square step. Sink results estimate contact and spray exposure.
No hardware or household compatibility is established.

### Sensor and control comparisons

[F12](evidence/registration.md) tests the same physical draw with
known-state control, a delayed encoder-based controller and a calibrated
depth-only station planner. Read [assumptions](design/observations.md)
and [precision audit](evidence/precision.md) before interpreting camera
or button success. Use the exact replay command in a record. The first
camera series had rounded display fields. The runner verifies config
digests and resolves full inputs automatically.

```sh
source scripts/env.sh
python -m robot.run replay staticview-0000-11369556
python -m robot.run replay routepilot-0018-78bf84f7
python -m scripts.registration_report
python -m scripts.panel_report
```

[Floor station holdouts](evidence/flooreval.md) link 900 trials and
the [post-release study](evidence/parking.md). Rebuild the analysis
and replay the shared failure with the checks below.

```sh
python -m scripts.floor_eval
python -m robot.run replay fallpair-0003-1f452581
```

[Storage and clearance](evidence/rail.md) separate the last half
second of the route from two minutes of supported storage. The setup
drawings and material assumptions are still provisional.

```sh
source scripts/env.sh
python -m scripts.rail_report
python -m robot.run replay mopseat-0008-2231aec1
```

### Numerical checks before interpreting laundry trials

The [coarse fold screens](evidence/thirds.md) include both passing and
failed release motions. The [CPU and GPU comparison](evidence/compute.md)
shows why a higher node count, changed integrator or different release
can invalidate an apparently feasible pickup. Run the analyses with
`python -m scripts.third_report` and `python -m scripts.compute_report`
in the default environment. Follow [device setup](accelerated/README.md)
for the CUDA solver and the independent Newton CPU control.

## Contact checks and continuous footage

The [latest tool station results](evidence/press.md) include paired
M/E/A attempts and stops. [Cloth mesh comparison](evidence/slots.md)
and [GPU setup](accelerated/README.md) document the provisional
support limit. Laundry fixtures are assisted controls. The primary
target is now unmodified work surfaces with a multi-use hand.

```sh
source scripts/env.sh
python -m scripts.press_report
python -m scripts.slot_report
python -m scripts.verify --tracked
```

Where the local originals are present, `python -m scripts.reel`
verifies and assembles them. `python -m scripts.brief_cut` selects
the [short sequence](video/short.md). Check the separate cloth
recordings with `python -m scripts.inspect_slots verify`. The
[original manifests](evidence/slotfilm.json) refer to locally streamed
camera views at 1/5×. Replays have their own overlay and digest.

The [paired edit](video/paired.md) uses two synchronized views to
compare landing position, motor response, contact width, scrub
force and wrist reach. With the nine original recordings and
traces present, run `python -m scripts.paired_cut`. It writes
`.local/paired.mp4` and a compact edit list. Its 61.8 s of
selected simulated comparisons include the original wash fault.
Keep the two [model](evidence/wet.md) and [speed](evidence/bite.md)
checks nearby when interpreting the frames.

The [support audit](evidence/faces.md), [held-out marker errors](evidence/markers.md)
and [independent Warp force tests](evidence/coupons.md) separate
numerical agreement from physical transfer. Follow the
[isolated setup](accelerated/README.md) to reproduce device work.
An unbroken surface is now the primary manipulation test.

The [gripper matrix](evidence/grip.md) and [two-hand comparison](evidence/free.md)
start with empty hands over an ordinary continuous surface. The
second experiment follows both hems through lift, opening and
withdrawal. These are simulated guide and contact tests. The
arm-reach checks alone cannot qualify a full robot.

## License

Copyright 2026 Gaelium. The code is under the [Apache License 2.0](LICENSE).
The robot and hand designs, mainly `hardware/`, `design/` and `fable/design/`,
are under [CERN-OHL-P-2.0](LICENSES/CERN-OHL-P-2.0.txt). Both come without
any warranty. Some files contain work or data of others and keep their terms.
Results computed from published cloth recordings may not be free for
commercial use. [NOTICE](NOTICE) says which folder is under which licence
and lists the parts of others.
