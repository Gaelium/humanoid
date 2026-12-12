# Humanoid · household manipulation lab

Design study for one mobile, two-handed household robot around USD 2,500.
The name is the repository name. The machine must handle separate household
tools. Physical compatibility, cost and reliability are open questions.

Read [the brief](Household_Robot_Codex.md) and [current status](STATUS.md) first.
See the [test plan](paper/experiments.md), [AhaRobot reconstruction](design/baseline.md),
[measurement sheet](design/measurements.md), [research outline](paper/outline.md),
[evidence index](evidence/index.md) and [storyboard](video/storyboard.md).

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
Physics is CPU headless. No display, ROS, cloud compute or hardware is required.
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
