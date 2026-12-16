# Controller experiments · 16 December 2026 UTC

## Identifiers and comparisons

All data here are development observations. All four archived Fable families
were inspected. The exact controller under test is Fable
`9824e719022a6a34198d291a9e92998af14a4aaa`. Keep checkpoint
`0db3004dc9689f8f8f0aa4af2199df5ce8d044ee` as A. Do not read the other
line's reserved generator, tests or scenes. Neither new agent proposals
nor local implementation snapshots enter any of these controllers.

- **cxmodel01** is a retrospective compilation check, first changed-room
  cup. Measure actual inertia, centroid, mass, start and geometry for
  unmodified and flatmixed bodies. **cxoptional01** reproduces the pin's
  missing import with a sentinel successful plan. Neither earns motion
  credit. Run `python -m cx.inspect_model`. Controllers below use no
  optional safety retiming.
- **cxcontrol01** runs the original controller in delayed mode on A
  and C (flatmixed). Use the eight targeted cases below, with the same
  task options, physical assumptions, collision policy, delay and
  execution settings as the original G7. Verify A against the checkpoint
  and C against previously saved observations where available. Report
  decision, state and interference witnesses even on a mismatch.
- **cxg701** runs one committed source on B (original hardware) and
  D (flatmixed) over all G7 requests. Each configuration plans once
  per request and executes in mechanical M and delayed E at 0.25 ms
  integration and 200 Hz servo. Keep the original Fable defaults,
  including free final headings. Use the public 15 tasks × four
  conditions × 25 draws for 1,500 requests per configuration per mode.
  Require exact equality of every request's gate decision before calling
  the earlier mixed-source score reproduced. Compare even unchanged
  credit with timing, path and contact changes. Preserve any differences.
  Analyze D vs B and D vs C separately. Do not select D solely on a
  positive net score. Report per-family regressions and physical
  packaging gaps.
- **cxrecover01** uses exactly the 28 admitted identities in committed
  fxrecover07, equally split by task. Keep the 12,000 check limit and
  camera mount, seeded physical perturbations, stale initial frame,
  delayed links and intervention rules from fxrecover07/08. Compare
  watch and retry on no change, push during waiting, push during reach,
  removal and low friction. Each of 280 sessions starts from reset and
  has a 140 s simulated budget. No force-triggered option or copies.
  Verify claim, declaration, delivered, placed and adapted strict
  decisions, room and frame identities and final state hashes where
  available. Report policy differences by request. A replan lasting
  longer than its modeled wait is a timing failure even if the
  frozen score credits it. Report every mismatch. Retain 28 unstressed
  trials and 112 disturbed trials per controller separately. Use the
  [archival methodology](../INDEPENDENT_REVIEW.md#recovery).

## Staging and failure accounting

The targeted G7 diagnostics are the five prescribed checkpoint replay
cases, then the first two distinct furniture tasks with yaw-case
losses in C by seed and the sole palm brush regression in historical E.
Their fixed order is [here](panel.py). The recovery diagnostic is the
first admitted case for each task, all five conditions and both policies.
These subsets are intentionally selected. Show their denominators,
never extrapolate from them and count each only once in the full panel.
Run the diagnostic stage before the remainder. The order and task sizes
stay fixed on restart. Case order may differ with worker completion.

Apply the inherited G7 gates in order. Record validity, maximum robot
overlap, whether a path was run, nonnegative predicted clearance,
unchanged event-free task success and ≤10 N peak excess for bowls,
plates and spoons. Check the compiled stowed start even for refusals.
Count refusals as failures. Measure first disallowed touches independently
of the ≥20 ms event and report strict sensitivity separately. No tuning
on these runs without a new ID and new candidate source. Keep all errors,
aborts and stops. A software error blocks the affected comparison. A job
with no complete atomic result can be resumed under identical source and
inputs. Preserve its interrupted start and count only its terminal result.
Never overwrite a terminal record. No human task interventions.

For complete comparisons use the [same paired statistics](../CROSS_BRANCH_COMPARISON.md)
as the archival analysis. Plot paired hardware and controller changes
for all tasks, including drawer and cupboard, and show timing distributions.
Report median, p95, maximum worker wall times and CPU times. Plan time
excludes scoring and logged program sampling. Keep actual simulation
wall time distinct from the commanded motion duration. Captures are
separate matched replays preserving start, final state, controller, event
timestamps and outcome. See [storyboard](../video/storyboard.md).

## Reproduction

Use a checkout at the registered experiment commit with both Git
histories, the isolated native environment and the project storage guard.
The runner derives a source snapshot from the commit using git archive,
then checks a limited Git export of reviewed Fable modules before import.
No uncommitted implementation enters a worker. Each invocation uses the
same source and Fable subset on resume. All outputs are under
`.local/cxjobs/BATCH`. To finish a diagnostic invocation after interruption
repeat with `--resume`. To request a graceful pause, create an empty
`.local/cxjobs/pause` and allow active jobs to finish. Check for a user
pause before removing that marker. Each job's JSON and a unique start
record survive separately.

```bash
source scripts/env.sh
python -m unittest tests.test_cx_jobs tests.test_cx_frozen tests.test_cx_archive
python -m cx.inspect_model | diff -u cx/results/cxmodel01.json -
python -m robot.storage --gb 1 python -m cx.launch cxcontrol01 --workers 2
python -m robot.storage --gb 1 python -m cx.launch cxg701 --workers 2
python -m robot.storage --gb 1 python -m cx.launch cxrecover01 --workers 2
python -m robot.storage --gb 1 python -m cx.launch cxg701 --resume --panel full --workers 4
python -m robot.storage --gb 1 python -m cx.launch cxrecover01 --resume --panel full --workers 4
```

When using the temporary nested branch, invoke the storage guard in the
original checkout with both trees accounted for and change into the
branch for the child process. Keep only one dynamics scheduler.

## CPU scheduling amendment · 16 December 2026 UTC

The eight-case diagnostic used two then four workers in cxcontrol01
and eight in cxg701. CPU frequency varied substantially. The first
recovery invocation paused after 29 of its 40 diagnostic jobs for
cooling. A chassis sensor had been mistaken for package temperature.
The actual x86 package reached 94 °C in spot checks. No GPU was used.

For subsequent trials prefer one CPU per physical efficiency core
cluster with a package sensor identified by type. On the current laptop,
an example inside the existing storage guard is

```bash
taskset -c 16,24,28 nice -n 10 python -m cx.thermal cxrecover01 --workers 3 --resume
```

[The CPU supervisor](thermal.py) wraps the unchanged launcher and samples
the Linux x86 package approximately five times per second. It starts only
at or below 76 °C. At 84 °C it suspends only its own child process group,
resuming when cool. If cooling fails for two minutes it interrupts the
child group and preserves completed jobs. These are local scheduling
choices. Samples may miss peaks and the operating system still controls
clock rates. Keep the timestamped CSV under `.local/cxjobs/thermals`.
The figures for worker wall, plan time and timeout sensitivity include
any pauses, so report timing violations conservatively. The simulator
advances solely through fixed steps. Do not use this CPU wrapper to
qualify timing or manage GPU work. No system configuration changes.

### Lower load revision · 01:38 UTC

At 01:33:27 UTC the CPU package reported 100 °C. It reported 64 °C
1.4 seconds later. The higher reading matches the host sensor's stated critical
temperature and [Intel's maximum operating temperature for the
i9-14900HX](https://www.intel.com/content/www/us/en/products/sku/235995/intel-core-i9-processor-14900hx-36m-cache-up-to-5-80-ghz/specifications.html).
The registered recovery run used two workers and separate CPU rendering
at that instant. On a different occasion a 97 °C reading occurred
during a render cooldown with the recovery scheduler already stopped.
Whole-package sampling includes other work on this shared laptop.
The observations cannot identify which process caused the excursions.
The simulation workers finished their active jobs and stopped at
121/280 recovery sessions. CPU timing is hardware and load dependent.

For subsequent work on this host, start with the [lower load
runner](cool.py) and a single selected CPU. It uses an advisory file
lock shared by its independent launches, including across PID namespaces.
No rendering, concurrent simulation, GPU access or other heavy work
alongside it. Preserve the same outputs, seeds and archived source.
Check existing pause markers and worker locks before resuming. The
following example runs inside the project storage guard.

```sh
taskset -c 28 nice -n 15 python -m cx.cool cx.launch cxrecover01 --resume --panel full
```

Start at or below 65 °C. The supervisor reads x86_pkg_temp approximately
20 times per second, adds brief rests from 70 °C, suspends its own
process group at 76 °C, resumes at 65 °C or lower after a cooldown
and interrupts the group at a sampled 94 °C or after two minutes without
cooling. These limits are conservative scheduling decisions. Transient
peaks may exceed the sampled maximum. Keep interrupted attempts. All
time-sensitive comparisons must include pauses in the raw wall clock.
The older [guard](thermal.py) remains for historical reproduction.
Neither method changes the operating system or protects GPU work.

The storage audit can briefly warm the processor before starting a
worker. After acquiring the lock, require three consecutive readings
at most 65 °C, 150 ms apart. Abort before creating the child if the
host exceeds the 94 °C limit, a global pause is requested or there is
no cool start within 90 seconds. This revision also enables the same
supervisor for compact mechanical and textile analysis jobs.
