# cxplan01 · Can single-arm planning keep the same commands with less CPU time?

## Motivation and prior information

A long delay between the depth frame and the first command makes the
observed scene less trustworthy. The historical G7 path refusals can take
minutes. Reducing clearance, changing approach order or dropping samples
would confound rejection and timing changes. First isolate the cost of
equivalent planning on the public development panel. Keep runtime and
quality improvements separate.

The original planner is [Fable at 9824e71](https://github.com/Gaelium/humanoid/tree/9824e719022a6a34198d291a9e92998af14a4aaa/fable).
The analytic inverse in kin.py already supports array inputs. Codex
adapts the single-pose loops in plan.py and skills.py to submit stacked
arrays and reuse exact calculation results within one static map. The
frozen B implementation remains unchanged. Neither arm simulation nor
sensors are included. No program is sent to a real machine.

## Frozen test and controls

Use the single-arm PickPlace tasks on original hardware, independent
lifts and the usual G7 M plan input. Select the numerically smallest seed
for each task with a historical E complete and the smallest with an E
path refusal in fxdev06. Historical E outcomes are only for sampling.
The historical implementation used a different snapshot. Evaluate the
new controller against the newly run single-source B in every pair.

| Task | Complete | Path refusal |
|---|---:|---:|
| Cup | 12420000 | 12420102 |
| Mug | 12420004 | 12420006 |
| Shelf | 12420036 | 12420038 |
| Sink | 12420048 | 12420051 |
| Rack | 12420052 | 12420055 |
| Block | 12420020 | 12420022 |
| Spoon | 12420016 | 12420219 |

Run the seven historically complete cases in table order followed by
rack, block, cup, shelf, sink, spoon and mug refusals. Alternate B then V
and V then B. The diagnostic includes the first nine pairs. Its two
refusals were selected for lower earlier runtime. Do not retune this
study from the diagnostic. Expose every planning failure, replay
interruption, change in program or counter and timed regression.
A changed input or interrupted, unrecoverable record blocks evaluation.
No substitution for an expensive case.

**B** plans the ordinary frozen skill. **V** uses [motion.py](motion.py)
on a fresh skill. Keep identical configuration, base travel, clearance
model including housing, orientation interpolation and step size,
ordered branch and placement candidates, PRNG, collision budget, scoring
assumptions and logical check count. Each line or point cache hit is
charged in full. A miss calls the original collision calculation for a
new point. No reuse across skills, observations, moving platforms,
coupled lifts, mutable obstacles or feedback. Do not infer physical
clearance or a valid dynamic trajectory from cached kinematic checks.

## Measurement and decision

Use one CPU process lane and BLAS thread. Collect garbage immediately
before each timed call. Measure process and elapsed seconds from skill
construction through return of the program or refusal, including caching
setup. The comparison excludes imports, scene generation and post-hoc
hashing on both sides. Record whole job times, cumulative process peak
RSS and repeated attempts separately. Clock variation from background
processes, warm imports, thermal limits and rests can affect these small
samples. Inspect both speeds by case. A new stale-scene check is still
necessary even for an improvement in planning time.

Compare canonical room and XML digests, counter totals, full rejection
witness histograms, ordered summary, final PRNG state, program identity,
duration, requested effort, aperture, clearance and notes. Hash the
complete program including command arrays and bound configuration at
original precision. Record raw world checks and exact reuse counts.
Recheck every historical seed and room in the committed evidence during
analysis. Report distinct CPU and elapsed speedups as summed B / summed
V for the same requests. Give a descriptive family-mix sensitivity
interval from 20,000 paired family resamples with replacement and
NumPy seed 16122026. This panel overrepresents refusals and is unsuitable
as a household planning latency forecast.

Advance only on **all 14** if every decision, command and logical
count is unchanged, summed CPU speedup is at least 1.5× and the median
paired CPU increase on the seven historical completions is at most
0.10 s. A pass qualifies dynamic and broader regression checks. It earns
no new execution credit. Otherwise preserve the failed control and
investigate differences on a separately recorded revision.

## Reproduction

After the resource checks in [PROTOCOL.md](PROTOCOL.md), from the Codex
checkout with the pinned Git objects and its isolated CPU environment,
use the following. Existing batches require explicit resume. Add
`--resume` on the diagnostic too if it was interrupted.

```bash
source scripts/env.sh
python -m robot.storage --gb .3 taskset -c 28 nice -n 15 python -B -s -m cx.cool unittest tests.test_cx_motion tests.test_cx_plan_bench tests.test_cx_jobs
python -m robot.storage --gb .3 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.motion_check
python -m robot.storage --gb .8 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.launch cxplan01
python -m robot.storage --gb .3 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.evaluate cxplan01
python -m robot.storage --gb .8 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.launch cxplan01 --resume --panel full
python -m robot.storage --gb .3 taskset -c 28 nice -n 15 python -B -s -m cx.cool cx.evaluate cxplan01 --full
```

The isolated archive includes the original cxsense command encoder
and its tape import. Earlier archived runs retain their own file sets.
Review [the implementation](plan_bench.py) and [the immutable sample](panel.py)
separately from the summary. The preflight found byte-identical joint
solutions and minima at 1,744 positions on 128 lines including moving
bases and angle wrapping, 1,065 reachable approach poses over two retreat
limits, and 904 standoffs. These synthetic positions precede all timed
plan comparisons and do not measure the search itself.
