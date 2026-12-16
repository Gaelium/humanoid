# cxreach01 · Use native grouping for the next five requests

The [registered diagnostic](REACH.md) kept all nine V, N and G programs,
refusals, clearance counters, witness histograms, random states and
command hashes identical to the nine cxplan01 B and V controls. The V,
N and G raw checks and cache statistics also matched. Both screens
meet the preliminary timing rule. The GPU screen does not meet the
extra 5% gain over native grouping. Preserve G as a selectable control.
The timing advantage of either treatment remains uncertain.

| Measure | V cached | N native batch | G CUDA batch |
|---|---:|---:|---:|
| Summed search wall, s | 70.952 | 53.295 | 54.185 |
| CPU including measured CUDA service, s | 42.883 | 39.377 | 39.696 |
| V / method wall [family-mix 95%] | 1 | 1.331 [0.887, 1.764] | 1.309 [0.980, 1.771] |
| V / method CPU [family-mix 95%] | 1 | 1.089 [1.001, 1.260] | 1.080 [0.998, 1.257] |
| Median wall increase on seven completions | — | 0.12 ms | 1.68 ms |
| Faster / slower requests vs V | — | 4 / 5 | 5 / 4 |

[All request-level records](results/cxreach01.json) preserve regressions.
These descriptive intervals resample the seven task families, including
both refusals with their task groups. They do not quantify run-to-run
variance, a generalization interval or fresh task credit. This timed
region includes thermal suspension and excludes process startup.
The N / G wall ratio was 0.984 [0.952, 1.108]. A stop in the final N
trial discarded the incomplete timer. Its successful repeat is the only
timer for that request. Keep both invocations in operational time.

| Slow searches | V wall s | N wall s | G wall s | Skipped / tried |
|---|---:|---:|---:|---:|
| Shelf completion | 4.855 | 5.531 | 4.973 | 269 / 650 |
| Rack refusal | 30.049 | 16.538 | 16.434 | 41,078 / 56,160 |
| Block refusal | 34.259 | 29.382 | 30.934 | 2,731 / 5,040 |

Six requests solved on their first individual candidate. They passed
through V without a packet. The other three produced 227 device batches
and 62,216 speculative predictions. Some predictions were never needed.
All predictions were audited against the original vector method after
each search, with no sign or skip change and maximum error 3.56 × 10⁻¹⁵
or less. The 19.05 ms sum of device events became 207 ms for the full
filter. The native equivalent was 160 ms. This explains why the larger
[offline speed gain](GPU.md) does not settle the deployment decision.
The greater gain came from ruling out 44,078 candidates before repeating
individual pose computations. The rack case saved about 3.1 CPU seconds.
Its 13.6 second wall difference includes large scheduler effects.

## Evidence and reproduction

At `8633341a48540c6301f39c2fcc15ea10e0b7f0c2`, run
[the two interpreter protocol](REACH.md) and preserve all starts. A
synthetic 604-line check gave maximum error 1.34 × 10⁻¹⁵ or less.
The first real job ended at 181.147 s with 57.943 s suspended, on a
94 °C package sample while active. It preserved 26/27 measurements.
The continuation took 31.505 s with 7.285 s suspended. Across both,
peak GPU was 49 °C, peak board activity 69%, attributed memory
160 MiB, free memory at least 7,075 MiB. No robot actuation or physics
ran. The tests of the initial local socket transport passed only on
the host. Both production and test code now use unnamed process pipes,
which passed in the sandbox as well.

The next five historical refusal requests must still verify V against
B. Evaluate N for the same identity checks in a separate fixed record.
Retain the existing clearance thresholds, input age checks and failure
records. Aim further GPU work at batched geometry, where many pairs
can be evaluated without crossing an interpreter boundary per grasp.
