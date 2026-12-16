# cxcloth03 · Static drape comparison · 16 December 2026 UTC

**No model cleared the physical gate.** On the same nine measured
fabrics, the corrected scalar rule reproduces principal bending much
better in isolation yet loses the original model's one accurate drape.
Changing the bending inputs to KES improves two other cases while
introducing a numerical failure. Keep all four controls. Do not choose
a gripper or adopt KES as a universal replacement from this comparison.

[Protocol](protocol03.md) and implementation frozen at
`a06323704a6eeb9090725a38a6910d6ba5cc612a`. The Fable reference is
`9824e719022a6a34198d291a9e92998af14a4aaa`, batch `fxcloth02`.
Measured Kd comes from [Petrak et al., 2021](https://www.mdpi.com/1996-1944/14/21/6259).
The independent C++ solver starts from the same slightly perturbed
flat disc at 5 mm pitch in all four cells for each fabric. It minimizes
static potential directly with the exact energy Hessian. The frozen
solver ran motion first and then settled. The static controls do not
reproduce the original time evolution.

## Complete primary set

| Condition | Valid | Within 0.05 | Wilson 95% | Mean error | MAE | Spearman | Median wall s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Archived Fable dynamic then settled | 9/9¹ | 1/9 | 2.0–43.5% | +0.1528 | 0.1528 | 0.917 | — |
| Static original scalar FAST | 9/9 | 1/9 | 2.0–43.5% | +0.1807 | 0.1807 | 0.883 | 8.69 |
| Static corrected scalar FAST | 9/9 | 0/9 | 0–29.9% | +0.1885 | 0.1885 | 0.917 | 7.77 |
| Static tensor FAST | 9/9 | 0/9 | 0–29.9% | +0.1753 | 0.1753 | 0.917 | 16.39 |
| Static tensor KES | 8/9 | 2/9 | 6.3–54.7% | — | — | — | 27.27 |

¹ Archived states cleared the [prior stationary-force check](results02.md).
Only the new static solver uses the tighter residual and positive
Hessian test in this protocol. All primary rates include every fabric.
The KES failure prevents aggregate rank and error qualification.
The common projection target requires at least six within 0.05 and
rank correlation above 0.8. Intervals describe a small, deliberately
reused development set. These are different fabric descriptions,
not independent household trials.

| Fabric | Measured | Archived | Static original | Corrected | Tensor FAST | Tensor KES |
|---|---:|---:|---:|---:|---:|---:|
| F1 | 0.222 | 0.4465 | 0.4644 | 0.5001 | 0.4514 | cap |
| F2 | 0.227 | 0.3764 | 0.4064 | 0.4236 | 0.4084 | 0.3222 |
| F3 | 0.285 | 0.3917 | 0.4136 | 0.4190 | 0.4020 | **0.2402** |
| F4 | 0.319 | 0.5211 | 0.5685 | 0.5630 | 0.5319 | 0.3757 |
| F5 | 0.348 | 0.4499 | 0.4938 | 0.5005 | 0.4886 | **0.3152** |
| F6 | 0.403 | 0.6289 | 0.6607 | 0.6597 | 0.6473 | 0.6508 |
| F7 | 0.442 | 0.6468 | 0.6814 | 0.6704 | 0.6493 | 0.7092 |
| F8 | 0.548 | 0.6844 | 0.7081 | 0.6789 | 0.6862 | 0.4327 |
| F9 | 0.647 | **0.6706** | **0.6706** | 0.7224 | 0.7534 | 0.5834 |

### Gains and losses

| Matched change | Gains | Losses | Net rate shift, pp (paired 95%) | Reduction in MAE (paired 95%) |
|---|---:|---:|---:|---:|
| Original → corrected | 0 | 1 | −11.1 (−33.3 to 0) | −0.0078 (−0.0232 to +0.0069) |
| Corrected → tensor FAST | 0 | 0 | 0 (0 to 0) | +0.0132 (−0.0012 to +0.0263) |
| Tensor FAST → tensor KES | 2 | 0 | +22.2 (0 to +55.6) | — |
| Original → tensor KES | 2 | 1 | +11.1 (−22.2 to +44.4) | — |

Percentile intervals resample paired fabrics. An interval of 0 to 0
here reflects identical binary outcomes on every available pair and
provides no guarantee about future cases.

**F3 and F5 gain. F9 regresses.** F3 with KES reaches 2.04% final peak
strain, above the separate 2% transfer concern. F1 with KES hits the
600-step cap with residual 170.4 m/s². The final iterate Kd 0.4733
stays in the failure record and receives no credit. F6 and F7 use
the unusually large weft values exactly as printed. Both fail by
over 0.24 under KES. Six of the 36 runs exceed the 2% strain screen.
None has a detected final overlap between triangles that share no
vertex. This does not exclude swept, near-neighbor or thickness effects.

### Fold selection changes the result

At identical original-rule material inputs, seven of nine static Kd
values differ from the archived result by more than 0.02. The largest
change is +0.0474 on F4. All seven produce more outline lobes in the
static solve. F1 and F9 retain their archived counts. This association
supports checking the fold selected by the solution path before
reinterpreting measured stiffness. It does not isolate dynamics from
implementation, discrete geometry or contact. Both methods underestimate
the amount of physical drape on average.

## Audit and remaining work

[Four pilot cases](results/cxcloth03_pilot.json), [32 other primary
cases](results/cxcloth03_primary.json) and the [paired
analysis](results/cxcloth03_primary_compare.json) retain the inputs,
failures and replay identifiers. Reproduce with the [registered
commands](protocol03.md#reproduce), using the above commit as
`REGISTERED_CLOTH`. Run the comparison with just the pilot and primary
files for this table. Use distinct local output names to preserve the
primary analysis when mesh controls become available.

Thirty-five of 36 solves meet the full numerical checks. Across all 36
the largest native versus NumPy residual discrepancy is below
2.1 × 10⁻⁹ m/s². Wall time totaled 740.84 s including the pilot on
one CPU worker, peak runner RSS 133,944 KiB. Other simulations and
thermal variation shared the laptop. No GPU, private state input,
interventions or physical work. The registered boundary and finer
mesh phases are **pending**. See the [refinement proposal](refinement.md)
and [passive height screen](passive.md) before scheduling further work.
