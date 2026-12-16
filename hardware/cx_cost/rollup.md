# Price reconciliation · 2026-12-16 UTC

**Keep $4,859.92 as the provisional Fable budget.** The present expected
dry build estimates $5,380.98 delivered. The lower-cost structure and
inboard route place the same **conditional** dry scope at $5,256.47.
Neither establishes a complete operating robot under $5,000.

## What changed

| One robot, USD delivered | Cost | Change |
|---|---:|---:|
| [Codex checkpoint](../BOM.md) | 2,777.56 | — |
| [Fable R](reference.csv), repriced old quantities | 3,894.40 | +1,116.84 |
| [Fable B](https://github.com/Gaelium/humanoid/blob/9824e719022a6a34198d291a9e92998af14a4aaa/fable/design/bom.json), extended scope | 4,859.92 | +965.52 |
| B with $55 cradle instead of $115 relay, $87 spares and $200 rework separate | 4,485.16 | −374.76 |
| [First Codex dry sensitivity](README.md) | 6,022.24 | +1,537.08 |
| [Reassessed dry expected](reassessment.md) | 5,380.98 | −641.26 |
| Conditional closed posts and link stock | 5,295.27 | −85.71 |
| [Conditional inboard route and fixed panel stations](harness.md) | **5,256.47** | **−38.80** |

The final row is $396.55 over Fable B, $771.31 over scope-adjusted B and
$2,478.91 over the original estimate. All changes include applicable tax
and freight. The [quantity bridge](reassessment.csv) and
[replacement log](rollup.py) retain original columns and references.

| Function before tax | Original | Fable B | Inboard expected | Change from B |
|---|---:|---:|---:|---:|
| Motion and structural parts | 1,201.22 | 1,687.48 | 1,666.68 | −20.80 |
| Frame and guards | 230.395 | 600.00 | 527.826 | −72.174 |
| Power and deck | 215.99 | 313.99 | 470.49 | +156.50 |
| Harness | 68.00 | 140.00 | 385.55 | +245.55 |
| Brakes and stops | 216.36 | 335.00 | 661.25 | +326.25 |
| Fabrication and hands | 329.20 | 535.45 | 587.45 | +52.00 |
| Control and fixtures | 166.30 | 282.30 | 282.30 | 0 |
| Computer provision | 0 | 115.00 | 55.00 | −60.00 |
| Spares and rework inside total | 0 | 287.00 | 0 | −287.00 |
| Freight and import allowance | 155.90 | 220.00 | 249.00 | +29.00 |

The largest remaining increases are the second monitored interruption
path, wired stop and brake functions, a count of moving **and fixed**
leads, and the regulated auxiliary supply and protected power distribution.
These are engineering choices and estimates pending component and fault
tests. The underlying safety objectives remain even if a cheaper design
can satisfy them. The earlier time and price allowances for machining
and industrial components remain separate sensitivities.

## Evidence and limits

| USD, before tax and freight | Economical | Expected | Conservative | Inboard economical | Inboard expected |
|---|---:|---:|---:|---:|---:|
| Dated listing × purchased quantity | 1,600.32 | 1,232.33 | 1,637.02 | 1,528.41 | 1,160.42 |
| Prior rate carried without new verification | 1,756.45 | 1,996.45 | 2,041.13 | 1,708.45 | 1,948.45 |
| Engineering estimate | 1,229.68 | 1,552.68 | 1,795.66 | 1,204.68 | 1,527.68 |
| Goods and repeat services | 4,586.45 | 4,781.46 | 5,473.81 | 4,441.54 | 4,636.55 |
| Assumed 8% merchandise tax | 366.92 | 382.52 | 437.90 | 355.32 | 370.92 |
| Freight and uncovered import | 189.00 | 217.00 | 266.00 | 221.00 | 249.00 |
| **Delivered dry** | **5,142.37** | **5,380.98** | **6,177.71** | **5,017.86** | **5,256.47** |

Fable's own $4,296.22 before freight and tax classified $1,409.22 as
listings, $1,905 as catalogue estimates and $982 as guesses. This uses
Fable's labels. Current Codex rates class all unchanged B inputs as carried,
even where the original label was a listing. A dated public price
establishes neither a firm delivered quote nor technical fit. See
[price inputs](bom.csv), [revisions](substitutions.csv),
[reviewed stock](review_sources.csv) and [route purchases](harness_parts.csv).

The owner supplies a laptop, ZED Mini, vacuum, Swiffer, assembly labor
and printer access. In the economical inboard sensitivity, supplying two
qualified finishing hours as well brings $5,017.86 to **$4,924.98**,
leaving $75.02. The corresponding expected value is $5,163.59. No such
machining capability has been verified. Separately budget $92.80–185.68
first-use fixtures, $280.80 reusable tools if missing, $93.96–124.09
spares and an optional $216 prototype reserve. These are outside the dry
installed price and should be charged only as applicable.

Unpriced items include any necessary closure and carrier hardware beyond
allowances, wear protection and arm wiring past the exit, sensor interfaces
that cannot share leads, drive or bearing changes, extra precision work,
wet operation, occupancy and stairs protection, untethered emergency stop,
instrumentation and life-cycle service. Keep changes to drive or guard
geometry separate until purchased quantities and capability are known.
A lower provisional price is never evidence that the design passes.

```sh
python -m hardware.cx_cost.rollup
python -m hardware.cx_cost.rollup --csv
python -m hardware.cx_cost.reassess --items
python -m hardware.cx_cost.reassess --bridge
```

### Check before substituting wrist hardware

The [fourteen-servo comparison](servo_check.md) prices both c01
lines as one order, retaining existing freight. A historical
quantity tier for the original part gives $4,983.45 economical
and $5,175.28 expected for the conditional inboard **dry** design.
Availability, incremental landed charges and independent control
timing are unresolved. Keep all three installed price estimates,
the provisional Fable baseline and the unpriced items unchanged.
