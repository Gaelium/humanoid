# F8 · dishwasher mechanism and continuous cycles

All results are synthetic reference trials at a prepared station.
Load and unload start from separate resets, with the door shut
in both directions. Only one plate is present. The door sleeve
is manually installed for every whole-cycle test.

## Isolated motions

Maximum terminal errors use degrees for doors and millimeters
for slides. The bare closing start was in collision and has no
dynamic measurements. Unavailable measurements are marked —.

| Contact | Task | Pass | End error | Worst wrist N m | Grip drift mm |
|---|---|---:|---:|---:|---:|
| [Bare](runs/door.0000.jsonl) | doorclose | 0/3 | — | — | — |
| [Bare](runs/door.0000.jsonl) | dooropen | 0/3 | 15.457 | 6.844 | 5.001 |
| [Sleeve](runs/door.0000.jsonl) | doorclose | 3/3 | 0.004 | 1.994 | 1.347 |
| [Sleeve](runs/door.0000.jsonl) | dooropen | 3/3 | 0.001 | 1.304 | 1.213 |
| [8 N m/rad](runs/returnforce.0000.jsonl) | doorclose | 3/3 | 0.004 | 2.368 | 1.608 |
| [8 N m/rad](runs/returnforce.0000.jsonl) | dooropen | 3/3 | 0.002 | 1.686 | 1.517 |
| [10 N m/rad](runs/returnforce.0000.jsonl) | doorclose | 3/3 | 0.004 | 1.994 | 1.347 |
| [10 N m/rad](runs/returnforce.0000.jsonl) | dooropen | 3/3 | 0.001 | 1.304 | 1.213 |
| [12 N m/rad](runs/returnforce.0000.jsonl) | doorclose | 3/3 | 0.004 | 1.634 | 0.998 |
| [12 N m/rad](runs/returnforce.0000.jsonl) | dooropen | 3/3 | 0.034 | 0.992 | 0.966 |
| [14 N m/rad](runs/returnforce.0000.jsonl) | doorclose | 0/3 | 3.887 | 5.300 | 40.415 |
| [14 N m/rad](runs/returnforce.0000.jsonl) | dooropen | 0/3 | 13.284 | 2.460 | 0.855 |
| [No overtravel](runs/rack.0000.jsonl) | rackin | 3/3 | 2.772 | 0.669 | 0.975 |
| [No overtravel](runs/rack.0000.jsonl) | rackout | 2/3 | 8.056 | 0.520 | 1.662 |
| [3 mm extra pull](runs/racktrim.0000.jsonl) | rackin | 4/4 | 3.957 | 0.780 | 0.975 |
| [3 mm extra pull](runs/racktrim.0000.jsonl) | rackout | 4/4 | 7.509 | 0.522 | 2.020 |

## All stages, no reset

The first bar strike occurred in transit, after load or before
unload. One vertical motion added 1.65 s. The first two rows
per direction use the same 250 g plate, 8 N basket drag and μ = 0.30.
Subsequent comparisons use both masses, 4/8/16 N and μ = 0.15/0.30.
Every maximum below includes failures. End x is relative to the actual
moving rack or fixed drain tray after the final door motion.

| Design | Task | Pass | Slip mm | Landing m/s | End x mm | Tip mm min | Duty ratio |
|---|---|---:|---:|---:|---:|---:|---:|
| [Original](runs/dishwasher.0000.jsonl) | load | 0/1 | 2.05 | 0.018 | 12.49 | 14.2 | 0.75 |
| [Original](runs/dishwasher.0000.jsonl) | unload | 0/1 | 2.47 | 0.031 | 6.23 | 87.3 | 0.56 |
| [Clear bar](runs/clearbar.0000.jsonl) | load | 1/1 | 2.05 | 0.018 | 9.46 | 85.2 | 0.55 |
| [Clear bar](runs/clearbar.0000.jsonl) | unload | 1/1 | 2.46 | 0.031 | 6.20 | 87.3 | 0.56 |
| [Flat](runs/rollcheck.0000.jsonl) | load | 12/12 | 6.90 | 0.037 | 13.42 | 85.0 | 0.56 |
| [Flat](runs/rollcheck.0000.jsonl) | unload | 11/12 | 9.82 | 0.056 | 12.56 | 85.2 | 0.57 |
| [Narrow](runs/rollstop.0000.jsonl) | load | 12/12 | 6.90 | 0.037 | 9.03 | 85.0 | 0.56 |
| [Narrow](runs/rollstop.0000.jsonl) | unload | 11/12 | 9.45 | 0.056 | 10.41 | 85.2 | 0.57 |
| [V](runs/saddle.0000.jsonl) | load | 12/12 | 6.60 | 0.037 | 13.42 | 85.0 | 0.56 |
| [V](runs/saddle.0000.jsonl) | unload | 11/12 | 9.82 | 0.078 | 0.00 | 86.2 | 0.57 |
| [Flat +5](runs/rimheight.0000.jsonl) | load | 12/12 | 5.80 | 0.034 | 13.42 | 84.9 | 0.56 |
| [Flat +5](runs/rimheight.0000.jsonl) | unload | 12/12 | 7.55 | 0.061 | 12.32 | 85.4 | 0.57 |
| [V +5](runs/rimheight.0000.jsonl) | load | 12/12 | 5.26 | 0.033 | 13.41 | 84.9 | 0.56 |
| [V +5](runs/rimheight.0000.jsonl) | unload | 12/12 | 7.54 | 0.070 | 0.00 | 86.5 | 0.57 |

The flat tray uses 14 mm stop offset. Narrow shifts both end
stops inward by 3 mm. V uses two passive slopes. +5 places the
grip center 24 mm above the rim instead of 19 mm. The contact
audit [rollcheck](configs/rollcheck.json) matched all 24 original
[rackcycle](runs/rackcycle.0000.jsonl) events, geometry digests
and measurements. Added signals count missing support samples and
maximum offsets during the last 250 ms of the transfer stage.
Each original and its audit are one result.

## Where the failures occurred

| Variant | ID | Task | g | μ | Drag N | First event | Time s | Pair at first incidental contact |
|---|---|---|---:|---:|---:|---|---:|---|
| Original | dishwasher-0000-e7856c00 | load | 250 | 0.30 | 8 | collision | 68.890 | brpad / bar |
| Original | dishwasher-0001-95bef99c | unload | 250 | 0.30 | 8 | collision | 36.005 | brpad / bar |
| Flat | rollcheck-0016-41811d03 | unload | 250 | 0.30 | 16 | placement | 58.880 | bpalm / ceramic |
| Narrow | rollstop-0022-38287230 | unload | 250 | 0.15 | 16 | placement | 59.070 | — |
| V | saddle-0016-2d6bad09 | unload | 250 | 0.30 | 16 | collision | 57.135 | bpalm / ceramic |

An incidental contact can be shorter than the collision threshold.
The pair can therefore differ from the first disqualifying event.

## End state and wet-grip sensitivity

Counts below require every gate. Each cell has six paired cases,
including three basket loads and two directions. The last columns
count the state at closure separately from the earlier gates.

| Tray | 250 g · 0.30 | 250 g · 0.15 | 600 g · 0.30 | 600 g · 0.15 | Seated | Latched |
|---|---:|---:|---:|---:|---:|---:|
| Flat | 5/6 | 6/6 | 6/6 | 6/6 | 24/24 | 24/24 |
| Narrow | 6/6 | 5/6 | 6/6 | 6/6 | 24/24 | 24/24 |
| V | 5/6 | 6/6 | 6/6 | 6/6 | 24/24 | 24/24 |
| Flat +5 | 6/6 | 6/6 | 6/6 | 6/6 | 24/24 | 24/24 |
| V +5 | 6/6 | 6/6 | 6/6 | 6/6 | 24/24 | 24/24 |

Interrupted workers outside the scored denominators — rollcheck 5, rollstop 5, saddle 0, rimheight 0.
Every case has a terminal record. Repeated captures and audit pairs
are excluded from independent counts. These are parameter grids.
They do not estimate the probability of completing a household load.

[Plot](figures/appliance.svg) · [Analysis](../scripts/appliance_report.py) · [Model](../design/appliance.md)
