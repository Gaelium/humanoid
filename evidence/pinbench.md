# F39o · moving a loaded pin coupling

![Force errors](figures/pinbench.svg)

Neither command law transfers across all six simulated assemblies.
The original inverse passes 184/192. A nominal circular inverse
passes 185/192. It fixes five high readings on the hard assembly
and adds four low readings on the soft one. Both pass the same
180 conditions. The ideal Early control passes 32/32.

## Measured in simulation

Each jaw travels from 12 mm toward a compliant stop at 3 mm.
The controller has a 100 µm slide scale. The stop force is hidden
from it. Score the reaction on one slide during the last 200 ms
of closure. The 1.07 N pulse gets an extra 1.55 s for slow travel.
Require ±20% on the two light requests and ±10% on the two heavier
ones. All runs made contact, retained positive mean force and
reopened clear. All 15 failures also fail the older force gates.
Both commands use the same physical assembly within a pair.

| Hardware | Gap (µm) | Rate | μ | Inverse | Passed | 1.07 N | 2.3 N | 20 N | 31.5 N |
|---|---:|---:|---:|---|---:|---:|---:|---:|---:|
| Ideal | – | – | – | Early | 32/32 | 1.016–1.026 | 2.390–2.406 | 19.687–20.334 | 30.873–31.835 |
| Zero | 0.0 | 1.0 | 0.0 | Early | 32/32 | 1.034–1.046 | 2.381–2.396 | 19.956–20.723 | 31.393–32.212 |
| Center | 22.5 | 1.0 | 0.0 | Early | 32/32 | 1.002–1.012 | 2.347–2.362 | 19.733–20.547 | 30.935–31.908 |
| Clear | 45.0 | 1.0 | 0.0 | Early | 32/32 | 0.969–0.978 | 2.314–2.336 | 19.155–19.987 | 30.567–31.550 |
| Drag | 22.5 | 1.0 | 0.1 | Early | 32/32 | 0.998–1.008 | 2.325–2.340 | 19.784–20.574 | 31.187–32.097 |
| Soft | 45.0 | 0.9 | 0.1 | Early | 32/32 | 0.877–0.883 | 2.085–2.098 | 18.050–18.759 | 28.391–29.463 |
| Hard | 0.0 | 1.1 | 0.1 | Early | 24/32 | 1.124–1.135 | 2.570–2.583 | 21.619–22.542 | 33.896–34.907 |
| Zero | 0.0 | 1.0 | 0.0 | Center | 32/32 | 1.034–1.046 | 2.447–2.461 | 19.942–20.645 | 31.289–32.105 |
| Center | 22.5 | 1.0 | 0.0 | Center | 32/32 | 1.002–1.012 | 2.413–2.428 | 19.725–20.473 | 30.834–31.796 |
| Clear | 45.0 | 1.0 | 0.0 | Center | 32/32 | 0.969–0.978 | 2.379–2.401 | 19.155–19.948 | 30.411–31.253 |
| Drag | 22.5 | 1.0 | 0.1 | Center | 32/32 | 0.998–1.008 | 2.389–2.404 | 19.772–20.490 | 31.069–31.994 |
| Soft | 45.0 | 0.9 | 0.1 | Center | 28/32 | 0.877–0.883 | 2.144–2.156 | 18.050–18.759 | 28.211–29.188 |
| Hard | 0.0 | 1.1 | 0.1 | Center | 29/32 | 1.124–1.135 | 2.639–2.651 | 21.496–22.384 | 33.728–34.800 |

Entries are ranges of mean force in N over the two clocks,
two motor models and two bus slots. The previous Early inverse
uses a piecewise linear spring. Center uses nominal pin geometry,
22.5 µm fitted clearance and zero friction. The high readings all
occur with M1. All four low readings occur with M6 at 31.5 N.

Only one of 208 clock pairs changes decision. `pinbench-0397-2cae4b97` at 8 kHz
gives 34.4208 N against a 34.65 N upper edge.
At 48 kHz `pinbench-0413-196216d9` gives 34.8003 N.
The 100 µm slide scale stays on code 19 in the first run and
code 18 in the second. The counts are individually stable.
A stable count cannot establish accurate force.

## Transmission check

The two coils act on circular pins through unilateral contact.
Each native step updates the fixed-tendon stiffness using the
secant of pin displacement and the instantaneous moment arm.
A separate virtual-work calculation includes sliding friction and
the original relative damping. Compare its signed effort with
the passive generalized forces of both slides and the rotor,
removing their separate joint damping. The largest discrepancy
across 27,809,600 steps was 3.6e-14 N.
Sixteen matching control runs reproduce the original native
motion, drive measurements and model hashes exactly.

Peak stop reaction 35.250 N, spring load 35.686 N,
travel 2.200 mm and slide speed 27.299 mm/s
are within the modeled limits. The massless, memoryless contact
has no follower impact, backlash history or static friction.
The [fit study](seats.md) and [energy test](shaft_energy.md)
remain separate. Do not infer safe loads or a hand ready for use.
Test a narrower spring rate band on displaced stops next.

[416 runs](pinbench.csv) · [Protocol](../paper/experiments.md) ·
[Model](../robot/pin_law.py). Run `python -m scripts.pin_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinbench](configs/pinbench.json) | [1](runs/pinbench.0000.jsonl) · [2](runs/pinbench.0001.jsonl) · [3](runs/pinbench.0002.jsonl) · [4](runs/pinbench.0003.jsonl) · [5](runs/pinbench.0004.jsonl) | 416 | 401 | 0 | 0 |
