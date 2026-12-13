# Plate release and retreat

![Recontact, clearance and pad speed](figures/withdraw.svg)

## F37h · the pad can move faster than the finger

The same eight assisted sink motions each use four passive
configurations. Two jaw profiles and two motor fits are crossed
with two starts. Mode M uses a reference on 42000. E uses
delayed commands and sensing on 42001. Mode and seed are
confounded. No unassisted sink claim follows. Each of the eight
unchanged repeats exactly reproduces the F37g XML digest,
previous measurements, events and times. The first 250 ms
of contact history were also checked independently during each
motion against the original observer, including 50 ms before
the open command. The CPU solver is MuJoCo 4.1.0 with
[single-contact brush rails](wet.md).

Solid and spring-supported shoe bodies each carry the same
65 g allocation. The movable shoe sits on an 80 N/mm stage.
The numbers refer to the 18 or 64 N s/m per-side damping of
the staged shaft coupling. The table shows worst samples
across the eight matched starts for each configuration.

| Pads and damping | Pass | Returns N | Later N s | Slip mm | Slider mm/s | Face mm/s |
|---|---:|---:|---:|---:|---:|---:|
| Rigid 18 | 8/8 | 13.716 | 0.141607 | 5.445 | 31.95 | 31.95 |
| Rigid 64 | 8/8 | 11.534 | 0.098923 | 5.450 | 26.69 | 26.69 |
| Spring 18 | 5/8 | 5.200 | 0.057967 | 8.163 | 29.53 | 60.67 |
| Spring 64 | 6/8 | 1.677 | 0.004197 | 8.157 | 21.13 | 58.57 |

All 5 failures occurred on the moving shoe. It reached
60.67 mm/s despite the slider staying below 40 mm/s.
The peak occurred 106.00–114.50 ms after the opening
command. The damped movable face reduced later force most
at this step but failed the speed and peak-slip change rules.
The registered selection is Rigid 64. Its maximum later
impulse fell 30.1%
and maximum peak fell 15.9%.
The peak increased in 3/8 individual pairs.
The ranking applies at 4 kHz. These transient loads have not
been verified on a physical plate.

## Separate unload from clearance

The first low reading requires both pads below 0.05 N. A
subsequent return counts the larger pad force at each later
loaded sample. Its integral is a force impulse. No stiffness,
damage, net external force or impact energy can be inferred.
Quiet 5 and 20 are the first windows lasting that many ms.
Sustained means the load stays below threshold to the end of
retreat. The 2 mm gap uses opposite-side projections of all
pad, strip and nose shapes along the moving plate axis.
A negative bound alone cannot demonstrate a collision.

| Pads | Withdrawal | Max returns | First ms | Quiet 5 ms | Quiet 20 ms | Sustained ms | 2 mm by ms | Min later gap mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Rigid 18 | 8/8 | 18 | 117.25 | 153.25 | 168.50 | 177.25 | 291.25 | 25.547 |
| Rigid 64 | 8/8 | 4 | 112.00 | 117.50 | 137.50 | 137.50 | 286.25 | 25.572 |
| Spring 18 | 8/8 | 16 | 152.50 | 173.75 | 192.00 | 202.00 | 310.75 | 25.488 |
| Spring 64 | 8/8 | 8 | 133.75 | 133.75 | 164.50 | 164.50 | 308.50 | 25.484 |

Each timing column is its own maximum. Withdrawal began
2360 ms after opening. Across all 42 trials the peak
load during withdrawal was 0.0000 N. The final
interval of at least 2 mm gap began by 310.75 ms.
This result uses the long stationary dwell. Cutting that
dwell requires a new test.

## Repeat the selected setup at finer steps

[All 42 attempts](withdraw.csv) · [Ten paired differences](withdraw_pairs.csv)

At 8 and 16 kHz the chosen configuration passed 10/10.
The earlier F34f comparisons agreed 5/10. Adding
5 ms on uninterrupted unloading and the larger of 1 N or
20% on peak return force gives 4/10 agreements.
Signed endpoint error changes by up to 0.0146 mm.
Case 175 has later peak loads of 11.534, 3.687, 0.716 N
at 4, 8 and 16 kHz. The movement screen and load estimation
have different precision requirements. Keep the rigid backing
for development. Compare joint load, release velocity and
support force on a retained test disc before buying dampers.

| Matched case | Step µs | First clear Δ ms | Sustained Δ ms | Peak Δ N | Agreement issues |
|---|---|---:|---:|---:|---|
| 156 | 250 → 125 | 0.500 | -2.500 | -0.432 | agree |
| 156 | 125 → 62.5 | 0.188 | -3.625 | -0.135 | agree |
| 157 | 250 → 125 | 7.000 | 1.125 | -4.776 | clear return |
| 157 | 125 → 62.5 | -6.438 | -2.000 | 4.217 | clear return |
| 158 | 250 → 125 | 1.625 | -2.125 | -0.451 | agree |
| 158 | 125 → 62.5 | 0.125 | -4.125 | -0.379 | agree |
| 159 | 250 → 125 | -5.375 | -11.125 | 3.193 | clear sustained return |
| 159 | 125 → 62.5 | 1.188 | 8.812 | -0.712 | sustained |
| 175 | 250 → 125 | 11.750 | -2.375 | -7.846 | slide clear return |
| 175 | 125 → 62.5 | 5.312 | 10.375 | -2.972 | clear sustained return |

Rebuild with `python -m scripts.withdraw_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [letgo](configs/letgo.json) | [1](runs/letgo.0000.jsonl) · [2](runs/letgo.0001.jsonl) | 32 | 27 | 0 | 0 |
| [letgostep](configs/letgostep.json) | [1](runs/letgostep.0000.jsonl) | 10 | 10 | 0 | 7 |
