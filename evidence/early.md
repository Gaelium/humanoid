# One spring across six other motions

![Paired drift and load margin](figures/early.svg)

The release study chose Early for the stick tool. Here the other
six assisted motions keep their 21 mm/s opening command.
Changing only the spring from Middle to Early recovers two
trials. One assisted rack load still slips above 10 mm. Four
more miss the tighter 8 mm design target. All five start with
the 220 mm plate in the same tray and the 14 mm stepped pad.

## Matched development set

| Motion | F38h | Middle | Early | Early + target | Peak drift (mm) | Spring margin (N) | Shaft margin (mm/s) | Slide margin (mm/s) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Level | 32/32 | 32/32 | 32/32 | 32/32 | 6.718 | 1.096 | 13.911 | 18.286 |
| Bevel | 32/32 | 32/32 | 32/32 | 32/32 | 7.305 | 1.130 | 13.939 | 18.272 |
| Counter | 32/32 | 32/32 | 32/32 | 32/32 | 4.521 | 0.690 | 14.065 | 18.320 |
| Load | 31/32 | 30/32 | 31/32 | 27/32 | 10.919 | 0.219 | 14.150 | 15.831 |
| Unload | 32/32 | 31/32 | 32/32 | 32/32 | 7.088 | 0.071 | 14.111 | 16.647 |
| Sink | 32/32 | 32/32 | 32/32 | 32/32 | 5.683 | 0.771 | 14.117 | 18.304 |

Margins use 36 N and 40 mm/s as limits. Counts include 24 starts
per row at 4 kHz with M, E and A commands, plus the eight M repeats
at 8 kHz. Mechanical checks assume a known world. E adds tracking
and A uses the existing limited checks. The 8 mm target applies
only to plate transfers. Hardware and starting aids are unchanged.
Level and Bevel use the assumed Swiffer. Sink still uses a stationary
washing implement. No end-to-end or held-out household trials here.

| Changed or failed record | F38h | Middle | Early | Clock (kHz) |
|---|---|---|---|---:|
| earlyrack-0050-ff15782b | pass | slip | slip | 8 |
| earlyrack-0051-ed11c4d5 | slip | slip | pass | 8 |
| earlyrack-0058-775d08d4 | pass | slip | pass | 8 |

## What changes under the plate

The full pad peaks at 1.176 mm across 32 transfers.
The nearest modeled guide bound over all plates is 4.666 mm.
In earlyrack-0050-ff15782b the smaller vertical span starts at
23.814 mm and averages 23.640 mm over the first five
samples. Drift is only 0.218 mm at 60.700 s.
It reaches 10.919 mm at 76.915 s and the span shrinks to
14.553 mm. Both sides together supply 65.96 N on the
pad, 0.00 N on the strip and 0.00 N on the nose.
The integrated relative contact path to peak is 10.761 mm.
The measured motion is consistent with relative sliding even
though the normal loads and initial span appear substantial.
The 4 kHz match reaches 8.708 mm. The peak changes by
2.210 mm with the integration clock alone.
This bounds what can be inferred from simulated pad contact.
Test a larger supporting heel and repeat at both clocks. Withhold
a common hand choice until it also passes free cloth work.

Every span uses only contact sites above 0.05 N and takes the
smaller side. The first five samples fall within 0.5 s of grasp
on an absolute 100 ms grid. The marker in panel D is the actual
sampled peak, which can occur between plotted timestamps. The
relative path uses the independent 5 ms carry observer. It does
not replace the full displacement test. Interrupted starts appear
separately. The source comparison includes earlier calibration
records for choosing the bus, valve and spring.

[192 matched rows](early.csv) include timer checks, all changed
flags and both earlier IDs. [64 carries](early_rim.csv) include
normal forces, travel and contact span at start, peak and end.

```sh
python -m robot.run replay earlyrack-0050-ff15782b
python -m scripts.early_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [wristpwm](configs/wristpwm.json) | [1](runs/wristpwm.0000.jsonl) · [2](runs/wristpwm.0001.jsonl) | 48 | 48 | 0 | 0 |
| [wristtime](configs/wristtime.json) | [1](runs/wristtime.0000.jsonl) | 24 | 24 | 0 | 0 |
| [pwmsense](configs/pwmsense.json) | [1](runs/pwmsense.0000.jsonl) · [2](runs/pwmsense.0001.jsonl) | 36 | 36 | 0 | 0 |
| [drivetools](configs/drivetools.json) | [1](runs/drivetools.0000.jsonl) · [2](runs/drivetools.0001.jsonl) · [3](runs/drivetools.0002.jsonl) · [4](runs/drivetools.0003.jsonl) · [5](runs/drivetools.0004.jsonl) | 132 | 132 | 0 | 0 |
| [driverack](configs/driverack.json) | [1](runs/driverack.0000.jsonl) · [2](runs/driverack.0001.jsonl) · [3](runs/driverack.0002.jsonl) · [4](runs/driverack.0003.jsonl) · [5](runs/driverack.0004.jsonl) | 48 | 47 | 0 | 12 |
| [drivesink](configs/drivesink.json) | [1](runs/drivesink.0000.jsonl) · [2](runs/drivesink.0001.jsonl) | 24 | 18 | 0 | 0 |
| [wiretime](configs/wiretime.json) | [1](runs/wiretime.0000.jsonl) · [2](runs/wiretime.0001.jsonl) · [3](runs/wiretime.0002.jsonl) | 88 | 88 | 0 | 0 |
| [valvelead](configs/valvelead.json) | [1](runs/valvelead.0000.jsonl) | 16 | 16 | 0 | 0 |
| [tapcheck](configs/tapcheck.json) | [1](runs/tapcheck.0000.jsonl) · [2](runs/tapcheck.0001.jsonl) | 24 | 24 | 0 | 0 |
| [wiretools](configs/wiretools.json) | [1](runs/wiretools.0000.jsonl) · [2](runs/wiretools.0001.jsonl) · [3](runs/wiretools.0002.jsonl) · [4](runs/wiretools.0003.jsonl) · [5](runs/wiretools.0004.jsonl) · [6](runs/wiretools.0005.jsonl) | 154 | 154 | 0 | 0 |
| [wirerack](configs/wirerack.json) | [1](runs/wirerack.0000.jsonl) · [2](runs/wirerack.0001.jsonl) · [3](runs/wirerack.0002.jsonl) · [4](runs/wirerack.0003.jsonl) · [5](runs/wirerack.0004.jsonl) | 48 | 48 | 0 | 0 |
| [wirewash](configs/wirewash.json) | [1](runs/wirewash.0000.jsonl) · [2](runs/wirewash.0001.jsonl) | 24 | 24 | 0 | 13 |
| [wirefine](configs/wirefine.json) | [1](runs/wirefine.0000.jsonl) · [2](runs/wirefine.0001.jsonl) · [3](runs/wirefine.0002.jsonl) · [4](runs/wirefine.0003.jsonl) | 72 | 71 | 0 | 0 |
| [washfine](configs/washfine.json) | [1](runs/washfine.0000.jsonl) | 8 | 8 | 0 | 4 |
| [midrack](configs/midrack.json) | [1](runs/midrack.0000.jsonl) · [2](runs/midrack.0001.jsonl) · [3](runs/midrack.0002.jsonl) · [4](runs/midrack.0003.jsonl) · [5](runs/midrack.0004.jsonl) | 48 | 48 | 0 | 0 |
| [midwash](configs/midwash.json) | [1](runs/midwash.0000.jsonl) · [2](runs/midwash.0001.jsonl) | 24 | 24 | 0 | 3 |
| [midtools](configs/midtools.json) | [1](runs/midtools.0000.jsonl) · [2](runs/midtools.0001.jsonl) · [3](runs/midtools.0002.jsonl) · [4](runs/midtools.0003.jsonl) · [5](runs/midtools.0004.jsonl) · [6](runs/midtools.0005.jsonl) | 168 | 138 | 0 | 17 |
| [midfine](configs/midfine.json) | [1](runs/midfine.0000.jsonl) · [2](runs/midfine.0001.jsonl) · [3](runs/midfine.0002.jsonl) · [4](runs/midfine.0003.jsonl) | 72 | 69 | 0 | 0 |
| [midfinewash](configs/midfinewash.json) | [1](runs/midfinewash.0000.jsonl) | 8 | 8 | 0 | 3 |
| [lastpress](configs/lastpress.json) | [1](runs/lastpress.0000.jsonl) · [2](runs/lastpress.0001.jsonl) · [3](runs/lastpress.0002.jsonl) | 48 | 38 | 0 | 0 |
| [pressmargin](configs/pressmargin.json) | [1](runs/pressmargin.0000.jsonl) · [2](runs/pressmargin.0001.jsonl) | 24 | 24 | 0 | 2 |
| [earlytools](configs/earlytools.json) | [1](runs/earlytools.0000.jsonl) · [2](runs/earlytools.0001.jsonl) · [3](runs/earlytools.0002.jsonl) · [4](runs/earlytools.0003.jsonl) | 96 | 96 | 0 | 3 |
| [earlyrack](configs/earlyrack.json) | [1](runs/earlyrack.0000.jsonl) · [2](runs/earlyrack.0001.jsonl) · [3](runs/earlyrack.0002.jsonl) · [4](runs/earlyrack.0003.jsonl) · [5](runs/earlyrack.0004.jsonl) · [6](runs/earlyrack.0005.jsonl) · [7](runs/earlyrack.0006.jsonl) | 64 | 63 | 0 | 0 |
| [earlywash](configs/earlywash.json) | [1](runs/earlywash.0000.jsonl) · [2](runs/earlywash.0001.jsonl) | 32 | 32 | 0 | 9 |
