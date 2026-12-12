# F13b–e · avoiding a fall after release

The three selected pilot starts are 12005, 12033 and 12074. The
rail is fixed in the station frame. The added post-release gates
require shaft inclination ≤12° and head inclination ≤5° in world
coordinates. An angle violation flags a risk even if the tool stays
on the rail. The parked head must also stay near its starting point.

| Rail | Start rad | Complete M | Idle | +x 0.02 | −x 0.02 | +y 0.02 | +x 0.05 | −x 0.05 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| No | 0.02 | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 | 0/3 |
| No | 0.13 | 2/3 | 3/3 | 2/3 | 3/3 | 3/3 | 0/3 | 0/3 |
| Yes | 0.02 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 0/3 |
| Yes | 0.13 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 | 3/3 |

[Moving grid](runs/parkingangle.0000.jsonl), [15 s without the robot](runs/rest.0000.jsonl).
Horizontal disturbances are half-sine impulses in N s at 900 mm
along the pole. Some low-angle starts fall before the applied load.
The most stable tested choice used the rail and 0.13 rad together.
[Initial comparison](runs/lean.0000.jsonl) changed both variables.

## Selected failures with the same nominal stop

No independent rate estimate from this table. The five previously
failed A seeds were rerun at 0.13 rad with an extended dwell. Only
the physical rail was changed within each pair.

| Mode | Bare | Rail | Bare worst lean | Rail worst lean |
|---|---:|---:|---:|---:|
| M | 4/5 | 5/5 | 93.1° | 7.5° |
| E | 4/5 | 5/5 | 93.1° | 7.5° |
| A | 0/5 | 5/5 | 93.1° | 7.5° |

[All 30 attempts](runs/fallpair.0000.jsonl). Seed 12074 reproduced
the failure with all three controllers and passed with the rail.
With free forward travel to 0.65 rad and the rail gap varied from
0 to 3 mm, [rest](runs/freerest.0000.jsonl) passed 36/36 and
[M/A motion](runs/freepark.0000.jsonl) passed 12/12.
These tests do not establish secure storage against unknown impacts
or the behavior of a heavier vacuum. No physical measurements.
