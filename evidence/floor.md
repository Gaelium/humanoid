# F1 · vacuum comparison

Each cell is one deterministic prepared-start development case. A number gives maximum head error in mm. **Bold** means every criterion passed.

| Jaws | Design | Strategy | 2 N | 5 N | 10 N | 15 N | 20 N | 30 N | 40 N |
|---|---|---|---|---|---|---|---|---|---|
| independent | aha | One hand | 94.5 | 126.7 | 136.5 | 155.4 | 202.7 | 223.0 | 230.9 |
| independent | aha | Two hands | 42.6 | 73.4 | 112.8 | 126.7 | 129.9 | 158.8 | 201.4 |
| independent | aha | Two + base | 41.5 | 70.0 | 110.8 | 127.1 | 129.4 | 170.3 | 201.1 |
| independent | twin | One hand | 57.1 | 86.8 | 120.5 | 129.0 | 132.3 | 199.0 | 202.7 |
| independent | twin | Two hands | 26.4 | 44.7 | 65.9 | 95.8 | 117.3 | 128.6 | 130.2 |
| independent | twin | Two + base | 25.0 | 41.3 | 59.7 | 91.5 | 115.4 | 127.9 | 129.7 |
| linked | aha | One hand | 88.3 | 125.9 | 137.8 | 141.6 | 202.7 | 223.0 | 230.9 |
| linked | aha | Two hands | **31.2** | 59.9 | 107.1 | 123.2 | 126.1 | 148.3 | 198.2 |
| linked | aha | Two + base | **25.7** | 50.1 | 100.1 | 123.2 | 127.5 | 160.6 | 201.7 |
| linked | twin | One hand | **41.8** | 78.0 | 119.6 | 129.9 | 133.9 | 200.5 | 202.7 |
| linked | twin | Two hands | **12.5** | **26.0** | 49.6 | 74.9 | 106.4 | 124.0 | 127.7 |
| linked | twin | Two + base | **9.9** | **19.9** | **38.6** | 57.9 | 97.5 | 124.3 | 128.6 |

## Checks and failures

| Batch | Pass / scored | Flags, possibly multiple per failure |
|---|---|---|
| [`zero`](runs/zero.0000.jsonl) | 22 / 24 | duty 2 |
| [`vacuum`](runs/vacuum.0000.jsonl) | 0 / 42 | slip 42, path 34, duty 31, return 13, ground 13, stroke 12, tip 6, grasp 4, turn 2, traction 2, interference 1 |
| [`linked`](runs/linked.0000.jsonl) | 8 / 42 | duty 34, path 30, ground 15, slip 12, stroke 12, return 11, tip 7, turn 5, interference 3, grasp 3, traction 2 |
| [`sensitivity`](runs/sensitivity.0000.jsonl) | 9 / 36 | slip 18, path 14, duty 12, ground 11, tip 8, turn 2 |

The separate featured recordings repeat existing conditions and are excluded from these counts.
[All F1 cells](floor.csv) · [figure](figures/vacuum.svg) · [generator](../scripts/floor_report.py)
