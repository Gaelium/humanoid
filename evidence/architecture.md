# F2 · analytical screen

Each cell counts feasible paths out of nine. Left of the slash is nominal, right is stress.
All paths use assumed actuator budgets. These are necessary conditions only.

| Package | Aha estimate | Twin | Boom | Serial |
|---|---|---|---|---|
| [architecture](runs/architecture.0000.jsonl) | 1 / 0 | 8 / 3 | 7 / 5 | 3 / 0 |
| [fixture](runs/fixture.0000.jsonl) | 1 / 0 | 8 / 6 | 7 / 6 | 2 / 1 |
| [structure](runs/structure.0000.jsonl) | 1 / 0 | 9 / 7 | 9 / 6 | 2 / 1 |
| [retimed](runs/retimed.0000.jsonl) | 1 / 0 | 9 / 7 | 9 / 7 | 2 / 1 |

## Failures after retiming

N and S mark nominal and stress. A dash means both passed.

| Task | Aha estimate | Twin | Boom | Serial |
|---|---|---|---|---|
| vacuum | N duty, grip<br>S grip, duty, peak | S grip, duty | S grip | N duty, travel<br>S duty, peak, grip, travel |
| swiffer | S grip, duty, peak | S grip, duty | S grip | N travel, duty<br>S grip, travel, duty |
| counter | N reach, peak, duty<br>S grip, peak, accuracy, reach, duty | – | – | N travel<br>S travel, duty |
| load | N duty<br>S accuracy, reach, duty | – | – | N duty<br>S accuracy, duty |
| unload | N duty<br>S reach, accuracy, duty | – | – | N duty<br>S accuracy, duty |
| door | N duty<br>S duty | – | – | – |
| rack | N reach<br>S reach, duty | – | – | N duty<br>S duty |
| sink | N duty<br>S duty | – | – | N travel, duty<br>S travel, duty |
| fold | N duty<br>S speed, reach, accuracy, duty | – | – | S duty |

[Conditions and limitations](../design/comparison.md) · [source](../robot/architecture.py) · [generator](../scripts/architecture_report.py)
