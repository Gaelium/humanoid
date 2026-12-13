# F39t · two tracks with independent manufacturing errors

![Force bands at one stop](figures/pinwindow.svg)

All 2,048 centered stops meet the registered gates. This
includes 16 repeats of the [exact fits](pinmatch.md). The
least mean force margin is 0.080 N. This is conditional on
achieving a narrow gap after measuring first contact.

## A passive rule

For the earlier shoulder leave 35–45 µm clearance. For the
later one leave 0–10 µm. This assumes a ±5 µm achieved
tolerance on each measured free length. The eight digits in
each fit key identify primary then secondary signs within
rate (±5%), radius (±50 µm), take-up (±15 and ±25 µm),
then seat residual (±5 µm). One selects the positive end.
All 256 combinations use 0.10 sliding friction, the same
Early controller, a 100 µm scale, 8 kHz and read slot A.
The controller has no access to the signs.

| Request (N) | Motor | Mean force range (N) | Worst room (N) | Peak stop / spring (N) | Travel (mm) | Critical fit |
|---:|---|---:|---:|---:|---:|---|
| 1.07 | M1 | 0.9365–1.0655 | 0.08045 | 1.084 / 1.080 | 0.473 | w_00001010 |
| 1.07 | M6 | 0.9418–1.0753 | 0.08576 | 1.095 / 1.090 | 0.476 | w_00001010 |
| 2.3 | M1 | 2.2078–2.4732 | 0.28682 | 2.839 / 2.825 | 1.159 | w_10100000 |
| 2.3 | M6 | 2.1971–2.4633 | 0.29665 | 2.787 / 2.772 | 1.147 | w_10100000 |
| 20.0 | M1 | 19.0820–21.7678 | 0.23221 | 21.974 / 22.159 | 1.794 | w_11110000 |
| 20.0 | M6 | 18.6075–21.0991 | 0.60752 | 21.258 / 21.486 | 1.774 | w_00001111 |
| 31.5 | M1 | 30.2577–34.0230 | 0.62696 | 34.409 / 34.776 | 2.184 | w_11110000 |
| 31.5 | M6 | 29.4143–33.1845 | 1.06434 | 33.518 / 33.921 | 2.163 | w_00001111 |

Each row summarizes 256 motions. The two light loads allow
20% error, the two heavy loads 10%. Sixteen observations
reproduce prior model hashes, measurements and events after
omitting only the earlier count trace. The maximum absolute
passive force discrepancy is 3.6e-14 N per slide.
Keep the two mean force extremes of each table row for
the timing and shifted-stop check. An intermediate spring
or stop position could still be worse. Also test actual
sliding and breakaway resistance. The fit intervals remain
unverified and do not set a production tolerance.

[All motions](pinwindow.csv) · [Model](../robot/pin_law.py) ·
[Protocol](../paper/experiments.md). Build with `python -m scripts.window_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinwindow](configs/pinwindow.json) | [1](runs/pinwindow.0000.jsonl) · [2](runs/pinwindow.0001.jsonl) · [3](runs/pinwindow.0002.jsonl) · [4](runs/pinwindow.0003.jsonl) · [5](runs/pinwindow.0004.jsonl) · [6](runs/pinwindow.0005.jsonl) · [7](runs/pinwindow.0006.jsonl) · [8](runs/pinwindow.0007.jsonl) · [9](runs/pinwindow.0008.jsonl) · [10](runs/pinwindow.0009.jsonl) · [11](runs/pinwindow.0010.jsonl) · [12](runs/pinwindow.0011.jsonl) · [13](runs/pinwindow.0012.jsonl) · [14](runs/pinwindow.0013.jsonl) · [15](runs/pinwindow.0014.jsonl) · [16](runs/pinwindow.0015.jsonl) · [17](runs/pinwindow.0016.jsonl) · [18](runs/pinwindow.0017.jsonl) · [19](runs/pinwindow.0018.jsonl) · [20](runs/pinwindow.0019.jsonl) · [21](runs/pinwindow.0020.jsonl) | 2048 | 2048 | 0 | 0 |
