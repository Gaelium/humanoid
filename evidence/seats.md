# The gap at the coil changes first contact

![Preload and free travel against four loads and the full ramp](figures/seats.svg)

With nominal coils and an unmeasured ±45 µm cavity error,
the force table loses guaranteed ordering in 128 of 2,048
sign combinations. The secondary pin can encounter a
0.82 N equivalent load step per jaw. A fitted gap of 0–45 µm
removes this step in the calculation. All four prescribed
loads then pass. The ramp still misses 173 of 610 requests.

## How the fit changes the force

The tooth and pin lever arms, rates and reference uncertainties
are unchanged from [the wide calibration](cell.md). When the
cavity exceeds the coil length the block can travel before it
transmits force. With preload the shoulder holds the spring
until pin contact. At that point the force interval includes
both one-sided limits. The inverse treats loads in this interval
as occurring at one position. No damping or inertia is included.

The first three bare cases combine independent cavity and coil
errors. All remaining fits assume a residual gap after matching.
The comparison uses the same 128 signed F39h rate, friction,
pin radius and take-up combinations crossed with sixteen length
and seating signs. Duplicate signs remain when a range is zero.
The matched-zero record reproduces every F39h case 7 ramp
endpoint and its four-load reserve.

| Fit or residual (µm) | Free length (±µm) | Four loads / 2,048 | Extra travel P/S (µm) | Jump P/S (N) | Spacing (µm) | Ramp misses / 610 |
|---|---:|---:|---:|---:|---:|---:|
| 0 to 0 | 0 | 2048 | 0.00 / 0.00 | 0.000 / 0.000 | 10.47 | 172 |
| 0 to 0 | 50 | 2048 | 0.00 / 0.00 | 0.000 / 0.000 | 10.47 | 172 |
| 0 to 0 | 100 | 2048 | 0.00 / 0.00 | 0.000 / 0.000 | 10.47 | 172 |
| As made | 0 | 1920 | 31.04 / 25.40 | 0.081 / 0.821 | -4.78 | 174 |
| As made | 50 | 1729 | 65.52 / 53.64 | 0.171 / 1.732 | -30.00 | 176 |
| As made | 100 | 1317 | 100.00 / 81.88 | 0.261 / 2.644 | -30.00 | 182 |
| -10 to 10 | 100 | 2048 | 6.90 / 5.64 | 0.018 / 0.182 | 10.47 | 172 |
| -20 to 0 | 100 | 2048 | 0.00 / 0.00 | 0.036 / 0.365 | 9.48 | 172 |
| 0 to 10 | 100 | 2048 | 6.90 / 5.64 | 0.000 / 0.000 | 10.47 | 172 |
| 0 to 20 | 100 | 2048 | 13.79 / 11.29 | 0.000 / 0.000 | 10.47 | 172 |
| 10 to 30 | 100 | 2048 | 20.69 / 16.93 | 0.000 / 0.000 | 10.48 | 172 |
| 0 to 45 | 100 | 2048 | 31.04 / 25.40 | 0.000 / 0.000 | 10.47 | 173 |

P and S are the primary and secondary pins. Spacing includes
the end stops of the reading table. Negative spacing indicates
overlap between the calibration intervals. The largest force
jump without matching is 2.644 N for the ±100 µm length
sensitivity. In that group 31 corners miss the travel margin,
692 lose ordering and 16 miss a test load. Counts can overlap.

## Decision

Use 0–45 µm as the widest nonnegative range tested that preserves
the four force checks. That leaves as little as
0.64 µm of position reserve after the assumed ±25 µm error
in use. The latest primary onset reaches 0.076 mm on the
nominal 0.030 mm take-up. A fitted length cannot substitute
for contact sensing. A real seat must also fit within the wall,
retain the coil, avoid binding and survive cycling. Calibrate
in both directions and test an alternative way to control low
force before building the whole hand. The length ranges are
assumptions. No claim of vendor tolerance or process yield.

[24 diagnostic rows](seats.csv) include both onsets, each
calibrated load range and reserves. The full request intervals
are in each record. Cases 0, 3–5 and 21–23 are the control,
bare fits and proposed passive checks. All 24 fail the ramp.

```sh
python -m robot.run replay seats-0005-5728cb37
python -m robot.run replay seats-0023-86933b72
python -m scripts.seat_slack_report
```

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [cellscale](configs/cellscale.json) | [1](runs/cellscale.0000.jsonl) | 15 | 11 | 0 | 0 |
| [seats](configs/seats.json) | [1](runs/seats.0000.jsonl) | 24 | 0 | 0 | 0 |
