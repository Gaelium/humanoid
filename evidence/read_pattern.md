# F41d · can an inexpensive printed target carry the signal?

![Sampled error and total displacement allowance](figures/read_pattern.svg)

**Keep the finer screen as a passive experiment.** A 1,200 dpi
target clears the modeled nominal test by 2.02 µm at the pinion.
Moving just one board by 25 µm after calibration loses that margin.
An obscured channel can give a large, plausible reading. Hold the
mechanism unpowered. The analysis assumes idealized optical transfer.

## One calibration, different observations

Each [reader pair](opposed.md) observes separate faces of the
coupler. Each face uses two opposed triplets. Simulate two-inch
patterns, 19.8 to 22.8 mm active radius, ten periods per turn,
using a continuous tone, two 16 × 16 ordered halftones or square
stripes. The continuous reference also uses a 600 dpi grid.
Convolve the nominal intensity map with an isotropic Gaussian
before sampling, with 35 µm midpoint displacement in the sensor
plane. Use an affine DC, cosine and sine fit on each channel and
a joint least squares inverse on each face. Calibrate once per
target at 0.50 mm standard deviation on 720 evenly spaced shaft
angles and score on 720 angles offset 0.25°. The repeated grating
has far fewer independent phases. Quantize to 12 bits. None clip.

Apply three individual conditions at each of 0.40, 0.50 and
0.60 mm footprint standard deviation. Use the centered state,
a stationary 50 µm shaft offset or a rotating 50 µm label
offset, with opposing signs on the two faces. A pass counts
one setting and includes all sampled angles.

| Pattern | Gain | Peaks ≤25 µm | With fast timing | With noise allowance | Total range (µm) |
|---|---:|---:|---:|---:|---:|
| Continuous | 0.9701 | 9/9 | 9/9 | 9/9 | 20.34–21.09 |
| Screen, 600 dpi | 0.9695 | 9/9 | 9/9 | 0/9 | 28.13–36.93 |
| Screen, 1,200 dpi | 0.9699 | 9/9 | 9/9 | 9/9 | 22.72–24.14 |
| Square, 600 dpi | 1.2353 | 0/9 | 0/9 | 0/9 | 213.92–404.09 |

At 1,200 dpi centered and 0.50 mm width, sum the absolute
peaks of 1.487 µm per face. Add the previous fast timing
allocation of 6.24 µm and 6.883 µm per face for 0.5% additive
channel variation. The latter uses the largest projected
vector over all 64 sign combinations on each face and the
minimum sampled signal. Totals use unrounded values. Timing
here is a fixed comparison allocation from the ideal reader.
A bound on timing jitter for the fitted reader needs its own
gain and edge slope checks. No claim between sample angles
or about simultaneous runout, tilt, print distortion, LED
coupling, contamination or temperature.

## Two failures with different remedies

* Shift all three sensors of one input board tangentially by
  25 µm. All three fine-screen tests keep a strong signal and
  exceed the full allowance at 28.53–29.68 µm. Check common
  mounting of both opposed boards and measure relative motion.
* Force one input channel to the exterior level. At 1,200 dpi
  and 0.50 mm the peak sum is 623.34 µm, above the 441.59 µm
  wrap reserve at full travel. Amplitude falls as low as
  0.324, yet 620 of 720 angles exceed 0.50. A single
  instantaneous threshold can miss the fault. Test individual
  channel checks and disagreement between groups over motion.

## Rebuild or inspect

Run `python -m scripts.print_cards` after [the board fit
build](../hardware/cad/readers.md), then
`python -m scripts.print_report`. Use Poppler tools for
image extraction and the independent viewer check. Two local
builds gave the same [archive and source hashes](reader_cards.json).
The private `.local/fit/boards/reader-fit.zip` includes the STEP
assemblies, passive fit instructions, separate PNGs, and
`print-check.pdf` for US Letter. All four unscaled 50.8 mm images
on the page retain their original pixels in PDF extraction,
including orientation correction. The separate [Poppler
render check](print_raster.json) at 600 dpi changed 178,397 of
1,440,000 pixels on one target and moved 69,772 over the 128
threshold. File fidelity does not establish print fidelity.
Check scale and inspect a magnified print before any inference
about contrast. Prefer a native bitmap path with no resizing
and verify it independently. No sensors or printed targets
were measured.

See the [60 cases](read_pattern.csv), [48 fitted channels](read_fit.csv),
[held-out errors](read_angles.csv) and [model](../scripts/track_pattern.py).
