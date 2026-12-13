# Passive damping at the output pinion

F43e · A candidate for testing. No mounting, service access,
torque transmission or environmental rating established.

The open-panel garment trials reached about 58 mm/s as
the contact unloaded. A damper on the output side could
dissipate energy through the pinion even when the elastic
coupling is giving it back. Motor damping and commanded
velocity do not directly determine slide speed. The damper
is a possible addition to a removable dry cartridge. Keep
the existing coupled jaw and avoid a new furniture interface.

## What is known

See the ACE [FRT-C2 instructions, page 3](https://www.acecontrols.com/media/msimages/pdf/ACE_FRT%28FRN%29-C2_Operating-Mounting_EN_21_22_0019.pdf#page=3)
and [family page](https://www.acecontrols.com/us/products/motion-control/rotary-dampers/frt-c2-and-frn-c2/frt-c2.html).
The candidate bidirectional 201 and 301 variants have nominal
torque of 0.020 ± 0.006 and 0.030 ± 0.008 N m respectively
at 20 rpm and 23 °C. The catalog speed ceiling is 50 rpm.
Each un-geared damper is about 2 g. Use an independently
supported axis with no shaft side or axial loads on the
damper. Reserve the 15 mm body and its two tabs over a
27.5 mm span. Keep clear of the readout and access path.
Protect from liquid and debris. Keep the housing, bushings,
adapter and cycle limits open for a bench test.

The [301 US listing](https://www.acecontrols.com/us/products/motion-control/rotary-dampers/frt-c2-and-frn-c2/frt-c2/frt-c2-301.html)
showed $7.50 per item on the listing consulted 2026-12-13.
One on each hand adds $15 to the optical scenario, bringing
it to $2,751.10 before the seat change, coupling, cover
and mounting. The 201 needs a confirmed quote. No buying
or budget credit. Do not include any damper in the reference
build until it solves a repeatable problem.

## Model

For a pinion of radius R = 0.010 m and equal and opposite
slides, use one slide speed v relative to the common motion.
The damper speed is |v| / R in rad/s. Apply half its resisting
force to each slide, τ / (2 R), opposite v. The dissipated power
is τ |v| / R. Only differential motion is damped. There is
no force on the common float or along the vertical approach.
The current mechanism would need a supported coaxial adapter.
This ideal one-to-one connection assumes no added inertia,
backlash or shaft play. Prototype input is a load curve,
not an existing coupling design.

The implementation interpolates a small set of approximate
readings from the 23 °C speed graph, anchored to the nominal
20 rpm values. The segment from zero torque at rest to
3 rpm is an assumption. Above 50 rpm hold the last magnitude
and flag the case. This saturation serves numerical continuity.
It supplies no usable performance evidence above the rating.
Check transients, breakaway, low-speed reversal, tolerance,
heat and mounting separately. The catalog states a cycle ceiling
of ten per minute. A continuous simulated sweep is not a
component lifetime or temperature test.

Local source copy `.local/catalog/frt-c2.pdf` has SHA-256
`50494fd50cf10edb78a6569c0db1373c02f104f5e1967bb96962cc115821ec0a`.
The curve image and manufacturer document stay outside Git.

## Check the update independently

From the native environment, run `python -m unittest tests.test_output_drag`.
For the two Warp comparisons use the isolated accelerated
environment. Substitute `cuda:0` for `cpu` on the supported device.

```bash
source scripts/gpu-env.sh
"$GPU_PYTHON" -m scripts.drag_checks cpu
```

9,792 scalar checks and 90 complete differential slide updates
per backend on 2026-12-13. The largest speed difference from a
separate bisection over both friction laws was 8.60 × 10⁻⁹ m/s
or less on both x86 and RTX 4070 Laptop. Maximum absolute
force error under 2.61 × 10⁻⁷ N. The constant-speed reference
is 1.0 N per slide at 20 rpm for the 201 and 1.5 N on the 301.
No physical damper has been measured.
