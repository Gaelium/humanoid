# cxbox01 · Longer comparison with a second CPU implementation

The [short control](results/cxbox01_short.json) retained every
ordered pair and changed 595.55 to 549.83 µs per call. It
missed both the 10% speed threshold and the paired duty gate
(10.154% to 7.786% on the primary). In 16.47 s, two original
worker rest intervals lasted 3.18 and 3.02 s, versus one of
3.07 s before. The passive observer measured roughly 500 and
660 ms of cumulative editor CPU in the two coincident 200 ms
samples, with one 530 ms burst before. This does not establish
causality. Preserve the short result and its ineligibility.

Run one longer panel to reduce sensitivity to a single hold
and test whether face screening also pays off locally without
dispatch. Keep the exact same 64 frames, compiled geometry,
contact model, ordering and absolute and relative thermal
gates. Use 24 alternating four-repeat comparisons per method,
original versus radius and original versus compiled radius
and face planes. Alternate the method order by pass. Rebuild
the mask on every timed call. Require both masks to reproduce
the original ordered tables bitwise in every pass. Validate
the second method also on the 28 synthetic boundary cases.
Instrument calls with process CPU time. Use pooled times.
Include compiler, import and verification time in the observed
host overlap. Bound the run to 360 s on CPU 26 at 1:7 with
the original CPU controls, leases and clock limits.

Require at least 90 s of observation, ≤2 percentage points
of primary duty loss, p95 ≤65 °C, worker peak ≤68 °C and all
original guards before permitting further CUDA geometry work.
Report all failures. A single seeded trajectory plus boundary
checks cannot qualify a controller. The [original geometry
protocol](BOX.md) and ≥10% advance rule remain unchanged.

Use `bash cx/box_long.sh`, then `python -B -s -m cx.box_read
control boxes-ID`. Only this longer control can now open the
CUDA phase. Leave the original short command and evidence
intact. Build the optional library in the invocation's local
directory. Do not install or publish the binary.
