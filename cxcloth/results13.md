# cxcloth13 · Early traction under tilt

**No tested placement satisfied the full geometric preference under all
nine offsets.** The first three tests leave 10,938 robust placements.
The 2 mm lead preference excludes all of them. This preference is a
debugging aid, not a physical law. The [registered study](protocol13.md)
ran independently of the two-way closure controls.

| Cumulative geometric requirement | Nominal | All nine offsets |
|---|---:|---:|
| Possible upward traction and clear of nominal lower plane | 126,309 | 18,221 |
| Also clear of the taller lower envelope | 118,923 | 14,608 |
| Also opposed before 4 mm opening | 110,121 | 10,938 |
| Also single-sided travel ≤2 mm | 22,095 | 0 |

Among 370,407 designs, 514 reached five of nine offsets and none
reached six. The prespecified 11 mm aim and 1.90 mm compression gave
0/9 level, 2/9 at 3.5° and 3/9 at 5°. The ranking nominated a
6.7 mm aim, 1.975 mm compression and 6.1° tilt, passing five. Four
of its nine cases met the first three tests but exceeded the lead
preference. Check reach, the real commanded transforms, lower loads
and pressure before interpreting this possibility. In particular the
[combined R2 control](results09.md) gathered fabric on the support
without an initial upward force. Tilt is a separate option in case of
fragility under changed geometry. No pressure model was involved here.

[All 3,333,663 comparisons](results/cxcloth13.json) agreed on flags,
with largest lead error 4.27 × 10⁻¹⁴ mm or less. The four warm
repetitions gave medians of 200.16 ms on the single CPU lane and
16.24 ms for CUDA including transfer and readback, 12.32× faster.
Device events took 1.59–1.63 ms. First calls took 0.207 s and 6.011 s
respectively, so an isolated cold run favors the host. The guarded
`bash cx/gpu.sh edge` worker used 8.575 s including 5.319 s of
supervisor rests. Board activity reached 52%, GPU 46 °C, CPU package
89 °C, process allocation 192 MiB, free at least 7,271 MiB.
These are measurements of the geometry screen only. Replay from
`8bd4cd84f329bf83e5e07dd75c41ea8dd551e766` or the unchanged
solver files listed in the output, using [the current guards](../cx/GPU.md).
