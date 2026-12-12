# A raised edge can still fail the grasp

No bare-table architecture passed both independent nominal models.
The 18 mm cylinder held the upper layer at the interior in the shell
both locked and driven. Power bought 19 mm more rise on that pair.
Both missed the aligned two-layer edge. A compliant 104 mm flat
shoe cleared that edge. Retain a wide flat gripping face while
testing compliance and a rounded, fixed leading surface before
adding wheel motors. Keep slots and folding leaves as [assisted
controls](thirds.md). [Design notes](../design/gripper.md).

![Common starts](figures/grip.svg)

Each cell is one deterministic mechanical attempt. 'Speed' is a
successful pickup that fails a separate drive screen. Force-limited
carriages can exceed the commanded jaw rate under spring unloading.
The 100 Hz patch score follows nearby material points from 2.08 s.
That motion includes bending. It is not pure interfacial sliding.
The trace shows the highest point of the upper cloth every 0.2 s
on the four two-layer acquisition passes. Only the compliant shoe
uses the edge there. Force, clearance, patch retention, lower layer
and release are scored separately. [All attempts](grip.csv).

## Location and layer selection

| Single start per method | Grip | Grip and speed | Numerical faults |
|---|---:|---:|---:|
| VBD interior | 0/8 | 0/8 | 0/8 |
| VBD edge | 2/8 | 0/8 | 0/8 |
| Shell interior | 3/8 | 2/8 | 3/8 |
| Shell edge | 3/8 | 0/8 | 5/8 |
| Two layers interior | 3/8 | 2/8 | 3/8 |
| Two layers edge | 1/8 | 1/8 | 4/8 |

The first independent shell runs refreshed broad-phase candidates every
20 steps. Nine exceeded the stale-list displacement limit. Refreshing
every five steps removed those flags. Eight of the sixteen still
had excessive intersection. A triangle can cross a thin toe despite
positive clearance at the sampled points. No such pickup counts.

| Two-layer pass | Hold mm | Patch mm | Lower lift mm | Lower drift mm | Lower N | Peak jaw mm/s | Drive N |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0 · Rigid flat | 77.14 | 0.088 | 1.214 | 0.008 | 0.000 | 44.3 | 7.06 |
| 4 · Locked roller | 86.85 | 11.991 | 3.674 | 0.006 | 0.000 | 33.1 | 8.00 |
| 5 · Powered roller | 106.14 | 11.152 | 3.531 | 0.006 | 0.000 | 35.2 | 7.99 |
| 9 · Compliant flat | 77.74 | 9.669 | 0.017 | 1.810 | 0.000 | 36.5 | 7.38 |

The locked wheel had less than 0.01 mm margin to the patch limit.
F23b/c checked [layer friction](layer.md) against analytical controls.
The two gripped pieces here move only under gravity, air, elasticity,
damping, friction and contact. The tests start flat with known layer
count. They do not establish handling of a pile or a finished fold.

## Numerical discrimination

The center VBD result flipped with a joint change from 1,200 to
2,400 Hz and 12 to 24 iterations. All four selected configurations
lifted at the higher settings. Only the taper passed. The narrow
pad missed by 0.51 mm of patch motion. At 1,200 Hz, offset, lower
table friction, finer mesh and initial corrugation each gave 0/4.
The independent shell rejected the interior taper on geometry and
release. No winner is stable under those solver differences.

| VBD acquisition pass | Location | Rise mm | Patch mm | Actual speed mm/s |
|---|---|---:|---:|---:|
| 4 · fixed | Edge | 72.79 | 2.324 | 72.3 |
| 6 · sweep | Edge | 75.30 | 1.916 | 95.8 |
| 21 · toe | Interior | 76.97 | 0.295 | 33.0 |
| 31 · sweep | Edge | 83.42 | 2.550 | 117.9 |

### Same locked wheel at the free edge

| Refit steps | Device | Held mm | Patch mm | Tip clearance mm | Max side N | Loop s | Worker MiB | Flags |
|---:|---|---:|---:|---:|---:|---:|---:|---|
| 20 | cpu | 78.55 | 9.79 | 1.12 | 5.37 | 138.3 | 335.9 | stale |
| 20 | cuda:0 | 77.76 | 9.75 | 1.12 | 5.37 | 11.1 | 552.1 | stale, face_into_hand |
| 5 | cpu | 78.55 | 9.79 | 1.12 | 5.37 | 175.6 | 335.8 | none |
| 5 | cuda:0 | 77.75 | 10.88 | 1.12 | 5.37 | 16.1 | 549.2 | face_into_hand |

Tip clearance here is sampled at vertices. The independent full-face
test rejected both GPU results for this wheel. The CPU result is
insufficient for a device-independent pass. Next halve the shell step,
isolate contact sampling density and repeat at 5 mm material pitch.

## Reproduction

Use the [GPU environment](../accelerated/README.md). For example,

```sh
bash scripts/gpu-run.sh replay singulate-0009-ea5e2d12
bash scripts/gpu-run.sh replay catchrepeat-0000-845b877c
python -m scripts.grip_report
```

The four [interior recordings](pinchfilm.json) preserve all four misses.
Flags agreed on 4/4 pairs. 0/4 had identical metrics.
Maximum rise difference was 0.0010 mm and peak
side-force difference was 0.2456 N. Recorded
repeats and timing controls are separate from method counts. Original
video and synchronized traces remain local. Inputs below include
every unsuccessful attempt and the original code revision.

## Device measurements

92 CUDA trials on NVIDIA GeForce RTX 4070 Laptop GPU, each with device-resident
states, nonzero compute-process allocation and CUDA event timing.
Across 16,872 readings the device averaged 94.5% utilization.
Maxima were 100%, 60 °C, 42.8 W and 2228 MiB for the process.
The whole device used up to 2851 MiB. Host worker peak was
2689.9 MiB. The driver reported
129 software and 0 hardware thermal samples.
Recorded guard waits totaled 3.3 s.
Process and board peaks are sampled. Utilization includes other clients.
Timing excludes setup and includes synchronization and pacing.
CPU evaluations ran concurrently on this laptop. Rates are
indicative of this workload. [Environment and limits](../accelerated/README.md).

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [pinchgrid](configs/pinchgrid.json) | [1](runs/pinchgrid.0000.jsonl) | 8 | 0 | 0 | 0 |
| [pinchedge](configs/pinchedge.json) | [1](runs/pinchedge.0000.jsonl) | 32 | 4 | 1 | 0 |
| [pinchfilm](configs/pinchfilm.json) | [1](runs/pinchfilm.0000.jsonl) | 4 | 0 | 0 | 0 |
| [catchgrid](configs/catchgrid.json) | [1](runs/catchgrid.0000.jsonl) | 16 | 3 | 12 | 0 |
| [catchcpu](configs/catchcpu.json) | [1](runs/catchcpu.0000.jsonl) | 1 | 0 | 1 | 0 |
| [catchtight](configs/catchtight.json) | [1](runs/catchtight.0000.jsonl) | 16 | 6 | 8 | 0 |
| [catchrepeat](configs/catchrepeat.json) | [1](runs/catchrepeat.0000.jsonl) | 1 | 1 | 0 | 0 |
| [singulate](configs/singulate.json) | [1](runs/singulate.0000.jsonl) | 16 | 4 | 7 | 0 |
