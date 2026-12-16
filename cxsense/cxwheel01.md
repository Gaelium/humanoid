# cxwheel01 · Requested motion and wheel feedback can both miss sliding

The [registered check](wheels_protocol.md) combined the last
three wheel velocity commands with encoder motion over 100 ms.
It caught 931 of 952 moving windows. **Reject it as a standstill
gate.** The 21 misses included 14.87 mm of rigid misregistration
at an optical anchor. All arose from the same failed bin action.

| Veto | Missed / 952 moving | Recordings with misses / 20 | Largest miss, mm | Extra holds / 7,542 quiet |
|---|---:|---:|---:|---:|
| Latest applied command C | 74 | 20 | 29.44 | 540 |
| Axle counts O | 105 | 2 | 41.25 | 34 |
| Combined P | 21 | 1 | 14.87 | 552 |
| P delayed another 50 ms | 21 | 1 | 14.83 | 570 |

P reduced the miss rate relative to C by 5.57 percentage points
[4.93, 6.16] and relative to O by 8.82 points [0, 15.84]. Extra
holds increased by 0.16 [0.05, 0.30] and 6.87 [0.59, 13.47]
points respectively. Intervals resample the eight complete
requests with execution, keeping all variants and overlapping
windows together. They describe the task mix, heavily weighted
toward mugs. There is no independent generalization denominator.

## Where it failed

The bin in the changed room with the changed object, method A,
contacted a side return with the second upper arm at 6.605 s.
The simulator recorded tip and traction events at 6.685 and
6.875 s. The first P miss ended at 7.85 s and the last at 14.80 s.
The archived peak wheel slip metric was 162.41 mm. The other tape
with an O miss was the A plate in a changed room. Its first upper
arm hit the side return at 5.83 s and peak wheel slip was 121.32 mm.
These two failures account for 492 of P's 552 extra holds. Recorded
events establish ordering. They were unavailable to the veto.

Keep P for diagnosis. Test whether an observable overload can
latch a refusal in time and whether the existing single depth
camera can detect the same slips. Keep collision ground truth and
all future frames out of the detector. A stationary decision is
insufficient to reset a collision.

## Reproduce

Use [the native procedure](wheels_protocol.md) at
`dcf77e9f4f4d22089708380e668d006f01f26acd`. The [summary](cxwheel01.json)
records all 20 tape digests, ignores nine copied outcomes and
includes the three-sample reference. The source is the [original
action pilot](cxview02.md). A single CPU guard took 2.56 s with
1.98 s suspended and reached 59 °C. No new dynamics, hardware or
task credit.
