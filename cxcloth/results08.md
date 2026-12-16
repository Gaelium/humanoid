# cxcloth08 · Dynamic contact on a compliant cuff

**Advance stagger12 to a coupled control.** In a reduced moving sock,
stagger12 retained contact on every exchange where a much denser
rule exceeded 2 mN and the original rule lost it completely.
The inboard finger traveled about 18 mm relative to the loaded surface
while the edge moved less than 0.001 mm. The opposing finger carried
zero load in all 14 runs. Both historical pickups remain failures.

## Change in force resolution

Each row covers all 4,978 exchanges at 4 kHz from Grip to the last
tick before mapped pad collision. R2 and R8 designate the two working
end radii in mm. Each comparison uses the same prescribed pad motion,
60 cloth steps per exchange and the same 52 mobile cross-sections.
The numerical reference is stagger48 within that reduction. Errors
are relative to the reference mean load or corresponding impulse.
Missed and extra exchanges use a strict 1 mN threshold. A complete
dropout requires ≤10⁻¹² N when the reference exceeds 2 mN.

| End | Sites on top | Load RMSE / mean | Normal impulse error | Shear impulse error | Missed / extra | Complete dropouts |
|---|---|---:|---:|---:|---:|---:|
| R2 | Original 4,429 | 112.35% | 31.354% | 31.335% | 2,918 / 0 | 2,597 |
| R2 | Stagger12 8,191 | 1.63% | 0.0521% | 0.0382% | 17 / 0 | 0 |
| R8 | Original 4,429 | 92.49% | 26.052% | 26.020% | 2,247 / 0 | 1,914 |
| R8 | Stagger12 8,191 | 0.74% | 0.0064% | 0.0041% | 0 / 2 | 0 |

The two extra R8 touches are a regression. The candidate also misses
17 weak R2 touches. Its largest time-aligned difference in edge x
from stagger48 was 0.000037 mm on R2 and 0.000012 mm on R8, rounding
up. These small discrepancies measure agreement between numerical
rules within a constrained model. Physical accuracy is unknown.

## What moves

| End | Rule | Ticks >1 mN | Peak mN | Normal mN·s | Shear mN·s | Loaded relative path, mm |
|---|---|---:|---:|---:|---:|---:|
| R2 | Original | 1,887 | 37.848 | 7.805 | 6.088 | 7.171 |
| R2 | Stagger12 | 4,788 | 12.421 | 11.363 | 8.862 | 18.034 |
| R2 | Stagger48 | 4,805 | 12.228 | 11.369 | 8.866 | 18.046 |
| R8 | Original | 2,617 | 40.216 | 12.072 | 9.416 | 9.941 |
| R8 | Stagger12 | 4,866 | 17.685 | 16.326 | 12.729 | 18.065 |
| R8 | Stagger48 | 4,864 | 17.611 | 16.325 | 12.728 | 18.065 |

The finer rules reduce the peak and increase the impulse. Intermittent
loading excluded much of the original path from the travel statistic.
The path integrates normal-weighted mean relative tangential speed
during loaded exchanges. Different sites can contribute over time.
Over 99.9% of the candidate's normal impulse on each end came from
local trials that reached the friction limit. The signed paths along
closure were 18.026 and 18.062 mm. Maximum outward edge excursions
were 0.000898 and 0.000932 mm, and mass-center excursions stayed
below 0.000131 mm. No run showed a sustained 4 mm displacement.
Sliding over a nearly stationary cuff explains the reduced response.
The peak load never reached 0.05 N on either end.

## Guards and limits

- The original-site 60-step reductions recovered all 1,808 and 2,518
  historical touches above 1 mN, adding 79 and 99 respectively.
  F1 was 0.979 and 0.981. Absolute normal impulse errors were
  14.17% and 8.54% relative to the two-way three-layer histories.
  This discrepancy is larger than many numerical differences above.
- Doubling the time step across six comparisons changed no 1 mN
  classifications. The largest normalized load RMSE was 0.0227%.
  Replacing stagger48 by aligned48 at the original time step gave
  0.138% and 0.060%, adding one R8 touch. Every run passed force
  and friction checks, with x–z momentum residual below 5 × 10⁻¹⁵ N·s.
- Both radii cleared every [registered gate](protocol08.md). The
  14 runs vary numerical settings on two recorded trajectories in
  one layout. No independent chore sample or reliability interval
  follows from those exchanges.
- All longitudinal stations can translate in x and z. Sections retain
  their width. A compliant stationary support replaces the lower
  articles. Gravity equilibrium initializes the top. The actual shell
  state at Grip was unavailable. The recorded poses cannot react to a
  different load. There is no transverse wrinkle, twist, self-contact,
  lower-layer recruitment, lift or release test here.

## Reproduction and audit

Use the [registered CPU commands](protocol08.md#reproduction-and-interruptions)
at `0343477dae191e16275dc3a84511c7b9cd976fdd`. The
[pilot](results/cxcloth08_pilot.json) counts once in the
[full matrix](results/cxcloth08_primary.json). The primary record
contains inputs, source and compiler fingerprints, per-run block
chain digests, scores and sensitivity checks. The
[50 Hz trace](results/cxcloth08_series.csv) includes the final
exchange and maps its index to the primary schedule. Scores use the
full 4 kHz records retained locally with the restart state.

Seven tests passed on one guarded CPU core. A deliberate two-block
stop and resume took 0.64 and 5.78 s on the outer supervisor. The
primary phase took 71.35 s including 23.61 s of thermal rest, with
90 °C package peak and 100,580 KiB process peak RSS. CPython 3.12.16,
NumPy 2.2.6 and GCC 11.4.0 compiled the [C++17 strip solver](strip.cpp)
with contraction disabled. The MuJoCo 4.1.0 environment supplied the
archive readers. No new arm dynamics, GPU work or hardware operations.
