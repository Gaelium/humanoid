# Can the same jaw regulate a light pinch and a tool grip?

![Two requested forces and the light-load slide readings](figures/knee.svg)

## F36j · shared jaw clock on CPU

Apply the 1 ms poll cycle and 5 ms reference to a free shaft
driving both slides on a symmetric compliant stop. MuJoCo
4.1.0 and Warp 1.20.1 on CPU each execute the same two-second
motion. 27/36 pairs agree within the predeclared bounds.
All nine differences concern seated reaction at 2.3 N.
Each side has 2,000 reads and writes per drive model. The
applied peak reaches 79% in both. The zero-delay control
and two delayed slots share the same stop and slide mass.
A reads at 0 µs, B at 250 µs. Both apply at 750 µs. The
controller phase unit test compares held and pending effort
under matched state inputs. Closed-loop motor motion differs.
The original timing transfer fails until the force issue is
resolved and the CUDA paths have been checked.

| Clock | Rate kHz | Agree | Δ seat N | Δ position mm | Δ first ms | Δ last ms | Flags on drive |
|---|---:|---:|---:|---:|---:|---:|---:|
| Loop | 4 | 4/4 | 0.296 | 0.101 | 0.000 | 4.000 | 0 |
| Loop | 8 | 4/4 | 0.288 | 0.101 | 0.000 | 4.000 | 0 |
| Loop | 48 | 4/4 | 0.301 | 0.101 | 0.000 | 4.021 | 0 |
| A | 4 | 2/4 | 1.192 | 0.101 | 0.000 | 4.000 | 0 |
| A | 8 | 2/4 | 1.201 | 0.103 | 0.000 | 4.000 | 0 |
| A | 48 | 2/4 | 1.216 | 0.104 | 0.021 | 4.000 | 0 |
| B | 4 | 3/4 | 1.143 | 0.102 | 0.000 | 3.750 | 0 |
| B | 8 | 3/4 | 1.156 | 0.102 | 0.000 | 3.875 | 0 |
| B | 48 | 3/4 | 1.164 | 0.103 | 0.000 | 3.938 | 0 |

Each difference column is the largest absolute difference
between solvers. [All 36 pairs](knee_slots.csv) also include
changes within each solver from removing the delay. The position
comparison checks every step. Mean seated force agreement alone
does not check whether either model delivers the requested force.

## F36k · change the low-force spring

Keep 45 µm of play, 30 N/mm after engagement and the same
drive. Compute the force command with each profile's own
static inverse. All eight original 8 kHz and eight nominal
48 kHz controls reproduce every earlier metric and event
after removing the extra seat summary and new checks.

| Profile | Scale µm | N/mm | Knee N | Travel at 36 N, mm | Passed / 8 | Max error % |
|---|---:|---:|---:|---:|---:|---:|
| Staged | 100 | 1.5 | 1.65 | 2.290 | 4 | 100.49 |
| Long | 100 | 1.5 | 2.55 | 2.860 | 7 | 14.47 |
| Middle | 100 | 2.4 | 3.60 | 2.625 | 8 | 4.96 |
| Firm | 100 | 3.0 | 3.30 | 2.235 | 8 | 7.15 |
| Staged | 25 | 1.5 | 1.65 | 2.290 | 4 | 81.83 |
| Long | 25 | 1.5 | 2.55 | 2.860 | 8 | 2.34 |
| Middle | 25 | 2.4 | 3.60 | 2.625 | 8 | 4.39 |
| Firm | 25 | 3.0 | 3.30 | 2.235 | 8 | 7.36 |

Select Middle on the existing 100 µm increment by the
registered rule. The finer sensor is a hypothetical alternative.
Long fits within 2.90 mm and has the lowest worst error
with the 25 µm model. It misses one coarser-scale check.
The fine step comparison varies each stop position while
keeping the encoder origin fixed.

| Profile | Shift µm | Passed | 2.3 N mean | 20 N mean | Worst error % | Peak deflection mm |
|---|---:|---:|---:|---:|---:|---:|
| Staged | -50 | 4/8 | 4.039–4.380 | 19.649–20.412 | 90.43 | 1.775 |
| Staged | -25 | 4/8 | 4.277–4.688 | 19.543–20.392 | 103.85 | 1.774 |
| Staged | +0 | 4/8 | 3.036–4.617 | 19.480–20.436 | 100.74 | 1.771 |
| Staged | +25 | 4/8 | 3.576–3.828 | 19.498–20.122 | 66.43 | 1.766 |
| Staged | +50 | 4/8 | 3.945–4.223 | 19.632–20.438 | 83.62 | 1.776 |
| Middle | -50 | 8/8 | 2.272–2.359 | 19.589–20.416 | 2.57 | 2.110 |
| Middle | -25 | 8/8 | 2.327–2.412 | 19.573–20.603 | 4.88 | 2.116 |
| Middle | +0 | 8/8 | 2.359–2.415 | 19.271–20.395 | 5.02 | 2.105 |
| Middle | +25 | 8/8 | 2.268–2.500 | 19.588–20.295 | 8.68 | 2.105 |
| Middle | +50 | 8/8 | 2.290–2.375 | 19.621–20.289 | 3.27 | 2.106 |

At nominal M1 in A with 2.3 N requested, the original spring
settles at 2.8461 and 2.8866 mm.
The two means fall on opposite sides of 2.85 mm. They
produce different counts and both spend the whole settled
window beyond the 1.65 N transition. Increasing sensor
resolution alone leaves large errors. The redesigned spring
remains below its knee for 100.0% or more of every light-load
window in this screen. Keep the current scale provisionally.
The upper plot offsets series horizontally for legibility.
The lower squares mark mean registers, with dashed boundaries
between adjacent counts. Forces are means over 1.10–1.30 s.
The shaded bands span ±20% at 2.3 N and ±10% at 20 N.

A static 36 N extension is a sizing check. The two grip
requests use a symmetric 30 N/mm stop with 80 N s/m damping.
This does not validate mounting clearance, fatigue, unknown
object stiffness, cloth pickup or the actual controller.
Recheck dish and tool transfer before selecting the spring.
The asset digest covers the native model. Stop position is an
external force parameter in the hashed configuration.

[All 144 spring trials](knee.csv). Regenerate via
`python -m scripts.jaw_slots` and `python -m scripts.knee_trials`,
run slotscpu and kneeprobe with the isolated environment,
then `python -m scripts.knee_trials select`, run kneefine
and use `python -m scripts.knee_report`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [slotscpu](configs/slotscpu.json) | [1](runs/slotscpu.0000.jsonl) | 36 | 27 | 0 | 0 |
| [kneeprobe](configs/kneeprobe.json) | [1](runs/kneeprobe.0000.jsonl) | 64 | 55 | 0 | 0 |
| [kneefine](configs/kneefine.json) | [1](runs/kneefine.0000.jsonl) | 80 | 60 | 0 | 0 |
