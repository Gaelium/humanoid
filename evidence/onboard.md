# G8a · Where to put the depth camera

**Use the right post for the next motion trial.** On this development set the right and center views both meet the visibility floor in every case. The right post saves 265 g of modeled hardware. This is a stowed snapshot. It gives no grasp or recognition credit.

![Simulated depth](figures/onboard.svg)

Look from one of three alternative positions on the same outboard robot. These are separate models of one camera. Every view includes the actual robot surfaces, package, fixture and opaque first returns. Corresponding scenes share object, furniture, stow and noise seed. See the [mount sketch and allowances](../hardware/view.md).

| View | Pass | Fewest usable pixels | 10th percentile | Median | Any self-occlusion | Worst loss | Robot, kg |
|---|---:|---:|---:|---:|---:|---:|---:|
| left | 69/75 | 0 | 113.6 | 658 | 28/75 | 100.0% | 51.283 |
| center | 75/75 | 83 | 255.0 | 736 | 0/75 | 0.0% | 51.548 |
| right | 75/75 | 92 | 255.0 | 663 | 1/75 | 8.8% | 51.283 |

Use at least 40 measured pixels on the named grasp region, spanning at least 4 pixels on the shorter image axis and 10 on the longer. The region is the vessel walls, utensil stem, jar body, drawer or cupboard bar, bin long sides, brush grip or whole target for other shapes. Span alone cannot ensure a reliable estimate. The right mount's weakest view is only 92 pixels. The scene distribution favors positive lateral target offsets. Include the other side and views during motion before finalizing a bracket.

### Every weak view

| Task | Cell | Position | Usable | Visible before dropout | Same rays without robot |
|---|---|---|---:|---:|---:|
| Spoon | same | left | 0 | 0 | 136 |
| Spoon | item | left | 1 | 1 | 172 |
| Basin extraction | room | left | 0 | 0 | 688 |
| Basin extraction | both | left | 0 | 0 | 735 |
| Rack extraction | same | left | 0 | 0 | 1182 |
| Rack extraction | item | left | 0 | 0 | 1244 |

The last column is a scoring counterfactual. All six occlusions are nearly complete before random sensor dropout. The assumed noise, reflectivity, calibration and camera envelope remain unmeasured. No observations have been collected on reflective or transparent real vessels.

Recreate the [paired values](onboard.csv) and figure with `python -m scripts.view_report`. Image regeneration checks the six displayed uint16 frames against the stored digests. Replay a weak view with `python -m robot.run replay onboard-0021-c1b5e560`.

## Source attempts

| Input | Records | Scored | Passed | Numerical flags | Interrupted |
|---|---|---:|---:|---:|---:|
| [onboard](configs/onboard.json) | [1](runs/onboard.0000.jsonl) · [2](runs/onboard.0001.jsonl) · [3](runs/onboard.0002.jsonl) | 225 | 219 | 0 | 0 |
