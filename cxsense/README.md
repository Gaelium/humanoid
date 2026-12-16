# Camera architecture decision

**Keep the existing ZED Mini for a stationary, supervised prototype study.
Defer a second camera.** The current evidence is from simulated range images.
No purchase, hardware test or assumption of untethered operation follows.
See the [G8 audit](review.md) for failures that motivate a second angle and
the [development protocol](protocol.md) for the test against a cheaper repeat view.

## Interfaces, cost and fit

US listings and manufacturer information checked 2026-12-16 UTC. Prices exclude
integration, tax and delivery. A complete build still needs a computing host,
a physical mount, cable retention, validated power and a protected location.

| Candidate | Public specification and price | Integration decision |
|---|---|---|
| Existing ZED Mini | Incremental camera cost $0. [Mini specifications](https://docs.stereolabs.com/docs/products/cameras/zed/specifications) list 62.9 g, 124.5 × 30.5 × 26.5 mm, 63 mm stereo baseline, 102° × 57° lens field, rolling shutters, typically 1.5 W via USB 3, no IP rating. | Start on a fixed high post. Four M2 × 0.4 threads, maximum 2.3 mm thread engagement per manufacturer. Provide a cable restraint separate from the USB-C connector. Protect from splashes. Recalibrate the actual rectified field. |
| Orbbec Gemini 335 | [Orbbec's US store](https://store.orbbec.com/products/gemini-335) lists **$264, sold out**. 97 g, 90 × 25 × 30 mm, 50 mm baseline, active/passive stereo, depth ASIC, global depth shutters, rolling RGB, 90° × 65° depth, ideal 0.26–3 m. | Fixed opposite post or one-camera mobile substitute. USB-C to A cable included. Verify 5 V at ≥1.5 A under concurrent load. Average <3 W and peak <6.5 W. Rear M3 pair or bottom ¼–20 mount. IP5X offers no stated splash rating. |
| RealSense D405 | [US list $272](https://www.realsenseai.com/compare-all-cameras/). [D405 specifications](https://www.realsenseai.com/products/d405-series/) give global shutters, onboard D4 processing, 87° × 58° and ideal 7–50 cm. | Wrist candidate for close inspection only. Even a bare 60 g camera 80 mm from a joint adds 0.047 N·m static moment at horizontal reach. Include bracket, flex cable, connector sweep and collision envelope before modeling any gain. |
| RealSense D435 | [US list $314](https://www.realsenseai.com/compare-all-cameras/), global shutters, 87° × 58° and nominal 0.3–3 m. | Another fixed-camera control if the 335 remains unavailable. No measured benefit here. |

The Mini's USB video is side-by-side raw stereo. [Stereolabs on CUDA](https://support.stereolabs.com/articles/7166665108-can-i-use-the-zed-without-cuda)
distinguishes raw UVC capture from SDK depth, which requires a CUDA-capable
NVIDIA host. [Supported platforms](https://docs.stereolabs.com/docs/development/zed-sdk/supported-platforms)
give compute capability ≥7.5 for SDK 5.6. A direct USB 3 link to the existing
RTX laptop is the prototype assumption. Driver, SDK, stream reliability,
concurrent GPU memory and temperature remain untested. A Pi-class relay
cannot be credited with SDK depth. Untethered alternatives include a secured,
ventilated laptop cradle with measured mass, battery runtime and tip margin,
a separately budgeted supported NVIDIA host, or one ASIC camera feeding a
small computer. Qualify a single mobile camera before paying for two.
A tether limits travel and introduces entanglement and trip hazards.

Using the [USB stream formats](https://docs.stereolabs.com/docs/products/cameras/zed/specifications),
2 × 1280 × 720 × 60 × 16 raw YUYV bits/s for the Mini is 1.769 Gbit/s.
The 335 adds 0.492 Gbit/s for 1280 × 800 × 30 × 16 depth alone, and
0.995 Gbit/s for optional uncompressed 1920 × 1080 × 30 × 16 RGB
([335 stream specifications](https://www.orbbec.com/wp-content/uploads/2025/06/Gemini-330-series-Datasheet-V1.6.pdf#page=25)).
Together that would be 3.256 Gbit/s of payload before framing and overhead,
subject to the supported combination of stream modes. Prefer independent
USB host paths. Verify simultaneous delivery, timestamp skew, dropped
frames, latency and thermal steady state. Hardware sync on the 335 cannot
trigger the Mini, which has software timestamps only. Frame periods at
60/30 Hz are 16.7/33.3 ms. Exposure, USB buffering, SDK depth, estimation
and planning add delay. These numbers are neither measured latency nor a
guarantee of simultaneous capture.

## Resolution, motion and occlusion

The inherited simulated camera covers about 68.6° × 54.2° at 512 × 384,
focal length 375 pixels. A pixel spans 2.67 mm at 1 m. The simulated
opaque first return has 1.2 mm range standard deviation at 1 m,
quantization to 1 mm and 5.5% independent dropout. Its 108 mm wide,
116 g housing understates the Mini width by 16.5 mm. The riser and seat
add 116 g. Never infer packaging clearance or field coverage from that
model alone.

The [Mini specification](https://docs.stereolabs.com/docs/products/cameras/zed/specifications)
lists depth accuracy <1% at 2 m. [Orbbec](https://store.orbbec.com/products/gemini-335)
lists spatial precision ≤1.5% at 2 m over a central region. The two metrics
differ, and their scales at 2 m are 20 and 30 mm. Neither supports a
5 mm grasp tolerance across materials. [Stereolabs depth guidance](https://docs.stereolabs.com/docs/development/zed-sdk/modules/depth-sensing)
describes the quadratic range dependence and [hardware guidance](https://docs.stereolabs.com/docs/getting-started/choosing-your-hardware)
identifies motion, texture, illumination, specular and transparent surfaces
as problems. In particular a glass wall can pass a ray to a plausible
background. Treating every returned depth as correct is hazardous.

At 0.2 m/s, 40 ms age alone gives 8 mm along travel. A 0.25° mount error
at 1 m costs another 4.4 mm in its transverse direction. A 10°/s turn
over the same interval gives 7 mm at 1 m. A single still image cannot
separate all these effects. For development, use stationary observations,
record calibration and clock alignment, and require a fresh occupancy
and grasp check after a long plan or base motion. A high post sees approach
space through many more arm poses than a wrist can, but a forearm can
hide an entire return. An opposite post can reveal that surface. A wrist
can resolve a rim or utensil after approach but has limited context and
may be blocked by fingers. Its camera-to-base transform depends on joint
error, load and cable strain. Neither viewpoint alone qualifies for safe
operation around people.

## Future validation boundaries

Simulation only in this phase. If separately authorized later, a low-cost
optical qualification would use the existing camera and a static measured
board with offset matte surfaces, a shiny utensil, black cloth and a clear
cup. Collect blind orientation and range repeats across dim, diffuse and
side illumination. Keep private frames local. Check calibration at near
and far distances, after remounting and under controlled vibration.
Report signed bias, absolute 95th percentile error, valid coverage,
background returns on glass, false commitments, clock drift and end-to-end
age. Compare to the task-specific limits in the protocol. A failure to
observe or refuse reliably on glass, a changed mounting transform above
2 mm or 0.1°, or 95th percentile target errors above the G8 pose limits
blocks using that setup for autonomous manipulation. These are proposed
engineering gates. They are insufficient for physical safety approval.
