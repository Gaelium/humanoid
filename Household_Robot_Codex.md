# Codex project brief — A reliable household robot for $2,500

Act as the lead mechanical, electrical, controls and robotics engineer. Design, implement, simulate, test and iteratively improve one buildable household robot. Begin work immediately. Continue past the design report into executable experiments, recorded evidence and build files. Choose the architecture freely and change it when evidence warrants.

## Objective

Design the hardware so a competent operator or a controller with accurate perception can reliably perform every required task in a defined home environment. Make any remaining limitations measurable. Then develop and test autonomy on that same machine. Prioritize safety, repeatability, durability and task coverage over speed or appearance.

- Retrieve, operate and return my existing Swiffer and vacuum. Use the actual standalone tools. Do not integrate a vacuum or mop into the chassis. Aim for general handle manipulation. Evaluate removable, inexpensive adapters or a storage dock if they materially improve reliability. Include their cost and demonstrate any required attachment changes. Report assisted and unassisted results separately.
- Scrub countertops using a suitable cleaning implement, including edges and corners. Regulate contact pressure and avoid moving objects or spilling liquid.
- Load and unload a dishwasher and wash dishes in a sink. Score these separately. Include rack and door interaction, wet grasps, transfer, washing, rinsing and safe placement. Progress from unbreakable test pieces to representative household items.
- Fold towels, T-shirts and pants. Progress from laid-out items to crumpled garments and mixed piles. Test separation, spreading, complete folds, release, retreat and stacking. Reuse available cloth simulations and starting states where useful. Preserve the freedom to replace the mechanism.

Treat prepared starts as milestones. Keep every requested task visible in a coverage table, including failures, manual setup and untested cases. A demonstration with a tool already in the gripper is only a partial result.

## Resources and constraints

Target less than USD 2,500 for one complete build at realistic US delivered prices. Prefer a justified $50 overrun to a meaningful loss in reliability. Show a within-target option and the recommended option with marginal costs and measurable tradeoffs if they differ. No arbitrary hard cutoff. Report an honest shortfall if necessary.

My Linux laptop with an RTX 4070 Laptop GPU, one depth camera, existing Swiffer and vacuum, 3D printer access and my assembly labor are free. Include filament, purchased fabrications, motors, controllers, power, battery, charger, additional sensors, wiring, connectors, safety hardware, fasteners, fixtures, mounts and any required onboard computer. Separate prototype iteration expenses, recurring costs and optional upgrades. Source parts with dated links, quantities, variant, availability and shipping assumptions. Flag estimates.

Use the laptop for development, simulation, training and inference. Default to the laptop offboard. Probe the actual Linux environment, GPU, available VRAM, drivers, CPU, RAM and disk before selecting dependencies. Benchmark real throughput and peak memory. Use isolated environments, resumable jobs, headless runs and CPU fallbacks. Avoid assuming desktop GPU performance. Keep control deadlines, watchdogs and protective stops local to the robot. Test stale commands, packet loss and laptop disconnects.

Run simulations and training locally. Do not purchase hardware, use paid compute, upload private data or actuate real hardware without explicit authorization. Public documentation and open-source dependencies are fine.

## Repository and push permissions

The project starts in my new, empty Git repository `humanoid`. The name places no constraint on the robot's form. Choose the architecture that best meets the engineering goals.

- You have standing permission to initialize the checkout if needed, create branches, commit, merge and push directly to the default branch of **this repository only**, including `main`. No separate approval or pull request is required. Respect existing branch protections. If direct pushes are blocked, push a development branch where allowed and continue work.
- Inspect the working tree, Git root and configured push destination before the first push and whenever the remote changes. Verify that the owner and repository match the intended `humanoid` checkout. Use the existing default branch, or initialize `main` if none exists. Never guess a remote URL. If access or identity is unresolved, continue locally and report what is needed for synchronization.
- Preserve existing work. Fetch and reconcile remote changes before pushing. Avoid force pushes, destructive resets, remote branch deletion and history rewrites. Never push to upstream robotics projects or other repositories.
- Before staging files, create a project-specific `.gitignore`. Track this brief, setup instructions, source, tests, designs, dependency locks, small reproducible examples, research plans, storyboard, compact sanitized results and evidence manifests. Keep secrets, private household data, local environments, caches, raw logs, simulation dumps, datasets, weights, rendered footage and large generated artifacts out of Git. Use relative artifact references, checksums and replay commands so the evidence index remains useful on another machine.
- Inspect staged changes for secrets and large files. Run relevant checks, commit meaningful milestones and push them without waiting for approval. Verify the remote branch contains the commit. Record failed pushes honestly and retry when possible. Avoid a commit per simulation run.

## First engineering experiments

1. Inspect the repository and establish a reproducible baseline. Study [AhaRobot](https://aha-robot.github.io/) and its [paper](https://aha-robot.github.io/static/videos/AhaRobot__IROS_2025_20250301_.pdf). Reconstruct enough geometry and dynamics to compare its lift, horizontal arms, wrists, grippers and mobile base. Separate published results from estimates. Investigate backlash, stiction, deflection, weight and collision sensing. Do not assume the published payload is continuous at full extension.
2. Build a parameterized tool and home model. The vacuum type and Swiffer model are unknown. Create a short measurement sheet for handle geometry, head articulation, mass distribution, push/pull and steering forces, button or trigger operation, cord or hose constraints, storage poses, floor transitions and kitchen dimensions. Until measured, label assumptions, test a plausible range and distinguish stick, upright and hose configurations where relevant. Continue independent work. Reserve compatibility claims for the actual tools.
3. Run a simulation of a vacuum stroke, reversal, turn and return across a floor transition with the head on the ground. Test the highest-load plausible case and sweep resistance. Measure grip slip, wrist moment, wheel slip, tip margin, joint limits, cable interference and thermal duty. Compare one-hand, two-hand and coordinated base motion. Repeat with the Swiffer, including swivel instability and pad drag. Identify the maximum usable force and handle geometry range. Do not size the arm from vacuum mass alone.
4. In parallel with the design comparison, test the opposing demands of a wet plate transfer into a lower dishwasher rack, controlled countertop scrubbing at full reach and a two-point garment grasp followed by a complete fold. Use these results to set workspace, orientation, stiffness, contact force and precision requirements.
5. Compare an improved AhaRobot-style design with at least two materially different alternatives under identical tasks and assumptions. Choose using evidence. Analyze where extra spending buys repeatability or lifetime. Allow major redesigns. Do not lock in actuators or detailed CAD before testing the limiting motions.

## Mechanical and controls qualification

Define the operating envelope and pass criteria before optimizing each experiment. Derive tolerances from clearances, grasp margins and task forces. Include uncertainty in the cheapest components. For each important joint, check load paths, bearing moments, transmission play, speed under load, sustained and peak torque, thermal duty and power. Include arm and tool mass, dynamic reversals and worst-case reach. Never substitute stall torque for a continuous rating.

Quantify loaded endpoint repeatability approaching from opposite directions, deflection, settling time, drift, grip retention, coordinated tracking, homing repeatability, wheel traction, stability and sustained duty. Include cable routing, strain relief, water exposure, cleanability, service access and separation of floor and food-contact items. Design for safe behavior during contact, jams, power loss, dropped communications and lift faults. Include physical emergency stop, collision sensing and appropriate force limits. Provide a staged, supervised physical test plan with clear abort criteria.

Use MuJoCo by default where suitable. Model finite actuators, control rates, friction, backlash, compliance, collisions, contact, sensor error and manufacturing variability. Check sensitivity to timestep and contact parameters. Do not teleport, weld tools to hands, script objects to follow the robot or hide unrealistic constraints. Model real latches and couplings explicitly. Floor coverage, pad pressure and brush motion are useful proxies. Verify actual debris pickup, soil removal, wet friction, water protection and wear with physical tests before claiming those outcomes.

## Separate mechanical capability from intelligence

Maintain three distinct evaluations on identical hardware and matched scenarios.

1. **Mechanical capability.** Use known scene state and a validated reference trajectory or skilled teleoperation. Keep physical dynamics, realistic low-level feedback, actuator limits and actual grasp contact active. Aim for zero hardware-induced failures throughout the declared envelope. Test boundary cases, repeated reversals and endurance separately. Any reproducible mechanical failure triggers investigation, redesign and regression testing.
2. **Execution and control.** Replay feasible task commands with realistic encoders, latency, disturbances and uncertain contact. Demonstrate tracking, force regulation, slip detection and safe recovery. Separate poor trajectories and controller errors from mechanical limits.
3. **Autonomous operation.** Use only deployable observations. Permit simulator truth for scoring only. Start with simple planning and feedback. Add learned perception or policies where they solve documented failures. Verify progress, detect mistakes and retry safely within a declared time and attempt budget. Aim for at least 95% end-to-end success per chore initially, then 99% with recovery.

For every failure keep a compact record of the initial conditions, failure event, relevant commands and replay recipe. Group recurring failures by cause. Keep detailed traces and clips for representative cases, new failure modes, regressions and hard-to-reproduce events. Replay with privileged perception and then a known-feasible controller where possible. Classify mechanical, control, perception, planning, simulation or unresolved causes. Do not assign all residual failures to AI. Count interventions and report retries separately. A safe abort is still an incomplete chore.

Use quick development tests, then at least 100 randomized held-out simulations per task for initial evaluation. Use fresh holdouts after tuning. Increase trials for stronger claims. Report counts, uncertainty, worst cases and exclusions by task and operating condition. Zero failures is an acceptance goal, never proof of absolute reliability. Keep simulation, analytical estimates and physical evidence separate.

## Plan the paper and video from day one

Before the first experiment, create the following files and a lightweight run logger. Update them after each experiment batch and major design change. Use missing evidence to choose the next experiment.

- **paper/outline.md** — Draft the research question, hypotheses, related work with verified citations, methods, expected comparisons, figures, results and limitations. Start by asking which design changes improve reliable household tool use at a fixed cost. Specify what would disprove each hypothesis. Leave results open until measured.
- **paper/experiments.md** — Before each comparison, record the baseline, design change, matched starting conditions, sample plan, metrics, pass criteria, exclusion rules and planned figure. Compare against the reconstructed AhaRobot baseline, clearly labeling estimates. Isolate the effect of individual changes where possible. Date protocol changes and distinguish exploratory work from held-out evaluation.
- **evidence/runs** — Automatically write one compact structured record per attempt, including failures, retries, exclusions and interrupted runs. Include a unique ID, UTC time, design and code revision, configuration and asset hashes, environment version, seed, initial conditions or reference, evaluation mode, outcome, measurements, intervention count and reproduction command. Store shared configurations once. Preserve the actual code and inputs needed to reproduce cited runs.
- **evidence/index.md** — Map each paper claim, figure, table and video segment to run IDs, source data, scripts, clip paths and timestamps. Record negative results, open questions and missing shots. Generate plots and tables from all eligible records. Version the analysis and verify the links and totals at each milestone.
- **video/storyboard.md** — Maintain a narrative, draft narration and shot list covering the problem, baseline, failures, engineering decisions, matched before-and-after trials, final full chores, costs and limitations. Plan framing before a significant test. Track captured and missing shots, timecodes, overlays and supporting measurements. Show contact, release and recovery clearly. Label simulation, actual hardware, teleoperation, privileged control, autonomy, replays, cuts and speed changes accurately.

Keep a running paper draft, reproducible figures, an edit decision list and a short rough cut as results accumulate. Preserve selected uninterrupted original trials alongside edited sequences. Include typical performance and meaningful failures with aggregate results. Never use a highlight clip as a success-rate estimate. At each milestone, regenerate one figure and check that a featured clip matches its recorded outcome. Version the paper outline, experiment plan, storyboard and sanitized evidence index in Git. Keep unpublished manuscript drafts, raw footage and video exports local.

## Keep the whole project near or below 100 GB

Use decimal GB. Aim for **80 GB or less** in normal operation, leaving **20 GB of headroom** within a **100 GB soft budget**. Count the entire project footprint including Git history, project-specific environments, dependencies, caches, datasets, checkpoints, logs, simulation outputs, renders, temporary files and exports, even outside the repository. Exclude unrelated or pre-existing shared resources. Track free space on each affected drive.

Implement and test a shared storage check before starting large jobs. Measure initial usage, estimate peak growth from a small pilot, reserve space across concurrent workers and include temporary copies during encoding or compression. Check before downloads, sweeps, training and rendering, periodically during long jobs and after each batch. Act on projected peak or actual usage, whichever is higher.

| Project usage | Required response |
| --- | --- |
| Below 80 GB | Run normally with compact logging and selective capture. |
| 80–90 GB | Report the largest contributors, cut optional outputs and reclaim disposable data. |
| 90–100 GB | Use the reserve for essential evidence, safe checkpoints and final exports. Reduce batch size and suspend bulk recording. |
| At or above 100 GB | Pause storage-heavy writes, preserve existing evidence and continue low-storage work. Allow only a small, documented temporary overrun to finish an essential save safely if the drive has room. Return below budget before resuming bulk work. |

- Run routine simulations headlessly. Compute metrics online. By default, omit per-step state dumps, cloth mesh sequences, RGB-D streams, raw frame folders and full videos. Use bounded in-memory buffers for short event windows. Stream selected recordings directly to compressed video.
- Select representative trials across tasks and outcomes using a documented rule. Test replay fidelity on a sample before relying on regeneration. A seed alone may be insufficient for contact or cloth dynamics. Preserve compact snapshots, action traces or original footage for important non-reproducible runs. Label regenerated footage as replay.
- Rotate logs, deduplicate assets, retain the best and latest resumable checkpoints plus cited versions, and keep generated binaries out of Git. Protect source data behind reported results, unique evidence, run records, user files and all pre-existing work. Automatically remove only project-generated items explicitly marked disposable and verified as replaceable. Log reclaimed bytes. When space is tight, reduce future capture first.
- Test threshold behavior with simulated usage and concurrent jobs. Include current and peak GB, remaining headroom, largest categories, cleanup actions and the next batch estimate in the status file. Never silently drop trials or relax benchmarks to save space.

## Deliverables and working loop

- Maintain a requirements and evidence table, architecture comparison, costed BOM, calculation notebooks or scripts, parametric CAD, printable parts, assembly drawings, electrical diagrams, calibration and maintenance procedures.
- Deliver runnable models, controllers, test scenes, a teleoperation or reference-control interface, autonomy code, Linux setup instructions and commands to reproduce each benchmark.
- Save representative successes and failures, including continuous full-task videos with visible tool contact, release and recovery. Link each clip to a design revision, configuration, seed and metrics. Maintain a demonstration storyboard and a short evidence reel. Label all simulation footage.
- Maintain a tracked STATUS.md with the best design, outstanding failures, evidence references, storage usage, test results and next experiment. Push it with each milestone. Resume from the brief and STATUS.md after interruptions.

Set up the repository, evidence plan, run logger and storage checks, then begin the tool-force and workspace experiments. Run, measure, diagnose, redesign and repeat. Preserve regressions across all chores as the platform evolves. Do not stop at a concept, one successful run or an attractive render. If physical measurements or hardware become indispensable, finish independent work and give a prioritized bench-test plan. Identify the cheapest experiment that could disprove the design before recommending a full build.

## Amendment of 2026-12-12 · GPU acceleration and simulation fidelity

Use the laptop's NVIDIA RTX 4070 Laptop GPU for local simulation,
training, inference and rendering. Request elevated execution for
device access where needed. Diagnose GPU visibility, driver and CUDA
compatibility and available VRAM. Install open-source dependencies
only in isolated project environments. Preserve the existing system
configuration and ask before modifying drivers, kernel settings or
global packages.

Evaluate MuJoCo Warp, NVIDIA Warp and other suitable GPU physics
engines. Verify GPU execution and benchmark utilization, throughput,
numerical stability and memory against the existing CPU implementation.
Use the accelerator aggressively within its actual thermal and memory
limits. Preserve CPU fallbacks, previous evidence, reproducibility and
the original storage budget. If blocked, identify the exact restriction
and minimum enabling steps while continuing independent work.

Prioritize the visibly unrealistic laundry simulation. Investigate
higher-resolution deformable meshes, bending, stretching, friction,
self-collision, folds, wrinkles, grasp and release. Evaluate dedicated
cloth and hybrid solvers where useful. Test convergence and validate
material behavior against physical measurements where available.
Visual plausibility alone cannot establish mechanical feasibility.
All original objectives, permissions and safety constraints remain.

## Amendment of 2026-12-12 · ordinary-surface manipulation

Treat laundry grasping as a mechanical design problem. Work on
ordinary uninterrupted household surfaces with no slots, folding
panels or specially prepared grasp points. Retain fixtures as
assisted baselines only. Compare compliant tips, tapered fingers,
top-down friction pinches, fabric-gathering rollers and alternative
hardware under contact dynamics. Evaluate actual acquisition,
separation, spreading, folding, release and stacking with the
improved GPU cloth simulation. Preserve general-purpose tool and
dish manipulation. Redesign hardware where warranted before
increasing controller complexity or adding special furniture.

## Amendment of 2026-12-12 · adaptability across ordinary homes

Preserve the current gripper and mechanical development milestones
and experiments. This is long-term direction. Prioritize general
manipulation, adaptability and dexterity across ordinary homes.
Minimize special fixtures, furniture changes and precise staging.
Keep justified inexpensive aids as separate assisted baselines,
including their installation, cost and effect on reliability.
Preserve architectural freedom, existing evidence, safety constraints
and the approximately USD 2,500 target.

Eventually coordinate both arms to acquire, reorient, scrub and
rinse plates, cups, mugs, bowls, utensils and cookware. Evaluate
handheld sponges, handled dish sponges, dishwashing wands, bottle
brushes and other commercially available implements. Prefer readily
available tools where practical. Select geometry on evidence for
general manipulation. Investigate direct sink-to-dishwasher transfer,
including upper-rack loading of cups and bowls. Test varied sinks,
counter heights, dishwasher configurations, object dimensions and
home layouts. Include previously unseen environments in held-out
qualification. Maintain the roadmap and requirements table.

## Amendment of 2026-12-13 · general-purpose household robotics

The primary objective is adaptable manipulation in unfamiliar ordinary
homes. Each chore is a benchmark of that broader capability. This
amendment changes priority immediately. Preserve all prior evidence,
software, experiments and designs. Allow live runs to finish. Hold
further component optimization until an integrated failure warrants it.
Keep the architectural freedom, Git permissions, storage and safety
boundaries above. There is no authorization to buy or operate hardware.

The next major milestone is a quantitative **whole-robot demonstration**
using the same best-supported mobile robot on substantially different
tasks. Show uninterrupted simulation footage including failures, contact,
release, retreat and recovery. Report mechanical opportunity, control
execution and perception separately. Keep all attempts and show where
arm, hand, base, navigation, sensing and control limit the integrated
system. Use the results to decide which architecture changes merit work.

Maintain a versioned, reproducible general manipulation benchmark.
Include floor sock pickup, separation from mixed piles, flat table towel
pickup, grasp and reorientation of plates, cups, mugs and bowls, flat
utensil and small object pickup, household cleaning implements, drawers
and cupboards, shelf retrieval, handoffs, cooperative large and
deformable payloads, tool retrieval through operation and return, and
manipulation inside sinks and dishwasher racks. Vary object dimensions,
orientation, materials, friction, clutter, furniture and home geometry.
Reserve unseen objects and home layouts. Measure transfer to both
separately and together. A reach check, a contact trial, a complete
sequence and a physical result are distinct. Continue the other task
requirements, the earlier assisted baselines and the ordinary-home
washing roadmap.

At each architecture review revisit the mobile base, routes, positioning,
arm strength, workspace, coordination, wrist approach, hand interchange
or complementary fingers, perception, tactile and force feedback,
confined spaces and failure recovery. For a detailed component study
identify the observed task failure, which architecture decision could
change, and whether an integrated trial or cheap physical experiment
would decide it sooner. Defer low-value refinements. Keep necessary
structural, electrical and safety checks. As guidance, aim for about
35% integrated work, 25% dexterity, 20% cloth and physical tests, 10%
navigation and generalization and 10% detailed components.

For cloth, seek 1–2 mm local spacing at manipulation contacts when
practical. Test adaptive refinement, through-face contact, measured
material properties, bending, wrinkles, self-collision, inter-layer
friction and separation with solver and hybrid alternatives. Use the
RTX 4070 within its monitored limits. Seek convergence and physical
comparison before adapting hardware to a computed contact.

Bring forward reversible passive finger, gripper and wrist trials.
Provide printable CAD, assembly guidance, costs, measurements and
rejection criteria. Prioritize inexpensive evidence that distinguishes
architectures. Keep USD 2,500 as a target. Modest justified overage
is acceptable. Show actual costs, estimated costs, missing costs and
marginal capability or risk reduction. Do not give up general-purpose
functionality solely to meet a threshold. Keep the roadmap, coverage,
paper, evidence map and film plan current. Track progress by unfamiliar
household work on the complete machine.

## Amendment of 2026-12-13 · owner-directed pause and independent handoff

Stop this development period at the verified `codex-checkpoint-01`
tag. The checkpoint includes the completed rigid transfer benchmark,
preserved tests, source history, hardware, results and replay procedures.
The [handoff](ENGINEERING_HANDOFF.md), [comparison guide](BENCHMARKS.md),
[installation notes](LOCAL_ARTIFACTS.md), [open questions](OPEN_QUESTIONS.md)
and [resume instructions](RESUME.md) distinguish current evidence from
proposals. Preserve local numeric checkpoints and original recordings
without uploading them.

The owner is responsible for a separate clone and development branch.
Codex is paused during independent development. Do not create that
branch or clone, start new experiments or schedule automatic work on
the owner's behalf during this pause. When explicitly asked to resume
Codex development, first reproduce the tagged baseline. Treat another
development line as a reference for independent review, reproduction
and selective integration. Preserve both histories and the ability
to run their controllers. Existing engineering objectives, local
storage and privacy limits, verified Git destination and restrictions
on physical work continue to apply.
