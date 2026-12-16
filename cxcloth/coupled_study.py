"""cxcloth09. Guarded, two-way native arm and Warp shell pile experiment.

Derived from robot.hybrid_pick.run at CHECKPOINT. All new studies are
isolated here. Replay is limited to the authenticated prefix of this cell.
"""
import argparse
import json
import os
import resource
import sys
import time
from uuid import uuid4

import numpy as np

from robot import ledger
from .coupled_setup import (
    ACTIVATE, BASE, BEGIN, BLOCK, CELLS, DT, LIFT, ROOT, SAMPLE, STEPS, SUBSTEPS,
    build, device_hand, fingerprint, margin_mm, observer, omitted_vertices, serial, stack_identity,
)
from .coupled_log import Progress, closing, compare_history, now, write_json
from .moving import Watch
from .reaction import journal


def options(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--cell", choices=CELLS)
    group.add_argument("--check", action="store_true", help="CPU native setup only")
    group.add_argument("--kernel-check", action="store_true", help="CPU Warp synthetic kernel control")
    cli.add_argument("--resume", action="store_true")
    cli.add_argument("--through", choices=("grip", "full"), default="grip")
    cli.add_argument("--max-blocks", type=int)
    args = cli.parse_args(argv)
    if not args.cell and (args.resume or args.through != "grip" or args.max_blocks is not None):
        cli.error("CPU checks do not accept scheduling flags")
    if args.max_blocks is not None and args.max_blocks < 1:
        cli.error("Require a positive block ceiling")
    return args


def require_guard():
    """The parent process owns the leases, NVML stream, CPU guard and termination."""
    if (os.environ.get("CX_GPU_GUARDED") != "1" or os.environ.get("CUDA_VISIBLE_DEVICES") != "0"
            or len(os.sched_getaffinity(0)) != 1 or os.path.abspath(sys.prefix) != str(ROOT/".local/gpu")):
        raise RuntimeError("Use the central cx.device supervisor with the original GPU interpreter")


def register(folder, registration, args):
    if folder.parent != BASE or folder.resolve() != folder:
        raise ValueError("Invalid study directory")
    header = folder/"registration.json"
    if args.resume:
        if not header.is_file() or header.is_symlink():
            raise ValueError("No immutable registration to resume")
        saved = json.loads(header.read_bytes())
        if saved["registration"] != serial(registration):
            raise ValueError("Source, settings or numerical inputs changed")
        if ((folder/"full.json").exists() or (folder/"failed.json").exists()
                or (args.max_blocks is not None and (folder/"profile.json").exists())
                or (args.through == "grip" and (folder/"grip.json").exists())):
            raise ValueError("Requested stage is already terminal")
    else:
        if folder.exists() and any(folder.iterdir()):
            raise ValueError("Explicit resume required for an existing study")
        folder.mkdir(parents=True, exist_ok=True)
        saved = dict(registration=registration, revision=ledger.revision(), started=now())
        write_json(header, saved)
    return fingerprint(saved["registration"]), saved["revision"]


def prerequisite(a, source):
    if a.cell.rule == "nodes":
        return
    required = ["nodes"+str(a.cell.end)]
    if a.cell.aim_mm != 1. or a.cell.deeper_mm:
        required.append("stagger"+str(a.cell.end))
    for name in required:
        path = BASE/name/"grip.json"
        if not path.exists():
            path = BASE/name/"full.json"
        if path.resolve() != path:
            raise ValueError("Redirected control")
        r = json.loads(path.read_bytes())
        expected_end = STEPS if r["phase"] == "full" else LIFT+1
        if (r["source"] != source or r["cell"]["cell"] != name or r["phase"] not in ("grip", "full")
                or r["cell"]["assets_sha256"] != a.record["assets_sha256"]
                or r["progress"]["end"] != expected_end or not r["archive_control_ok"]
                or r["clock"] != (expected_end-ACTIVATE)*SUBSTEPS):
            raise ValueError("Require a verified same-end control prefix")


def archive_summary(a, progress, archive):
    history = progress.history[:progress.first-ACTIVATE]
    result = compare_history(history, archive)
    if a.cell.rule != "nodes":
        return result, True
    return result, result["exact"]


def full_scores(a, task, shell, mon, metrics, wrist, clearance):
    """Retain the complete original Pickup, shell and robot disqualifiers."""
    from robot import home, laundry_contact as trial
    state, faults = shell.scores()
    if clearance < .005:
        faults.append("activation")
    if task.outside:
        faults.append("outside_model")
    if getattr(mon.servo, "stale", False):
        mon.flag("timeout", True)
    task.indent = max(state.get("jaw_indent_mm", 0.), state.get("plane_indent_mm", 0.))*.001
    extra = task.finish()
    metrics.update(final_sha256=home.state_hash(a.v))
    wrist.finish(metrics, mon)
    for name in faults:
        mon.flag(name, True)
    result = {}
    mon.finish(result, metrics)
    kept = {k: v for k, v in result["metrics"].items() if k in trial.KEEP}
    result["metrics"] = dict(extra, **kept, airborne_min_mm=1000.*clearance)
    result["shell"] = state
    if faults or set(result["events"]) & {"strain", "penetration"}:
        result["cause"] = "simulation"
    if a.cell.rule == "nodes":
        historical = a.row["metrics"]
        result["reference_match"] = bool(result["events"] == a.row["events"]
            and result["outcome"] == a.row["outcome"] and result["event_s"] == a.row["event_s"]
            and kept["final_sha256"] == historical["final_sha256"]
            and list(kept.get("interference") or ()) == historical["interference"])
    return result


class Fault(Exception):
    """Measured integration failure, distinct from a scheduler or storage interruption."""


def advance(a, progress, meter, args, invocation, archive):
    import mujoco as mj
    from robot import home, hybrid_pick, instruments
    from robot.monitor import Monitor
    from robot.wrist_load import on_path
    from robot.weave import timing

    start = time.perf_counter()
    z, p, b, m, v, arm = a.z, a.p, a.b, a.m, a.v, a.arm
    if hybrid_pick.parameters(a.c, a.stack, a.g) != a.config:
        raise ValueError("Historical shell configuration changed")
    meter.check()
    shell = hybrid_pick.Shell(a.config, a.g, a.x)
    hand = device_hand(a, shell)
    shell.prepare(SUBSTEPS, [hybrid_pick.Load(a.config, a.g),
                             hybrid_pick.SelfTouch(a.config, shell), hand])
    meter.check()
    servo = instruments.loop(b, m, v, z)
    mon = Monitor(b, m, v, servo)
    task = hybrid_pick.Witness(mon, z, p, a.g, a.x, a.origin, hand, a.sheets)
    metrics = dict(initial_sha256=home.state_hash(v))
    guides = mon.center_recorder(metrics)
    wrist = on_path(servo, z, STEPS, p.phase)
    watch = Watch(hand, progress.probe, BEGIN, LIFT)
    omitted = omitted_vertices(a.sheets[-1])+task.top.start
    pad_pair = frozenset(arm.ids)
    clearance = 100.
    first_pair = fault = None
    finish = STEPS if args.through == "full" else LIFT+1
    if args.max_blocks is not None:
        finish = min(finish, ((ACTIVATE+BLOCK-1)//BLOCK+args.max_blocks-1)*BLOCK+1)
    if finish < progress.first:
        raise ValueError("Cannot replay a shorter stage on this branch")
    perf = dict(setup_s=time.perf_counter()-start)
    print(f"{a.name} replay {progress.rewind-ACTIVATE} active ticks, stop before {finish}", flush=True)

    with timing(meter, perf):
        try:
            for i in range(finish):
                active = i >= ACTIVATE
                replay = active and i < progress.rewind
                # Fresh launches are synchronous at the wrench transfer. The external
                # supervisor continues monitoring through all passive or paused stages.
                if (active and not replay and (i-ACTIVATE) % 4 == 0) or i % BLOCK == 0:
                    meter.check()
                t = i*DT
                if t+1.e-7 >= servo.next:
                    phase, poses, base, vel, closed = p.at(round(t, 7))
                    forces = tuple(-p.effort if tag in closed else None for tag in "aabb")
                    servo.drive(poses, base, vel, close=instruments.Jaws(.5*p.gap, force=forces))
                guides.before()
                wrist.drive.update(i)
                if active:
                    j = i-ACTIVATE
                    mj.mj_step1(m, v)
                    if first_pair is None:
                        for x, y in v.contact.geom:
                            if frozenset((mon.pad_alias.get(x, x), mon.pad_alias.get(y, y))) == pad_pair:
                                first_pair = i
                                break
                    ok = hand.step(shell, progress.history[j]) if replay else watch.step(i, shell)
                    if not ok:
                        raise Fault("nonfinite reaction")
                    if not replay:
                        progress.history[j] = hand.reduced
                    mj.mj_step2(m, v)
                    arm.release()
                else:
                    mj.mj_step(m, v)
                wrist.sample()
                guides.observe(t)
                if i % SAMPLE:
                    continue
                if v.time < t or not np.isfinite(v.qpos).all() or any(v.warning.number):
                    raise Fault("native rigid warnings")
                if not active:
                    pose = arm.measure()
                    dz = pose[:, 0, 2]-np.abs(pose[:, 1:4, 2])@np.array([.008, .052, .029])
                    clearance = min(clearance, np.min(dz)-(a.stack.thickness+a.stack.height)-.00035)
                elif shell.high.numpy()[5]:
                    raise Fault("shell invalid")
                pairs = mon.sample(t, SAMPLE*DT, task.allowed)
                if replay:
                    if i+1 == progress.rewind:
                        progress.restore(i, shell, task)
                    continue
                values = task.update(shell, t, phase, pairs, active)
                if active or progress.rewind == ACTIVATE:
                    progress.frames.observe(i, task, values)
                if active:
                    progress.observe_margin(i, margin_mm(task.x[omitted]-a.origin, arm.packet))
                    if i % BLOCK == 0:
                        progress.record(i+1, shell, task)
                        if i % 2000 == 0 or i+1 == finish:
                            print(f"{a.name} through tick {i}, block {progress.blocks}", flush=True)
            meter.check()
        except Fault as e:
            fault = dict(tick=i, reason=str(e))
    clock = int(shell.clock.numpy()[0])
    if fault is None and clock != (finish-ACTIVATE)*SUBSTEPS:
        raise RuntimeError("Incomplete or double-counted shell ticks")
    result = dict(clock=clock, performance=perf, interference_tick=first_pair,
                  monitor_events=dict(mon.events), terminal_rigid_sha256=home.state_hash(v))
    if fault is not None:
        result.update(phase="failed", outcome="fail", cause="simulation", fault=fault)
    elif finish == STEPS:
        result.update(phase="full", **full_scores(a, task, shell, mon, metrics, wrist, clearance))
        progress.record(STEPS, shell, task, invocation)
        result.update(tail="tail-"+invocation+".npz")
    elif finish == LIFT+1:
        result.update(phase="grip", outcome="diagnostic")
    else:
        result.update(phase="profile", outcome="diagnostic")
    if fault is None and finish > LIFT:
        result.update(probe=watch.finish(), grip=closing(progress.history, task),
                      lower_lift_mm=task.other_lift*1000., lower_drag_mm=task.other_drag*1000.)
    result["progress"] = progress.summary()
    if progress.first > ACTIVATE:
        result["archive"], result["archive_control_ok"] = archive_summary(a, progress, archive)
        if result["phase"] == "full" and a.cell.rule == "nodes":
            result["archive_control_ok"] &= result["reference_match"]
    perf.update(new_steps=max(0, clock-(progress.rewind-ACTIVATE)*SUBSTEPS),
                replayed_exchanges=progress.rewind-ACTIVATE)
    return result


def execute(args):
    require_guard()
    started, cpu = time.perf_counter(), time.process_time()
    source = stack_identity()
    a = build(args.cell)
    prerequisite(a, source)
    _, raw, hashes = journal(ROOT/".local/progress", a.row)
    archive = raw["journal"]
    del raw
    registration = dict(source=source, cell=a.record, journal=hashes, frame_rate=25, block_ticks=BLOCK)
    folder = BASE/args.cell
    root_sha, revision = register(folder, registration, args)
    invocation = uuid4().hex
    header = dict(utc=now(), run=invocation, revision=revision, execution_revision=ledger.revision(),
                  resume=args.resume, through=args.through, max_blocks=args.max_blocks,
                  root_sha256=root_sha)
    write_json(folder/(invocation+".start.json"), header)
    try:
        progress = Progress(folder, root_sha, observer(a), len(a.x), a.m.ngeom)
        if a.record["reference_faults"]:
            result = dict(phase="failed", outcome="fail", cause="reference",
                          events=a.record["reference_faults"])
        else:
            from robot.weave import device
            with device(a.c, 1070+len(a.x)//4+64) as meter:
                result = advance(a, progress, meter, args, invocation, archive)
        record = dict(**header, **registration, **result, finished=now(),
                      invocation_s=time.perf_counter()-started, cpu_s=time.process_time()-cpu,
                      peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        phase = result["phase"]
        path = folder/(phase+".json")
        write_json(path, record)
        print(json.dumps(serial(dict(cell=a.name, phase=phase, outcome=result["outcome"],
                                     clock=result.get("clock"), archive=result.get("archive"),
                                     grip=result.get("grip"), progress=result.get("progress"),
                                     performance=result.get("performance")))), flush=True)
        if result.get("archive_control_ok") is False:
            raise RuntimeError("Original-site control differs from the archived reaction record")
    except BaseException as exc:
        write_json(folder/(invocation+".stop.json"), dict(utc=now(), error=type(exc).__name__))
        raise


def main():
    args = options()
    if args.cell:
        execute(args)
        return
    if os.environ.get("CUDA_VISIBLE_DEVICES") != "":
        raise RuntimeError("Hide the GPU for CPU checks")
    source = stack_identity()
    if args.check:
        rows = []
        for name in CELLS:
            a = build(name)
            observer(a)
            rows.append(a.record)
    else:
        from .kernel_control import verify
        rows = verify()
    print(json.dumps(serial(dict(source=source, controls=rows)), allow_nan=False))


if __name__ == "__main__":
    main()
