"""cxcloth05. Rigid replay of local G3 reaction journals without a cloth solve.

The path through the controller and plant follows robot.hybrid_pick.run at
the checkpoint. Apply only the archived force and moment rows, exactly as
robot.coupling.Exchange.step does when replaying a checkpoint. No Warp or
renderer import. A replay may never be used to score a changed controller.
"""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import platform
import resource
import subprocess
import sys
import time

import numpy as np

from .access import CASES, CHECKPOINT, HERE, baseline, digest
from .transport import barrel, classify, force_window, frame, patch_motion, planar_bounds

BATCH = "cxcloth05"


def save(path, data):
    with path.open("x") as out:
        json.dump(data, out, indent=2, allow_nan=False)
        out.write("\n")


def journal(folder, row):
    """Read one immutable input. Ignore any other data in the local folder."""
    from robot.ledger import canonical
    from robot.shell_resume import unpack
    key = {k: row[k] for k in ("revision", "config_sha256", "assets_sha256", "case")}
    token = digest(canonical(key).encode())
    path = folder/(token+".npz")
    arrays, sha = unpack(path)
    meta = json.loads(str(arrays["meta"]))
    force = arrays["journal"]
    n = meta["steps"]
    if (meta["run"] != row["id"] or token != meta["token"] or n != 33482
            or meta["activate"] != 37519 or force.shape != (n, 2, 3, 3)
            or force.dtype != np.float64 or not np.isfinite(force).all()
            or np.any(force[:, :, 2, :2] < 0.) or np.any(force[:, :, 2, 2])):
        raise ValueError("Unexpected journal, origin or time base")
    hashes = dict(file_sha256=digest(path.read_bytes()), contents_sha256=sha, key_sha256=token)
    return meta, arrays, hashes


def public_row(name):
    shard = baseline("evidence/runs/pilelift.0000.jsonl")
    rows = [json.loads(line) for line in shard.splitlines()]
    row, = [r for r in rows if r["id"] == name]
    c = row["initial"]
    if (c["task"] != "pile" or c["mode"] != "M" or c["model"] != "hybrid_pick"
            or c["cell"] != "nominal" or c["dt"] != .00025 or c["focus_mm"] != 4
            or c["order"] != 2 or c["compression"] != .00085 or c["substeps"] != 60
            or row["outcome"] != "fail" or "collision" not in row["events"]):
        raise ValueError("Unexpected pile control")
    return row, digest(shard)


def recorder(n):
    return dict(tcp=np.empty((n, 3)), half_gaps=np.empty((n, 4)),
                centers=np.empty((n, 2, 3)), axes=np.empty((n, 2, 3)),
                packet=np.empty((n, 2, 6, 3)))


def replay(row, meta, forces, guard):
    """Rebuild rigid motion to the recorded end state, including reset-free prefix."""
    import mujoco as mj
    from robot import coupled_room as model, laundry_room as room, home, instruments
    from robot.monitor import Monitor
    from robot.wrist_load import on_path
    from robot.ledger import canonical

    c, metrics = row["initial"], row["metrics"]
    z, p, info = room.prepare(c)
    if (not info["executed"] or info["room_sha256"] != metrics["room_sha256"]
            or z["grasp"] != "a" or c.get("half_fold")):
        raise ValueError("Room or command generation changed")
    stack, g, _, origin, sheets = model.pile(z, c["focus_mm"])
    if g.hash() != metrics["mesh_sha256"] or [a.hash() for a in sheets] != metrics["sheet_sha256"]:
        raise ValueError("Changed material charts")
    b, m, v, xml = model.rigid(z, p)
    arm = model.Interface(m, v, z, origin)
    arm.measure()
    # Keep the archived device label as an input to the asset digest only.
    config = dict(c, task="pinch", dt=c["dt"]/c["substeps"],
                  radius=.5*stack.thickness, density=float(stack.mass/g.area),
                  ramp_s=.01, strata=stack.strata)
    assets = [digest(xml.encode()), g.hash(), stack.__dict__, config, arm.keys, arm.profile.tolist()]
    if digest(canonical(assets).encode()) != row["assets_sha256"]:
        raise ValueError("Rigid XML, hand or shell metadata mismatch")
    radius = .002 if c["short_end"] else .008
    ids = np.array([m.geom(k+"nose").id for k in arm.keys])
    if (not np.all(m.geom_type[ids] == int(mj.mjtGeom.mjGEOM_CYLINDER))
            or not np.allclose(m.geom_size[ids, :2], [radius, .032], atol=1.e-12, rtol=0.)):
        raise ValueError("Unexpected G3 pad ends")
    servo = instruments.loop(b, m, v, z)
    monitor = Monitor(b, m, v, servo)
    initial = home.state_hash(v)
    if initial != metrics["initial_sha256"]:
        raise ValueError("Rigid initial state mismatch")
    guides = monitor.center_recorder({})
    dt = b.dt
    sample = round(.005/dt)
    steps = round(p.duration/dt)
    wrist = on_path(servo, z, steps, p.phase)
    activate = max(0, int((p.path.t[p.names.index("Descend")]-.16)/dt))
    n = len(forces)
    if (activate != meta["activate"] or dt != .00025 or activate+n > steps
            or abs(activate*dt-metrics["activation_s"]) > 1.e-9):
        raise ValueError("Activation or clock mismatch")
    ticks = np.arange(activate, activate+n)
    data = recorder(n)
    tcp = v.site("atcp").xpos
    ref = {round(a[0]/dt): a for a in metrics["trace"] if round(a[0]/dt) < activate+n}
    pad_pair = frozenset(arm.ids)
    aliases = monitor.pad_alias
    first = None
    errors = []
    for i in range(activate+n):
        if i % 500 == 0:
            guard()
        t = i*dt
        if t+1.e-7 >= servo.next:
            phase, poses, base, vel, closed = p.at(round(t, 7))
            efforts = tuple(-p.effort if tag in closed else None for tag in "aabb")
            servo.drive(poses, base, vel, close=instruments.Jaws(.5*p.gap, force=efforts))
        guides.before()
        wrist.drive.update(i)
        if i >= activate:
            j = i-activate
            mj.mj_step1(m, v)
            data["packet"][j] = arm.measure()
            data["centers"][j] = v.geom_xpos[ids]
            data["axes"][j] = v.geom_xmat[ids, 2::3]
            data["tcp"][j] = tcp
            if first is None:
                for a, b_id in v.contact.geom:
                    if frozenset((aliases.get(a, a), aliases.get(b_id, b_id))) == pad_pair:
                        first = i
                        break
            arm.apply(np.ascontiguousarray(forces[j, :, :2]))
            mj.mj_step2(m, v)
            arm.release()
            data["half_gaps"][j] = servo.gap()
        else:
            mj.mj_step(m, v)
        wrist.sample()
        guides.observe(t)
        if i % sample == 0:
            if v.time < t or not np.isfinite(v.qpos).all() or any(v.warning.number):
                raise ValueError(f"MuJoCo fault on tick {i}")
            monitor.sample(t, sample*dt, set())
        if i in ref:
            rec = ref[i]
            if phase != rec[1]:
                raise ValueError("Archived phase changed")
            errors.append(np.max(np.abs(tcp-rec[2:5])))
    if first is None:
        raise ValueError("Original pad collision absent")
    packet = data["packet"]
    expected = (origin+packet[:, :, 0]+.006*arm.profile[None, :, None]*packet[:, :, 1]
                +(radius-.029)*packet[:, :, 3])
    nose_err = np.max(np.linalg.norm(expected-data["centers"], axis=-1))
    axis_err = np.max(np.linalg.norm(data["axes"]+packet[:, :, 2], axis=-1))
    jaw = np.array([a[:1]+a[2:] for a in metrics["jaw_trace"] if round(a[0]/dt) < activate+n])
    j = np.rint(jaw[:, 0]/dt).astype(int)-activate
    load_err = np.max(np.abs(forces[j, :, 2, 0]-jaw[:, 1:3]))
    other_err = np.max(np.abs(forces[j, :, 2, 1]-jaw[:, -2:]))
    gap_err = np.max(np.abs(data["half_gaps"][j]*1000.-jaw[:, 3:7]))
    terminal = home.state_hash(v)
    tests = dict(initial_sha256=initial, state_sha256=terminal, expected_sha256=meta["rigid"],
                 trace_n=len(errors), trace_max_mm=1000.*float(max(errors)),
                 jaw_n=len(j), jaw_max_mm=float(gap_err), top_max_N=float(load_err),
                 lower_max_N=float(other_err), center_max_mm=1000.*float(nose_err), axis_max=float(axis_err),
                 first_pad_s=first*dt, collision_s=monitor.events.get("collision"),
                 first_pair=list(getattr(monitor, "first_pair", [])))
    tests["passed"] = bool(
        terminal == meta["rigid"] and len(errors) == len(ref) and max(errors) <= 5.1e-7
        and len(j) == len(ticks[ticks % 200 == 0]) and np.all(j >= 0)
        and max(gap_err, load_err, other_err) <= 5.1e-5
        and nose_err <= 1.e-9 and axis_err <= 1.e-9
        and monitor.events.get("collision") == row["event_s"]["collision"]
        and tests["first_pair"] == metrics["interference"])
    data.update(ticks=ticks, origin=origin)
    return data, tests, p, stack


def summarize(row, meta, arrays, replayed, tests, p, stack):
    dt = row["initial"]["dt"]
    radius = 2. if row["initial"]["short_end"] else 8.
    top = stack.layers[-1]
    width = .76*top["size"][1]*1000.
    length = top["size"][0]*1000.
    mat = frame(top["yaw"])
    ticks = replayed["ticks"]
    t = ticks*dt
    grip = round(p.path.t[p.names.index("Grip")]/dt)
    lift = round(p.path.t[p.names.index("Lift")]/dt)
    before = grip-round(.65/dt)
    start = round(p.path.t[p.names.index("Touch")]/dt)
    stop = round(tests["first_pad_s"]/dt)
    ring = (ticks >= start) & (ticks < stop)
    closing = (ticks >= grip) & (ticks < stop)
    acquire = (ticks >= lift-round(.12/dt)) & (ticks < lift)
    if not start <= grip < stop < lift or acquire.sum() != 480:
        raise ValueError("Unexpected contact or gripper clock")
    load = arrays["journal"][:, :, 2, 0]
    lower = arrays["journal"][:, :, 2, 1]

    def window(idx):
        return force_window(t[idx], load[idx], lower[idx], dt)

    public = row["metrics"]
    sampled = acquire & (ticks % 20 == 0)
    high = window(acquire)
    fraction = float(np.mean((load[sampled] >= .05).all(axis=1)))
    if sampled.sum() != 24 or abs(fraction-public["bite"]) > 5.1e-7:
        raise ValueError("Acquisition gate disagrees with public evidence")
    forces = window(ring)

    def local(x):
        return 1000.*(x-replayed["origin"])@mat+[.5*length, 0., 0.]

    centers = local(replayed["centers"])
    axes = replayed["axes"]@mat
    tcp = local(replayed["tcp"])
    gap = np.linalg.norm(centers[:, 0]-centers[:, 1], axis=1)-2.*radius
    # The taper may start within a mesh cell. End the inscribed rectangle
    # at the last full background column before the 14% material breakpoint.
    count = int(np.ceil(length/4.))
    end = length*int(.14*count)/count
    toward_palm = replayed["packet"][closing, :, 3]@mat
    for x in (0., end):
        for y in (-.5*width, .5*width):
            side = np.sum(toward_palm*([x, y, 7.]-centers[closing]), axis=-1)
            if side.max() >= 0.:
                raise ValueError("Cuff extends beyond the rounded distal half")
    mid, low = barrel(centers[closing], axes[closing], radius)
    sure, possible = planar_bounds(centers[closing], axes[closing], radius, width, end)
    # A wider bounding rectangle encloses the entire nominal planar sock.
    _, envelope = planar_bounds(centers[closing], axes[closing], radius, 2.*width, length)
    nose = []
    for k, key in enumerate(("inboard", "outboard")):
        upright = tcp[closing, 2]-29.
        nose.append(dict(
            pad=key, midpoint_min_mm=float(mid[:, k].min()), midpoint_max_mm=float(mid[:, k].max()),
            lowest_min_mm=float(low[:, k].min()), lowest_max_mm=float(low[:, k].max()),
            max_axis_rise_mm=float(2.*(mid[:, k]-low[:, k]).max()),
            max_upright_error_mm=float(np.max(np.abs(low[:, k]-upright))),
            best_cuff_witness_mm=float(sure[:, k].max()), best_cuff_upper_mm=float(possible[:, k].max()),
            best_sock_upper_mm=float(envelope[:, k].max()),
            certain_overlap_ticks=int((sure[:, k] > 1.e-7).sum()),
            possible_overlap_ticks=int((possible[:, k] >= -1.e-7).sum())))
    values = []
    for threshold in (8., 4., 0.):
        picks = np.flatnonzero((ticks >= grip) & (ticks <= stop) & (gap <= threshold))
        if not len(picks):
            values.append(dict(threshold_mm=threshold, reached=False))
            continue
        j = int(picks[0])
        _, heights = barrel(centers[j], axes[j], radius)
        values.append(dict(threshold_mm=threshold, reached=True, at_s=float(t[j]), gap_mm=float(gap[j]),
                           centers_x_mm=centers[j, :, 0].tolist(), low_mm=heights.tolist(),
                           normal_N=load[j].tolist()))
    # Preserve material identity. The checkpoint stores offsets from the TCP
    # on the first Lift tick, not the contact center or a moving nearest ID.
    n = stack.strata[-1][0]
    source = arrays["w_before"][-n:]
    ids, offsets = meta["task"]["patches"]["0"]
    ids, offsets = np.asarray(ids), np.asarray(offsets)
    if (ids.ndim != 1 or len(np.unique(ids)) != len(ids) or ids.min() < 0 or ids.max() >= n
            or np.max(np.linalg.norm(offsets+[0., 0., .025], axis=1)) > .0180001):
        raise ValueError("Unexpected lifted patch")
    j0, j1 = before-ticks[0], lift-ticks[0]
    a = local(source[ids])
    b = local(replayed["tcp"][j1]+offsets)
    motion = patch_motion(a, b, centers[j0], centers[j1])
    motion.update(initial_midsurface_range_mm=[float(a[:, 2].min()), float(a[:, 2].max())],
                  min_initial_x_mm=float(a[:, 0].min()), max_initial_x_mm=float(a[:, 0].max()),
                  initial_span_mm=float(np.ptp(a[:, 1])), before_s=before*dt, lift_s=lift*dt)
    return dict(
        radius_mm=radius, opening_samples=values, closing_samples=int(closing.sum()), nose=nose,
        pre_touch=window(ticks < start), touch_to_first_pad=forces, final_120_ms=high, acquisition_200Hz=fraction,
        material=motion, signatures=classify(motion, forces, high),
        original_lower=dict(peak_N=public["lower_peak_N"], lift_mm=public["lower_lift_mm"],
                            drag_mm=public["lower_drag_mm"]), original_events=row["events"])


class Guard:
    """Supervise only this process. Read the package sensor by name."""
    def __init__(self):
        from cx import thermal
        self.thermal = thermal
        self.paths = thermal.sensors()
        self.high = 0.
        self.paused = 0.
        self.start = time.monotonic()
        self.check()

    def check(self):
        temp = self.thermal.read(self.paths)
        self.high = max(temp, self.high)
        if self.thermal.throttled(False, temp):
            start = time.monotonic()
            while self.thermal.throttled(True, temp):
                if time.monotonic()-start > 120.:
                    raise RuntimeError("Package temperature failed to recover")
                time.sleep(.2)
                temp = self.thermal.read(self.paths)
                self.high = max(temp, self.high)
            self.paused += time.monotonic()-start
        if time.monotonic()-self.start > 300.:
            raise TimeoutError("Five-minute wall limit per case")


def run(case, folder, out):
    if (os.environ.get("CUDA_VISIBLE_DEVICES") != "" or os.environ.get("MUJOCO_GL") != "disable"
            or os.environ.get("OPENBLAS_NUM_THREADS") != "1" or os.environ.get("OMP_NUM_THREADS") != "1"
            or len(os.sched_getaffinity(0)) != 1 or "warp" in sys.modules):
        raise RuntimeError("Use a single CPU core with CUDA and rendering disabled")
    import mujoco as mj
    if mj.__version__ != "4.1.0":
        raise RuntimeError("Require the original MuJoCo 4.1.0")
    subprocess.run(["git", "diff", "--quiet", CHECKPOINT, "--", "robot"], check=True)
    out.mkdir(exist_ok=False, parents=True)
    name = CASES["pilelift"][case]
    header = dict(batch=BATCH, case=case, id=name, checkpoint=CHECKPOINT,
                  revision=subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip(),
                  source_sha256={k: digest((HERE/k).read_bytes()) for k in
                                 ("reaction.py", "transport.py", "access.py", "protocol05.md")},
                  thermal_sha256=digest((HERE.parent/"cx/thermal.py").read_bytes()),
                  python=platform.python_version(), numpy=np.__version__, mujoco=mj.__version__,
                  utc=datetime.now(timezone.utc).isoformat(), cpu_workers=1, gpu=False)
    save(out/"started.json", header)
    try:
        guard = Guard()
        row, shard = public_row(name)
        meta, arrays, hashes = journal(folder, row)
        header.update(shard_sha256=shard, original_revision=row["revision"], journal=hashes)
        data, tests, p, stack = replay(row, meta, arrays["journal"], guard.check)
        header.update(replay=tests)
        raw = out/"positions.npz"
        with raw.open("xb") as file:
            np.savez(file, **data)
        header.update(local_sha256=digest(raw.read_bytes()))
        guard.check()
        if tests["passed"]:
            header.update(analysis=summarize(row, meta, arrays, data, tests, p, stack))
        guard.check()
        header.update(status="complete" if tests["passed"] else "mismatch",
                      peak_package_C=guard.high, paused_s=guard.paused, wall_s=time.monotonic()-guard.start,
                      peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        save(out/f"{BATCH}_{case}.json", header)
        print(name, header["status"], round(header["wall_s"], 3), "s", flush=True)
        return 0 if tests["passed"] else 1
    except BaseException as exc:
        save(out/"failure.json", dict(**header, error=type(exc).__name__))
        raise


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--case", type=int, choices=(0, 1), required=True)
    ap.add_argument("--progress", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    raise SystemExit(run(args.case, args.progress, args.out))


if __name__ == "__main__":
    main()
