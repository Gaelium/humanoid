"""Matched G3 pile configurations. Native MuJoCo setup uses no device or shell."""
from dataclasses import asdict, dataclass
import json
import subprocess
from types import SimpleNamespace

import numpy as np

from robot import ledger
from robot.shell_resume import plain, signature

from .access import CASES, CHECKPOINT, HERE, baseline, digest
from .material_sites import Sites, contact_sites
from .moving import Probe, Skin, target_rows
from .reaction import public_row

BATCH = "cxcloth09"
ROOT = HERE.parent
BASE = ROOT/".local"/"cxcloth"/BATCH
FOCUS = .056
ACTIVATE, BEGIN, GRIP, LIFT, STEPS = 37519, 38200, 40800, 47200, 71720
DT, SUBSTEPS, SAMPLE, BLOCK, MOVIE = .00025, 60, 20, 200, 160


@dataclass(frozen=True)
class Cell:
    end: int
    rule: str
    aim_mm: float
    deeper_mm: float


CELLS = {
    which+str(r): Cell(r, "nodes" if which == "nodes" else "stagger12",
                       r+3.5 if which in ("aim", "both") else 1.,
                       .25 if which in ("deep", "both") else 0.)
    for r in (2, 8) for which in ("nodes", "stagger", "aim", "deep", "both")
}


def serial(data):
    return json.loads(json.dumps(data, default=plain, allow_nan=False))


def fingerprint(data):
    return digest(ledger.canonical(serial(data)).encode())


def stack_identity():
    """Check installed native, shell and source versions against committed evidence."""
    frozen = json.loads(baseline("evidence/configs/pilelift.json"))
    runtime = ledger.environment({"runtime": "accelerated"})
    if runtime != frozen["environment"]:
        raise ValueError("Require the original accelerated environment including native MuJoCo 4.1")
    subprocess.run(["git", "diff", "--quiet", CHECKPOINT, "--", "robot", "native"], check=True)
    sources = ["access.py", "cuff.py", "transport.py", "reaction.py", "moving.py", "material_sites.py",
               "coupled_setup.py", "coupled_log.py", "coupled_study.py", "kernel_control.py", "protocol09.md"]
    return dict(batch=BATCH, checkpoint=CHECKPOINT, runtime=runtime,
                historical_sha256=frozen["code_sha256"], robot_sha256=ledger.code_hash(),
                source_sha256={name: digest((HERE/name).read_bytes()) for name in sources})


def split_sites(sites, first):
    """Keep integrated points on exactly one article and preserve global order."""
    mask = sites.ids >= first
    keep = mask.all(axis=1)
    if np.any(keep != mask.any(axis=1)) or not keep.any() or keep.all():
        raise ValueError("Cross-article or missing pressure sites")
    return Sites(sites.ids[keep]-first, sites.bary[keep], sites.area[keep])


def weights(g, sheets, rule):
    first = sum(len(s.vertices) for s in sheets[:-1])
    sites = contact_sites(g, rule, first, FOCUS)
    top = split_sites(sites, first)
    # Integral of every basis function, not just the total contact area.
    lump = np.bincount(sites.ids.ravel(), (sites.area[:, None]*sites.bary).ravel(),
                       minlength=len(g.vertices))
    np.testing.assert_allclose(lump, g.area*g.mass_fraction, rtol=2.e-12, atol=1.e-18)
    count = (41883, 4429) if rule == "nodes" else (48153, 10699)
    if (len(sites.ids), len(top.ids)) != count:
        raise ValueError("Unexpected pressure site count")
    return sites, top


def term_count(g, c, count, tips):
    """Same bound as robot.reduction.check_terms, checked again at device upload."""
    v = len(g.vertices)
    e = len(g.edges)
    terms = 3*len(g.triangles)+4*e+9*v+e*c["ee"]+3*count*tips
    if not 0 < terms < 2**23:
        raise ValueError("Fixed accumulation population bound exceeded")
    return terms


def stencil_record(g, c, sites, top):
    arrays = dict(ids=sites.ids.astype("<i4"), weights=sites.bary.astype("<f4"),
                  area=sites.area.astype("<f4"))
    return dict(sites=len(sites.ids), top_sites=len(top.ids), width_mm=FOCUS*1.e3,
                sites_sha256=signature(arrays), terms=term_count(g, c, len(sites.ids), 2))


def build(name):
    """Rebuild the unmodified room, stack, and mobile machine before any path change."""
    import mujoco as mj
    from robot import coupled_room as model, laundry_room as room, home
    from robot.home_transfer import faults
    if mj.__version__ != "4.1.0":
        raise ValueError("Wrong native MuJoCo version")
    cell = CELLS[name]
    row, shard = public_row(CASES["pilelift"][int(cell.end == 8)])
    c, metrics = row["initial"], row["metrics"]
    z, p, info = room.prepare(c)
    if (not info["executed"] or info["room_sha256"] != metrics["room_sha256"]
            or z["grasp"] != "a" or c["device"] != "cuda:0" or c["refit"] != 10
            or c["ee"] != 128 or c["vf"] != 128 or c["accumulation"] != "fixed"
            or c["dt"] != DT or c["substeps"] != SUBSTEPS or c["face_mu"] != .78
            or c["layer_mu"] != .35 or c["stiffness"] != 5.e7 or c["damping"] != .35
            or p.gap != .036 or p.effort != 2.3 or c.get("half_fold")):
        raise ValueError("Changed original program")
    stack, g, x, origin, sheets = model.pile(z, c["focus_mm"])
    top = stack.layers[-1]
    if (g.hash() != metrics["mesh_sha256"] or [a.hash() for a in sheets] != metrics["sheet_sha256"]
            or len(g.vertices) != 10644 or top["thickness"] != .004):
        raise ValueError("Changed initial stack")
    rows = np.array(p.rows)
    changed = target_rows(rows, p.names, top["yaw"], cell.aim_mm, cell.deeper_mm)
    if cell.aim_mm == 1. and not cell.deeper_mm:
        np.testing.assert_array_equal(changed, rows)
    else:
        p.rows = changed.tolist()
        p.poses = changed[-1, 2:].reshape(2, 6).copy()
        p.finish()
        info.update(program=p.check, executed=not faults(p), changed_reference_flags=faults(p))
    activate = max(0, int((p.path.t[p.names.index("Descend")]-.16)/DT))
    times = [round(p.path.t[p.names.index(k)]/DT) for k in ("Grip", "Lift")]
    if (activate != ACTIVATE or times != [GRIP, LIFT] or round(p.duration/DT) != STEPS
            or p.names[p.names.index("Lift")-1] != "Grip"):
        raise ValueError("Unexpected phase clocks")
    b, m, v, xml = model.rigid(z, p)
    arm = model.Interface(m, v, z, origin)
    arm.measure()
    config = dict(c, task="pinch", dt=DT/SUBSTEPS, radius=.5*stack.thickness,
                  density=float(stack.mass/g.area), ramp_s=.01, strata=stack.strata)
    assets = [digest(xml.encode()), g.hash(), stack.__dict__, config, arm.keys, arm.profile.tolist()]
    if (fingerprint(assets) != row["assets_sha256"] or home.state_hash(v) != metrics["initial_sha256"]
            or arm.n != 2 or b.dt != DT or arm.keys != ["al", "ar"]):
        raise ValueError("Changed mobile machine, hands, metadata or reset state")
    sites, sensor = weights(g, sheets, cell.rule)
    record = dict(cell=name, inputs=asdict(cell), reference=row["id"], shard_sha256=shard,
                  assets_sha256=row["assets_sha256"], mesh_sha256=g.hash(),
                  room_sha256=info["room_sha256"], original_revision=row["revision"],
                  xyzt_sha256=signature(dict(x=x, origin=origin, rows=changed)),
                  program=serial(p.check), reference_faults=faults(p),
                  **stencil_record(g, c, sites, sensor))
    return SimpleNamespace(name=name, cell=cell, row=row, c=c, z=z, p=p, info=info, stack=stack, g=g,
                           x=x, origin=origin, sheets=sheets, b=b, m=m, v=v, arm=arm, config=config,
                           sites=sites, sensor=sensor, record=record)


def observer(a):
    """Reuse cxcloth05's passive probe with the actual material stencil for each cell."""
    top = a.stack.layers[-1]
    skin = Skin(.001*a.cell.end, a.stack.strata[-1][2], a.c["stiffness"], a.c["damping"])
    probe = Probe(a.sheets[-1], top["size"][0], top["yaw"], skin)
    if a.cell.rule == "nodes":
        for original, new in zip((probe.ids, probe.weights, probe.area), a.sensor, strict=True):
            np.testing.assert_allclose(original, new, rtol=1.e-13, atol=1.e-18)
    probe.ids, probe.weights, probe.area = a.sensor
    return probe


def omitted_vertices(sheet):
    """Every vertex on any face left at the lower hand quadrature order."""
    x = sheet.vertices[:, 0]
    mask = x[sheet.triangles].min(axis=1) >= x.min()+FOCUS
    if mask.all() or not mask.any():
        raise ValueError("No local boundary to test")
    return np.unique(sheet.triangles[mask])


def margin_mm(x, packet):
    """Lower bound on separation from the omitted faces at an observation.

    All omitted vertices must lie strictly outside one plane of the padded
    box. A negative value only means that this sufficient test is inconclusive.
    """
    gap = []
    for pose in packet:
        q = (x-pose[0])@pose[1:4].T
        separation = np.maximum(q.min(axis=0), -q.max(axis=0))-[.010, .054, .031]
        gap.append(float(1.e3*separation.max()))
    return min(gap)


def device_hand(a, shell):
    import warp as wp
    from robot import reduction
    from robot.coupling import Exchange
    hand = Exchange(a.config, shell, a.arm)
    n = len(a.sites.ids)
    if reduction.check_terms(a.g, a.config, n, a.arm.n) != a.record["terms"]:
        raise ValueError("Reduction mismatch")
    if a.cell.rule != "nodes":
        hand.ids = wp.array(a.sites.ids, dtype=wp.vec3i)
        hand.weights = wp.array(a.sites.bary, dtype=wp.vec3)
        hand.area = wp.array(a.sites.area, dtype=float)
        hand.memory = wp.zeros((n, a.arm.n), dtype=wp.vec3)
        hand.reset(shell)
    loaded = dict(ids=hand.ids.numpy(), weights=hand.weights.numpy(), area=hand.area.numpy())
    if (signature(loaded) != a.record["sites_sha256"]
            or hand.memory.shape != (n, a.arm.n)):
        raise ValueError("Device site upload differs from CPU definition")
    return hand
