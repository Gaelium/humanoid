"""Controlled foreground substitutions and scoring on a previously recorded plate path."""
from dataclasses import dataclass
from math import hypot
import json
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from robot import home_domain, home_view
from . import motion_frames as prior, motionbench, optics, raybench, refresh, selfview, study

# Relative horizontal position and total height in metres. Same 58 mm diameter.
INSERTS = {"can": (0., -.210, .124), "front": (-.090, -.210, .124),
           "side": (0., -.290, .124), "outer": (0., -.420, .124), "low": (0., -.290, .016)}
TALL = tuple(k for k in INSERTS if k != "low")
PROFILES = ("nominal", "drift")
FULL = ("moving", "frozen", "outage", *INSERTS, "removed")


def jobs(phase):
    anchors = {j: (p, verify) for p, j, verify in prior.indices(phase).values()}
    result = {}
    for profile in PROFILES:
        for p in prior.PHASES:
            indices, = np.nonzero(phase == p)
            for k in indices[1:]:
                j = int(k)
                if profile == "nominal" or j in anchors:
                    result[f"{profile}/{p}/{j:03}"] = (profile, p, j, j in anchors,
                                                     anchors.get(j, (p, False))[1])
    return result


def load():
    info, streams, fixture = prior.load()
    original = json.loads((study.ROOT/"cxsense/cxmotion01.json").read_bytes())
    data = (motionbench.DIRECTORY/"rows.jsonl").read_bytes()
    if original["rows_sha256"] != study.digest(data) or original["spec"]["source"] != info:
        raise ValueError("Different motion evidence or camera input")
    rows = list(map(json.loads, data.splitlines()))
    if [(r["phase"], r["index"], r["sentinel"]) for r in rows] != list(prior.indices(streams["phase"]).values()):
        raise ValueError("Changed motion observations")
    return dict(info, motion=original["rows_sha256"]), streams, fixture, {r["index"]: r for r in rows}


def perturb(case, key):
    """Hold other physical geometry fixed. Only one extra static object per exposure."""
    world = home_view.environment(case)
    scene = refresh.perturb(world, "can")
    dx, dy, height = INSERTS[key]
    neighbors = scene["neighbors"][:-1]
    if (any(hypot(x-dx, y-dy) <= .058 for x, y, _ in neighbors)
            or hypot(dx, dy) <= .51*max(world["dims"][:2])+.029):
        raise ValueError("Unsupported insertion position")
    scene["neighbors"] = [*neighbors, [dx, dy, 0.]]
    if min(home_domain.support(scene)) <= 0:
        raise ValueError("Inserted object extends beyond the surface")
    _, m, v, xml = home_view.initial(case, scene)
    name = "neighbor"+str(world["clutter"])
    if height != .124:
        doc = ET.fromstring(xml)
        shape = doc.find(f".//geom[@name='{name}']")
        x, y, _ = shape.get("pos").split()
        shape.set("pos", f"{x} {y} {world['z']+.5*height:.10g}")
        shape.set("size", f".029 {.5*height:.10g}")
        xml = ET.tostring(doc, encoding="unicode")
        m = mj.MjModel.from_xml_string(xml)
        v = mj.MjData(m)
    return m, v, m.geom(name).id, study.digest(xml.encode())


def clearance(model, state, geom_id):
    """Minimum signed distance to visible or collision robot geometry, capped at 120 mm."""
    mask = model.body_rootid[model.geom_bodyid] == model.body("base").id
    ids = np.flatnonzero(mask)
    near = min(mj.mj_geomDistance(model, state, geom_id, int(g), .120, None) for g in ids)
    contacts = [float(c.dist) for c in state.contact if geom_id in c.geom]
    return float(1000.*min([near, *contacts]))


def picture(sensor, distance, seed, index, profile):
    if profile == "nominal":
        return prior.frame(sensor, distance, seed, index)
    if profile != "drift":
        raise ValueError("Unknown optical profile")
    # Keep exactly the same per-pixel normal and uniform draws as nominal.
    rng = np.random.default_rng([seed, index, 20071])
    z = distance*sensor.cos
    mask = (z > .28) & (z < 3.) & (rng.random(len(z)) > sensor.drop)
    noise = rng.normal(size=len(z))*sensor.noise*(.5+.5*z*z)
    image = np.zeros((sensor.cam.height, sensor.cam.width), np.uint16)
    image.ravel()[mask] = np.rint(1000.*(1.005*z[mask]+noise[mask]))
    return optics.Frame(sensor.cam, image)


@dataclass
class Observations:
    first: selfview.Packet
    last: selfview.Packet
    ms: int
    frames: dict
    events: dict
    controls: dict
    cast_ns: dict

    def input(self, condition):
        a, b = ("removed", "moving") if condition == "removed" else ("prior", condition)
        return selfview.Input(self.frames[a], self.frames[b], self.first, self.last, self.ms)

    def audit(self):
        result = {}
        for key, (labels, idx, gap) in self.events.items():
            unperturbed = "prior" if key == "removed" else "moving"
            info = prior.score(labels, self.frames[unperturbed], self.frames[key], idx)
            result[key] = dict(info, clearance_mm=gap, valid=gap > 1., near=1. < gap <= 30.)
        return result


class Scene(prior.Scene):
    def __init__(self, renderer, streams, fixture):
        super().__init__(renderer, streams, fixture)
        case, = refresh.jobs()[prior.CASE]
        self.models = {key: perturb(case, key) for key in INSERTS}
        if self.models["can"][3] != self.variant:
            raise ValueError("Changed original insertion")
        for m, v, _, _ in self.models.values():
            if m.nq != self.m.nq or m.nu != self.m.nu or m.nv != self.m.nv or m.ngeom != self.m.ngeom+1:
                raise ValueError("Physical mechanism changed")
            if any(self.m.joint(i).name != m.joint(i).name for i in range(self.m.njnt)):
                raise ValueError("Changed joint order")
        self.rays = {"nominal": self.sensor.vec,
                     "drift": Rotation.from_euler("xyz", [.10, .25, -.12], degrees=True).apply(self.sensor.vec)}

    def observe(self, profile, index, anchor, sentinel):
        frames, events, controls, cast_ns = {}, {}, {}, {}
        prior.pose(self.m, self.v, self.streams, index-2)
        first = prior.packet(self.feedback, index-2)
        keys = ("prior", "moving", *INSERTS, "removed") if anchor else ("prior", "moving")
        for name in keys:
            key = "can" if name == "removed" else name
            j = index-1 if name in ("prior", "removed") else index
            if key in INSERTS:
                m, v, id_, _ = self.models[key]
            else:
                m, v = self.m, self.v
            prior.pose(m, v, self.streams, j)
            if name == "prior":
                last = prior.packet(self.feedback, j)
            base = v.body("base")
            rot = base.xmat.reshape(3, 3)
            eye = base.xpos+rot@self.sensor.origin
            rays = np.ascontiguousarray(self.rays[profile]@rot.T)
            args = (m, v, eye, rays)
            result, cast_ns[name] = raybench.timed(self.renderer.cast, *args)
            result.check(len(rays), m.ngeom)
            frames[name] = picture(self.sensor, result.distance, self.seed, j, profile)
            if anchor and name == "prior":
                frames["frozen"] = picture(self.sensor, result.distance, self.seed, index, profile)
                frames["outage"] = optics.Frame(self.sensor.cam, np.zeros_like(frames[name].image))
            if key in INSERTS:
                events[name] = result.geometry, id_, clearance(m, v, id_)
            if sentinel:
                control = raybench.cpu_cast(*args)
                article = m.body_rootid[m.geom_bodyid] == m.body("article").id
                host = picture(self.sensor, control.distance, self.seed, j, profile)
                controls[name] = dict(raybench.compare(self.sensor, article, control, result),
                                      equal=host.digest == frames[name].digest)
        return Observations(first, last, index*selfview.FRAME_MS, frames, events, controls, cast_ns)
