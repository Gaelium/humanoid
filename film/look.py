"""A second model for the eye: what the simulation knows as boxes is drawn with the shapes of the parts that will be printed.

The simulated hand of package 5 is ten boxes and four cylinders for the two hands together. The model that is made here has every other shape of the simulated one, in the same
place, and in place of those boxes the parts of hardware/hand/cad.py (film/parts.py writes them). Nothing can touch anything in it and nothing moves by itself:
it takes the place of every body from the simulated model. Only the picture changes, never a run and never a verdict.
"""
from functools import lru_cache
import hashlib
import json
import re

import mujoco as mj
import numpy as np

from . import ROOT, SIM

PARTS = SIM / "parts"
HANDS = dict(cad_pair=dict(a="slim", b="broad"), cad_broad=dict(a="broad", b="broad"), cad_slim=dict(a="slim", b="slim"))      # name of a hand: its parts on the left and on the right arm
SIMPLE = "[ab](palm|carrier|guide|[lr](stem|pad|strip|nose))"          # the boxes that are left out where the parts are drawn
COLOURS = dict(servo=(.10, .11, .13), steel=(.74, .77, .80), tpu=(.96, .49, .09))
WEIGHT = "[ab](unit|extra)"         # boxes that only carry the weight of the drawn wrist (robot/package.py, fit_unit): nothing can touch them, and they stick out of the parts whose weight they are
SAID = "The hands are drawn in the shapes of the parts that will be printed. The simulation knows them as simple boxes"


@lru_cache(maxsize=1)
def listed():
    """The parts of film/parts.py, if they are those of the hand as it is committed, and unchanged."""
    if not (PARTS / "parts.json").is_file():
        raise SystemExit(f"No shapes of the printed hand in {PARTS}. film/parts.py says how to make them")
    said, now = json.loads((PARTS / "parts.json").read_text()), json.loads((ROOT / "hardware" / "hand" / "manifest.json").read_text())
    if any(said[k] != now[k] for k in ("params_sha256", "source_sha256")):
        raise SystemExit(f"{PARTS} holds the shapes of an older hand. film/parts.py says how to make them again")
    for name, z in (x for hand in said["hands"].values() for x in hand.items()):
        if hashlib.sha256((PARTS / name).read_bytes()).hexdigest() != z["sha256"]:
            raise SystemExit(f"{PARTS / name} was changed")
    return said["hands"]


def identity():
    """What the note of a film keeps about these shapes."""
    listed()
    return json.loads((ROOT / "hardware" / "hand" / "manifest.json").read_text())["source_sha256"]


def corners(name):
    """All corners of an STL file, in metres of the frame of the hand."""
    data = np.frombuffer((PARTS / name).read_bytes()[84:], dtype=np.dtype([("n", "<3f4"), ("p", "<(3,3)f4"), ("a", "<u2")]))
    return data["p"].astype(float) * 1e-3


def fits(m, tag, hand):
    """Do the parts lie where the simulated boxes are? Heel, toe and frame of the hand, within a millimetre: else the picture would show another hand than the run had."""
    wrong, ends = [], lambda name: np.array([m.geom(name).pos - m.geom(name).size, m.geom(name).pos + m.geom(name).size])
    for side in "lr":
        skin, box = corners(f"{hand}-{side}-tpu.stl").reshape(-1, 3), ends(f"{tag}{side}pad")
        wrong += [f"{tag}{side} heel"] * bool(np.abs([skin.min(0)[[0, 2]] - box[0][[0, 2]], skin.max(0)[[0, 2]] - box[1][[0, 2]]]).max() > 1e-3)
        toe, box = corners(f"{hand}-{side}tip-tpu.stl").reshape(-1, 3), ends(f"{tag}{side}strip")
        wrong += [f"{tag}{side} toe"] * bool(abs(toe[:, 0].max() - m.geom(f"{tag}{side}nose").pos[0] - m.geom(f"{tag}{side}nose").size[0]) > 1e-3 or np.abs([toe[:, 2].min() - box[0][2], toe[:, 2].max() - box[1][2]]).max() > 1e-3)
    return wrong


class Look:
    """The model for the eye. m: the simulated one, hands: a value of HANDS"""

    def __init__(self, m, hands):
        for tag, hand in hands.items():
            if wrong := fits(m, tag, hand):
                raise SystemExit(f"The printed parts are not where the simulated hand is: {', '.join(wrong)}")
        spec = mj.MjSpec()
        for n in range(m.ntex):
            spec.add_texture(name=f"t{n}", type=mj.mjtTexture(m.tex_type[n]), builtin=mj.mjtBuiltin.mjBUILTIN_FLAT, width=int(m.tex_width[n]), height=int(m.tex_height[n]), nchannel=int(m.tex_nchannel[n]))
        for n in range(m.nmat):
            z = spec.add_material(name=f"m{n}")
            if (on := int(m.mat_texid[n][mj.mjtTextureRole.mjTEXROLE_RGB])) >= 0:
                z.textures[mj.mjtTextureRole.mjTEXROLE_RGB] = f"t{on}"
        spec.add_material(name="printed", specular=.25, shininess=.35, rgba=[1, 1, 1, 1])
        spec.add_material(name="metal", specular=.8, shininess=.7, rgba=[1, 1, 1, 1])
        nodes = [spec.worldbody] + [spec.worldbody.add_body(name=f"at-{n}", mocap=True) for n in range(1, m.nbody)]
        for n in range(m.nlight):
            nodes[m.light_bodyid[n]].add_light(name=f"l{n}")
        for n in range(m.nmesh):
            v, f = (slice(a[n], a[n] + k[n]) for a, k in ((m.mesh_vertadr, m.mesh_vertnum), (m.mesh_faceadr, m.mesh_facenum)))
            spec.add_mesh(name=f"was-{n}", uservert=m.mesh_vert[v].astype(float).ravel().tolist(), userface=m.mesh_face[f].ravel().tolist(), inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        kept = [n for n in range(m.ngeom) if not (re.fullmatch(SIMPLE, m.geom(n).name) and m.geom(n).name[0] in hands)]
        for n in kept:
            kind = mj.mjtGeom(m.geom_type[n])
            more = dict(material=f"m{m.geom_matid[n]}") if m.geom_matid[n] >= 0 else {}
            if kind == mj.mjtGeom.mjGEOM_MESH:
                k = int(m.geom_dataid[n])                   # the compiler turned and moved the mesh into its own frame, and does so again
                nodes[m.geom_bodyid[n]].add_geom(name=f"{n}", type=kind, meshname=f"was-{k}", pos=m.geom_pos[n], quat=m.geom_quat[n], rgba=m.geom_rgba[n], contype=0, conaffinity=0, group=int(m.geom_group[n]), **more)
            else:
                nodes[m.geom_bodyid[n]].add_geom(name=f"{n}", type=kind, size=m.geom_size[n], pos=m.geom_pos[n], quat=m.geom_quat[n], rgba=m.geom_rgba[n], contype=0, conaffinity=0, group=int(m.geom_group[n]), **more)
        self.gears = []
        for tag, hand in hands.items():
            colour = m.geom(f"{tag}palm").rgba[:3]
            carrier = f"{tag}sled" if mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, f"{tag}sled") >= 0 else f"{tag}wrist"
            home = dict(palm=f"{tag}wrist", frame=carrier, l=f"{tag}lfinger", r=f"{tag}rfinger", ltip=f"{tag}ltip", rtip=f"{tag}rtip")
            gear = spec.worldbody.add_body(name=f"gear-{tag}", mocap=True)
            self.gears.append((f"gear-{tag}", m.body(carrier).id, m.joint(f"{tag}l").qposadr[0]))
            for name, z in listed()[hand].items():
                if name not in [x.name for x in spec.meshes]:
                    spec.add_mesh(name=name, file=str(PARTS / name), scale=[1e-3] * 3, inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL)
                lighter = .35 if z["body"] in ("l", "r", "ltip", "rtip", "pinion") else 0.          # so that the fingers stand out from the frame that they slide in
                rgb = COLOURS.get(z["look"]) or (1. - lighter) * colour + lighter
                node = gear if z["body"] == "pinion" else nodes[m.body(home[z["body"]]).id]
                node.add_geom(name=f"{tag}:{name}", type=mj.mjtGeom.mjGEOM_MESH, meshname=name, rgba=[*rgb, 1.], material="metal" if z["look"] == "steel" else "printed", contype=0, conaffinity=0)
        self.m = spec.compile()
        self.v, self.of = mj.MjData(self.m), m
        self.id = {n: self.m.geom(f"{n}").id for n in kept}             # number of a shape in the simulated model: its number here
        self.places = [(n, int(self.m.body_mocapid[self.m.body(f"at-{n}").id])) for n in range(1, m.nbody)]
        self.gears = [(int(self.m.body_mocapid[self.m.body(name).id]), body, at) for name, body, at in self.gears]
        self.same()

    def same(self):
        """Light, colours and haze of the simulated model."""
        a, b = self.of, self.m
        if a.ntex and a.tex_data.size == b.tex_data.size:
            b.tex_data[:] = a.tex_data
        for k in ("specular", "shininess", "reflectance", "rgba", "emission", "texrepeat", "texuniform"):
            getattr(b, "mat_" + k)[:a.nmat] = getattr(a, "mat_" + k)
        for k in ("pos", "dir", "pos0", "dir0", "poscom0", "castshadow", "attenuation", "cutoff", "exponent", "ambient", "diffuse", "specular", "active", "mode", "bulbradius"):
            getattr(b, "light_" + k)[:] = getattr(a, "light_" + k)
        for k in ("type", "directional"):
            if hasattr(a, "light_" + k):
                getattr(b, "light_" + k)[:] = getattr(a, "light_" + k)
        b.stat.extent, b.stat.center[:] = a.stat.extent, a.stat.center
        for part in ("global_", "quality", "headlight", "map", "scale", "rgba"):
            x, y = getattr(a.vis, part), getattr(b.vis, part)
            for k in (k for k in dir(x) if not k.startswith("_")):
                value = getattr(x, k)
                if isinstance(value, np.ndarray):
                    getattr(y, k)[:] = value
                elif isinstance(value, (int, float)):
                    setattr(y, k, value)

    def at(self, v):
        """Every body where the simulated one is. -> positions of this model"""
        from hardware.hand import params as P
        for body, k in self.places:
            self.v.mocap_pos[k], self.v.mocap_quat[k] = v.xpos[body], v.xquat[body]
        for k, body, joint in self.gears:                   # the gear turns with the racks of the fingers
            turn, quat = np.zeros(4), np.zeros(4)
            mj.mju_axisAngle2Quat(turn, np.array([1., 0., 0.]), -1e3 * v.qpos[joint] / P.R_PITCH)
            axis, moved = np.array([0., 1e-3 * P.AXIS_Y, 0.]), np.zeros(3)
            mj.mju_rotVecQuat(moved, axis, turn)
            mj.mju_mulQuat(quat, v.xquat[body], turn)
            self.v.mocap_pos[k], self.v.mocap_quat[k] = v.xpos[body] + v.xmat[body].reshape(3, 3) @ (axis - moved), quat
        mj.mj_kinematics(self.m, self.v)
        mj.mj_comPos(self.m, self.v)
        mj.mj_camlight(self.m, self.v)
        return self.v


def unseen(m):
    """Take the boxes of WEIGHT out of the picture, and out of the way of a camera that asks what it can see. The other boxes of that wrist are its size, and stay."""
    for n in range(m.ngeom):
        if re.fullmatch(WEIGHT, m.geom(n).name) and not m.geom_contype[n] and not m.geom_conaffinity[n]:
            m.geom_matid[n], m.geom_rgba[n, 3] = -1, 0.


def of(m, hand):
    """The look of a model whose hands have printed parts, else None."""
    return Look(m, HANDS[hand]) if hand in HANDS else None
