"""What a first build gets wrong, applied to the simulated robot and never told to a controller.

The numbers and random streams are those of the owner's ``error_injection.py``, read from it. One hidden seed
per request picks the direction of the offset and the joint-zero errors, so all conditions of a request push the
same way and can be compared in pairs.

Position and height errors mean: the WHOLE scene sits somewhere else relative to the robot than the controller
believes. The room description alone cannot say that. It has no lateral origin, so ``error_injection.world_of``
moves the article, its canisters and the fixtures drawn around it, but not the worktop, side returns, partitions or
overhead cabinet. Those are moved here, in ``builder``. Only the floor stays, because the robot stands on it.
A camera controller takes its picture before the shift: for it the offset is a camera-to-arm calibration error and
its own errors of seeing come on top. ``*_seen`` leaves the offset out, so that seeing is the only source.
"""
from dataclasses import asdict, dataclass, replace
import hashlib
from xml.etree import ElementTree as ET

import numpy as np

from . import error_injection as owner


@dataclass(frozen=True)
class Condition:
    name: str
    pos_mm: float = 0.          # horizontal offset of the scene, one random direction per request
    low_mm: float = 0.          # hands lower than believed; negative: higher
    zero_mrad: float = 0.       # rotary joint zeros, uniform within +-
    play_mrad: float = 0.       # rotary output play
    mu_scale: float = 1.        # true object friction over believed friction
    turned: bool = False        # the offset has another cause: not a camera that stands elsewhere but one that is turned. Only a controller that takes a further frame can tell, plant/frames.py

    def record(self):
        """``turned`` stands there only where it is so: records from before 30 December 2026 don't have it."""
        out = asdict(self)
        return out if self.turned else {k: v for k, v in out.items() if k != "turned"}


def _owner(name, p):
    return Condition(name, p.get("pos", 0), p.get("sag", 0), p.get("zero", 0), p.get("play", 0), p.get("mu", 1.))


CONDITIONS = {n: _owner(n, owner.CONDITIONS[k]) for n, k in
              (("none", "base"), ("tuned", "tuned"), ("mid", "mid"), ("firstbuild", "firstbuild"))}
for _n in ("tuned", "mid", "firstbuild"):
    CONDITIONS[_n + "_seen"] = _owner(_n + "_seen", {k: v for k, v in owner.CONDITIONS[_n].items() if k not in ("pos", "sag")})
for _z in (*range(-6, 0), *range(1, 7)):         # a height error alone: hands so many mm lower than believed
    CONDITIONS[f"low{_z:+d}"] = Condition(f"low{_z:+d}", low_mm=float(_z))
MAIN = ("none", "tuned", "mid", "firstbuild")
DECOY = Condition("decoy", 7.1, 4.3, 3.7, 11., .83)      # shares no figure with a real one; score/leaks.py compares against it
# Every named condition puts the hands too low. These two put them as much too high, with everything else as in mid and firstbuild. They
# are for tests of a controller; no headline uses them and MAIN does not name them.
CONDITIONS.update({f"{n}-high": replace(CONDITIONS[n], name=f"{n}-high", low_mm=-CONDITIONS[n].low_mm) for n in ("mid", "firstbuild")})

# Rougher or simpler than the named ones, to see where a controller breaks. Nobody quotes them as a headline and MAIN does not name them.
# What is wrong in each, and nothing else; the directions and joint-zero errors are drawn from the same hidden seed as in firstbuild:
#   rough       the scene 15 mm sideways and the hands 9 mm too low (firstbuild: 10 and 6), joint zeros within 5 mrad, 15 mrad of play, the friction of the article 0.7
#               of what is believed
#   rough-high  the same with the hands 9 mm too high
#   slippery    firstbuild with the friction of the article 0.5 of what is believed, not 0.7: half, not half of 0.7. The article's friction holds for its contacts with
#               the pads and with walls and cabinets. Worktop, draining board, basin and rack have their own, which stays
#   side        the scene 10 mm sideways, and no other error
#   low, high   the hands 6 mm too low or too high, and no other error. The same as low+6 and low-6, by a name that says so
CONDITIONS.update({c.name: c for c in (replace(CONDITIONS["firstbuild"], name="rough", pos_mm=15., low_mm=9.),
                                       replace(CONDITIONS["firstbuild"], name="rough-high", pos_mm=15., low_mm=-9.),
                                       replace(CONDITIONS["firstbuild"], name="slippery", mu_scale=.5),
                                       Condition("side", pos_mm=CONDITIONS["firstbuild"].pos_mm),
                                       Condition("low", low_mm=CONDITIONS["firstbuild"].low_mm),
                                       Condition("high", low_mm=-CONDITIONS["firstbuild"].low_mm))})

# mid and firstbuild once more with a camera that is turned, not shifted (lead's decision, 30 December 2026). In no headline: they stand beside every count of a controller that looks a second time. The injected scene,
# the joints, the friction and all hidden draws are those of mid and firstbuild, and so is every run of a controller that takes no further frame (tests/test_frames.py)
CONDITIONS.update({f"{n}-turned": replace(CONDITIONS[n], name=f"{n}-turned", turned=True) for n in ("mid", "firstbuild")})


def hidden(salt, request, stream):
    """Seed of one hidden random stream. The salt is held by the runner; see score/leaks.py for the check."""
    text = f"{salt}|{request['set']}|{request['index']}|{stream}"
    return int.from_bytes(hashlib.sha256(text.encode()).digest()[:4], "big")


@dataclass(frozen=True)
class Errors:
    """Everything that is wrong in one run. For the simulated robot and the leak check only."""
    condition: Condition
    seed: int

    @property
    def angle(self):
        return float(np.random.default_rng([self.seed, 777]).uniform(0, 2 * np.pi))

    @property
    def shift(self):
        e = self.condition.pos_mm * 1e-3
        return np.array([e * np.cos(self.angle), e * np.sin(self.angle), self.condition.low_mm * 1e-3])

    @property
    def unit(self):
        """The joint-zero errors before they are scaled: the same in all conditions."""
        return np.random.default_rng([self.seed, 4242]).uniform(-1., 1., 12)

    @property
    def zero(self):
        return self.unit * self.condition.zero_mrad * 1e-3

    @property
    def play(self):
        return self.condition.play_mrad * 1e-3 if self.condition.play_mrad else None

    def world(self, room):
        """True room for a believed one, as a description. ``builder`` moves what this leaves behind."""
        c = self.condition
        return owner.world_of(room, dict(pos=c.pos_mm, sag=c.low_mm, mu=c.mu_scale), self.seed)[0]


def _places(room):
    from robot import home_room
    text = "<r>" + home_room.room(room) + home_room.furnishing(room) + "</r>"
    return {g.get("name"): np.fromstring(g.get("fromto") or g.get("pos"), sep=" ").reshape(-1, 3).mean(axis=0)
            for g in ET.fromstring(text)}


def fixtures(room):
    return set(_places(room))


def left_behind(room, world):
    """{fixed geom: axes on which the description did not move it}. A geom that stretches counts as moved: the
    foot of the worktop case, and the rear end of the floor edges 1.2 m behind the robot, stay where they are."""
    a, b = _places(room), _places(world)
    return {n: np.abs(b[n] - a[n]) < 1e-9 for n in b}


def builder(errors, room, world):
    """What ``rig.g7.G7Robot(build=...)`` takes for this run: a model of ``world`` with the whole scene shifted, not only
    the article. It is handed to the one robot that needs it. No module is patched, so a copy of the scene that anybody
    else builds meanwhile, a planning copy of a controller for example, shows the believed room."""
    from fable import hardware
    shift = errors.shift
    if not shift.any():
        return hardware.build
    still = left_behind(room, world)

    def build(c, plan):
        b, _, _, xml, p = hardware.build(c, plan)
        return (b, *_shifted(b, xml, still, shift), p)
    return build


def _shifted(b, xml, still, shift):
    import mujoco as mj
    from robot.machine import vec
    doc = ET.fromstring(xml)
    for g in doc.find("worldbody").findall("geom"):
        if g.get("name") in still:
            key = "fromto" if g.get("fromto") else "pos"
            place = np.array(g.get(key).split(), dtype=float).reshape(-1, 3) + shift * still[g.get("name")]
            g.set(key, vec(place.ravel()))
    xml = ET.tostring(doc, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    v = mj.MjData(m)
    for joint, q in b.start.items():                    # initial state as in robot.machine.Build.create
        v.joint(joint).qpos[0] = q
        if joint in b.names and not (b.wrist_clock and joint in b.wrist_tuning):
            v.actuator(joint).ctrl[0] = q
    mj.mj_forward(m, v)
    return m, v, xml
