"""Scene for the floor-tool cycle: integrated robot, a storage wall, a rug seam, a chair leg, the tool.

World frame: the robot starts at the origin facing +x. The storage wall is the plane
``y = wall_y`` (the room is on the -y side). The rug covers ``x >= seam_x``. The tool is the
inherited model (``robot.floor.TOOLS``): only three things differ, all declared here:

* the neck has no forward stop by default (``stop`` = 1.35 rad instead of the assumed
  0.13 rad that let the inherited tool stand by itself), so the tool cannot free-stand;
* the four head skids carry a real Coulomb coefficient ``mu_head`` (inherited: 0.016 plus a
  speed-regularised drag that vanishes at rest and so cannot hold a leaning tool);
* the inherited regularised drag ``resistance`` is kept as an additional running load.
"""
import math

import mujoco as mj
import numpy as np

from robot import floor, home_motion as motion
from robot.home_layout import machine
from robot.machine import Build, DESIGNS, DARK, METAL, ORANGE

NECK = floor.NECK
POLE = 1.095                      # tube length of the inherited model
WALL_T = .06
LEG_R, LEG_H = .020, .45
# Grip stations along the tube (upper, lower). The stick keeps the inherited pair. The inherited mop
# pair (.97, .55) puts the finger tips of the upper hand into the wall the mop leans on, so the mop
# is held 0.15 m lower with the same 0.42 m spacing.
HANDS = {"stick": (.85, .43), "swiffer": (.82, .40)}
DOWN = {"stick": .002, "swiffer": .005}                  # inherited downward bias
DEFAULT = dict(tool="stick", seed=0, mode="M", wall_y=1.45, tool_x=.10, tool_d=.20, tool_yaw=0.,
               mu_head=.20, resistance=3., tire=.60, rise=.004, seam_x=1.45, patch_y=0., patch_w=.56,
               patch_l=.60, patch_before=.25, leg_side=1, leg_dx=.10, leg_gap=.030, stop=1.35, wall=True,
               leg=True, dt=.00025)


def request(**kw):
    q = dict(DEFAULT)
    q.update(kw)
    return q


def settings(q):
    """Machine options of the integrated household robot (``robot.home_layout.machine``)."""
    z = dict(machine(), mode=q["mode"], seed=q["seed"], task="floor", model="home")
    z.update(neutral=True, dt=q.get("dt", .00025), swing=True, design="outboard155", short_end="ab",
             low_return=True)
    return z


def shape(q):
    """Inherited tool constants with the per-request overrides (masses, diameter, tube friction)."""
    hm, sm, diameter, stiffness, damping, hx = floor.TOOLS[q["tool"]]
    return dict(head=q.get("head_kg", hm), pole=q.get("pole_kg", sm), diameter=q.get("diameter", diameter),
                stiffness=q.get("swivel", stiffness), damping=damping, hx=hx, mu=q.get("mu", .78),
                height=.014 if q["tool"] == "swiffer" else .022, skid=.009 if q["tool"] == "swiffer" else .019,
                half=(hx + .011, .12))


def patch(q):
    """Declared floor patch (x0, x1, y0, y1) straddling the rug seam."""
    x0 = q["seam_x"] - q["patch_before"]
    return x0, x0 + q["patch_l"], q["patch_y"] - .5 * q["patch_w"], q["patch_y"] + .5 * q["patch_w"]


def leg_xy(q):
    x0, x1, y0, y1 = patch(q)
    edge = y1 if q["leg_side"] > 0 else y0
    lane_edge = edge + q["leg_side"] * .02        # the outer lane overruns the patch edge by 20 mm
    return q["seam_x"] + q["leg_dx"], lane_edge + q["leg_side"] * (q["leg_gap"] + LEG_R)


def room_xml(q):
    parts = []
    if q["rise"] > 0:
        r = .5 * q["rise"]
        parts.append(f'<geom type="box" name="rug" pos="{q["seam_x"] + .60} {q["patch_y"]} {r}" size=".60 1 {r}" '
                     'rgba=".32 .49 .54 1" friction=".05 .001 .0001"/>')
    if q["wall"]:
        parts.append(f'<geom type="box" name="wall" pos="{q["tool_x"]} {q["wall_y"] + .5 * WALL_T} .65" '
                     f'size="1.0 {.5 * WALL_T} .65" rgba=".76 .78 .74 1"/>')
    if q["leg"]:
        x, y = leg_xy(q)
        z = q["rise"] + .5 * LEG_H
        parts.append(f'<geom type="cylinder" name="leg" pos="{x} {y} {z}" size="{LEG_R} {.5 * LEG_H}" '
                     'rgba=".53 .37 .23 1"/>')
    x0, x1, y0, y1 = patch(q)
    parts.append(f'<site name="patch" type="box" pos="{.5 * (x0 + x1)} {.5 * (y0 + y1)} .0005" '
                 f'size="{.5 * (x1 - x0)} {.5 * (y1 - y0)} .0005" rgba=".95 .85 .2 .25"/>')
    return "".join(parts)


def tool_xml(q):
    s = shape(q)
    hx, skid, height = s["hx"], s["skid"], s["height"]
    feet = "".join(f'<geom name="skid{i}" type="sphere" size="{skid}" pos="{sx * hx} {sy * .097} {skid - NECK}" '
                   f'mass=".001" priority="2" friction="{q["mu_head"]} .0001 .0001" rgba="{DARK}"/>'
                   for i, (sx, sy) in enumerate([(1, 1), (-1, 1), (1, -1), (-1, -1)]))
    stations = "".join(f'<site name="hold{i}" pos="0 0 {h}" size=".002"/>' for i, h in enumerate(HANDS[q["tool"]]))
    # Optional contact impedance of the tube (it has the higher priority, so it governs pad-tube
    # contact). Absent: the machine default (.94 .99 .001), as everywhere else on the robot.
    grip = f' solimp="{q["tube_solimp"]}"' if q.get("tube_solimp") else ""
    return f"""
      <body name="head" pos="{q['tool_x']} {q['wall_y'] - q['tool_d']} {NECK}">
        <freejoint name="floating"/>
        <geom name="shell" type="box" pos="0 0 {height + .007 - NECK}" size="{hx + .011} .12 {height}"
          mass="{s['head'] - .004}" rgba="{ORANGE}"/>
        {feet}
        <body name="pole">
          <joint name="swivel" type="hinge" axis="0 0 1" range="-1.2 1.2"
            stiffness="{s['stiffness']}" damping="{s['damping']}" frictionloss=".015"/>
          <joint name="tilt" axis="0 1 0" range="-1.35 {q['stop']}" damping=".09" frictionloss=".04"/>
          <geom name="tube" type="capsule" size="{s['diameter'] / 2}" fromto="0 0 0 0 0 {POLE}"
            mass="{s['pole']}" rgba="{METAL}" priority="3" condim="4" friction="{s['mu']} .004 .0001"{grip}/>
          {stations}
        </body>
      </body>"""


def lean_angle(q):
    """Tilt at which the tube end touches the wall for a head ``tool_d`` from it (wall-normal lean)."""
    r = .5 * shape(q)["diameter"]
    best = 0.
    for _ in range(40):
        best = math.asin(min(1., (q["tool_d"] - r * math.cos(best)) / POLE))
    return best


def place(m, v, q, tilt=None):
    """Put the tool head at its mark, yawed ``pi/2 + tool_yaw`` (facing the wall), pole tilted."""
    a = m.joint("floating").qposadr[0]
    yaw = .5 * math.pi + q["tool_yaw"]
    v.qpos[a:a + 3] = q["tool_x"], q["wall_y"] - q["tool_d"], NECK
    v.qpos[a + 3:a + 7] = math.cos(.5 * yaw), 0., 0., math.sin(.5 * yaw)
    v.qpos[m.joint("swivel").qposadr[0]] = 0.
    v.qpos[m.joint("tilt").qposadr[0]] = lean_angle(q) / max(.2, math.cos(q["tool_yaw"])) - .01 if tilt is None else tilt
    mj.mj_forward(m, v)


def tool_state(m, v):
    """Head pivot position, head yaw, pole direction, swivel and tilt of the tool."""
    head, pole = v.body("head"), v.body("pole")
    u = pole.xmat.reshape(3, 3)[:, 2].copy()
    return dict(pivot=head.xpos.copy(), yaw=math.atan2(head.xmat[3], head.xmat[0]), axis=u,
                heading=math.atan2(u[1], u[0]), lean=math.acos(min(1., u[2])),
                swivel=float(v.joint("swivel").qpos[0]), tilt=float(v.joint("tilt").qpos[0]),
                qpos=v.qpos[m.joint("floating").qposadr[0]:m.joint("floating").qposadr[0] + 9].copy())


def passive(q, seconds=8., dt=.001, tilt=None, record=None):
    """Tool and room without the robot: how the tool rests when nobody holds it.

    Returns the final state plus the speed of the tube end during the last 5 s (or the last half).
    The inherited regularised drag acts on the head as in ``robot.floor``."""
    b = Build(DESIGNS["outboard155"], dt)
    b.bodies.extend((room_xml(q), tool_xml(q)))
    m, v, _ = b.create()
    place(m, v, q, tilt)
    head, pole = v.body("head"), v.body("pole")
    index = m.joint("floating").dofadr[0]
    drag = v.xfrc_applied[head.id]
    n = round(seconds / dt)
    tail = n - round(min(5., .5 * seconds) / dt)
    peak = travel = 0.
    start = None
    tip = lambda: pole.xpos + POLE * pole.xmat.reshape(3, 3)[:, 2]
    for i in range(n):
        apply_drag(q, v, head, index, drag)
        mj.mj_step(m, v)
        if i == tail:
            start = (head.xpos.copy(), tip())
        if i > tail:
            peak = max(peak, float(np.linalg.norm(v.qvel[index:index + 3])))
        if record is not None and i % 20 == 0:
            record.append((i * dt, *head.xpos, float(v.joint("tilt").qpos[0])))
    out = tool_state(m, v)
    travel = max(float(np.linalg.norm(head.xpos - start[0])), float(np.linalg.norm(tip() - start[1])))
    touching = any({m.geom(a).name, m.geom(g).name} == {"tube", "wall"} for a, g in v.contact.geom) if q["wall"] else False
    out.update(peak_speed=peak, tail_travel=travel, on_wall=touching, top_z=float(tip()[2]),
               fallen=bool(tip()[2] < .6))
    return out


def apply_drag(q, v, head, index, drag):
    """Inherited running resistance: smooth opposing load, 72 % before the seam, 100 % on the rug.

    The load does not depend on the head pressure, so it must stop when the head leaves the
    floor. ``drag_gap`` is the height of the sole above the local surface up to which it acts:
    1.5 mm by default (the same band that counts as "on the floor" in the score). The first
    formal batches (fxfloor01, fxfloor02) ran with a 12 mm band above the rug height, which
    kept dragging a head carried 8 mm high over the seam and flipped the 0.32 kg mop head about
    its neck hinge (fxfloor01 mop rows)."""
    vx, vy = v.qvel[index:index + 2]
    x, _, z = head.xpos
    coef = .72 + .28 * min(1., max(0., .5 + (x - q["seam_x"]) / .08))
    load = q["resistance"] * coef / math.sqrt(vx * vx + vy * vy + .017 ** 2)
    surface = q["rise"] if q["rise"] and x + shape(q)["hx"] > q["seam_x"] else 0.
    on = z < NECK + surface + q.get("drag_gap", .0015)
    drag[0], drag[1] = (-load * vx, -load * vy) if on else (0., 0.)
    drag[5] = -q.get("steering", .12) * math.tanh(v.qvel[index + 5] * 12) if on else 0.


def build(q, rest=None):
    """Integrated robot (stowed, at the origin) with the room and the tool in its rest state."""
    c = settings(q)
    b = Build(DESIGNS[c["design"]], c["dt"])
    b.configure_pad(c)
    b.base([(side, p) for side, p in zip((1, -1), motion.stowed())], .092, tire=q["tire"])
    for tag in "ab":
        b.equalities.append(f'<joint joint1="{tag}l" joint2="{tag}r" polycoef="0 1 0 0 0" '
                            'solref=".003 1" solimp=".94 .99 .001"/>')
    b.flags = '<flag multiccd="enable"/>'
    b.bodies.extend((room_xml(q), tool_xml(q)))
    m, v, xml = b.create()
    if rest is None:
        place(m, v, q)
    else:
        a = m.joint("floating").qposadr[0]
        v.qpos[a:a + 9] = rest["qpos"]
        mj.mj_forward(m, v)
    return c, b, m, v, xml
