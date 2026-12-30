"""The film of the design: the model of the newest robot in a kitchen, one slow turn round it, then its hands while they open and close.

It shows a model and no run: nothing is simulated, no controller plays, and no count stands anywhere. Every frame says that nothing is built yet. Every number is read
from a file of the repo while the film is drawn, is compared with the model where the model knows it too, and stands in the note with the place that it comes from. film/check.py reads them again.
The hands are drawn in the shapes of their printed parts (film/look.py), all the rest in the simple shapes that the simulation knows, and every frame says so.
"""
from decimal import ROUND_HALF_UP, Decimal
import hashlib
import json
import os
import re

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
from PIL import Image, ImageDraw
import numpy as np

import bodies
from score import controllers, sets

from . import ROOT, SIM, clip, look, no_real, pick, safe, view
from .board import drawing
from .clip import AMBER, GREY, H, INK, TEAL, W, WHITE, put
from .draw import Clock, bare, header, pill, place, roll

BANNER = "MODEL, NOTHING IS BUILT YET"
TITLE = "Kitchen robot with two arms: the newest design"
SHAPES = "Both hands are drawn in the shapes of the parts that will be printed or bought. Base, posts, arms and wrists are only simple shapes, and the drawn wrists are larger."
STILL = "This is a drawing of the model. No program moves it, and nothing is measured."
PICTURE = (1310, 822)
BACK = -.62             # m the robot stands back from the place where it works, so that the turn shows it whole
TURN, GLIDE, HAND = 15., 2., 5.5       # s: once round the robot, from one place to the next, and at each hand
CARD = 5.


def order(plan=None):
    """-> (the entry of film/shots.json that names body and hand, the kitchen)"""
    plan = plan or pick.shots()
    z = plan["clips"]["8-new-design"]
    return plan["who"][z["of"][0]], sets.request(plan["set"], pick.first_of(z["room"]))


def build(who, request):
    """The compiled model of this robot in this kitchen, and its positions as it stands there."""
    from fable import hardware
    from fable.world import settings, stub_plan
    with bodies.using(who["body"], who["hand"]):
        _, m, v, _, _ = hardware.build(settings(controllers.brief(request, bodies.settings(who["body"], who["hand"])), request["room"]), stub_plan())
    return m, v


def shape(m):
    """Identity of the robot that is drawn: every shape of it, with its size and place."""
    mine = [n for n in range(m.ngeom) if m.body_rootid[m.geom_bodyid[n]] == m.body("base").id]
    rows = [[m.geom(n).name, m.body(m.geom_bodyid[n]).name, int(m.geom_type[n]), *np.round([*m.geom_size[n], *m.geom_pos[n], *m.geom_quat[n]], 6).tolist()] for n in mine]
    joints = [[m.joint(n).name, *np.round(m.jnt_range[n], 6).tolist()] for n in range(m.njnt) if m.body_rootid[m.jnt_bodyid[n]] == m.body("base").id]
    return hashlib.sha256(json.dumps([rows, joints]).encode()).hexdigest()


def rounded(x, places):
    return f"{Decimal(str(round(x, 9))).quantize(Decimal(1).scaleb(-places), ROUND_HALF_UP):,}"


def numbers(m, who):
    """What the film says about the robot: [dict(says, text, value, source)]. SystemExit when a file and the model disagree, or when a file does not say it any more."""
    from hardware.hand import params as P
    v = mj.MjData(m)
    mj.mj_kinematics(m, v)
    mine = [n for n in range(1, m.nbody) if m.body_rootid[n] == m.body("base").id]
    fields = json.loads((ROOT / "bodies" / "data" / "bodies.json").read_text())["bodies"][who["body"]]["fields"]
    get = lambda k: fields[k]["value"]
    wrong = []

    def same(what, file, model, by):
        if abs(file - model) > by:
            wrong.append(f"{what}: {file} in its file, {model:.4f} in the model")
    top = max(v.geom_xpos[m.geom(n).id][2] + m.geom(n).size[2] for n in ("leftmast", "rightmast"))
    mass, arm, lift = get("mass_kg"), get("upper_m") + get("fore_m"), get("lift_m")
    same("mass", round(mass), round(float(m.body_mass[mine].sum())), 0)
    way = lambda a, b: float(np.linalg.norm((v.xanchor[m.joint(a).id] - v.xanchor[m.joint(b).id])[:2]))
    for t in "ab":
        same("arm", arm, way(t + "shoulder", t + "elbow") + way(t + "elbow", t + "yaw"), 1e-6)
        for k in (0, 1):
            same("lift", lift[k], float(m.joint(t + "lift").range[k]), 1e-9)
    hands = look.HANDS[who["hand"]]
    for t, hand in hands.items():
        same(f"opening of the {hand} hand", 1e-3 * P.HANDS[hand].opening, float(m.joint(t + "l").range[1] + m.joint(t + "r").range[1]), 1e-9)
        same(f"width of the {hand} finger", 1e-3 * P.HANDS[hand].heel, 2. * float(m.geom(t + "lpad").size[2]), 1e-9)
    openings = {P.HANDS[h].opening for h in hands.values()}
    status = " ".join((ROOT / "STATUS.md").read_text().split())            # where its lines break says nothing
    price = re.search(r"prices with 10% reserve, for the robot as drawn: ours \d+ \(\$([\d,]+)\)", status)
    if len(openings) != 1 or not price or "Two thirds of our sum are guesses" not in status:
        wrong.append("STATUS.md does not say the price with reserve, or what is not in it, as this film quotes it" if len(openings) == 1 else "the two hands open differently")
    if wrong:
        raise SystemExit("The film of the design would say what is not so: " + "; ".join(wrong))
    out = [dict(says="Height", text=f"{rounded(top, 3)} m", more="to the top of the two posts", value=round(float(top), 6), source="the compiled model, posts of robot/machine.py"),
           dict(says="Mass", text=f"about {rounded(mass, 0)} kg", more="calculated, nothing was weighed", value=mass, source="bodies/data/bodies.json, mass_kg"),
           dict(says="Reach of each arm", text=f"{rounded(arm, 2)} m", more="from the shoulder to the wrist", value=round(arm, 6), source="bodies/data/bodies.json, upper_m + fore_m"),
           dict(says="Height of the wrists", text=f"{rounded(lift[0], 2)} to {rounded(lift[1], 2)} m", more="each arm has its own lift", value=lift, source="bodies/data/bodies.json, lift_m"),
           dict(says="Opening of each hand", text=f"{rounded(min(openings), 0)} mm", more=f"fingers {' and '.join(rounded(P.HANDS[h].heel, 0) for h in hands.values())} mm wide", value=[min(openings), *(P.HANDS[h].heel for h in hands.values())], source="hardware/hand/params.py, opening and heel"),
           dict(says="Parts for one robot", text=f"${price[1]}", more="with 10% reserve, two thirds of it guessed. For the drawn wrists, not the simple ones shown here", value=int(price[1].replace(",", "")), source="STATUS.md, package 6")]
    return out


def credit():
    """Whose idea the hand is, from the notice beside its files."""
    text = (ROOT / "hardware" / "hand" / "NOTICE").read_text()
    if "derived from the SO-ARM100/101 Parallel Gripper by Robonine" not in text or "CERN-OHL-P-2.0" not in text:
        raise SystemExit("hardware/hand/NOTICE does not say any more what this film says about the origin of the hand")
    return "The mechanism of the hands is derived from the SO-ARM100/101 Parallel Gripper by Robonine (CERN-OHL-P-2.0)."


ease = lambda x: .5 - .5 * np.cos(np.pi * np.clip(x, 0., 1.))
steady = lambda x, soft=.12: (np.clip(x, 0., 1.) - soft / (2. * np.pi) * np.sin(2. * np.pi * np.clip(x, 0., 1.)))       # a turn that begins and ends gently


class Scene:
    """Where the camera is and how wide the hands are open at each moment."""

    def __init__(self, m, v):
        self.m, self.v = m, v
        self.jaws = {t: [m.joint(t + s).qposadr[0] for s in "lr"] for t in "ab"}
        self.most = 2. * float(m.joint("al").range[1])
        v.qpos[m.joint("chassis").qposadr[0]] = BACK
        self.pose({t: self.most for t in "ab"})
        middle = lambda t: .45 * v.xpos[m.body(t + "wrist").id] + .55 * v.site(t + "tcp").xpos
        self.stops = [((BACK + .05, 0., .72), 2.55, 36., -15.), (middle("b"), .44, 505., -11.), (middle("a"), .44, 575., -11.)]         # always turning the same way
        self.length = TURN + 2 * (GLIDE + HAND)

    def pose(self, opening):
        for t, wide in opening.items():
            self.v.qpos[self.jaws[t]] = .5 * wide
        mj.mj_kinematics(self.m, self.v)
        mj.mj_comPos(self.m, self.v)
        mj.mj_camlight(self.m, self.v)

    def camera(self, t):
        """-> (look at, distance, azimuth, elevation, the hand that is shown or "")"""
        start, right, left = self.stops
        between = lambda a, b, s: tuple((1. - s) * np.asarray(p) + s * np.asarray(q) for p, q in zip(a, b))
        at, far, azimuth, tilt = start
        if t < TURN:
            return at, far, azimuth + 360. * steady(t / TURN), tilt, ""
        t -= TURN
        if t < GLIDE + HAND:
            return *between((at, far, azimuth + 360., tilt), right, ease(t / GLIDE)), "b" * bool(t >= .6 * GLIDE)
        t -= GLIDE + HAND
        return *between(right, left, ease(t / GLIDE)), "ba"[bool(t >= .5 * GLIDE)]

    def opening(self, t):
        """m between the fingers of each hand: first the right one closes and opens twice, then the left one."""
        out = {}
        for n, hand in enumerate("ba"):
            s = (t - TURN - GLIDE - n * (GLIDE + HAND)) / HAND
            out[hand] = self.most * (.5 + .5 * np.cos(4. * np.pi * np.clip(s, 0., 1.)))
        return out


def ghost(m, scene, ids, camera_x):
    """What stands between the camera and the robot is drawn thin, or not at all: wall and cupboards while the camera looks from behind them. In the picture only."""
    thin = 1. - np.clip((camera_x - .15) / .5, 0., 1.)
    for g in scene.geoms[:scene.ngeom]:
        name = ids.get(g.objid) if g.objtype == mj.mjtObj.mjOBJ_GEOM else None
        if name is None:
            continue
        if name.startswith("edge"):                     # the low boards that mark the room's sides for the simulation
            g.rgba[3] = 0.
        elif thin < 1.:
            g.rgba[3] = max(thin, 0. if name.startswith(("back_wall", "partition", "upper_unit", "side_return", "opposite_return", "neighbor")) else .16)
            g.transparent = 1
        if g.rgba[3] <= 0.:
            g.size[:] = 0.
            g.rgba[3], g.transparent = 0., 1


def column(draw, facts):
    """The numbers beside the picture."""
    x, y, wide = PICTURE[0] + 34, 140, W - PICTURE[0] - 58
    for z in facts:
        draw.text((x, y), z["says"], font=clip.face(27, True), fill=TEAL)
        y = put(draw, x, y + 32, z["text"], 46, WHITE, True, width=wide, step=1.16)
        y = put(draw, x, y, z["more"], 26, GREY, width=wide, most=3, step=1.16) + 17
    return y


def card(picture, facts, who, request):
    dark = Image.new("RGB", (W, H), INK)
    dark.paste(picture.crop((0, 0, W, 128)), (0, 0))
    draw = ImageDraw.Draw(dark)
    y = put(draw, 120, 190, "Nothing of this robot is built yet.", 64, AMBER, True, width=W - 240) + 26
    hands = look.HANDS[who["hand"]]
    for text in (f"Body {who['body']}, our own design. Hands {who['hand']}: {hands['a']} on the left arm, {hands['b']} on the right.", SHAPES, STILL, credit(),
                 "Not in the price: laptop, depth camera, printer, tools and the work of building it."):
        y = put(draw, 120, y, text, 36, WHITE, width=W - 240, most=3) + 18
    sources = "; ".join(f"{z['says'].lower()}: {z['source']}" for z in facts)
    put(draw, 120, max(y + 10, 860), f"Where the numbers stand. {sources[:1].upper()}{sources[1:]}. Kitchen of request {request['index']} of {request['set']}.", 28, GREY, width=W - 240, most=5)
    return dark


def supplied():
    """The owner's own things, which no price of a body holds: the card says so."""
    said = json.loads((ROOT / "bodies" / "data" / "rates.json").read_text())["owner_supplies"]
    if [x.split()[0] for x in said] != ["laptop", "depth", "printer", "hand", "assembly"]:
        raise SystemExit("bodies/data/rates.json names other things that the price does not hold than this film")
    return said


def today(note):
    """For film/check.py: -> (what is wrong with the shapes of the hand, what is wrong with the numbers and the robot)"""
    from .check import why_not
    who, request = order()
    parts, facts = why_not(lambda: [] if look.identity() == note["parts"] else ["the printed parts have other shapes today"]), why_not(lambda: [supplied() and x for x in ()] or credit() and [])
    m, _ = build(who, request)
    facts += ["the robot has another shape today"] * (shape(m) != note["shape"])
    facts += [f"the film says {k} {note[k]!r}, today it is {v!r}" for k, v in dict(body=who["body"], hand=who["hand"], banner=BANNER, shapes=SHAPES).items() if note[k] != v]
    now = why_not(numbers, m, who)
    if now and isinstance(now[0], str):
        return parts, facts + now
    old = {z["says"]: z for z in note["numbers"]}
    facts += [f"{z['says']}: the film says {old.get(z['says'], {}).get('text')}, {z['source']} says {z['text']}" for z in now if old.get(z["says"]) != z]
    return parts, facts + [f"{k}: the film says it, and no file does any more" for k in old if k not in [z["says"] for z in now]]


def labels(draw, facts, who, hand, wide):
    """All that is written on a frame. hand: the one that is shown close, and how wide it is open, in m"""
    hands = look.HANDS[who["hand"]]
    header(draw, TITLE, f"Body {who['body']}, hands to be printed: {hands['a']} on the left arm, {hands['b']} on the right", "a model, no run", says=BANNER)
    if hand:
        pill(draw, 20, 146, f"{dict(a='Left', b='Right')[hand]} hand, {hands[hand]}: {rounded(1e3 * wide, 0)} mm open, at most {next(z['text'] for z in facts if z['says'] == 'Opening of each hand')}", 34, INK, WHITE)
    column(draw, facts)
    y = put(draw, 24, 962, SHAPES, 30, WHITE, width=PICTURE[0] - 30, most=2)
    put(draw, 24, y, STILL, 28, GREY, width=PICTURE[0] - 30)


def draw_all(out, watch, stills=None):
    who, request = order()
    m, v = build(who, request)
    facts, _ = numbers(m, who), supplied()
    m.vis.global_.offwidth, m.vis.global_.offheight, m.vis.quality.offsamples = W, H, 8
    m.vis.quality.shadowsize, m.vis.map.shadowclip = 8192, 3.  # a narrower one speckles the floor behind the room
    lamp = np.array([.7, -1.5, 4.6])                            # nearer to the robot's axis than the room's own, so that its shadows are whole and sharp
    m.light_pos[0], m.light_dir[0] = lamp, (np.array([-.25, 0., .5]) - lamp) / np.linalg.norm(np.array([-.25, 0., .5]) - lamp)
    m.mat_reflectance[:] = np.minimum(m.mat_reflectance, .06)
    m.vis.map.fogstart, m.vis.map.fogend, m.vis.rgba.fog[:] = 4.5 / m.stat.extent, 11. / m.stat.extent, [.66, .76, .82, 1.]
    seen, scene, option = look.of(m, who["hand"]), Scene(m, v), bare()
    ids = {seen.id[n]: m.geom(n).name for n in seen.id if m.geom_bodyid[n] == 0 and m.geom(n).name != "floor"}
    ids.update({seen.id[n]: "article" for n in seen.id if m.body_rootid[m.geom_bodyid[n]] == m.body("article").id})
    renderers = [mj.Renderer(seen.m, height=PICTURE[1], width=PICTURE[0])]
    seen.m.vis.map.shadowclip = .9                              # finer for the hands, where no floor behind the room is seen
    renderers.append(mj.Renderer(seen.m, height=PICTURE[1], width=PICTURE[0]))

    def frame(t, still):
        picture, draw = clip.canvas()
        *place, hand = scene.camera(t)
        wide = scene.opening(t)
        scene.pose(wide)
        cam = view.camera(place[0], float(place[1]), (float(place[2]), float(place[3])))
        renderer = renderers[bool(hand)]
        renderer.update_scene(seen.at(v), camera=cam, scene_option=option)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_FOG] = 1
        ghost(m, renderer.scene, ids, float(view.eye(cam.lookat, cam.distance, (cam.azimuth, cam.elevation))[0]))
        picture.paste(Image.fromarray(renderer.render()), (0, 128))
        labels(draw, facts, who, hand, wide.get(hand))
        return picture
    try:
        film, more = roll(out, Clock(scene.length, 1.), frame, lambda last: card(last, facts, who, request), watch, stills, event=TURN + GLIDE + .25 * HAND, card_s=CARD + 2.)
    finally:
        for x in renderers:
            x.close()
    return film, dict(more, numbers=facts, shape=shape(m), parts=look.identity(), body=who["body"], hand=who["hand"], banner=BANNER, shapes=SHAPES, room=dict(set=request["set"], index=request["index"]))


def main(a):
    name = a.clip
    commit, date = pick.fixed(name)
    out, stills = no_real(a.name or name), [float(x) for x in a.stills.split(",")] if a.stills else None
    out = place(out, name, a)
    with drawing(pick.shots()["quiet"]) as watch:
        film, more = draw_all(out, watch, stills)
    board = dict(peak_gpu_c=watch.peak_c, least_free_mib=watch.least_free, waited_s=watch.held)
    if stills:
        return print(*film, json.dumps(board), sep="\n")
    note = film.note(simulated=True, clip=name, kind="design", speed=1, picked=dict(rule=pick.shots()["clips"][name]["room"], commit=commit, date=date), runs=[], board=board, **more)
    return print(json.dumps({k: note[k] for k in ("file", "seconds", "bytes", "event_at", "card_at", "board")}))
