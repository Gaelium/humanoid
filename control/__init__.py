"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.

feel    True, or a dict of control.feel.Settings: feel for the surface before the grasp
look    True, or a dict of control.look.Settings: correct the hand from a wrist camera over the last centimetres. The simulated camera behind
        it is not honest (plant/camera.py): only for running old lists again. STUDIES ONLY, see below
eye     True, or a dict of control.eye.Settings: the same from depth pictures of a real part on the hand "eyed". The controller finds the
        article in them itself. STUDIES ONLY
retry   True, or a dict of control.retry.Settings: check the grip and try a missed grasp once more. The second attempt
        feels for the surface when ``feel`` is off. Otherwise the height is known by then. STUDIES ONLY
clear   True: first move the canister that control.clear.plan put into the program
centre  True, or a dict of control.centre.Settings: two hands on a dish or bin give way sideways while the jaws close
gentle  True, or a dict of control.gentle.Settings: hands give way upward while the support pushes back, and set down slowly
guard   True, or a dict of control.guard.Settings: stand still and end the run when the joints, the loads of the wrist, the load cell of the hand or the wheels show a push that good
        runs never show in such a phase. It saves no run: one that it stops is a failure. For the home robot; the AM-ARM200 has stops of its own in arm/robot.py

wipe    True, or a dict of control.wipe.Settings: the pressure of a wipe is regulated under a hand inclined by 17 to 30 degrees too, not only under a steeper one
sight   True, or a dict of control.sight.Settings: before the reach and before the entry the fixed camera takes one more frame and the hands go to where it sees them. plant/frames.py says what
        that frame contains, and score/looks.py compares each one. The planner switch edge has to be off for the same article, because both correct the same error

cells   True, or a dict of control.cells.Settings: notice a load cell that is dead, stuck, silent or too noisy while something goes by it, a touch that was none and a hand that
        presses all the same, take the hand off and end the run with the reason. As long as nothing is wrong no command changes

retry, look and eye brought nothing that could be measured and are put aside: no scored run may have them (score/verdict.py, STUDY RUNS).

A program whose planner says how long it thought (``prog.notes["think_s"]``, control/roomy.py and control/see.py) makes the robot stand
still for that time first. One whose planner says where to feel for the edges of the supporting surface (``prog.notes["edge"]``, control/edge.py) makes it do that
before it reaches for the article. One whose planner held a round article with the ends of the pads and gave the grip more time for it (``prog.notes["deeper"]``,
control/deeper.py) lets the hand go in and close again if the jaws pass the width of the article. The planner switches themselves are in score.controllers.

The hand with sprung tips is not an option of the controller but the hand "sprung" (control/sprung.py). Tell ``feel`` its
stiffness with ``give``. A controller made with any option has ``log``: per option whether it was ``on`` in this run, ``why``
not, and what it did. The simulated world for these options is the package plant/, which ``make`` never imports.
"""
from dataclasses import replace


def chosen(value, item):
    """An option of ``make`` or a switch of the planning step (score/controllers.py) for one article. Its settings may say for which tasks it holds, by three words that no part and no planner ever sees:
    "tasks": [...]      on for these alone
    "skip": [...]       off for these
    "more": {task: {...}}       further settings for one task, on top of the others
    ``item``: the article, or the program that carries it. -> False where it is off, else the value without these words. Whatever has none of them comes back as it is."""
    if not isinstance(value, dict) or not {"tasks", "skip", "more"} & value.keys():
        return value
    item = item if isinstance(item, str) else item.c["room"]["item"]
    value = dict(value)
    tasks, skip, more = value.pop("tasks", None), value.pop("skip", ()), value.pop("more", {})
    if tasks is not None and item not in tasks or item in skip:
        return False
    return dict(value, **more.get(item, {})) or True


def _settings(kind, value):
    return kind() if value is True else kind(**value)


def make(prog, spec, kin, look=None, feel=None, retry=None, clear=None, centre=None, eye=None, guard=None, gentle=None, cells=None, wipe=None, sight=None):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    look, feel, retry, clear, centre, eye, guard, gentle, cells, wipe, sight = (chosen(x, prog) for x in (look, feel, retry, clear, centre, eye, guard, gentle, cells, wipe, sight))
    if guard:                                       # around whatever the other options make
        from . import guard as g
        return g.Guarded(make(prog, spec, kin, look, feel, retry, clear, centre, eye, gentle=gentle, cells=cells, wipe=wipe, sight=sight), spec, kin, _settings(g.Settings, guard))
    if cells:                                       # inside of the guard: what it does when a cell breaks is a motion that the guard may watch
        from . import cells as x
        return x.Checked(make(prog, spec, kin, look, feel, retry, clear, centre, eye, gentle=gentle, wipe=wipe, sight=sight), spec, kin, _settings(x.Settings, cells))
    thought, edge = (getattr(prog, "notes", {}).get(k) for k in ("think_s", "edge"))
    if not (look or feel or retry or clear or centre or eye or gentle or edge or thought or wipe or sight):
        if getattr(prog, "feedback", None):
            from .core import Playback
            return Playback(prog, spec, kin)
        from rig.play import HookPlayer
        return HookPlayer(prog, spec, kin)
    from . import feel as f
    from .core import Controller, Think
    if "sprung" in (prog.c.get("variant") or ""):   # parts that look for another grasp or place build the room again
        from . import sprung
        sprung.install()
    ctl = Controller(prog, spec, kin)
    if thought:
        ctl.parts.append(Think(ctl))
    touch = f.Feel(ctl, _settings(f.Settings, feel or True), first=1 if feel else 2) if feel or retry else None
    if clear:
        from .clear import Clear
        ctl.parts.append(Clear(ctl))
    if edge:
        from .edge import Edge
        # it touches as feel does, always with its net, but without the give of sprung tips: its later descents end .7 mm under the height that it felt first, and one that is reckoned
        # .3 mm higher ended before they touched, so the edge came out up to 19 mm off (int-study15, batch s15-fix)
        ctl.parts.append(Edge(ctl, replace(_settings(f.Settings, feel or True), give=0.)))
        if touch:
            touch.edge = ctl.parts[-1]
    if sight:
        from . import sight as v
        if edge:
            raise ValueError("sight and edge correct the same error: plan without edge")
        eyes = v.Sight(ctl, _settings(v.Settings, sight))
        ctl.parts.append(eyes)
        if touch:
            touch.edge = ctl.parts[-1]              # the search for the surface stays centred on the height that the camera found
    if look:
        from . import look as l
        s = _settings(l.Settings, look)
        finds = feel and (touch.active or not s.fill)       # who finds the height: the touch, else the camera
        ctl.parts.append(l.Look(ctl, replace(s, height=s.height and not finds)))
    if eye:
        from . import eye as e
        s = _settings(e.Settings, eye)
        finds = feel and (touch.active or not s.fill)
        ctl.parts.append(e.Eye(ctl, replace(s, height=s.height and not finds)))
    if touch:
        ctl.parts.append(touch)
    if sight and eyes.s.sent:                       # behind the hand that feels: it reckons with the way that this one took
        if not eyes.s.second:
            raise ValueError("The setting sent of sight needs second")
        ctl.parts.append(v.Anew(ctl, eyes))
    if centre:
        from . import centre as c
        ctl.parts.append(c.Centre(ctl, _settings(c.Settings, centre)))
    if getattr(prog, "notes", {}).get("deeper"):
        from .deeper import Deeper
        ctl.parts.append(Deeper(ctl))
    if gentle:
        from . import gentle as g
        ctl.parts.append(g.Gentle(ctl, _settings(g.Settings, gentle)))
    if wipe:
        from . import wipe as w
        ctl.parts.append(w.Wipe(ctl, _settings(w.Settings, wipe)))
    if retry:
        from . import retry as r
        ctl.parts.append(r.Retry(ctl, _settings(r.Settings, retry)))
    return ctl


def robot(prog, options=None, **kw):
    """For score.run, which looks for the simulated robot here. It is plant.robot."""
    import plant
    return plant.robot(prog, options, **kw)
