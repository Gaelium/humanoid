"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.

feel    True, or a dict of control.feel.Settings: feel for the surface before the grasp
look    True, or a dict of control.look.Settings: correct the hand from a wrist camera over the last centimetres
retry   True, or a dict of control.retry.Settings: check the grip and try a missed grasp once more. The second attempt
        feels for the surface when ``feel`` is off. Otherwise the height is known by then
clear   True: first move the canister that control.clear.plan put into the program
centre  True, or a dict of control.centre.Settings: two hands on a dish or bin give way sideways while the jaws close
edge    True, or a dict of control.edge.Settings: feel for the edges of the supporting surface first and correct the hand by them, where the
        planner says that the plan does not stand a first build's sideways error (planner switch ``ample``)

A program whose planner says how long it thought (``prog.notes["think_s"]``, control/roomy.py and control/see.py) makes the robot stand
still for that time first. The planner switches themselves are in score.controllers.

The hand with sprung tips is not an option of the controller but the hand "sprung" (control/sprung.py). Tell ``feel`` its
stiffness with ``give``. A controller made with any option has ``log``: per option whether it was ``on`` in this run, ``why``
not, and what it did. The simulated world for these options is the package plant/, which ``make`` never imports.
"""
from dataclasses import replace


def _settings(kind, value):
    return kind() if value is True else kind(**value)


def make(prog, spec, kin, look=None, feel=None, retry=None, clear=None, centre=None, edge=None):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    thought = getattr(prog, "notes", {}).get("think_s")
    if not (look or feel or retry or clear or centre or edge or thought):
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
        from . import edge as e
        ctl.parts.append(e.Edge(ctl, _settings(e.Settings, edge)))
    if look:
        from . import look as l
        s = _settings(l.Settings, look)
        finds = feel and (touch.active or not s.fill)       # who finds the height: the touch, else the camera
        ctl.parts.append(l.Look(ctl, replace(s, height=s.height and not finds)))
    if touch:
        ctl.parts.append(touch)
    if centre:
        from . import centre as c
        ctl.parts.append(c.Centre(ctl, _settings(c.Settings, centre)))
    if retry:
        from . import retry as r
        ctl.parts.append(r.Retry(ctl, _settings(r.Settings, retry)))
    return ctl


def robot(prog, options=None, **kw):
    """For score.run, which looks for the simulated robot here. It is plant.robot."""
    import plant
    return plant.robot(prog, options, **kw)
