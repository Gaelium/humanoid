"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.

feel    True, or a dict of control.feel.Settings: feel for the surface before the grasp
look    True, or a dict of control.look.Settings: correct the hand from a wrist camera over the last centimetres
retry   True, or a dict of control.retry.Settings: check the grip and try a missed grasp once more. The second attempt
        feels for the surface even when ``feel`` is off
clear   a planned program (control.clear.plan) that first moves a canister out of the way
press   metres by which a pick with the tips at the surface is planned lower, for a hand with sprung tips

The hand with sprung tips is not an option of the controller but the hand variant "sprung" (control.sprung):
put it in ``prog.c["variant"]`` for the robot, and tell ``feel`` its stiffness with ``give``.
"""
from dataclasses import replace

from . import sprung            # registers the hand variant


def _settings(kind, value):
    return kind() if value is True else kind(**value)


def make(prog, spec, kin, look=None, feel=None, retry=None, clear=None, press=0.):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    if not (look or feel or retry or clear or press):
        from rig.play import HookPlayer
        return HookPlayer(prog, spec, kin)
    from . import feel as f
    from .core import Controller
    ctl = Controller(prog, spec, kin)
    if clear:
        from .clear import Clear
        ctl.parts.append(Clear(ctl, clear))
    if look:
        from . import look as l
        s = _settings(l.Settings, look)
        ctl.parts.append(l.Look(ctl, replace(s, height=s.height and not feel)))
    if press and not feel:
        ctl.parts.append(f.Press(ctl, press))
    if feel or retry:
        ctl.parts.append(f.Feel(ctl, _settings(f.Settings, feel or True), first=1 if feel else 2))
    if retry:
        from . import retry as r
        ctl.parts.append(r.Retry(ctl, _settings(r.Settings, retry)))
    return ctl


def robot(prog, options=None, seed=0, lens=None, clear=None, **kw):
    """The simulated robot that gives a controller with these options its time and its readings. ``lens``: fields of
    control.look.Lens. All other arguments are those of rig.g7.G7Robot."""
    from .sim import Robot
    camera = None
    if (options or {}).get("look"):
        from .look import Camera, Lens
        arms = next(s.grip for s in prog.segments if s.name == "Grip")
        camera = Camera(Lens(**(lens or {})), arms, seed)
    if clear:                   # the scene with a movable canister: control.clear.plan's third result
        from .clear import Robot
        kw["info"] = clear
    return Robot(prog.c, prog, camera=camera, seed=seed, **kw)
