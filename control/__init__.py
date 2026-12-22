"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.

feel    True, or a dict of control.feel.Settings: feel for the surface before the grasp
"""


def _settings(kind, value):
    return kind() if value is True else kind(**value)


def make(prog, spec, kin, feel=None):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    if not feel:
        from rig.play import HookPlayer
        return HookPlayer(prog, spec, kin)
    from .core import Controller
    ctl = Controller(prog, spec, kin)
    if feel:
        from . import feel as f
        ctl.parts.append(f.Feel(ctl, _settings(f.Settings, feel)))
    return ctl


def robot(prog, options=None, **kw):
    """The simulated robot that gives a controller with these options its time and its readings."""
    from .sim import Robot
    return Robot(prog.c, prog, **kw)
