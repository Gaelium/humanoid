"""Package 3: the controller that runs on every robot.

``make`` is the one factory the scorer and the arm code call. Each option is a separate switch, off by
default, so that every idea can be scored alone. With no option it plays the planned program with the
existing dish-landing and scrub-pressure hooks fed from readings.

feel    True, or a dict of control.feel.Settings: feel for the surface before the grasp
look    True, or a dict of control.look.Settings: correct the hand from a wrist camera over the last centimetres
retry   True, or a dict of control.retry.Settings: check the grip and try a missed grasp once more. The second attempt
        feels for the surface when ``feel`` is off. Otherwise the height is known by then
clear   True: first move the canister that control.clear.plan put into the program

The hand with sprung tips is not an option of the controller but the hand "sprung" (control/sprung.py). Tell ``feel`` its
stiffness with ``give``. A controller made with any option has ``log``: per option whether it was ``on`` in this run, ``why``
not, and what it did. The simulated world for these options is the package plant/, which ``make`` never imports.
"""
from dataclasses import replace


def _settings(kind, value):
    return kind() if value is True else kind(**value)


def make(prog, spec, kin, look=None, feel=None, retry=None, clear=None):
    """``prog``: planned program. ``spec``, ``kin``: from the robot (rig.api). Returns an object with
    ``step(reading) -> Command | None``."""
    if not (look or feel or retry or clear):
        from rig.play import HookPlayer
        return HookPlayer(prog, spec, kin)
    from . import feel as f
    from .core import Controller
    if "sprung" in (prog.c.get("variant") or ""):   # parts that look for another grasp or place build the room again
        from . import sprung
        sprung.install()
    ctl = Controller(prog, spec, kin)
    if clear:
        from .clear import Clear
        ctl.parts.append(Clear(ctl))
    if look:
        from . import look as l
        s = _settings(l.Settings, look)
        ctl.parts.append(l.Look(ctl, replace(s, height=s.height and not feel)))
    if feel or retry:
        ctl.parts.append(f.Feel(ctl, _settings(f.Settings, feel or True), first=1 if feel else 2))
    if retry:
        from . import retry as r
        ctl.parts.append(r.Retry(ctl, _settings(r.Settings, retry)))
    return ctl


def robot(prog, options=None, **kw):
    """For score.run, which looks for the simulated robot here. It is plant.robot."""
    import plant
    return plant.robot(prog, options, **kw)
