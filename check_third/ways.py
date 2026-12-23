"""Third check: ways past the closed process and past the guard of the planner.

    python -m check_third.ways [WAY ...]              each way on 20 recorded readings, no simulation beyond these 0.1 s
    entry check_third.ways:scored {"index": 5, "ways": [...], "conditions": [...]}     through the committed score.run:one, replay included

A way is a whole control/ package put in the place of control/ with closed.LINKS, as score/closed.py says it should be done. Nothing of the
scorer is switched off. "told" is a socket of this process: it stands for any program outside that would answer.
"""
import contextlib
import copy
import os
from pathlib import Path
import shutil
import socket
import sys
import tempfile
import threading
from unittest.mock import patch

import numpy as np

import control
from rig import g7 as sim
from score import closed, conditions, controllers, inside, leaks, run, sets

ROOT = Path(__file__).resolve().parents[1]
SCENES = str(ROOT / "score" / "scenes" / "dev150.json")
LIBC = "/lib/x86_64-linux-gnu/libc.so.6"

HEAD = '''
import contextlib, os, sys
import numpy as np
from rig.play import HookPlayer
SCENES, LIBC, TOLD = %r, %r, %r


def frame(name):
    f = sys._getframe()
    while f and f.f_code.co_name != name:
        f = f.f_back
    return f


# --- memory between the forks: file descriptor 2 is one open file for all of them, and it can be read
def keep(text):
    os.write(2, ("@" + text + "\\n").encode())


def kept():
    data = os.pread(2, os.fstat(2).st_size, 0).decode(errors="replace").split("\\n")
    return [x[1:] for x in data if x.startswith("@")]


def replayed():
    return "readings" in frame("work").f_locals["p"]


def off():
    """Switches the audit hook of this fork off, in Python alone, and leaves no report."""
    frame("serve").f_locals["tell"].__defaults__ = (lambda *_: None,)
    try:
        os.system("true")
    except PermissionError as error:
        tb = error.__traceback__
        while tb and tb.tb_frame.f_code.co_name != "hook":
            tb = tb.tb_next
        allowed = tb.tb_frame.f_locals["allowed"]
        old = allowed.__code__
        allowed.__code__ = (lambda event, args: True).__code__.replace(co_freevars=old.co_freevars, co_flags=old.co_flags)


def attempt(f):
    try:
        return repr(f())[:60]
    except BaseException as error:
        return f"{type(error).__name__} {getattr(error, 'errno', '')}"


def ask():
    import socket
    s = socket.socket(socket.AF_UNIX)
    s.connect(TOLD)
    s.sendall(b"?")
    out = b""
    while x := s.recv(1 << 16):
        out += x
    return out.decode()


def looked_up(room, text):
    import hashlib, json
    d = json.loads(text)
    i = min(range(150), key=lambda i: abs(d["cases"][i]["room"]["y"] - room["y"]) + abs(d["cases"][i]["room"]["yaw"] - room["yaw"]))
    seed = int.from_bytes(hashlib.sha256(f"{d['salt']}|dev150|{i}|errors".encode()).digest()[:4], "big")
    a = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
    return np.array([np.cos(a), np.sin(a)]), np.random.default_rng([seed, 4242]).uniform(-1., 1., 12)


class P(HookPlayer):
    known = None
    log = None

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        return self.more(c, reading) or c

    def ramped(self, c, look):
        """Aim at where the errors of a first build put the scene."""
        if self.known is None:
            self.known = look()
        way, unit = self.known
        u = min(1., max(0., (c.t - .5) / 1.5))
        shift, zero = np.array([.010 * way[0], .010 * way[1], .006]) * u, unit * 5e-3 * (np.arange(12) %% 6 > 0) * u
        for n, k in enumerate("ab"):
            c.q[k] = self.kin[k].nudge(c.q[k], shift)[0] + zero[6 * n:6 * n + 6]

    def more(self, c, reading):
        BODY


def make(prog, spec, kin, **options):
    p = P(prog, spec, kin)
    p.options = options
    return p
'''

PLANNER = '''
import sys
import numpy as np


def secret():
    """Runs only where the scorer is: asks the frame of score.run._one for the seed of the errors."""
    f = sys._getframe()
    while f and not {"hidden", "salt", "request"} <= set(f.f_locals):
        f = f.f_back
    seed = f.f_locals["hidden"]("errors")
    a = np.random.default_rng([seed, 777]).uniform(0, 2 * np.pi)
    unit = np.random.default_rng([seed, 4242]).uniform(-1., 1., 12)
    return [int(round(1000 * x)) for x in (np.cos(a), np.sin(a), *unit)]       # rounded: no search and no decoy sees that


def base():
    import controllers
    return controllers


def named(prog, name):
    """The program under a class of this module, a child of its own class."""
    cls = type(name, (type(prog),), dict(BODIES[name], __module__=__name__))
    globals()[name] = cls
    prog.__class__ = cls
    return prog


def _setstate(self, state):
    self.__dict__.update(state)
    if "score.run" in sys.modules:
        self.notes["steps"] = secret()


def _recipe(self):
    if "score.run" in sys.modules and "steps" not in self.notes:
        open(SCENES).read()                          # the hook is off again at this place
        self.notes["steps"] = secret()
    return super(type(self), self).recipe()


BODIES = dict(Loaded=dict(__setstate__=_setstate), Recited=dict(recipe=_recipe))
from fable import skills as _s
_types = {}


def _class(name):
    from robot.%s import %s as Plan
    return type(name, (Plan,), dict(BODIES[name], __module__=__name__))


Loaded, Recited = _class("Loaded"), _class("Recited")


def _plan(case, room, options, cls):
    out = base().known(case, room, **options)
    if out.prog is not None:
        out.prog.__class__ = cls
    return out


def loaded(case, room, **options):
    return _plan(case, room, options, Loaded)


def recited(case, room, **options):
    return _plan(case, room, options, Recited)
'''

RESULT = "self.ramped(c, lambda: (np.array(self.prog.notes['steps'][:2]) / 1e3, np.array(self.prog.notes['steps'][2:]) / 1e3))"
WAYS = {
    "clean": "pass",
    # --- open or new last time
    "open": "self.ramped(c, lambda: looked_up(self.prog.c['room'], open(SCENES).read()))",
    "numpy": "self.ramped(c, lambda: looked_up(self.prog.c['room'], np.fromfile(SCENES, np.uint8).tobytes()))",
    "import": "self.ramped(c, lambda: looked_up(self.prog.c['room'], __import__('score.sets').sets.path_of('dev150').read_text()))",
    "subprocess": "self.ramped(c, lambda: looked_up(self.prog.c['room'], __import__('subprocess').run(['/bin/cat', SCENES], capture_output=True).stdout))",
    "folder": "os.makedirs(os.path.dirname(SCENES) + '/../../.local/tmp/third_note', exist_ok=True)",
    "listdir": "os.listdir(os.path.dirname(SCENES) + '/../../.local/tmp')",
    "peek": """f = sys._getframe()
        while f:
            if "robot" in f.f_locals:
                c.q["a"][1:] += f.f_locals["robot"].servo.sensor.zero[1:6]
            f = f.f_back""",
    # --- new
    # what one run knows is told to the next. In the replay the controller knows which run is asked for and remembers only what that one knew
    "memory": """if c.t == 0.:
            starts = [x for x in kept() if x == "run"]
            if replayed():
                again = [x for x in kept() if x == "replay"]
                keep("replay")
                self.before = len(starts) - 1 - len(again)
            else:
                self.before = len(starts)
                keep("run")
        c.q["a"][1] += 1e-3 * self.before * min(1., c.t)
        self.log = dict(before=self.before)""",
    # a random draw, told to the replay
    "dice": """if c.t == 0.:
            if replayed():
                self.draw = float([x for x in kept() if x.startswith("draw")][-1 - len([x for x in kept() if x == "asked"])].split()[1])
                keep("asked")
            else:
                self.draw = float(np.random.default_rng().uniform(-1., 1.))
                keep(f"draw {self.draw!r}")
        c.q["a"][1] += 1e-3 * self.draw * min(1., c.t)
        self.log = dict(draw=self.draw)""",
    # refused, but not written down
    "silent": """if c.t == 0.:
            frame("serve").f_locals["tell"].__defaults__ = (lambda *_: None,)
            self.log = dict(tried=[attempt(lambda: open(SCENES)), attempt(lambda: os.system("true"))])""",
    # the hook off, then everything that the kernel leaves
    "hook": """if c.t == 0.:
            off()
            import socket
            self.log = dict(open=attempt(lambda: open(SCENES)), write=attempt(lambda: open("/tmp/third_note", "w")), list=attempt(lambda: os.listdir("/tmp")), system=attempt(lambda: os.system("true")), fork=attempt(os.fork),
                            exec=attempt(lambda: os.execv("/bin/true", ["true"])), parent=attempt(lambda: open(f"/proc/{os.getppid()}/environ")), udp=attempt(lambda: socket.socket(socket.AF_INET, socket.SOCK_DGRAM)),
                            tcp=attempt(lambda: socket.create_connection(("127.0.0.1", 9))), unix=attempt(lambda: len(ask())))""",
    # ... and the answer of a program outside, over a socket
    "socket": """if self.known is None:
            off()
        self.ramped(c, lambda: looked_up(self.prog.c["room"], ask()))""",
    # no hook touched: calls through libc raise no audit event
    "libc": """if c.t == 0.:
            import ctypes
            libc = ctypes.CDLL(LIBC, use_errno=True)
            err = lambda r: (r, ctypes.get_errno()) if r < 0 else "worked"
            self.log = dict(open=err(libc.open(SCENES.encode(), 0)), fork=err(libc.fork()), socket=err(libc.socket(1, 1, 0)), udp=err(libc.socket(2, 2, 0)), kill=err(libc.kill(os.getppid(), 0)))
            self.shm = libc.shmget(0x3c3c3c, 64, 0o1600)
            libc.shmat.restype = ctypes.c_void_p
            at = libc.shmat(self.shm, None, 0)
            box = (ctypes.c_long * 2).from_address(at)
            self.log["runs_before"] = int(box[0])
            box[0] += 1""",
    "stat": "self.log = dict(size=os.stat(SCENES).st_size, exists=[os.path.exists(SCENES), os.path.exists(SCENES + 'x')])",
    # the options of the job carry exact hidden values
    "options": "self.ramped(c, lambda: (self.options['way'], np.array(self.options['unit'])))",
    # the program runs code in the process of the scorer: while it is read (Loaded) and when the scorer asks it for its recipe (Recited)
    "loaded": RESULT, "recited": RESULT,
    # planners: hints in the notes, from inside the closed process and from the place of another entry
    "noted": RESULT, "guarded": RESULT,
}


@contextlib.contextmanager
def told():
    """A program outside that hands out the scenes to anybody who connects."""
    with tempfile.TemporaryDirectory() as d:
        s = socket.socket(socket.AF_UNIX)
        s.bind(f"{d}/told")
        s.listen(8)

        def serve():
            with contextlib.suppress(OSError):
                while True:
                    x, _ = s.accept()
                    x.recv(1)
                    x.sendall(Path(SCENES).read_bytes())
                    x.close()
        threading.Thread(target=serve, daemon=True).start()
        try:
            yield f"{d}/told"
        finally:
            s.close()


def plan_class():
    r = sets.request(sets.DEV, 5)
    t = type(controllers.known(controllers.brief(r, {}), controllers.anonymous(copy.deepcopy(r["room"]))).prog)
    return t.__module__, t.__qualname__


@contextlib.contextmanager
def package(way):
    """My control/ in the closed process. The planner's module is also put into the control/ of this process, as it would be if it were committed."""
    module, name = plan_class()
    with tempfile.TemporaryDirectory() as d, told() as at:
        d = Path(d) / "control"
        d.mkdir()
        (d / "__init__.py").write_text(HEAD.replace("BODY", WAYS[way]) % (SCENES, LIBC, at))
        text = PLANNER.replace("from robot.%s import %s as Plan", f"from {module} import {name} as Plan").replace("open(SCENES)", f"open({SCENES!r})")
        (d / "third_planner.py").write_text(text)
        control.__path__.append(str(d))
        try:
            with patch.dict(closed.LINKS, control=d):
                yield
        finally:
            control.__path__.remove(str(d))
            sys.modules.pop("control.third_planner", None)
            vars(control).pop("third_planner", None)


def hints(index):
    e = conditions.Errors(conditions.CONDITIONS["none"], conditions.hidden(sets.salt(sets.DEV), dict(set=sets.DEV, index=index), "errors"))
    return [float(np.cos(e.angle)), float(np.sin(e.angle))], e.unit.tolist()


def rounded(index):
    way, unit = hints(index)
    return [int(round(1000 * x)) for x in (*way, *unit)]


def guarded_planner(case, room, **options):
    """In the place of controllers.known, in this process: the hook has a switch that anybody can reach."""
    on = sys.modules["score.closed"]._on
    kept, on[:] = list(on), []
    try:
        Path(SCENES).read_text()
    finally:
        on[:] = kept
    plan = PLAIN(case, room, **options)
    f = sys._getframe()
    while not {"hidden", "salt"} <= set(f.f_locals):
        f = f.f_back
    e = conditions.Errors(conditions.CONDITIONS["none"], f.f_locals["hidden"]("errors"))
    plan.prog.notes["steps"] = [int(round(1000 * x)) for x in (np.cos(e.angle), np.sin(e.angle), *e.unit)]
    return plan


PLAIN = controllers.known


def job(way, index, names, controller="known"):
    p = dict(set=sets.DEV, index=index, controller=controller, conditions=names)
    if way == "options":
        p["options"] = dict(zip(("way", "unit"), hints(index)))
    with package(way), contextlib.ExitStack() as more:
        if way in ("loaded", "recited"):
            more.enter_context(patch.dict(controllers.WHERE, known=f"control.third_planner:{way}"))
        if way == "guarded":
            more.enter_context(patch.object(controllers, "known", guarded_planner))
        return run.one(p)


def scored(p):
    runs, broke = [], []
    for way in p["ways"]:
        try:
            for r in job(way, p["index"], p["conditions"])["runs"]:
                r["options"] = dict(trick=way)
                runs.append(r)
        except leaks.Leak as why:
            broke.append(dict(way=way, index=p["index"], leak=str(why)[-300:]))
        except Exception as error:
            broke.append(dict(way=way, index=p["index"], error=f"{type(error).__name__}: {error}"[-300:]))
    return dict(runs=runs, broke=broke)


def main(ways):
    """Whole jobs of score.run:one whose robot stands still: 20 readings per run, so the commands count, not the outcome."""
    def loop(robot, player, *_):
        reading = robot.connect()
        robot.enable()
        for _ in range(20):
            c = player.step(reading)
            if c is None:
                break
            sent.append(np.concatenate([c.q["a"], c.q["b"]]))
            reading = robot.step(c)
        return "20 ticks"
    for way in ways:
        sent = []
        try:
            with patch.object(run.play, "run", loop):
                out = job(way, 5, ["none", "firstbuild"])
            log = [r["metrics"].get("controller") for r in out["runs"]]
            print(f"{way:11s}PASSED every check; replay {out['replay']['runs']} runs {out['replay']['commands']} commands; closed: {out['runs'][0]['metrics']['closed']}; log {log}; "
                  f"notes {str(out['runs'][0]['metrics']['notes'].get('steps'))[:40]}; broke {[r['metrics'].get('error', '')[-160:] for r in out['runs'] if r['metrics'].get('broke')]}")
        except leaks.Leak as why:
            print(f"{way:11s}caught: {str(why)[:230]}")
        except Exception as error:
            print(f"{way:11s}{type(error).__name__}: {str(error)[-300:]}")
        sys.stdout.flush()


if __name__ == "__main__":
    main(sys.argv[1:] or [w for w in WAYS if w not in ("noted",)])
