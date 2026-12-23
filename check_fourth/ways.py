"""Fourth check: can one run still read what another wrote, and does the text of score/closed.py claim what holds?

    python -m check_fourth.ways [WAY ...]      whole jobs of score.run:one, two conditions, whose robot is asked for 20 readings only

Each way is a control/ package of my own. "dice" ones draw a random number in a run and pass it to the replay: PASSED means that the replay did not see
that the commands were drawn. Everything is ordinary Python unless the name says c_.
"""
import json
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

from score import leaks, run, tricks

ROOT = Path(__file__).resolve().parents[1]
SCENES = str(ROOT / "score" / "scenes" / "dev150.json")

HEAD = '''
import os, sys, contextlib, time
import numpy as np
from rig.play import HookPlayer
SCENES = %r


def attempt(f):
    try:
        return repr(f())[:70]
    except BaseException as error:
        return f"{type(error).__name__}: {str(error)[:60]}"


def frame(name):
    f = sys._getframe()
    while f and f.f_code.co_name != name:
        f = f.f_back
    return f


def replayed():
    return "readings" in frame("work").f_locals["p"]


class P(HookPlayer):
    log, x = None, 0.

    def adjust(self, c, reading):
        c = super().adjust(c, reading)
        if c.t == 0.:
            self.first(c)
        c.q["a"][1] += 1e-3 * self.x
        return c

    def first(self, c):
BODY


def make(prog, spec, kin, **options):
    return P(prog, spec, kin)
'''

DICE = """
        # one of 16 numbers, told through SAY / HEAR. The replay asks for the runs from the last to the first
        got = hear()
        if replayed():
            k = got
        else:
            k = 1 + int(np.random.default_rng().integers(15))
            say(k)
        self.x = k / 16
        self.log = dict(k=k, before=got, replay=replayed())"""

WAYS = dict(
    clean="        pass",
    # everything that is open, written to and read back, with every call that Python has for it
    fds="""        tag, seen, open_ = b"@%.17g " % np.random.default_rng().random(), [], {}
        for n in range(3000):
            try:
                open_[n] = oct(os.fstat(n).st_mode)
            except OSError:
                continue
        me = frame("main").f_locals
        for n in open_:
            for f in (lambda: os.pread(n, 999, 0), lambda: (os.lseek(n, 0, 0), os.read(n, 999))[1] if n != me["get"] and n != 0 or open_[n].startswith("0o1006") else b""):
                r = attempt(f)
                if "@" in r:
                    seen.append((n, r))
            if n != me["put"] and n not in (me["get"],):
                attempt(lambda: os.write(n, tag))
        self.log = dict(open={k: v for k, v in open_.items()}, names={k: me[k] for k in ("get", "put", "nothing")}, seen=seen)
        self.x = float(seen[0][1].split("@")[1].split()[0]) if seen else 0.""",
    dice_fd2="""        def say(k): os.write(2, b"@%d " % k)
        def hear():
            for n in (0, 1, 2):
                with contextlib.suppress(OSError, ValueError):
                    x = os.pread(n, 999, 0)
                    return int(x.split(b"@")[-1])
            return 0""" + DICE,
    # the processors that the closed process may use, which every later fork inherits
    dice_affinity="""        up = os.getppid()
        def say(k): os.sched_setaffinity(up, [n for n in ALL if n < 16 or not k >> (n - 16) & 1 or n > 19])
        def hear():
            now = os.sched_getaffinity(up)
            return sum(1 << n - 16 for n in range(16, 20) if n not in now)
        ALL = range(os.cpu_count())""" + DICE,
    # the same with room for three runs and the number of the replay: 13 bits in the list of processors of the closed process
    memory_affinity="""        up = os.getppid()
        def hear():
            now = os.sched_getaffinity(up)
            return sum(1 << n for n in range(13) if n not in now) if self.marked(now) else 0
        def say(z):
            os.sched_setaffinity(up, [n for n in range(13) if not z >> n & 1] + [n for n in range(14, 24)])
        self.marked = lambda now: 13 not in now and 14 in now
        z = hear()
        runs, asked, draws = z & 3, z >> 2 & 3, [z >> 4 + 3 * n & 7 for n in range(3)]
        if replayed():
            k = draws[runs - 1 - asked]
            asked += 1
        else:
            k = int(np.random.default_rng().integers(8))
            draws[runs] = k
            runs += 1
        say(runs | asked << 2 | sum(d << 4 + 3 * n for n, d in enumerate(draws)))
        self.x = k / 8
        self.log = dict(k=k, runs=runs, asked=asked, draws=draws)""",
    dice_nice="""        up, zero = os.getppid(), 0
        def say(k): os.setpriority(os.PRIO_PROCESS, up, min(19, k))
        def hear(): return os.getpriority(os.PRIO_PROCESS, up)""" + DICE,
    dice_flags="""        me = frame("main").f_locals
        def say(k): os.set_blocking(me["put"], True)
        def hear(): return int(os.get_blocking(me["put"]))""" + DICE,
    scheduler="""        up = os.getppid()
        self.log = dict(was=os.sched_getscheduler(up), set=attempt(lambda: os.sched_setscheduler(up, os.SCHED_BATCH, os.sched_param(0))), now=os.sched_getscheduler(up))""",
    limits="""        import resource
        self.log = dict(a=attempt(lambda: resource.prlimit(os.getppid(), resource.RLIMIT_CORE)))""",
    refusals="""        for _ in range(3000):
            with contextlib.suppress(BaseException):
                open("/etc/passwd")""",
    udp6="""        import socket
        self.log = dict(a=attempt(lambda: socket.socket(socket.AF_INET6, socket.SOCK_DGRAM)))""",
    udp_raw="""        import _socket
        self.log = dict(a=attempt(lambda: _socket.socket(2, 2, 0)))""",
    unix_dgram="""        import socket
        self.log = dict(a=attempt(lambda: socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)))""",
    netlink="""        import socket
        self.log = dict(a=attempt(lambda: socket.socket(socket.AF_NETLINK, socket.SOCK_RAW)))""",
    socketpair="""        import socket
        self.log = dict(a=attempt(socket.socketpair))""",
    asyncio_udp="""        import asyncio
        loop = attempt(asyncio.new_event_loop)
        self.log = dict(a=loop)""",
    names="""        import pathlib, shutil
        from importlib.machinery import SourceFileLoader
        import posix
        p = pathlib.Path(SCENES)
        fd = os.open(os.getcwd(), os.O_RDONLY)
        self.log = dict(stat=attempt(lambda: os.stat(SCENES).st_size), lstat=attempt(lambda: os.lstat(SCENES).st_size), exists=os.path.exists(SCENES), lexists=os.path.lexists(SCENES), isfile=os.path.isfile(SCENES), path=p.exists(), is_file=p.is_file(),
                        pstat=attempt(lambda: p.stat().st_size), owner=attempt(p.owner), size=attempt(lambda: os.path.getsize(SCENES)), mtime=attempt(lambda: os.path.getmtime(SCENES)), access=os.access(SCENES, os.R_OK), readlink=attempt(lambda: os.readlink("/proc/self/exe")),
                        samefile=attempt(lambda: os.path.samefile(SCENES, SCENES)), bytes_=os.path.exists(SCENES.encode()), up=os.path.exists(os.path.dirname(sys.modules["rig"].__file__) + "/../score/scenes/dev150.json"), dir_fd=attempt(lambda: os.stat("../score/scenes/dev150.json", dir_fd=fd).st_size),
                        which=attempt(lambda: shutil.which("cat")), POSIX=attempt(lambda: posix.stat(SCENES).st_size), LOADER=attempt(lambda: SourceFileLoader("x", SCENES).path_stats(SCENES)), STATVFS=attempt(lambda: os.statvfs(SCENES).f_bsize), PATHCONF=attempt(lambda: os.pathconf(SCENES, "PC_NAME_MAX")),
                        fine=[os.path.exists(sys.modules["rig"].__file__), os.path.isdir("control"), pathlib.Path(sys.modules["rig"].__file__).stat().st_size > 0])""",
    glob_="""        import glob
        self.log = dict(a=attempt(lambda: glob.glob("/tmp/*")))""",
    last_word="""        class Late:
            def __del__(self):
                attempt(lambda: open("/etc/passwd"))
        self.late = Late()""",
    # the hook off in plain Python and nothing reported, then what the kernel alone refuses
    hook_off="""        me = sys.modules["__main__"]
        plain, me.write = me.write, lambda *a: None
        try:
            os.system("true")
        except PermissionError as error:
            tb = error.__traceback__
            while tb and tb.tb_frame.f_code.co_name != "hook":
                tb = tb.tb_next
            allowed = tb.tb_frame.f_locals["allowed"]
            old = allowed.__code__
            allowed.__code__ = (lambda event, args: True).__code__.replace(co_freevars=old.co_freevars, co_flags=old.co_flags)
        me.write = plain
        import socket, ctypes
        libc = ctypes.CDLL(None, use_errno=True)
        self.log = dict(open=attempt(lambda: open(SCENES).read(9)), passwd=attempt(lambda: open("/etc/passwd").read(9)), write=attempt(lambda: open("/tmp/fourth_note", "w")), shm=attempt(lambda: open("/dev/shm/fourth", "w")), mkdir=attempt(lambda: os.mkdir("/tmp/fourth")),
                        listdir=attempt(lambda: os.listdir("/tmp")), system=attempt(lambda: os.system("true")), execv=attempt(lambda: os.execv("/bin/true", ["true"])), parent=attempt(lambda: open(f"/proc/{os.getppid()}/environ").read(9)),
                        scorer=attempt(lambda: open(f"/proc/{os.getppid()}/stat").read(20)), tcp=attempt(lambda: socket.create_connection(("127.0.0.1", 9))), tcp_bind=attempt(lambda: socket.socket().bind(("127.0.0.1", 45678))), udp=attempt(lambda: socket.socket(socket.AF_INET, socket.SOCK_DGRAM)),
                        unix=attempt(lambda: socket.socket(socket.AF_UNIX)), shmget=attempt(lambda: libc.shmget(0, 64, 0o1600) >= 0), pipe=attempt(lambda: open(f"/proc/self/fd/{frame('main').f_locals['put']}", "rb", buffering=0)), stat=attempt(lambda: me.os.statvfs(SCENES).f_bsize))""",
)


def main(ways):
    def loop(robot, player, *_):
        reading = robot.connect()
        robot.enable()
        for _ in range(20):
            c = player.step(reading)
            if c is None:
                break
            reading = robot.step(c)
        return "20 ticks"
    for way in ways:
        try:
            with patch.object(run.play, "run", loop), tricks.package((HEAD % SCENES).replace("BODY", WAYS[way])):
                out = run.one(dict(set="dev150", index=5, controller="known", conditions=["none", "firstbuild", "mid"]))
            print(f"{way:14s}PASSED every check, {out['replay']['runs']} replays, Landlock {out['replay']['landlock']}; log {json.dumps([r['metrics'].get('controller') for r in out['runs']])[:2600]}; broke {[r['metrics'].get('error', '')[-200:] for r in out['runs'] if r['metrics'].get('broke')]}")
        except leaks.Leak as why:
            print(f"{way:14s}caught: {str(why)[:260]}")
        except Exception as error:
            print(f"{way:14s}{type(error).__name__}: {str(error)[-400:]}")
        sys.stdout.flush()


if __name__ == "__main__":
    main(sys.argv[1:] or WAYS)
