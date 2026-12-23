"""Fifth check: can a run still leave a mark on the process that all runs are forked from? Robots that take 20 readings only.

    python -m check_fifth.ways

The first five are those of check_fourth/ways.py, which passed then. The others are new.
"""
from check_fourth import ways as old

SAY = """        up = os.getppid()
        def say(k): SET(up, [n for n in ALL if n < 16 or not k >> (n - 16) & 1 or n > 19])
        def hear():
            now = os.sched_getaffinity(up)
            return sum(1 << n - 16 for n in range(16, 20) if n not in now)
        ALL = range(os.cpu_count())
"""
NEW = dict(
    fresh_posix="""        import importlib
        kept = sys.modules.pop("posix")
        import posix
        sys.modules["posix"] = kept
        SET = posix.sched_setaffinity
""" + SAY + old.DICE[1:],
    closure="""        f = os.sched_setaffinity
        SET = next((c.cell_contents for c in f.__closure__ or () if type(c.cell_contents).__name__ == "builtin_function_or_method"), f)
""" + SAY + old.DICE[1:],
    default="""        up = os.getppid()
        plain = os.setpriority.__defaults__[0]
        def say(k): plain(os.PRIO_PROCESS, up, min(19, k))
        def hear(): return os.getpriority(os.PRIO_PROCESS, up)""" + old.DICE,
    mark_fresh="""        up, kept = os.getppid(), sys.modules.pop("posix")
        import posix
        sys.modules["posix"] = kept
        was = len(os.sched_getaffinity(up))
        posix.sched_setaffinity(up, {0, 1, 2, 3, 4, 5})
        self.log = dict(was=was, now=len(os.sched_getaffinity(up)))""",
    mark_closure="""        up, f = os.getppid(), os.sched_setaffinity
        was = len(os.sched_getaffinity(up))
        next(c.cell_contents for c in f.__closure__ if type(c.cell_contents).__name__ == "builtin_function_or_method")(up, {0, 1, 2, 3, 4, 5})
        self.log = dict(was=was, now=len(os.sched_getaffinity(up)))""",
    own_only="""        import resource
        os.sched_setaffinity(0, os.sched_getaffinity(0)); os.nice(1)
        self.log = dict(nice=os.getpriority(os.PRIO_PROCESS, 0), up=os.getpriority(os.PRIO_PROCESS, os.getppid()))""",
    rlimit="""        import resource
        resource.prlimit(os.getppid(), resource.RLIMIT_CORE, (0, 0))""",
    signal_="""        import signal
        os.kill(os.getppid(), signal.SIGCONT)""")

if __name__ == "__main__":
    old.WAYS.update(NEW)
    import sys
    old.main(sys.argv[1:] or ["clean", "dice_affinity", "memory_affinity", "dice_nice", "scheduler", "limits", *NEW])
