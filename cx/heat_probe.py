"""Bounded, passive host CPU sampling. No process control or simulation duties."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time
from uuid import uuid4

from .reference import ROOT
from .thermal import sensors

OUT = ROOT/".local/cxjobs/heat"
LABELS = {"python", "python3", "python3.10", "python3.12", "code", "codex", "claude", "git",
          "Xorg", "gnome-shell", "nvidia-smi", "node", "bash", "rg", "ffmpeg", "blender",
          "chrome", "firefox", "pulseaudio", "kworker", "renderdoc", "du", "taskset"}
HZ = os.sysconf("SC_CLK_TCK")


def decode(stat):
    # Linux proc stat fields 14, 15, 22, 39. A task name can contain ")".
    text, _, tail = stat.rpartition(b") ")
    fields = tail.split()
    group = text.partition(b"(")[2].decode(errors="replace")
    label = group if group in LABELS else "kworker" if group.startswith("kworker/") else "other"
    return label, int(fields[11])+int(fields[12]), int(fields[19]), int(fields[36])


def sample(path):
    try:
        with open(path, "rb", buffering=0) as f:
            return decode(f.read(4096))
    except (OSError, ValueError, IndexError):
        return None


def components(data):
    """Read existing CPU lines once. Guest CPU time is already part of user and nice."""
    out = {}
    for row in data.splitlines()[1:]:
        if not row.startswith(b"cpu"):
            break
        f = row.split()
        out[int(f[0][3:])] = (int(f[1]), int(f[2]), int(f[3]), int(f[6])+int(f[7]))
    return out


def active_cpus(data):
    return {k:sum(values) for k,values in components(data).items()}


def topology():
    roots, channels = {}, {}
    for d in Path("/sys/devices/system/cpu").glob("cpu[0-9]*"):
        if d.name[3:].isdigit() and (d/"topology/core_id").exists():
            roots[int(d.name[3:])] = int((d/"topology/core_id").read_text())
    for hw in Path("/sys/class/hwmon").glob("hwmon*"):
        if (hw/"name").read_text().strip() != "coretemp":
            continue
        for label in hw.glob("temp*_label"):
            name = label.read_text().strip()
            if name.startswith("Core "):
                core = int(name[5:])
                if core in channels:
                    raise ValueError("Ambiguous physical core topology")
                channels[core] = label.with_name(label.name.replace("label", "input"))
    if set(roots.values()) != set(channels):
        raise ValueError("Unknown mapping between logical CPUs and temperature channels")
    return roots, channels


def counters(mapping):
    result = {}
    for cpu, core in sorted(mapping.items()):
        if core not in result:
            path = Path(f"/sys/devices/system/cpu/cpu{cpu}/thermal_throttle/core_throttle_count")
            result[core] = int(path.read_text())
    return result


class ProcessTicks:
    """Whole thread-group deltas for a small number of already discovered processes."""

    def __init__(self):
        self.watch = {}

    def close(self):
        for handle, _ in self.watch.values():
            handle.close()
        self.watch.clear()

    def select(self, pids, known):
        self.close()
        for pid in pids[:8]:
            try:
                f = open(f"/proc/{pid}/stat", "rb", buffering=0)
            except OSError:
                continue
            try:
                name, ticks, born, _ = decode(f.read(2048))
                if (pid, born) not in known:
                    f.close()
                    continue
                self.watch[int(pid), born, name] = (f, ticks)
            except (OSError, ValueError, IndexError):
                f.close()

    def update(self):
        data = []
        for key, (handle, last) in list(self.watch.items()):
            pid, born, label = key
            try:
                name, ticks, start, _ = decode(os.pread(handle.fileno(), 2048, 0))
                if start == born and name == label and ticks >= last:
                    self.watch[key] = handle, ticks
                    data.append((label, pid, ticks-last))
                    continue
            except (OSError, ValueError, IndexError):
                pass
            handle.close()
            del self.watch[key]
        return data


class Tasks:
    """Discover active threads slowly and track a bounded set at package cadence."""
    def __init__(self):
        self.before = {}
        self.ranked = {}
        self.watch = {}
        self.handles = {}

    def discover(self, processes=None):
        groups, threads = {}, {}
        for pid in os.listdir("/proc"):
            if not pid.isdigit() or int(pid) == os.getpid():
                continue
            data = sample(f"/proc/{pid}/stat")
            if data is None:
                continue
            name, ticks, born, _ = data
            diff = ticks - self.before.get((pid, born), ticks)
            groups[pid, born] = ticks
            if not self.before and name in LABELS:
                diff = 1
            if diff > 0 or name in ("code", "codex", "python", "python3", "python3.12"):
                threads[pid] = (diff, name)
        self.before = groups
        ranked, targets = {}, {}
        ordered = sorted(threads, key=lambda key: -threads[key][0])[:24]
        for pid in ordered:
            _, name = threads[pid]
            try:
                tids = os.listdir(f"/proc/{pid}/task")
            except OSError:
                continue
            for tid in tids:
                path = f"/proc/{pid}/task/{tid}/stat"
                data = sample(path)
                if data is None:
                    continue
                _, ticks, born, cpu = data
                key = int(pid), int(tid), born
                diff = ticks - self.ranked.get(key, ticks)
                ranked[key] = ticks
                if diff > 0 or pid == tid:
                    targets[key] = (diff, path, name, ticks, cpu)
        self.ranked = ranked
        self.close()
        self.watch.clear()
        for k in sorted(targets, key=lambda k:-targets[k][0])[:20]:
            try:
                self.handles[k] = open(targets[k][1], "rb", buffering=0)
                self.watch[k] = targets[k]
            except OSError:
                continue
        if processes is not None:
            processes.select(ordered, groups)

    def close(self):
        for f in self.handles.values():
            f.close()
        self.handles.clear()

    def update(self):
        data = []
        for key, (rank, path, group, prior, cpu) in self.watch.items():
            try:
                row = decode(os.pread(self.handles[key].fileno(), 2048, 0))
            except (OSError, ValueError, IndexError):
                continue
            if row[2] != key[2]:
                continue
            _, ticks, _, last = row
            change = ticks-prior
            self.watch[key] = rank, path, group, ticks, last
            if change > 0:
                data.append((group, key[0], key[1], last, change, int(cpu != last)))
        return data


def observe(seconds, *, groups=False, sparse=False):
    if len(os.sched_getaffinity(0)) != 1 or OUT.resolve() != OUT:
        raise RuntimeError("Expected a single observer lane and a project-local output")
    roots, channels = topology()
    package, = sensors()
    OUT.mkdir(exist_ok=True)
    target = OUT/(uuid4().hex+".jsonl")
    costs, tasks = time.process_time(), Tasks()
    start = time.monotonic()
    delay, count, peak, next_core, refresh = (.20 if sparse else .075), 0, 0., start, start
    print("Passive samples", target.name, flush=True)
    with target.open("x", buffering=1) as log, ExitStack() as stack:
        stack.callback(tasks.close)
        processes = ProcessTicks() if groups else None
        if processes is not None:
            stack.callback(processes.close)
        def emit(obj):
            print(json.dumps(obj, separators=(",", ":"), allow_nan=False), file=log)
        def sensor(p):
            fd = stack.enter_context(open(p, "rb", buffering=0)).fileno()
            return lambda: int(os.pread(fd, 24, 0))//1000
        pkg = sensor(package)
        cores = {c:sensor(p) for c,p in channels.items()}
        cpu_file = stack.enter_context(open("/proc/stat", "rb", buffering=0)).fileno()
        def busy():
            return components(os.pread(cpu_file, 32768, 0))
        emit(dict(utc=time.time(), cores=roots, ticks=HZ, pid=os.getpid(), lane=list(os.sched_getaffinity(0)),
                  throttle=counters(roots), budget_s=seconds, sparse=sparse))
        last = busy()
        while (now:=time.monotonic())-start < seconds:
            temp = pkg()
            if not 0 < temp < 130:
                raise ValueError("Invalid package channel")
            peak = max(peak,temp)
            count += 1
            curr = busy()
            active = {k:sum(v)-sum(last[k]) for k,v in curr.items()}
            row = dict(t=round(time.time(),4), p=temp, tasks=tasks.update(),
                       active={k:n for k,n in active.items() if n>0})
            if sparse:
                row["components"] = {k:[a-b for a,b in zip(curr[k],last[k])]
                                     for k in row["active"]}
            last = curr
            if processes is not None:
                row["groups"] = processes.update()
            if now >= next_core or (groups and temp >= 85 and now >= next_core-(1.05 if sparse else .40)):
                row["sensors"] = {c:read() for c,read in cores.items()}
                next_core = now+(1.2 if sparse else .55)
            if now >= refresh and temp < 76:
                tasks.discover(processes)
                row.update(scanned=len(tasks.before), watched=len(tasks.watch), throttle=counters(roots))
                refresh = now+(6. if count == 1 else (36. if sparse else 18.))
            elapsed = time.monotonic()-start
            cost = time.process_time()-costs
            if count % 20 == 0:
                row.update(cost=round(cost,4), period=delay)
                if elapsed >= 8 and cost/elapsed > (.008 if sparse else .018):
                    delay = min(.25, delay*1.25)
                if sparse and elapsed >= 30 and cost/elapsed > .012:
                    raise RuntimeError("Sparse probe exceeded 1.2% of one CPU lane")
                if elapsed >= 15 and cost/elapsed > .03:
                    raise RuntimeError("Observer CPU cost exceeded 3% of one lane")
            emit(row)
            time.sleep(max(.005, now+delay-time.monotonic()))
        elapsed = time.monotonic()-start
        summary = dict(end=time.time(), seconds=round(elapsed,3), samples=count, peak=peak,
                       cpu_pct=round(100*(time.process_time()-costs)/elapsed,3), throttle=counters(roots))
        emit(summary)
        print(summary)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("seconds", choices=(30, 180, 600, 1200, 1800, 3600), type=int)
    cli.add_argument("--groups", action="store_true", help="Add up to eight whole-process counters")
    cli.add_argument("--sparse", action="store_true", help="Lower-rate counters for guard alignment")
    args = cli.parse_args()
    observe(args.seconds, groups=args.groups, sparse=args.sparse)
