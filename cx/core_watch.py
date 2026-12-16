"""Read-only checks on the CPU lanes reserved for the device supervisor."""
from pathlib import Path


class Lanes:
    """Match each pinned CPU to a coretemp label, never a guessed channel number."""
    def __init__(self, guard, worker, root=Path("/sys")):
        self.paths = []
        for cpu in (guard, worker):
            base = root/"devices/system/cpu"/f"cpu{cpu}"
            core = int((base/"topology/core_id").read_text())
            matches = [label for label in (root/"class/hwmon").glob("hwmon*/temp*_label")
                       if (label.parent/"name").read_text().strip() == "coretemp"
                       and label.read_text().strip() == f"Core {core}"]
            if len(matches) != 1:
                raise RuntimeError("No unique coretemp label")
            self.paths.append((matches[0].with_name(matches[0].name.replace("_label", "_input")),
                               base/"thermal_throttle/core_throttle_count"))
        if self.paths[0][0] == self.paths[1][0]:
            raise RuntimeError("Use different physical cores")
        self.initial = tuple(int(path.read_text()) for _, path in self.paths)
        self.check(self.read())

    def read(self):
        row = {}
        for key, (temp, counter), initial in zip(("guard", "worker"), self.paths, self.initial):
            row["core_"+key] = int(temp.read_text())/1000.
            row["throttle_"+key] = int(counter.read_text())-initial
        return row

    @staticmethod
    def check(row):
        for key in ("guard", "worker"):
            if row["throttle_"+key] != 0 or not 0 < row["core_"+key] < 94:
                raise RuntimeError("Pinned core throttled or invalid temperature")


def stopped(pid, root=Path("/proc")):
    """Require stopped threads throughout our worker tree. A race denies deferral."""
    try:
        pending = {int(pid)}
        seen = set()
        while pending:
            current = pending.pop()
            seen.add(current)
            tasks = list((root/str(current)/"task").iterdir())
            if not tasks:
                return False
            for task in tasks:
                status = (task/"status").read_text().splitlines()
                if not any(row.startswith("State:") and row.split()[1] == "T" for row in status):
                    return False
                pending.update({int(i) for i in (task/"children").read_text().split()} - seen)
    except (OSError, ValueError, IndexError):
        return False
    return True
