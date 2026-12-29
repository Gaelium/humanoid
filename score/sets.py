"""Request sets. Every room is stored in full, so a set does not depend on generator code that may drift.

    python -m score.sets check            hashes of the sets against score/scenes/index.json
    python -m score.sets dev              writes score/scenes/dev150.json. Done once; refuses to do it again
    python -m score.sets final --out DIR  writes a new final set outside the repository and its hash inside
    python -m score.sets once NAME        draws a new set that can be opened for one claim only, see below
    python -m score.sets claim NAME --commit REV --jobs FILE --say "SENTENCE" --out FILE     opens it
    python -m score.sets retire NAME      makes a used one a development set
    python -m score.sets public           writes score/scenes/fresh7.json by the rule below. Done once; refuses to do it again

``dev150``      150 development requests, 10 per task, 75 in familiar and 75 in unfamiliar rooms. Look at them freely.
``final1500``   100 per task, 25 per cell. Outside the repository, opened only for a claim. The seeds come from a
               random salt inside the file, so the committed generator cannot rebuild it.
``homesone``.. the public G7 requests, for old rows only
``fresh7``      440 public requests for the trials of round 7 of package 3, built by the generator of dev150, see THE FRESH BLOCK below

Once sets: 150 requests that nobody has seen, built like dev150, for ONE claim. How the lead uses one, with once01 as the example:
  1. python -m score.sets once once01     on the branch that will be frozen. Commit score/scenes/index.json: it gets the hash and the size of the set and
     nothing else. The set itself is work/once/once01.once, packed, so that no text search can print a room. No command shows anything of it.
  2. Freeze the controller: one commit that has this index and everything both sides of the claim need. Every new switch is off by default, so
     baseline and new controller run from the same commit.
  3. Write the job list, without looking at anything: both sides, all 150 requests, the conditions of the claim. For example
     python -m score.run jobs --set once01 --conditions none,firstbuild > jobs.jsonl, and the same with --more '{"options": ...}' >> jobs.jsonl
  4. python -m score.sets claim once01 --commit REV --jobs jobs.jsonl --say "With these options known delivers more at firstbuild than without" --out claimed.jsonl
     The sentence says what is claimed, for which condition and column. It goes to work/once/opened.jsonl with the commit and the hash of every job, before there
     is any result. claimed.jsonl holds the same jobs with the number of the claim. There is no way back: a second claim on this set is refused.
     So everything that is needed afterwards is tried first, and the list is written before the opening is on record. If the output, the index or the folder in
     which the queue unpacks commits can't be written, the command says so and the set stays shut.
     The claim also stands in score/scenes/index.json from now on: commit that, so that a lost log doesn't make the set look unseen.
  5. python -m simq submit --batch NAME --track pkg2 --commit REV --entry score.run:one --jobs claimed.jsonl, then score.table and score.table compare. The separate
     agent who checks the claim submits the same list again under another batch name.
  6. python -m score.sets retire once01   when the result has been read and checked. It writes the rooms to score/scenes/once01.json: commit them. From then on
     it is a development set like dev150. The same runs give the same final states there.
A job of a once set checks for itself, before it reads a room: that the set was opened with this number, that it runs in the queue's export of the
claimed commit, and that it is a job of the claimed list, to the letter. So a smoke run, another commit and a job that was changed or added later are all
refused. This stops mistakes. Somebody who wants to can unpack the file by hand, as with the final set.
Seeds are 2,000,000,000 to 4,292,000,000. dev150 (61 million), the public G7 requests (12 million), fable/holdout.py (from 53.1 million) and the final set (100 million to
1,999,999,999) lie below, cxbench far above (from 2**52). They fit 32 bits with everything that is added to a seed (up to 1,000,003), and numpy takes them.
``--first 15`` with a name that begins with "try" draws a throw-away set for tests, one request per task.

THE FRESH BLOCK, by leave of the lead (29 December 2026), rule committed before the first room was made. Name fresh7, kind "public". Its tasks and numbers stand in FRESH, in that order: for bowl, plate, bin, mug, palmbrush,
scrubber, handoff, spoon and cup the cells same, room, item, both in turn, so half of them are familiar; for shelf, block, drawer, cupboard, sink and rack room and both in turn, all unfamiliar. The seed of request k of a task is
70,000,000 + 1,000 times the place of the task in FULL + k. With all that is added to a seed they stay under 72 million, and no other set has seeds from 70,000,000 to 79,999,999. Every room is taken as it comes: one that does not fit
together stops the draw. The hidden errors come from a random salt in the file, as in dev150. The block is for development and never for a claim: claim, admit and plant/claimed6.py refuse it. Which step of round 7 may look at which of its
requests, and in which order, stands in plant/plan7.json. Whoever tunes something on a request takes it out of there.
"""
import argparse
import copy
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import zlib

ROOT = Path(__file__).resolve().parents[1]
SCENES = Path(__file__).resolve().parent / "scenes"
INDEX = SCENES / "index.json"
CELLS = ("same", "item", "room", "both")
FAMILIAR = ("same", "item")
DEV, FINAL = "dev150", "final1500"
DEV_ORIGIN = 61_000_000
PUBLIC, PUBLIC_ORIGIN = "fresh7", 70_000_000
FRESH = dict(bowl=60, plate=60, bin=40, mug=20, palmbrush=40, scrubber=40, shelf=40, handoff=40, spoon=20, cup=20, block=12, drawer=12, cupboard=12, sink=12, rack=12)
STRANGE = ("shelf", "block", "drawer", "cupboard", "sink", "rack")      # in FRESH only in unfamiliar rooms
ONCE = 2_000_000_000, 4_292_000_000             # first seed of a once set, and the end
G7 = ("homesone", "homestwo", "homesthree", "homesfour", "homesfive")
ROOM = 20e6                                     # bytes that must be free where a claim writes
_cache = {}


def case(task, cell, seed):
    from fable.control import TASK_OPTIONS
    from robot import home_holdout as rooms
    room = rooms.unseen(task, seed, cell)
    margin = min(rooms.structural_margins(room))
    if margin < 0.:
        raise ValueError(f"{task} {cell} {seed} does not fit together ({1000 * margin:.1f} mm). Do not draw it again: fix the generator")
    # cohort.requests drops these options, and plates, bowls and spoons then fail for want of a load reading.
    return dict(task=task, cell=cell, seed=seed, options=TASK_OPTIONS.get(task, {}), room=room)


def dev_cells(j):
    """Ten cells for task j: two of each, one more familiar and one more unfamiliar. The first two differ in room."""
    order = [("same", "room"), ("item", "both"), ("both", "same"), ("room", "item")][j % 4]
    rest = [c for c in CELLS if c not in order]
    more = (("same", "item")[j % 2], ("room", "both")[(j // 2) % 2])
    return [*order, *rest, *order, *rest, *more]


def dev():
    from robot.home_layout import FULL
    cells = [dev_cells(j) for j in range(len(FULL))]
    return [case(task, cells[j][k], DEV_ORIGIN + 100 * k + 4 * j + CELLS.index(cells[j][k]))
            for k in range(10) for j, task in enumerate(FULL)]


def public():
    """[(task, cell, seed)] of the fresh block, without making a room."""
    from robot.home_layout import FULL
    turn = lambda task: ("room", "both") if task in STRANGE else ("same", "room", "item", "both")
    return [(task, turn(task)[k % len(turn(task))], PUBLIC_ORIGIN + 1000 * FULL.index(task) + k) for task, n in FRESH.items() for k in range(n)]


def final(salt):
    """Seeds from 100,000,000 up: clear of G7, dev150 and every reserved range below that."""
    from robot.home_layout import FULL
    out = []
    for k in range(25):
        for task in FULL:
            for cell in CELLS:
                x = hashlib.sha256(f"{salt}|{task}|{cell}|{k}".encode()).digest()
                out.append(case(task, cell, 100_000_000 + int.from_bytes(x[:8], "big") % 1_900_000_000))
    if len({c["seed"] for c in out}) != len(out):
        raise ValueError("Repeated seed")
    return out


def once(salt, count=150):
    """As dev, with seeds from the salt."""
    from robot.home_layout import FULL
    low, end = ONCE
    seed = lambda task, k: low + int.from_bytes(hashlib.sha256(f"{salt}|once|{task}|{k}".encode()).digest()[:8], "big") % (end - low)
    cells = [dev_cells(j) for j in range(len(FULL))]
    try:
        out = [case(task, cells[j][k], seed(task, k)) for k in range(count // len(FULL)) for j, task in enumerate(FULL)]
    except ValueError:                                  # its text names a request
        raise ValueError("A room of the new set does not fit together. Nothing was written, and nothing is shown. Fix the generator first") from None
    if len({c["seed"] for c in out}) != count:
        raise ValueError("Repeated seed, or a number of requests that is no multiple of 15. Nothing was written")
    return out


def packed(name, salt, cases):
    text = json.dumps(dict(name=name, salt=salt, created=datetime.date.today().isoformat(), cases=cases), sort_keys=True)
    return text.replace('{"cell"', '\n{"cell"') + "\n"


def listed():
    return json.loads(INDEX.read_text()) if INDEX.exists() else {}


def enter(name, entry):
    INDEX.write_text(json.dumps(dict(listed(), **{name: entry}), indent=1, sort_keys=True) + "\n")
    return entry


def store(path, name, salt, cases, **more):
    with open(path, "x") as f:                          # frozen: an existing set is never replaced
        f.write(packed(name, salt, cases))
    if name in listed():
        raise ValueError(f"{name} is already in the index")
    return enter(name, dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), cases=len(cases), **more))


# --- once sets --------------------------------------------------------------------------------------
def is_once(name):
    return listed().get(name, {}).get("kind") == "once"


def home():
    """work/once, from a worktree and from an export of the queue."""
    return (ROOT.parents[2] if running() else ROOT.parent) / "once"         # work/simq/src/COMMIT or work/TRACK


def draw(name, count=150):
    if not re.fullmatch(r"[a-z][a-z0-9-]*", name) or name in (DEV, FINAL, PUBLIC, *G7) or name in listed() or (SCENES / f"{name}.json").exists() or (home() / f"{name}.once").exists():
        raise ValueError(f"{name} is taken, or no name in small letters and digits")
    if count != 150 and not (name.startswith("try") and count in range(15, 150, 15)):
        raise ValueError("A set has 150 requests. Only a throw-away one, whose name begins with try, may have 15, 30 and so on")
    key = secrets.token_hex(16)
    data = zlib.compress(packed(name, key, once(key, count)).encode(), 9)
    home().mkdir(exist_ok=True)
    path = home() / f"{name}.once"
    with open(path, "xb") as f:
        f.write(data)
    path.chmod(0o400)
    return enter(name, dict(kind="once", sha256=hashlib.sha256(data).hexdigest(), cases=count, bytes=len(data)))


def claims():
    """{set: its claim}, from the log of the once sets."""
    book = home() / "opened.jsonl"
    return {x["set"]: x for x in map(json.loads, book.read_text().splitlines())} if book.exists() else {}


def print_of(p):
    """Hash of a job without the number of its claim."""
    return hashlib.sha256(json.dumps({k: v for k, v in p.items() if k != "claim"}, sort_keys=True).encode()).hexdigest()


def spent(name, z):
    return (f"{name} was opened on {z['at']} for commit {z['commit'][:9]} and the claim \"{z['say']}\". A set is unseen only once. "
            f"Draw a new one for a new claim: python -m score.sets once NAME")


def missing(out=None):
    """What a claim needs once its opening is on record and would not find now, in words. Looks only. A set that is open and has no job list is spent for nothing.
    out: the file for the jobs."""
    if out is not None:
        folder = out.absolute().parent
        if os.path.lexists(out):
            yield f"{out} is there already, and --out must be a new file"
        elif not folder.is_dir():
            yield f"{folder}, the folder of --out, is not there"
        elif not os.access(folder, os.W_OK | os.X_OK):
            yield f"nothing can be written into {folder}, the folder of --out"
    for path in (INDEX, home() / "opened.jsonl"):
        if not os.access(path if path.exists() else path.parent, os.W_OK):
            yield f"{path} can't be written"
    queue = Path(os.environ.get("SIMQ_HOME") or ROOT.parent / "simq").absolute()           # as simq/store.py
    if queue.resolve().parent != home().parent.resolve():
        yield f"the queue lies in {queue} (SIMQ_HOME), and its jobs look for the set in {queue.parent / 'once'}, not in {home()}"
    exports = queue / "src"
    there = next(p for p in (exports, *exports.parents) if p.exists())                      # the queue makes the rest itself
    if not there.is_dir() or not os.access(there, os.W_OK | os.X_OK):
        yield f"the queue can't unpack the commit into {exports}: nothing can be written into {there}"
    for folder in dict.fromkeys(p for p in (out and out.absolute().parent, INDEX.parent, home(), there) if p and p.is_dir()):
        if shutil.disk_usage(folder).free < ROOM:
            yield f"less than {ROOM / 1e6:.0f} MB are free on the disk of {folder}"


def put(name, log, line):
    """``line`` at the end of the open, unbuffered ``log``, the whole of it or nothing: with half a line in it no command could read the log any more, for any set."""
    end, rest = os.fstat(log.fileno()).st_size, line.encode()
    try:
        while rest:
            rest = rest[log.write(rest):]
    except BaseException as error:
        log.truncate(end)
        if isinstance(error, OSError):
            raise ValueError(f"{name} was not opened: {log.name} can't be written ({error.strerror})") from None
        raise


def claim(name, rev, jobs, say, out=None):
    """Opens a once set for one claim -> its jobs with the number of the claim. ``out``: a new file for them. It is written before the opening is on record, and taken away again if that is refused."""
    entry = listed().get(name, {})
    if entry.get("kind") == "public" or name == PUBLIC:
        raise ValueError(f"{name} is a public block for trying steps, and never for a claim")
    if entry.get("kind") != "once":
        raise ValueError(f"{name} is no once set" + (", it is open to everybody" if name in listed() else " of this checkout"))
    if name in claims() or "claim" in entry:
        raise PermissionError(spent(name, claims().get(name) or entry))
    if len(say.strip()) < 20:
        raise ValueError("Say in a sentence what is claimed: which options, against what, which condition")
    git = lambda *a: subprocess.run(["git", *a], cwd=ROOT, capture_output=True, text=True)
    commit = git("rev-parse", "--verify", rev + "^{commit}").stdout.strip()
    there = git("show", f"{commit}:{INDEX.relative_to(ROOT)}").stdout if commit else ""
    if not commit or json.loads(there or "{}").get(name) != entry or "claim" in entry:
        raise ValueError(f"{rev} is no commit that has {name} in its index. Commit score/scenes/index.json before you freeze the controller")
    if hashlib.sha256((home() / f"{name}.once").read_bytes()).hexdigest() != entry["sha256"]:
        raise ValueError(f"{name}.once is not the frozen set")
    if not jobs or any(p.get("set") != name or p.get("index") not in range(entry["cases"]) or not isinstance(p.get("conditions"), list) or "claim" in p for p in jobs):
        raise ValueError(f"The list must hold jobs of score.run:one on {name}, without a claim, and nothing else")
    prints = [print_of(p) for p in jobs]
    if len(set(prints)) != len(prints):
        raise ValueError("A job is in the list twice")
    if wrong := list(missing(out)):
        raise ValueError(f"{name} was not opened: {'; '.join(wrong)}")
    number = f"{name}-" + hashlib.sha256("|".join([commit, say, *prints]).encode()).hexdigest()[:12]
    claimed = [dict(p, claim=number) for p in jobs]
    if out is not None:
        write_new(name, out, "".join(json.dumps(p, sort_keys=True) + "\n" for p in claimed))
    on_record = False
    try:
        with open(home() / "opened.jsonl", "ab", buffering=0) as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            if name in claims():
                raise PermissionError(spent(name, claims()[name]))
            put(name, f, json.dumps(dict(set=name, claim=number, commit=commit, say=say, at=datetime.datetime.now().isoformat(timespec="seconds"), jobs=prints)) + "\n")
            on_record = True
    except BaseException:
        if out is not None and not on_record:           # also when somebody else has just opened it with the very same claim: that one has a list of its own
            out.unlink(missing_ok=True)
        raise
    try:
        enter(name, dict(entry, claim=number, commit=commit, say=say, at=claims()[name]["at"]))     # to be committed: a lost log doesn't make the set unseen again
    except OSError as error:
        raise OSError(f"{name} IS OPEN for claim {number}" + f", and its jobs are in {out}" * (out is not None) + f". Only {INDEX} could not be written ({error.strerror}): copy the claim there from {home() / 'opened.jsonl'}") from None
    return claimed


def write_new(name, out, text):
    """A new file in one piece or none."""
    try:
        f = open(out, "x")
    except OSError as error:
        raise ValueError(f"{name} was not opened: {out} can't be written ({error.strerror})") from None
    try:
        with f:
            f.write(text)
    except OSError as error:
        out.unlink()
        raise ValueError(f"{name} was not opened: {out} can't be written ({error.strerror})") from None


def running():
    """The commit whose export by the queue this code is, or None."""
    return ROOT.name if re.fullmatch("[0-9a-f]{40}", ROOT.name) and not (ROOT / ".git").exists() else None


def opened(name, number):
    """The claim for which a once set is open to this process, or an error that says why it is shut."""
    z = claims().get(name)
    if z is None:
        raise PermissionError(f"{name} is shut. It opens for one claim: python -m score.sets claim {name}, see python -m score.sets --help")
    if number != z["claim"]:
        raise PermissionError(spent(name, z) if number else f"{name} is open for claim {z['claim']} only, and this job names none")
    if running() != z["commit"]:
        raise PermissionError(f"{name} is open for commit {z['commit'][:9]} in the queue only, and this is {(running() or 'a working tree')[:14]}")
    return z


def admit(p):
    """score.run asks this first: may the job ``p`` see its set?"""
    if p["set"] == PUBLIC and p.get("claim"):
        raise PermissionError(f"{PUBLIC} is a public block for trying steps. No job on it belongs to a claim")
    if is_once(p["set"]) and print_of(p) not in opened(p["set"], p.get("claim"))["jobs"]:
        raise PermissionError(f"This job is not in the list for which {p['set']} was opened. The list was fixed with the claim")


def retire(name):
    """A used once set becomes a development set. Its rooms come into the repository."""
    if not is_once(name):
        raise ValueError(f"{name} is no once set of this checkout")
    if name not in claims():
        raise PermissionError(f"{name} has not been used. It stays shut until it is opened for a claim")
    data = (home() / f"{name}.once").read_bytes()
    if hashlib.sha256(data).hexdigest() != listed()[name]["sha256"]:
        raise ValueError(f"{name}.once is not the frozen set")
    text = zlib.decompress(data).decode()
    with open(SCENES / f"{name}.json", "x") as f:
        f.write(text)
    return enter(name, dict(kind="development", sha256=hashlib.sha256(text.encode()).hexdigest(), cases=len(json.loads(text)["cases"]),
                            once=listed()[name]["sha256"], claim=claims()[name]["claim"], retired=datetime.date.today().isoformat(),
                            **{k: listed()[name][k] for k in ("at", "commit", "say") if k in listed()[name]}))         # what was claimed stays on record


def path_of(name):
    if name == DEV or listed().get(name, {}).get("kind") in ("development", "public"):
        return SCENES / f"{name}.json"
    if is_once(name):
        return home() / f"{name}.once"
    if name != FINAL:
        raise FileNotFoundError(f"{name} is no set of this checkout: score/scenes/index.json does not name it")
    if os.environ.get("SCORE_FINAL"):
        return Path(os.environ["SCORE_FINAL"])
    for p in ROOT.parents:                              # work/final from a worktree and from a simq export
        if (p / "final" / f"{name}.json").exists():
            return p / "final" / f"{name}.json"
    raise FileNotFoundError(f"{name}.json is on the machine that generated it, in work/final")


def read(name, claim=None):
    if name == FINAL and not (isinstance(claim, str) and len(claim.strip()) >= 20):
        raise PermissionError(f"{FINAL} is opened only for a claim: give its commit and the claim itself in 'claim'")
    if (name not in _cache or _cache[name].get("once")) and is_once(name):      # at every call: a set that is in the cache is as shut as before
        opened(name, claim)
    if name not in _cache:
        path = path_of(name)
        data = path.read_bytes()
        if hashlib.sha256(data).hexdigest() != json.loads(INDEX.read_text())[name]["sha256"]:
            raise ValueError(f"{path} is not the frozen set")
        _cache[name] = dict(json.loads(zlib.decompress(data)), once=True) if is_once(name) else json.loads(data)
    if name == FINAL:
        book = path_of(name).with_name("opened.jsonl")  # who opened it, once per claim
        if claim not in (json.loads(x)["claim"] for x in (book.read_text().splitlines() if book.exists() else ())):
            with open(book, "a") as f:
                f.write(json.dumps(dict(claim=claim, at=datetime.datetime.now().isoformat(timespec="seconds"))) + "\n")
    return _cache[name]


def identity(name, index):
    """What a request is, for a run that left no record. Opens no final or once set: the order is that of ``final``, and of ``dev``."""
    from robot.home_layout import FULL
    if name == FINAL:
        task, cell, seed = FULL[index // len(CELLS) % len(FULL)], CELLS[index % len(CELLS)], None
    elif is_once(name):
        j = index % len(FULL)
        task, cell, seed = FULL[j], dev_cells(j)[index // len(FULL)], None
    else:
        task, cell, seed = (request(name, index)[k] for k in ("task", "cell", "seed"))
    return dict(set=name, index=index, task=task, cell=cell, familiar=cell in FAMILIAR, seed=seed)


def request(name, index, claim=None):
    """One request as the runner needs it. Nothing here goes to a controller as it is."""
    if name in G7:
        from fable import g7
        from robot import home_domain as domain
        old, = [r for r in g7.requests(blocks=[G7.index(name)]) if r["index"] == index]
        from fable.control import TASK_OPTIONS
        c = dict(task=old["task"], cell=old["cell"], seed=old["seed"], options=TASK_OPTIONS.get(old["task"], {}),
                 room=domain.conditions(dict(old, mode="M")))
    else:
        c = copy.deepcopy(read(name, claim)["cases"][index])
    return dict(c, set=name, index=index, familiar=c["cell"] in FAMILIAR)


def salt(name, claim=None):
    return read(DEV if name in G7 else name, claim)["salt"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("check", "dev", "final", "once", "claim", "retire", "public"))
    ap.add_argument("name", nargs="?", help="of a once set")
    ap.add_argument("--out", type=Path, help="final: a folder; claim: the file for the jobs")
    ap.add_argument("--first", type=int, default=150, help="once: fewer requests, only for a set whose name begins with try")
    ap.add_argument("--commit", help="claim: the frozen commit")
    ap.add_argument("--jobs", type=Path, help="claim: the job list, one JSON object per line")
    ap.add_argument("--say", default="", help="claim: what is claimed, in a sentence")
    a = ap.parse_args()
    if a.do in ("once", "claim", "retire"):
        if not a.name:
            raise SystemExit(f"python -m score.sets {a.do} NAME")
        try:
            if a.do == "once":
                z = draw(a.name, a.first)
                print(f"{a.name}: {z['cases']} requests, {z['bytes']} bytes, sha256 {z['sha256']}. Commit score/scenes/index.json. The set stays shut until it is opened for a claim")
            elif a.do == "claim":
                if not (a.commit and a.jobs and a.out):
                    raise ValueError("A claim needs --commit, --jobs, --say and --out, and --out must be a new file")
                jobs = claim(a.name, a.commit, [json.loads(x) for x in a.jobs.read_text().splitlines() if x.strip()], a.say, a.out)
                print(f"{a.name} is open for claim {jobs[0]['claim']} and for nothing else: {len(jobs)} jobs in {a.out}")
            else:
                z = retire(a.name)
                print(f"{a.name} is a development set now: {z['cases']} requests in score/scenes/{a.name}.json. Commit it with the index")
        except (ValueError, OSError) as error:
            raise SystemExit(str(error))
    elif a.do == "check":
        for name, z in json.loads(INDEX.read_text()).items():
            try:
                same = hashlib.sha256(path_of(name).read_bytes()).hexdigest() == z["sha256"]
            except FileNotFoundError as e:
                same = e
            state = "" if z.get("kind") != "once" else ", used" if name in claims() else ", shut"
            print(name, z["cases"], "requests,", ("as frozen" if same is True else str(same or "CHANGED")) + state)
    elif a.do == "dev":
        print(store(SCENES / f"{DEV}.json", DEV, secrets.token_hex(16), dev()))
    elif a.do == "public":
        print(store(SCENES / f"{PUBLIC}.json", PUBLIC, secrets.token_hex(16), [case(*x) for x in public()], kind="public"))
    else:
        if a.out is None or ROOT in (a.out.resolve(), *a.out.resolve().parents):
            raise SystemExit("--out must be a folder outside the repository")
        a.out.mkdir(parents=True, exist_ok=True)
        key = secrets.token_hex(16)
        path = a.out / f"{FINAL}.json"
        print(store(path, FINAL, key, final(key)))
        path.chmod(0o400)


if __name__ == "__main__":
    main()
