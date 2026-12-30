"""Are the finished films still true today? A film is fixed once it is drawn, and what it shows and says can become false behind it.

For every film in work/films/sim four things are looked at, each by reading files and never by drawing:

    note       the file is the one that the note beside it describes, and a reel holds the films that lie there today
    take       the replay that it was drawn from is there, unchanged, and of the same run
    record     the results of the batch still say what the film says: verdict, cause, final state, count, label, the choice of the rule, and for the mock arm every sentence. The hand is still
               the one that today's code gives such a robot (film/hand.py). For the film of the design: every number is still the one in its file, and the robot has the same shape
    real arm   the film says that no real arm has moved, and none has. This becomes false with the first real trial

Writes nothing. A film that is not true any more is drawn again with --replace, or put away.
"""
import json

from . import SIM, WORK, beside, claim, design, draw, hand, match, mock, pick, proof, reel, shoot, words

PLACES = ("note", "take", "record", "real arm")


def why_not(f, *a):
    """What a function of this package complains about, as a list. SystemExit, Waits and Differs are how they say that something is wrong."""
    try:
        return f(*a)
    except (SystemExit, pick.Waits, shoot.Differs) as why:
        return [str(why)]


def files(folder, take):
    """Is everything of a take as the replay left it?"""
    lost = [f for f, digest in take["files"].items() if not (folder / f).is_file() or shoot.sha(folder / f) != digest]
    return [f"{folder}: {', '.join(lost)} missing or changed"] * bool(lost)


def load(folder):
    path = folder / "take.json"
    return json.loads(path.read_text()) if path.is_file() else None


def count(ref):
    """The count that a run picked by hand belongs to, as film/draw.py works it out."""
    return pick.count(pick.by_one_rule({"": pick.runs(ref, ref["condition"])}, pick.rule(ref["batch"]))[""], 10**6)


def scored(note):
    """Runs of the home robot. -> (what is wrong with the takes, what is wrong with the records)"""
    takes, records, plan, by_hand, seen = [], [], pick.shots(), note["picked"] == "by hand", []
    labels = {who["batch"]: who["label"] for who in plan["who"].values() if who.get("batch")}
    for r in note["runs"]:
        name = f"{r['controller']} {r['index']} {r['condition']}"
        try:
            line, now = shoot.find({k: r[k] for k in ("batch", "controller", "index", "condition", "options", "set") if k in r})
        except SystemExit as why:
            records.append(f"{name}: {why}")
            continue
        seen.append((now, dict(count=r.get("count") or (0, 0), verified=note.get("verified"))))
        records += [f"{name}: {why}" for why in (hand.aged(line["commit"], now) if "commit" in line else ())]
        folder = shoot.folder(dict(r, options=now["options"]))
        take = load(folder)
        takes += [f"{name}: {why}" for why in (files(folder, take) + [f"{folder} is of another record than the batch has today"] * (take["record"] != now) if take else [f"no take in {folder}"])]
        said = dict(final=r["final"], delivered_with_touch=r["delivered_with_touch"], cause=r["cause"])
        today = dict(final=now["hashes"].get("final"), delivered_with_touch=now["delivered_with_touch"], cause=now["cause"])
        if by_hand:
            said.update(count=r["count"], label=r["label"])
            today.update(count=why_not(count, dict(r, options=now["options"])), label=", ".join(filter(None, ("picked by hand", labels.get(r["batch"])))))
        records += [f"{name}: the film says {k} {said[k]!r}, today it is {today[k]!r}" for k in said if said[k] != today[k]]
    records += why_not(sensed, note) if by_hand else why_not(chosen, note, plan)
    owed = draw.owes(*zip(*seen)) if seen else {}
    records += [f"its card does not say: {x}" for k, x in owed.items() if note.get(k) != x] + (proof.built() if "unbuilt" in owed else [])
    return takes, records


def sensed(note):
    """Does the card say that the force sensor is a perfect one, and what the wrist weighs, where the steps of the controller need such a sensor?"""
    felt = next(filter(None, map(words.sensor, note["runs"])), "")
    return claim.missing(felt, [note.get("sensor") or ""]) if felt else []


def chosen(note, plan):
    """Does the rule still choose these requests, with these counts and labels?"""
    if note["clip"] not in plan["clips"]:
        return [f"film/shots.json has no clip {note['clip']} any more"]
    now, rooms = [r for row in pick.answer(note["clip"], plan) for r in row], pick.apart(note["clip"], plan)
    out = [f"the rule picks requests {[r['index'] for r in now]} today, the film shows {[r['index'] for r in note['runs']]}" + ", another run of the same" * ([r["index"] for r in now] == [r["index"] for r in note["runs"]])] * ([(r["who"], r["index"], r["final"]) for r in now] != [(r["who"], r["index"], r["final"]) for r in note["runs"]])
    for k, new in (("count", {r["who"]: r["count"] for r in now}), ("label", {r["who"]: plan["who"][r["who"]].get("label", "") for r in now}),
                   ("aside", {r["who"]: pick.aside(plan["who"][r["who"]], r["condition"]) for r in note["runs"]}), ("also", {r["who"]: r.get("also", "") for r in now}), ("rooms", {r["who"]: rooms.get(r["who"], "") for r in now})):
        old = {r["who"]: r.get(k, "") for r in note["runs"]}
        out += [f"the film gives the {dict(also='second count', rooms='counts by rooms').get(k, k)} {old}, today it is {new}"] * (old != new)
    often, path = pick.common(plan["clips"][note["clip"]]), plan["clips"][note["clip"]].get("verified")
    checked = claim.read(path, note["runs"][0]["controller"]) if path else None
    then = {k: v for k, v in (note.get("verified") or {}).items() if k not in ("wrist_g", "simulated_g")}           # the grams stood here until 28 December 2026: claim.missing looks at them
    out += [f"the film says of the checked claim {then}, today it is {checked}"] * (then != (checked or {}))
    out += [f"the card about the checked claim: {x}" for x in (proof.verified(checked, claim.sentences(checked)) if path else ())]
    out += [why for x in (*claim.sentences(checked), words.TUNED) for why in claim.missing(x, note.get("card_says", ()))] if path else sensed(note)           # the checked claim says it in its own words
    return out + [f"the film says that {note['runs'][0].get('often')} failures have this cause, today it is {often}"] * (note["runs"][0].get("often") != often)


def tried(note):
    """A try of the mock arm. -> (take, record): the log is read again, and every sentence of the film goes through film/proof.py, also those of an older version of the tool."""
    try:
        entry, r, of = mock.found(note["clip"])
    except (SystemExit, pick.Waits) as why:
        return [], [str(why)]
    p, run = dict(clip=note["clip"], entry=entry, record=r, of=of, commit=entry["commit"]), note["runs"][0]
    folder = mock.folder(note["clip"], entry)
    take, record = load(folder), []
    takes = [f"no take in {folder}"] if not take else files(folder, take) + [f"{folder} is of another record than the batch has today"] * (take["record"] != r) + [f"{folder}: {why}" for why in mock.stale(take, p)]
    try:
        mock.logged(p)
    except shoot.Differs as why:
        record.append(str(why))
    said, today = {k: run.get(k) for k in ("batch", "commit", "log", "log_sha256", "beside", "final", "count")}, dict(beside=entry.get("beside"), batch=entry["batch"], commit=entry["commit"], log=mock.short(entry["log"]), log_sha256=entry["sha256"], final=entry["final"], count=of)
    record += [f"the film says {k} {said[k]!r}, today it is {today[k]!r}" for k in said if said[k] != today[k]]
    if take and not takes:
        record += [f"it says what is not borne out: {x}" for x in proof.tried(take, dict(note["words"], steps=mock.said(take)["steps"])) if not x.startswith("end: ")]
    return takes, record


def pair(note):
    """A phone's film beside its replay: is the log still the one, is the film, and are they still what they were called, a real film of this very trial or one that nothing ties to a real trial?"""
    film, log = WORK / note["film"]["file"], WORK / note["log"]["file"]
    gone = [f"{path} is gone or was changed" for path, digest in ((film, note["film"]["sha256"]), (log, note["log"]["sha256"])) if not path.is_file() or shoot.sha(path) != digest]
    where = SIM / "takes" / "arm" / f"{log.stem}-{note['log']['sha256'][:8]}"

    def called():
        now = beside.LABEL[beside.whose(film, log)[0] is not None]
        says = note.get("label") if note["real"] == (note.get("label") == beside.LABEL[True]) else None          # an older version of the tool said TEST FILM
        return [f"its left half says {says or 'what nobody had checked'!r}, and today that is {now!r}"] * (says != now)
    return [f"no take in {where}"] * (load(where) is None), gone or why_not(called)


def program(note):
    """A remark when the program of the mock arm has changed since: the film stays true, but it does not show what the arm does today."""
    from arm import trial
    try:
        then, now = mock.found(note["clip"])[1]["hashes"].get("code"), trial.plays_hash()
    except (SystemExit, pick.Waits, KeyError):
        return []
    return [f"it shows the arm's program {str(then)[:8]}, and today's is {now[:8]}: newer tries are needed if it is to show what the arm does now"] * (then != now)


def arm_moved(note):
    """What is wrong with the words about the real arm; None when the film has none."""
    says = note.get("words", {}).get("end", "")
    if not says.startswith("No real arm"):
        return None
    now = mock.still_no_arm()
    return [] if now == says else [f"it says {says!r}, but there is a log or a film of the real arm by now"]


def one(path):
    """-> ({place: [what is wrong], or None where it does not apply}, remarks) of one film"""
    note = path.with_suffix(".json")
    try:
        note = json.loads(note.read_text())
        z = dict(note=[f"the file is not the one that {path.stem}.json describes"] * (shoot.sha(path) != note["sha256"]), take=None, record=None)
        remarks = [f"its note calls it {note['file']}"] * (note["file"] != path.name) + ["it was drawn by code that was not committed"] * ("+" in note["drawn_by"])
        if note["kind"] == "reel":
            z["note"] += spliced(note)
            z["record"] = why_not(carded, note)
        else:
            z["take"], z["record"] = dict(arm=tried, beside=pair, design=design.today).get(note["kind"], scored)(note)
        remarks += program(note) if note["kind"] == "arm" else []
        z["real arm"] = in_reel(note) if note["kind"] == "reel" else arm_moved(note)
    except FileNotFoundError:
        return dict(note=["there is no note beside it"], take=None, record=None, **{"real arm": None}), []
    except (ValueError, KeyError, TypeError) as why:
        return dict(note=[f"its note can't be read: {type(why).__name__} {why}"], take=None, record=None, **{"real arm": None}), []
    return z, remarks


def spliced(note):
    """Parts of a reel whose films are not the ones that lie there today."""
    out = []
    for p in note["parts"]:
        film = SIM / f"{p['clip']}.mp4"
        if not film.is_file() or shoot.sha(film) != p["sha256"]:
            out.append(f"{p['clip']} was drawn again or taken away since")
        else:
            out += [f"{p['clip']}: {why}" for k, whys in one(film)[0].items() if k != "real arm" for why in whys or ()]
    return out


def carded(note):
    """The title cards of a reel, with every number read from its file once more. One that the plan has dropped or worded anew is out of date too."""
    told = note.get("cards", [["cards without a note", ""]])
    now = [list(x) for x in reel.cards(pick.shots()["reel"])] if told else []
    return [f"a card says {' / '.join(x)!r}, and today no card of film/shots.json says that" for x in told if list(x) not in now]


def in_reel(note):
    """The words about the real arm stand on the last card, and on the end card of a clip. Does the reel show that much of the film?"""
    now = mock.still_no_arm()
    told = [x for _, x in note.get("cards", ()) if "No real arm" in x]
    out = [f"a card says {x!r}, but there is a log or a film of the real arm by now" for x in told if now not in x] if told else None
    for p in note["parts"]:
        path = SIM / f"{p['clip']}.json"
        z = json.loads(path.read_text()) if path.is_file() else {}
        if p["from_s"] + p["length_s"] > z.get("card_at", 1e9) and (said := arm_moved(z)) is not None:
            out = (out or []) + [f"{p['clip']}: {why}" for why in said]
    return out


def main(names=()):
    paths = [p for p in sorted(SIM.glob("*.mp4")) if not p.name.endswith(".partial.mp4")]
    if lost := [n for n in names if n not in [p.stem for p in paths]]:
        raise SystemExit(f"No finished film {', '.join(lost)} in {SIM}")
    paths, bad = [p for p in paths if not names or p.stem in names], {}
    wide = max([len(p.stem) for p in paths], default=0) + 2
    print("film".ljust(wide) + "".join(k.ljust(10) for k in PLACES))
    for path in paths:
        z, remarks = one(path)
        print(path.stem.ljust(wide) + "".join((("not said" if k == "real arm" else "-") if z[k] is None else "NO" if z[k] else "true").ljust(10) for k in PLACES))
        lines = [f"{k}: {why}" for k in PLACES for why in z[k] or ()]
        for line in lines[:6] + [f"and {len(lines) - 6} more"] * (len(lines) > 6) + [f"remark: {x}" for x in remarks]:
            print(f"    {line}")
        if lines:
            bad[path.stem] = json.loads(path.with_suffix(".json").read_text()).get("clip") if path.with_suffix(".json").is_file() and "can't be read" not in lines[0] else None
    print(f"{len(paths) - len(bad)} of {len(paths)} finished films are true today" + f". To be drawn again, or put away: {', '.join(bad)}" * bool(bad))
    if bad:
        print(f"  python -m film away {' '.join(map(repr, bad))}")
    plan = pick.shots()["clips"]
    for name, clip in bad.items():
        if clip == name and name in plan:
            print("  " + f"python -m film shoot {name}; " * (plan[name]["kind"] != "design") + f"python -m film draw {name} --replace")
    if bad:
        raise SystemExit(1)
