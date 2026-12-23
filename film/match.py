"""Ties the phone films of real trials to the logs of these trials and says what is missing. Reads the films, copies nothing, deletes
nothing and writes nothing into their folder: the index is work/films/real.json.

A trial is a line of package 4's tries.jsonl (run/1, source real) with its log ID.jsonl (robot-run/1) beside it, or a log of the
real arm that has no line, because the program broke off. A film belongs to a trial, in this order,
  confirmed  when the owner has said so: python -m film confirm FILM TRIAL. The decision stands in the index and follows the film's content
  id         when the trial's id stands in its file name; capitals, spaces and other separators do not matter
  record     when the trial's record names the file
  time       when it was recorded over exactly one trial that has no film yet, and no other film was
A tie by id or record is certain only if the film was recorded during that trial. All others, and every tie by time alone, are guesses: they
are printed for the owner to confirm and do not count. Nor does a film count that gives no picture. Anything else is left open and
listed. A missing film does not void a trial, but the count says how many are missing.
"""
import datetime
import json
from pathlib import Path
import re
import sys

from rig import record

from . import FILMS, REAL, WORK, clip, safe
from .shoot import sha

KINDS = tuple(".mp4 .mov .m4v .3gp .3g2 .mts .m2ts .hevc .h265 .h264 .avi .mkv .webm .mpg .mpeg .wmv".split())
SLACK = datetime.timedelta(seconds=10)
UTC = datetime.timezone.utc
ID = re.compile(r"-([a-z]\w*-[a-z]+-\d{1,3})(?=-)")           # what looks like PREDICTION-OBJECT-NN in a name


def when(text):
    if not text:
        return None
    t = datetime.datetime.fromisoformat(str(text).replace("Z", "+00:00"))
    return t if t.tzinfo else t.replace(tzinfo=UTC)


def plain(name):
    """Letters and digits, one dash between groups, with a dash at both ends so that block-1 is not found in block-10."""
    return "-" + re.sub(r"[^a-z0-9]+", "-", name.lower()).strip("-") + "-"


def logged(path):
    """-> (header, seconds from the first to the last time in the log, reason it ended or None). A log whose last line was cut
    off, because the laptop or the program stopped, is read up to there. None if it is no log of an arm."""
    rows = []
    for line in path.read_text(errors="replace").splitlines():
        try:
            rows.append(json.loads(line))
        except ValueError:
            break
    if not rows or not isinstance(rows[0], dict) or rows[0].get("format") != record.STREAM:
        return None
    times = [r["t"] for r in rows if isinstance(r.get("t"), (int, float))]
    end = rows[-1] if rows[-1]["kind"] == "end" else {}
    return rows[0], (max(times) - min(times) if times else 0.), end.get("stop")


def lines(path):
    """-> (records of a tries.jsonl, [what is wrong with which line]). A line that was cut off, because the laptop or the program stopped,
    is left out. When the next record was written straight behind it, that one is still read."""
    good, bad = [], []
    for n, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
        if not line.strip():
            continue
        for start in sorted({0, max(0, line.rfind('{"format"'))}):
            try:
                r = json.loads(line[start:])
                q = r["request"]
                good.append((str(r.get("trial") or f"{q['set']}-{q['task']}-{q['index']:02d}"), r, r["source"] == "real", r["delivered"]))
                break
            except (ValueError, KeyError, TypeError, AttributeError):
                bad += [f"{path}, line {n}: cut off or damaged"] * (not start)
    return good, bad


def trials(folders):
    """-> ({id: trial} for every motion of the real arm that these folders know of, [files that are no log], [damaged lines])"""
    out, unread, broken = {}, [], []
    for folder in map(Path, folders):
        rows = {}
        if (folder / "tries.jsonl").exists():
            good, bad = lines(folder / "tries.jsonl")
            broken += bad
            for name, r, real, _ in good:
                if real:
                    broken += [f"{folder / 'tries.jsonl'}: two lines for {name}, the last one counts"] * (name in rows)
                    rows[name] = r
        logs = {}
        for p in (*sorted(folder.glob("*.jsonl")), *sorted(folder.glob("*.old"))):          # .old, from arm/run.py: an earlier motion of that name
            if p.name != "tries.jsonl":
                got = logged(p)
                if got:
                    logs[p.name.removesuffix(".old") if p.suffix == ".old" else str(got[0].get("trial") or p.stem)] = p, *got
                else:
                    try:                                        # another kind of record is no trouble
                        json.loads(p.read_text(errors="replace").split("\n", 1)[0])
                    except ValueError:
                        unread.append(str(p))
        for name in sorted({*rows, *logs}):
            r, (path, head, length, stop) = rows.get(name), logs.get(name, (None, {}, None, None))
            if not r and head.get("source") != "real":
                continue
            start, from_file = when((r or {}).get("started_at") or head.get("started_at")), False
            if start is None and path:                          # the log was closed when the arm had stopped
                start, from_file = datetime.datetime.fromtimestamp(path.stat().st_mtime, UTC) - datetime.timedelta(seconds=length), True
            if name in out:                                     # for example the calibration motion of a second calibration
                name = f"{folder.name}-{name}"
            if name in out:
                raise SystemExit(f"Trial {name} is there twice")
            seconds = length if length is not None else (r or {}).get("duration_s", 0.)
            out[name] = dict(trial=name, folder=str(folder), log=path and path.name, log_sha256=path and sha(path), has_result=r is not None, worked=r and r["delivered"],
                             stop=stop or (r or {}).get("metrics", {}).get("stop"), said=(r or {}).get("film"), start=start,
                             start_from="date of the log file" if from_file else "record" if start else None, seconds=seconds)
    return out, unread, broken


def filmed(folder):
    out, other = [], []
    for p in sorted(Path(folder).rglob("*")):
        if not p.is_file():
            continue
        if p.suffix.lower() not in KINDS:
            other.append(str(p.relative_to(folder)))
            continue
        z = clip.probe(p)
        opens = bool(z["seconds"]) and clip.opens(p)
        f = dict(file=str(p.relative_to(folder)), sha256=sha(p), bytes=p.stat().st_size, seconds=z["seconds"], picture=z["size"], recorded=z["recorded"],
                 readable=opens, trial=None, tied_by=None, sure=False, notes=[])
        if not opens:
            f["notes"].append("no picture comes out of this file: it does not count as a film")
        elif z["seconds"] > 2. and p.suffix.lower() not in (".hevc", ".h265", ".h264") and not clip.opens(p, z["seconds"] - 1.):
            f["notes"].append("breaks off: its last second cannot be read")
        if z["size"] and z["size"][0] < z["size"][1]:
            f["notes"].append(f"portrait format ({z['size'][0]} x {z['size'][1]}): the plan asks for landscape, so turn the phone")
        out.append(f)
    return out, other


def spans(film, trial):
    """The recording and the trial in time, [(film from, film to)] and (trial from, trial to), or None. Some phones stamp a film with its
    start, others with its end."""
    if not film["recorded"] or not film["seconds"] or not trial["start"]:
        return None
    long = datetime.timedelta(seconds=film["seconds"])
    return [(s, s + long) for s in (film["recorded"], film["recorded"] - long)], (trial["start"], trial["start"] + datetime.timedelta(seconds=trial["seconds"]))


def covers(film, trial):
    """Does the trial lie inside the recording?"""
    z = spans(film, trial)
    return bool(z) and any(s - SLACK <= z[1][0] and z[1][1] <= e + SLACK for s, e in z[0])


def apart(film, trial):
    """How long before (minus) or after (plus) the trial the film was recorded. 0 when they overlap, None when a time is missing."""
    z = spans(film, trial)
    if not z:
        return None
    (a, b), zero = z[1], datetime.timedelta(0)
    return min((s - b if s > b else e - a if e < a else zero for s, e in z[0]), key=abs)


def ago(gap):
    s = abs(gap.total_seconds())
    return (f"{s:.0f} s" if s < 90 else f"{s / 60:.0f} min" if s < 5400 else f"{s / 3600:.1f} h") + (" before" if gap.total_seconds() < 0 else " after")


def agrees(film, trial, known):
    """Does the time of recording speak for this trial? If the film covers another trial and not this one, it does not."""
    gap = apart(film, trial)
    return gap is not None and abs(gap) <= SLACK and (covers(film, trial) or not any(covers(film, t) for t in known.values()))


def tie(films, known, confirmed=()):
    """Fills trial, tied_by, sure and notes of the films. confirmed: the owner's decisions, the last one of a film counts."""
    names, decided = {n: plain(n) for n in known}, {c["sha256"]: c for c in confirmed}
    for f in films:
        c = decided.get(f["sha256"])
        if c and (c["trial"] is None or c["trial"] in known and stamp(known[c["trial"]]["start"]) == c["started_at"]):
            f.update(trial=c["trial"], tied_by="confirmed", sure=True)
            continue
        if c:
            f["notes"].append(f"was confirmed for {c['trial']}, but that is " + ("another trial now" if c["trial"] in known else "no trial any more") + ": confirm it again")
        stem = plain(Path(f["file"]).stem)
        there = [n for n, p in names.items() if p in stem]
        longest = [n for n in there if not any(names[n] != names[m] and names[n] in names[m] for m in there)]
        if len(longest) == 1:                                   # of two ids that lie in each other, as 01 and 01.1, the time decides
            fit = [n for n in there if agrees(f, known[n], known)]
            f.update(trial=fit[0] if len(fit) == 1 else longest[0], tied_by="id")
        elif there:
            f["notes"].append(f"its name fits several trials: {', '.join(longest)}")
        elif ID.search(stem):
            f["notes"].append(f"its name holds {ID.search(stem)[1]}, and there is no such trial")
    for f in films:
        said = [n for n, t in known.items() if t["said"] and Path(str(t["said"])).name.lower() == Path(f["file"]).name.lower()]
        if f["trial"] is None and not f["tied_by"] and len(said) == 1:
            f.update(trial=said[0], tied_by="record")
        elif f["trial"] and said and said != [f["trial"]]:
            f["notes"].append(f"the record of {', '.join(said)} names this file, " + ("the owner confirmed" if f["tied_by"] == "confirmed" else "its name says") + f" {f['trial']}")
        if f["trial"] and f["tied_by"] in ("id", "record"):
            t, gap = known[f["trial"]], apart(f, known[f["trial"]])
            f["sure"] = agrees(f, t, known) and said in ([], [f["trial"]])
            over = [n for n, u in known.items() if n != f["trial"] and covers(f, u)]
            what = "its name says" if f["tied_by"] == "id" else "a record names it for"
            if gap is None:
                f["notes"].append(f"{what} {f['trial']}, but " + ("the file does not say when it was recorded" if not f["recorded"] else "the time of that trial is not known"))
            elif not agrees(f, t, known):
                f["notes"].append(f"{what} {f['trial']}, but it was recorded " + (f"{ago(gap)} that trial" if gap else "only partly during that trial") + f", over {', '.join(over)}" * bool(over))
    open_films = [f for f in films if f["trial"] is None and not f["tied_by"] and f["readable"]]
    open_trials = [t for n, t in known.items() if n not in {f["trial"] for f in films if f["readable"]}]
    fits = [(f, t) for f in open_films for t in open_trials if covers(f, t)]
    for f, t in fits:
        if sum(g is f for g, _ in fits) == 1 and sum(u is t for _, u in fits) == 1:
            f.update(trial=t["trial"], tied_by="time")
            f["notes"].append(f"recorded over {t['trial']}: a guess by the clock alone")
        else:
            f["notes"].append(f"recorded over {t['trial']}, but not over that one alone")
    for f in films:
        t = known.get(f["trial"])
        if t and f["readable"] and f["seconds"] < t["seconds"]:
            f["notes"].append(f"shorter than the trial ({t['seconds']:.0f} s): not one uncut take")
    return films


def stamp(t):
    return t and t.astimezone(UTC).isoformat(timespec="seconds")


def index(folder, tries, confirmed=()):
    known, unread, broken = trials(tries)
    films, other = filmed(folder)
    tie(films, known, confirmed)
    have = lambda n, sure: [f["file"] for f in films if f["trial"] == n and f["readable"] and f["sure"] is sure]
    rows = [dict(trial=n, films=have(n, True), to_confirm=have(n, False), unreadable=[f["file"] for f in films if f["trial"] == n and not f["readable"]], said=t["said"], worked=t["worked"],
                 stop=t["stop"], has_result=t["has_result"], started_at=stamp(t["start"]), start_from=t["start_from"], seconds=round(t["seconds"], 1), log=t["log"], log_sha256=t["log_sha256"],
                 folder=t["folder"]) for n, t in known.items()]
    bare = [r["trial"] for r in rows if not r["films"] and not r["to_confirm"]]
    good = [f for f in films if f["readable"]]
    return dict(format="film-index/2", made=stamp(datetime.datetime.now(UTC)), films_folder=str(folder), tries_folders=[str(t) for t in tries],
                counts=dict(trials=len(rows), with_film=sum(bool(r["films"]) for r in rows), to_confirm=sum(bool(r["to_confirm"]) and not r["films"] for r in rows), without_film=len(bare),
                            films=len(good), films_without_trial=sum(f["trial"] is None for f in good), unreadable=len(films) - len(good), trials_with_several_films=sum(len(r["films"]) > 1 for r in rows)),
                trials_without_film=bare, films_without_trial=[f["file"] for f in good if f["trial"] is None], confirmed=list(confirmed),
                films=[dict(f, recorded=stamp(f["recorded"])) for f in films], trials=rows, other_files=other, unread_logs=unread, damaged_lines=broken)


def report(z):
    c = z["counts"]
    out = [f"{c['with_film']} of {c['trials']} real trials have a film for certain, {c['to_confirm']} have one to confirm, {c['without_film']} have none; "
           f"{c['films']} films, {c['films_without_trial']} without a trial" + f", {c['unreadable']} more files that cannot be read" * bool(c["unreadable"])]
    by = dict(id="its name", record="its record", time="the clock alone")
    out += [f"  TO CONFIRM: {f['file']} -> {f['trial']}, by {by[f['tied_by']]}. After looking at the card in the film: python -m film confirm {f['file']!r} {f['trial']}"
            for f in z["films"] if f["trial"] and f["readable"] and not f["sure"]]
    said = {r["trial"]: r["said"] for r in z["trials"]}
    out += [f"  no film: {n}" + f" (the record says: {said[n]})" * bool(said[n]) for n in z["trials_without_film"]]
    out += [f"  no trial: {n}" for n in z["films_without_trial"]]
    out += [f"  {f['file']}: {note}" for f in z["films"] for note in f["notes"]]
    out += [f"  {r['trial']}: several films, {', '.join(r['films'])}" for r in z["trials"] if len(r["films"]) > 1]
    out += [f"  {line}; its trial counts only if its log is there" for line in z["damaged_lines"]]
    out += [f"  not a log that can be read, look at it by hand: {n}" for n in z["unread_logs"]]
    out += [f"  other files in the folder: {', '.join(z['other_files'])}"] * bool(z["other_files"])
    return "\n".join(out)


def old(out):
    """The index as it stands, or an empty one. It holds the owner's decisions, so one that cannot be read is not written over."""
    if not out.exists():
        return {}
    try:
        return json.loads(out.read_text())
    except ValueError:
        raise SystemExit(f"{out} cannot be read and may hold the owner's decisions. Move it aside by hand, then run this again") from None


def main(films=None, tries=(), out=None, confirm=None, ask=input):
    films, out = films or REAL, safe(out or FILMS / "real.json")
    if not films.is_dir():
        raise SystemExit(f"No folder {films}")
    if films.resolve() in (out.resolve(), *out.resolve().parents):
        raise SystemExit("The index does not go into the folder of the films")
    before = old(out)
    if confirm and not tries:
        tries = [Path(t) for t in before.get("tries_folders", ())]
    tries = tries or sorted(p for p in WORK.glob("*/private/*") if p.is_dir())
    z = index(films, tries, before.get("confirmed", ()))
    if confirm:
        z = index(films, tries, [*z["confirmed"], decision(z, *confirm, ask)])
    tmp = safe(out.with_suffix(".part"))
    tmp.write_text(json.dumps(z, indent=1) + "\n")
    tmp.replace(out)
    print(report(z) + f"\ntries read from: {', '.join(map(str, tries)) or 'nowhere, no folder private/tries yet'}\nindex: {out}")


def decision(z, name, trial, ask):
    """The owner says which trial a film shows, or none. The film keeps its name: the decision goes into the index."""
    f = next((f for f in z["films"] if f["file"] == name or Path(name).is_file() and sha(name) == f["sha256"]), None)
    t = next((t for t in z["trials"] if t["trial"] == trial), None)
    if not f:
        raise SystemExit(f"No film {name} in {z['films_folder']}. There are: {', '.join(x['file'] for x in z['films']) or 'none'}")
    if not f["readable"]:
        raise SystemExit(f"{name} gives no picture, so it cannot show a trial")
    if not t and trial != "none":
        raise SystemExit(f"No trial {trial}. There are: {', '.join(x['trial'] for x in z['trials']) or 'none'}; or say none")
    if ask is input and not sys.stdin.isatty():
        raise SystemExit("This is the owner's decision. Run it yourself in a terminal window; no program answers the question")
    print(f"{f['file']}: recorded {f['recorded'] or 'at an unknown time'}, {f['seconds']:.0f} s long\n{trial}: " + (f"started {t['started_at']}, {t['seconds']:.0f} s long" if t else "this film shows no trial"))
    if ask(f"Have you looked at the film, and does its card say {trial}? Type yes " if t else "Have you looked at the film, and does it show no trial? Type yes ").strip().lower() != "yes":
        raise SystemExit("Nothing changed")
    return dict(file=f["file"], sha256=f["sha256"], trial=t and trial, started_at=t and t["started_at"], confirmed_at=stamp(datetime.datetime.now(UTC)))


def certain(film, log, out=None):
    """-> (film, trial) as they stand in the index, if match has tied this very film to the trial of this very log for certain. film/beside.py
    asks before it calls a film real."""
    z = old(out or FILMS / "real.json")
    f = next((f for f in z.get("films", ()) if f["sha256"] == sha(film)), None)
    t = next((t for t in z.get("trials", ()) if t["log_sha256"] == sha(log)), None)
    if not f or not t:
        raise SystemExit(f"{film if not f else log} is not in the index of the real films. Run python -m film match first")
    if f["trial"] != t["trial"]:
        raise SystemExit(f"{film} is tied to {f['trial'] or 'no trial'}, and this log is that of {t['trial']}")
    if not f["sure"] or not f["readable"]:
        raise SystemExit(f"That {film} shows {t['trial']} is only a guess: {'; '.join(f['notes'])}. Look at it, then python -m film confirm {f['file']!r} {t['trial']}")
    return f, t
