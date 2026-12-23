"""Ties the phone films of real trials to the logs of these trials and says what is missing. Reads the films, copies nothing, deletes
nothing and writes nothing into their folder: the index is work/films/real.json.

A trial is a line of package 4's tries.jsonl (run/1, source real) with its log ID.jsonl (robot-run/1) beside it, or a log of the
real arm that has no line, because the program broke off. A film belongs to a trial, in this order,
  id      when the trial's id stands in its file name; capitals, spaces and other separators do not matter
  record  when the trial's record names the file
  time    when it was recorded over exactly one trial that has no film yet, and no other film was
Anything else is left open and listed. A missing film does not void a trial, but the count says how many are missing.
"""
import datetime
import json
from pathlib import Path
import re

from rig import record

from . import FILMS, REAL, WORK, clip
from .shoot import sha

KINDS = (".mp4", ".mov", ".m4v")
SLACK = datetime.timedelta(seconds=10)
UTC = datetime.timezone.utc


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


def trials(folders):
    """-> ({id: trial} for every motion of the real arm that these folders know of, [files that are no log])"""
    out, unread = {}, []
    for folder in map(Path, folders):
        rows = {}
        if (folder / "tries.jsonl").exists():
            for line in (folder / "tries.jsonl").read_text().splitlines():
                r = json.loads(line)
                if r["source"] == "real":
                    q = r["request"]
                    rows[r.get("trial") or f"{q['set']}-{q['task']}-{q['index']:02d}"] = r
        logs = {p.name.removesuffix(".jsonl"): p for p in sorted(folder.glob("*.jsonl")) if p.name != "tries.jsonl"}
        logs.update({p.name.removesuffix(".old"): p for p in sorted(folder.glob("*.old"))})       # arm/run.py: an earlier motion of that name
        for name in sorted({*rows, *logs}):
            r, path, head, length, stop = rows.get(name), logs.get(name), {}, None, None
            if path:
                got = logged(path)
                if got:
                    head, length, stop = got
                else:
                    unread.append(str(path))
                if not r and head.get("source") != "real":
                    continue
            start, from_file = when((r or {}).get("started_at") or head.get("started_at")), False
            if start is None and path:                          # the log was closed when the arm had stopped
                start, from_file = datetime.datetime.fromtimestamp(path.stat().st_mtime, UTC) - datetime.timedelta(seconds=length), True
            if name in out:
                raise SystemExit(f"Trial {name} is in two folders")
            seconds = length if length is not None else (r or {}).get("duration_s", 0.)
            out[name] = dict(trial=name, folder=str(folder), log=path and path.name, has_result=r is not None, worked=r and r["delivered"], stop=stop or (r or {}).get("metrics", {}).get("stop"),
                             said=(r or {}).get("film"), start=start, start_from="date of the log file" if from_file else "record" if start else None, seconds=seconds)
    return out, unread


def filmed(folder):
    out, other = [], []
    for p in sorted(Path(folder).rglob("*")):
        if not p.is_file():
            continue
        if p.suffix.lower() not in KINDS:
            other.append(str(p.relative_to(folder)))
            continue
        z = clip.probe(p)
        out.append(dict(file=str(p.relative_to(folder)), sha256=sha(p), bytes=p.stat().st_size, seconds=z["seconds"], picture=z["size"], recorded=z["recorded"],
                        readable=z["seconds"] is not None, trial=None, tied_by=None, notes=[]))
    return out, other


def covers(film, trial):
    """Does the trial lie inside the recording? Some phones stamp a film with its start, others with its end."""
    if not film["recorded"] or not film["seconds"] or not trial["start"]:
        return False
    a, long = trial["start"], datetime.timedelta(seconds=film["seconds"])
    b = a + datetime.timedelta(seconds=trial["seconds"])
    return any(s - SLACK <= a and b <= s + long + SLACK for s in (film["recorded"], film["recorded"] - long))


def tie(films, known):
    """Fills trial, tied_by and notes of the films."""
    names = {n: plain(n) for n in known}
    for f in films:
        there = [n for n, p in names.items() if p in plain(Path(f["file"]).stem)]
        there = [n for n in there if not any(names[n] != names[m] and names[n] in names[m] for m in there)]     # the longest id wins
        if len(there) == 1:
            f.update(trial=there[0], tied_by="id")
        elif there:
            f["notes"].append(f"its name fits several trials: {', '.join(there)}")
    for f in films:
        said = [n for n, t in known.items() if t["said"] and Path(str(t["said"])).name.lower() == Path(f["file"]).name.lower()]
        if f["trial"] is None and len(said) == 1:
            f.update(trial=said[0], tied_by="record")
        elif f["trial"] and said and said != [f["trial"]]:
            f["notes"].append(f"the record of {', '.join(said)} names this file, its name says {f['trial']}")
    open_films = [f for f in films if f["trial"] is None]
    open_trials = [t for n, t in known.items() if n not in {f["trial"] for f in films}]
    fits = [(f, t) for f in open_films for t in open_trials if covers(f, t)]
    for f, t in fits:
        if sum(g is f for g, _ in fits) == 1 and sum(u is t for _, u in fits) == 1:
            f.update(trial=t["trial"], tied_by="time")
        else:
            f["notes"].append(f"recorded over {t['trial']}, but not over that one alone")
    for f in films:
        t = known.get(f["trial"])
        if not f["readable"]:
            f["notes"].append("the encoder cannot read this file")
        elif t and f["seconds"] < t["seconds"]:
            f["notes"].append(f"shorter than the trial ({t['seconds']:.0f} s): not one uncut take")
    return films


def index(folder, tries):
    known, unread = trials(tries)
    films, other = filmed(folder)
    tie(films, known)
    per = {n: [f["file"] for f in films if f["trial"] == n] for n in known}
    text = lambda t: t and t.astimezone(UTC).isoformat(timespec="seconds")
    rows = [dict(trial=n, films=per[n], said=t["said"], worked=t["worked"], stop=t["stop"], has_result=t["has_result"], started_at=text(t["start"]), start_from=t["start_from"],
                 seconds=round(t["seconds"], 1), log=t["log"], folder=t["folder"]) for n, t in known.items()]
    bare = [r["trial"] for r in rows if not r["films"]]
    return dict(format="film-index/1", made=text(datetime.datetime.now(UTC)), films_folder=str(folder), tries_folders=[str(t) for t in tries],
                counts=dict(trials=len(rows), with_film=len(rows) - len(bare), without_film=len(bare), films=len(films), films_without_trial=sum(f["trial"] is None for f in films),
                            trials_with_several_films=sum(len(r["films"]) > 1 for r in rows)),
                trials_without_film=bare, films_without_trial=[f["file"] for f in films if f["trial"] is None],
                films=[dict(f, recorded=text(f["recorded"])) for f in films], trials=rows, other_files=other, unread_logs=unread)


def report(z):
    c = z["counts"]
    out = [f"{c['with_film']} of {c['trials']} real trials have a film, {c['without_film']} are missing one; {c['films']} films, {c['films_without_trial']} without a trial"]
    said = {r["trial"]: r["said"] for r in z["trials"]}
    out += [f"  no film: {n}" + f" (the record says: {said[n]})" * bool(said[n]) for n in z["trials_without_film"]]
    out += [f"  no trial: {n}" for n in z["films_without_trial"]]
    out += [f"  {f['file']}: {note}" for f in z["films"] for note in f["notes"]]
    out += [f"  {r['trial']}: several films, {', '.join(r['films'])}" for r in z["trials"] if len(r["films"]) > 1]
    out += [f"  not a log that can be read, look at it by hand: {n}" for n in z["unread_logs"]]
    return "\n".join(out)


def main(films=None, tries=(), out=None):
    films, out = films or REAL, out or FILMS / "real.json"
    tries = tries or sorted(WORK.glob("*/private/tries"))
    if not films.is_dir():
        raise SystemExit(f"No folder {films}")
    if films.resolve() in (out.resolve(), *out.resolve().parents):
        raise SystemExit("The index does not go into the folder of the films")
    z = index(films, tries)
    tmp = out.with_suffix(".part")
    tmp.write_text(json.dumps(z, indent=1) + "\n")
    tmp.replace(out)
    print(report(z) + f"\ntries read from: {', '.join(map(str, tries)) or 'nowhere, no folder private/tries yet'}\nindex: {out}")
