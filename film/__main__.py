"""Films of scored runs, and the index of the films of real trials.

  python -m film fill WHO=BATCH ...                    name the lists of package 3 that the clips wait for: all, feel, cabinet. Once each, when the list
                                                      is finished and a separate agent has reproduced it
  python -m film run WHO                               make the runs of an entry of film/shots.json that names its commit, through the queue: only the requests that its clips show
  python -m film pick [CLIP ...]                       apply the rules of film/shots.json to finished batches
  python -m film shoot CLIP [--batch NAME]             replay the runs a clip needs: through the queue as batch NAME, else as smoke runs
  python -m film shoot --run BATCH/CONTROLLER/INDEX/CONDITION        the same for one run of your choice. A batch that holds two sets of requests has every
                                                      number twice: then write /SET behind it, for example p3j-r6/camera/4/firstbuild/dev150
  python -m film draw CLIP                            draw a clip of film/shots.json; also grid CLIP and pair CLIP. The clips 6-mock-* show tries of the
                                                      mock arm (film/mock.py): pick, shoot and draw take them by name like the others. With --name N the film
                                                      gets that name. A finished film stays where it is without --replace. With it the older one goes to older/
  python -m film draw|grid|pair --run ... [--name N]   the same for runs of your choice; the clip then says it was picked by hand
  python -m film reel [--drop-missing]                 join clips with title cards, as film/shots.json says
  python -m film check [NAME ...]                      are the finished films still true today: their notes, takes and records, and the words that no real arm has
                                                      moved? Names those to draw again. Run it after the first real trial, and before a film leaves the laptop
  python -m film away NAME ...                         put finished films aside into work/films/sim/older, with their notes. Nothing is deleted
  python -m film rehearse                              print the jobs of the rehearsal that clip 6 shows, by the rule in film/shots.json, for python -m simq submit --entry arm.run:milestone
  python -m film list REHEARSALS FAULTS                write film/clip6.json, the tries of the mock arm that clip 6 shows, by package 4's rule from two finished batches. The present
                                                      forecast for the real arm (arm/results/forecast.json) stands beside the count of the one arm
  python -m film look FILE                             stills of a clip: start, middle, event, end
  python -m film match [--tries DIR ...]               tie the films in work/films/real to the logs of real trials
  python -m film confirm FILM TRIAL                    for the owner: this film shows this trial (or none). Goes into the index, renames nothing
  python -m film beside FILM --log LOG --root DIR      a real film next to the simulated replay of the same trial
  python -m film words BATCH [--contacts NAME]         hold every sentence the clips would say about a finished batch against its records
  python -m film size                                  bytes of everything in work/films/sim

A clip is made only of takes whose final state is that of the record. Drawing uses the GPU for one clip at a time (film/board.py).
"""
import argparse
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(prog="film", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    sub.add_parser("fill").add_argument("pairs", nargs="+", metavar="WHO=BATCH")
    p = sub.add_parser("run")
    p.add_argument("who")
    p.add_argument("--priority", type=int, help="in the queue, where the lead allows another than that of the track")
    sub.add_parser("pick").add_argument("clips", nargs="*")
    for name in ("shoot", "draw", "grid", "pair"):
        p = sub.add_parser(name)
        p.add_argument("clip", nargs="?")
        p.add_argument("--run", action="append", default=[], metavar="BATCH/CONTROLLER/INDEX/CONDITION[/SET]")
        if name == "shoot":
            p.add_argument("--batch", help="name of the queue batch; without it the runs go one by one as smoke runs")
            p.add_argument("--priority", type=int, help="in the queue, where the lead allows another than that of the track")
        else:
            p.add_argument("--name")
            p.add_argument("--speed", type=float, default=1.)
            p.add_argument("--replace", action="store_true", help="take the place of a finished film of that name, which goes to older/")
            p.add_argument("--stills", help="only these moments, in seconds of the clip, as PNG files: 0,3.5,12")
    r = sub.add_parser("reel")
    r.add_argument("--drop-missing", action="store_true")
    r.add_argument("--replace", action="store_true", help="take the place of the finished reel, which goes to older/")
    sub.add_parser("check").add_argument("names", nargs="*", metavar="NAME")
    sub.add_parser("away").add_argument("names", nargs="+", metavar="NAME")
    sub.add_parser("rehearse")
    n = sub.add_parser("list")
    n.add_argument("rehearsals")
    n.add_argument("faults")
    k = sub.add_parser("look")
    k.add_argument("file", type=Path)
    k.add_argument("--at", help="seconds, for example 0,3.5,12")
    m = sub.add_parser("match")
    m.add_argument("--films", type=Path)
    m.add_argument("--tries", type=Path, action="append", default=[])
    m.add_argument("--out", type=Path)
    c = sub.add_parser("confirm")
    c.add_argument("film")
    c.add_argument("trial", help="its id as match prints it, or none")
    s = sub.add_parser("words")
    s.add_argument("batch")
    s.add_argument("--contacts", help="queue batch that holds what the runs touched")
    s.add_argument("--order", action="store_true", help="put that batch into the queue first")
    b = sub.add_parser("beside")
    b.add_argument("film", type=Path)
    b.add_argument("--log", type=Path, required=True)
    b.add_argument("--root", type=Path, required=True, help="a checkout or export with package 4, best of the commit in the log")
    b.add_argument("--start", type=float, required=True, help="second of the film at which the arm's program starts")
    b.add_argument("--name")
    b.add_argument("--replace", action="store_true", help="take the place of a finished film of that name, which goes to older/")
    sub.add_parser("size")
    a = ap.parse_args()
    if a.do == "fill":
        from . import pick
        return pick.fill(a.pairs)
    if a.do == "run":
        from . import pick
        return pick.run(a.who, a.priority)
    if a.do == "pick":
        from . import pick
        return pick.main(a.clips)
    if a.do == "shoot":
        from . import pick, shoot
        if a.clip and pick.shots()["clips"].get(a.clip, {}).get("kind") == "arm":
            from . import mock
            return shoot.make([mock.order(a.clip)], "film.mock:job", a.batch, lambda o: o["clip"], mock.kept, a.priority)
        refs = [shoot.parse(x) for x in a.run] or [r for row in pick.picked(a.clip)["runs"] for r in row]
        return shoot.shoot(refs, a.batch, a.priority)
    if a.do in ("draw", "grid", "pair"):
        from . import draw
        return draw.main(a)
    if a.do == "reel":
        from . import reel
        return reel.main(a.drop_missing, a.replace)
    if a.do == "check":
        from . import check
        return check.main(a.names)
    if a.do == "away":
        from . import clip
        return clip.away(a.names)
    if a.do == "rehearse":
        import json
        from . import mock
        return print(*map(json.dumps, mock.jobs()), sep="\n")
    if a.do == "list":
        from . import mock
        return mock.collect(a.rehearsals, a.faults)
    if a.do == "look":
        from . import clip
        return print(*clip.look(a.file, a.at and [float(x) for x in a.at.split(",")]), sep="\n")
    if a.do == "match":
        from . import match
        return match.main(a.films, a.tries, a.out)
    if a.do == "confirm":
        from . import match
        return match.main(confirm=(a.film, a.trial))
    if a.do == "words":
        from . import proof
        return proof.submit(a.batch, a.contacts) if a.order else proof.main(a.batch, a.contacts)
    if a.do == "beside":
        from . import beside
        return beside.main(a)
    from . import clip
    return print(clip.size())


if __name__ == "__main__":
    main()
